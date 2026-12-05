// L1 instruction cache: US5721855 Fig. 4 instruction cache 420 with snoop
// logic 455; C7 §7.3.1/Fig. 7.6 (stage 11 next-IP selection, 12-13 cache
// access). P6: 8 KiB, 4-way, 32-byte lines, virtually indexed and
// physically tagged (Gwennap 1995 Table 2), non-blocking. z86 v16 M2
// (doc/specification/cache.md): 8 KiB, 4-way, 16-byte lines, 128 sets, VIPT,
// blocking. One way is 2 KiB, inside a page, so the stage-11 linear index is
// also the physical one.
//
// Stage 11 (lookup) reads all four ways' tags and data with page-offset
// bits. Stage 12 (commit) compares the physical tag from the ITLB with each
// way and the current valid bits; a hit's line is registered for stage 13.
// A miss, or any uncacheable fetch, sends one 16-byte line read to the EBL
// and blocks further commits until the line returns. Cacheable fills install
// into the first invalid way, else the pseudo-LRU victim.
//
// Coherence: invalidate_valid names a physical line written by the CPU or a
// platform master (bbl.sv). A duplicate tag array (snoop logic 455) is read
// on arrival and matching ways are cleared on the next clock; a matching
// pending fill is poisoned (returned, not installed). A stage-11 sample that
// an install or snoop to its set may have outdated is marked stale; its
// commit re-reads the set (one replay clock) instead of trusting it.
module l1_icache
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int          SIZE_KIB        = L1I_KIB,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000,
    parameter bit          MARK_CACHE_EN   = L1I_MARK_CACHE_EN
) (
    input  logic         clk,
    input  logic         reset_n,
    input  logic         lookup_valid,
    input  logic [31:0]  lookup_linear,
    input  logic         req_valid,
    output logic         req_ready,
    input  logic [31:0]  req_addr,
    input  logic [31:0]  req_id,
    input  logic         req_bypass,
    input  logic         cr0_cd,
    output logic         resp_valid,
    input  logic         resp_ready,
    (* extract_reset = "no" *) output logic [31:0]  resp_id,
    (* extract_reset = "no" *) output logic [127:0] resp_data,
    (* extract_reset = "no" *) output ild_byte_pre_t [15:0] resp_pre,
    output icache_mark_line_t    resp_marks,
    input  icache_mark_wb_t      mark_wb,
    input  logic         invalidate_all,
    input  logic         invalidate_valid,
    input  logic [31:0]  invalidate_addr,
    output logic         mem_valid,
    input  logic         mem_ready,
    output logic [31:0]  mem_addr,
    output logic [31:0]  mem_data,
    output logic [3:0]   mem_be,
    output logic         mem_write,
    output logic         mem_line,
    output logic         mem_io,
    output logic         mem_bypass,
    input  logic         mem_resp_valid,
    input  logic [127:0] mem_resp_data,
    output logic [31:0]  hits,
    output logic [31:0]  misses,
    output logic [31:0]  merges,         // replays of an outdated stage-11 sample
    output logic         ev_hit,
    output logic         ev_miss,
    // Self-modifying-code snoop (US5721855 Fig. 4 snoop 455 / US5434987):
    // read-only tag probe for STA and SAB set-conflict stall for stage 11/12.
    input  logic         smc_probe_valid = 1'b0,
    input  logic [31:0]  smc_probe_addr  = 32'd0,
    output logic         smc_l1_hit,
    output logic         snoop_busy,
    input  sb_sab_t      sb_sab          = '0,
    input  logic         dcu_store_valid = 1'b0,
    input  logic [27:0]  dcu_store_set   = 28'd0
);
    localparam int WAYS = (SIZE_KIB <= 8) ? 2 : 4;
    localparam int WAY_BITS = $clog2(WAYS);
    localparam int SET_BITS = 8, TAG_BITS = 32 - SET_BITS - 4;
    typedef logic [SET_BITS-1:0] set_t;
    typedef logic [TAG_BITS-1:0] tag_t;
    function automatic set_t set_of(input logic [31:0] a);
        return a[SET_BITS+3:4];
    endfunction
    function automatic tag_t tag_of(input logic [31:0] a);
        return a[31:SET_BITS+4];
    endfunction

    logic [WAYS-1:0] valid [1<<SET_BITS];
    (* ram_style = "distributed" *) logic plru0_ram [1<<SET_BITS];
    logic plru_fill_b0, plru_fill_b1, plru_fill_b2;
    initial begin
        for (int s = 0; s < (1 << SET_BITS); s++) plru0_ram[s] = 1'b0;
    end
    logic sample_valid, sample_stale;
    set_t sample_set;
    logic miss_active, miss_sent, miss_cacheable, miss_no_alloc, miss_bypass, miss_poisoned;
    (* extract_reset = "no" *) logic [31:0] miss_line, miss_id;
    logic snoop_s2;
    set_t snoop_set;
    (* extract_reset = "no" *) tag_t snoop_tag;
    sb_sab_t      sb_sab_local_q;
    (* extract_reset = "no" *) logic [7:0]   sb_sab_set1_q[NST];
    logic [NST-1:0] sb_sab_wrap_q;
    logic         dcu_store_valid_local_q;
    (* extract_reset = "no" *) logic [27:0]  dcu_store_set_local_q;
    logic smc_s2_valid_q, smc_s2_t1_hit_q;
    (* extract_reset = "no" *) logic [31:4] smc_s2_line_q;
    localparam int PRE_BITS = $bits(ild_byte_pre_t) * 16;
    localparam int LINE_WORD_BITS = 128 + PRE_BITS;
    logic [LINE_WORD_BITS-1:0] way_word [WAYS];
    tag_t way_tag [WAYS], snoop_way_tag [WAYS], smc_way_tag [WAYS];
    ild_byte_pre_t [15:0] fill_pre;
    assign fill_pre = ild_predecode_line(mem_resp_data);

    // 12: tag compare against the stage-11 sample and the current valid bits.
    // Pre-match 8-bit page-offset line index (`req_addr[11:4]`, invariant across ITLB)
    // before qualifying with ITLB physical tag `[31:12]`, keeping `sab_conflict` local.
    logic replay, cacheable, accept, fresh_nosab;
    (* max_fanout = 40 *) logic hit;
    (* keep = "true" *) logic sab_conflict, fresh;
    logic [WAYS-1:0]     hit_way;
    (* max_fanout = 40 *) logic [WAY_BITS-1:0] hit_way_idx;
    logic [LINE_WORD_BITS-1:0] hit_word;
    logic [NST-1:0] sab_lo_match, sab_hi_match;
    logic dcu_lo_match;
    // 12: compare compressed SAB line0 + wrapped set1 against ITLB physical address
    // using one shared `req_pfn_m1` subtractor (replaces 12x28b adders + 12x20b comparators).
    always_comb begin : stage12_sab_prematch
        logic [19:0] req_pfn_m1;
        req_pfn_m1 = req_addr[31:12] - 20'd1;
        for (int r = 0; r < NST; r++) begin
            logic lo0, lo1;
            logic [19:0] exp_pfn;
            lo0 = sb_sab_local_q[r].valid && (sb_sab_local_q[r].line0[7:0] == req_addr[11:4]);
            lo1 = sb_sab_local_q[r].valid && sb_sab_local_q[r].crosses_16b && (sb_sab_set1_q[r] == req_addr[11:4]);
            exp_pfn = (lo1 && sb_sab_wrap_q[r]) ? req_pfn_m1 : req_addr[31:12];
            sab_lo_match[r] = lo0 || lo1;
            sab_hi_match[r] = sb_sab_local_q[r].line0[27:8] == exp_pfn;
        end
        dcu_lo_match = dcu_store_valid_local_q && (dcu_store_set_local_q[7:0] == req_addr[11:4]);
    end
    always_comb begin : stage12_compare
        cacheable = !req_bypass && l2_cacheable(req_addr, CACHEABLE_LIMIT);
        sab_conflict = req_valid && ((|(sab_lo_match & sab_hi_match)) ||
            (dcu_lo_match && (dcu_store_set_local_q[27:8] == req_addr[31:12])));
        fresh_nosab = sample_valid && !sample_stale && sample_set == set_of(req_addr) &&
                      !(snoop_s2 && snoop_set == set_of(req_addr));
        fresh = fresh_nosab && !sab_conflict;
        hit_way_idx = '0;
        for (int w = 0; w < WAYS; w++) begin
            hit_way[w] = valid[set_of(req_addr)][w] && way_tag[w] == tag_of(req_addr);
            if (hit_way[w]) hit_way_idx = WAY_BITS'(w);
        end
        // Binary-encoded 4:1 mux (LUT6F7) for 240-bit {predecode, line_data} instead of 4-way OR.
        hit_word = way_word[hit_way_idx];
        hit = cacheable && fresh && |hit_way;
        req_ready = reset_n && !invalidate_all && !miss_active && (!resp_valid || resp_ready) &&
                    !sab_conflict && (!cacheable || fresh);
        accept = req_valid && req_ready;
        replay = req_valid && cacheable && !fresh_nosab && !miss_active && !invalidate_all;
    end

    // 11 (lookup) or a stage-12 replay: one read of every way's arrays.
    // Keep physical URAM/BRAM read ports enabled every cycle (`ram_read_en = 1'b1`) and select
    // `req_addr` on any stalled/replaying Stage-12 request else `lookup_linear`, completely
    // severing 33-level `cs_base -> ISB -> lookup_valid` from URAM `EN_A`.
    wire read_enable     = lookup_valid || replay;
    wire hold_req_sample = req_valid && !accept && sample_valid;
    wire set_t read_set  = replay ? set_of(req_addr) : set_of(lookup_linear);
    wire set_t ram_read_set = (replay || hold_req_sample) ? set_of(req_addr) : set_of(lookup_linear);
    wire ram_read_en     = 1'b1;
    assign snoop_busy = invalidate_valid || snoop_s2;

    // SMC probe stage 2 (US5721855 Fig. 4 snoop 455): compare registered SMC
    // tag copy against the probed line plus any matching in-flight fill/request.
    always_comb begin : smc_tag_compare
        set_t p_set;
        tag_t p_tag;
        p_set = smc_s2_line_q[SET_BITS+3:4];
        p_tag = smc_s2_line_q[31:SET_BITS+4];
        smc_l1_hit = smc_s2_valid_q && (smc_s2_t1_hit_q ||
            (miss_active && miss_line[31:4] == smc_s2_line_q) ||
            (req_valid && req_addr[31:4] == smc_s2_line_q));
        if (smc_s2_valid_q) begin
            for (int w = 0; w < WAYS; w++)
                if (valid[p_set][w] && smc_way_tag[w] == p_tag)
                    smc_l1_hit = 1'b1;
        end
    end

    // Fill: install into the first invalid way, else the pseudo-LRU victim.
    wire set_t fill_set = set_of(miss_line);
    wire fill_line_snooped = invalidate_all ||
        (invalidate_valid && invalidate_addr[31:4] == miss_line[31:4]);
    wire install = miss_active && mem_resp_valid && miss_cacheable && !miss_no_alloc && !miss_poisoned &&
                   !fill_line_snooped;
    logic [WAY_BITS-1:0] victim;
    assign plru_fill_b0 = plru0_ram[fill_set];
    generate
        if (WAYS > 2) begin : gen_plru_4way
            (* ram_style = "distributed" *) logic plru1_ram [1<<SET_BITS];
            (* ram_style = "distributed" *) logic plru2_ram [1<<SET_BITS];
            initial begin
                for (int s = 0; s < (1 << SET_BITS); s++) begin
                    plru1_ram[s] = 1'b0;
                    plru2_ram[s] = 1'b0;
                end
            end
            assign plru_fill_b1 = plru1_ram[fill_set];
            assign plru_fill_b2 = plru2_ram[fill_set];
            // 12/fill: update 4-way PLRU sub-trees in distributed 256x1 LUTRAMs (accept && hit and install are mutually exclusive).
            always_ff @(posedge clk) begin : update_plru_12
                if (accept && hit) begin
                    if (hit_way[0] || hit_way[1]) plru1_ram[set_of(req_addr)] <= hit_way[0];
                    if (hit_way[2] || hit_way[3]) plru2_ram[set_of(req_addr)] <= hit_way[2];
                end else if (install) begin
                    if (!victim[1]) plru1_ram[fill_set] <= !victim[0];
                    else            plru2_ram[fill_set] <= !victim[0];
                end
            end
        end else begin : gen_plru_2way
            assign plru_fill_b1 = 1'b0;
            assign plru_fill_b2 = 1'b0;
        end
    endgenerate
    // 12/fill: update root PLRU bit in distributed 256x1 LUTRAM.
    always_ff @(posedge clk) begin : update_plru_0
        if (accept && hit) begin
            if (WAYS == 2) plru0_ram[set_of(req_addr)] <= hit_way[0];
            else           plru0_ram[set_of(req_addr)] <= (hit_way[0] || hit_way[1]);
        end else if (install) begin
            if (WAYS == 2) plru0_ram[fill_set] <= !victim[0];
            else           plru0_ram[fill_set] <= !victim[(WAYS > 2) ? 1 : 0];
        end
    end
    // Fill: select invalid way first, else distributed-LUTRAM PLRU victim.
    always_comb begin
        victim = WAY_BITS'(plru4_victim({plru_fill_b2, plru_fill_b1, plru_fill_b0}, WAYS == 2));
        for (int w = WAYS - 1; w >= 0; w--) if (!valid[fill_set][w]) victim = WAY_BITS'(w);
    end

    generate
        for (genvar w = 0; w < WAYS; w++) begin : way
            wire write = install && victim == WAY_BITS'(w);
            sdp_ram #(.WIDTH(LINE_WORD_BITS), .ADDR_BITS(SET_BITS), .STYLE("block")) data (
                .clk, .write_enable(write), .write_address(fill_set), .write_data({fill_pre, mem_resp_data}),
                .read_enable(ram_read_en), .read_address(ram_read_set), .read_data(way_word[w]));
            sdp_ram #(.WIDTH(TAG_BITS), .ADDR_BITS(SET_BITS), .STYLE("block")) tag (
                .clk, .write_enable(write), .write_address(fill_set), .write_data(tag_of(miss_line)),
                .read_enable(ram_read_en), .read_address(ram_read_set), .read_data(way_tag[w]));
            // Snoop logic 455's copy, read when an invalidation arrives.
            sdp_ram #(.WIDTH(TAG_BITS), .ADDR_BITS(SET_BITS), .STYLE("block")) snoop_tag_copy (
                .clk, .write_enable(write), .write_address(fill_set), .write_data(tag_of(miss_line)),
                .read_enable(invalidate_valid), .read_address(set_of(invalidate_addr)),
                .read_data(snoop_way_tag[w]));
            // Snoop logic 455's read-only STA SMC probe copy.
            sdp_ram #(.WIDTH(TAG_BITS), .ADDR_BITS(SET_BITS), .STYLE("block")) smc_tag_copy (
                .clk, .write_enable(write), .write_address(fill_set), .write_data(tag_of(miss_line)),
                .read_enable(smc_probe_valid), .read_address(set_of(smc_probe_addr)),
                .read_data(smc_way_tag[w]));
        end
    endgenerate

    // Co-located 4-way BRAM ILD mark cache (Stage 11-13, FULL profile):
    // indexed directly by L1I (set, way) with 4-entry response-ID tracker and
    // 16-bit epoch stored in the spare bits of each 72-bit RAMB36E2 (0 valid FFs, 0 tag LUTs).
    localparam int MC_BITS     = 54;
    localparam int MC_EPOCH_W  = 16;
    localparam int MC_RAM_BITS = MC_BITS + MC_EPOCH_W; // 70 <= 72 bits/RAMB36E2
    generate
        if (MARK_CACHE_EN) begin : gen_mark_cache
            logic [MC_EPOCH_W-1:0] mc_epoch_q;
            logic [MC_RAM_BITS-1:0] mc_word [WAYS];
            logic                 sample_mc_stale;
            logic [3:0]           mc_trk_valid;
            logic [5:0]           mc_trk_id [4];
            set_t                 mc_trk_set [4];
            logic [WAY_BITS-1:0]  mc_trk_way [4];
            logic [1:0]           mc_trk_ptr;
            logic                 wb_hit, wb_do;
            logic [1:0]           wb_idx;
            set_t                 wb_set;
            logic [WAY_BITS-1:0]  wb_way;
            logic [MC_BITS-1:0]   wb_data;
            logic                 hit_mc_valid;
            logic [MC_BITS-1:0]   hit_mc_word;
            logic [MC_RAM_BITS-1:0] hit_mc_raw;

            // 13L->L1I: resolve ILD mark writeback block_id to its tracked physical (set, way).
            always_comb begin : mc_wb_resolve
                wb_hit = 1'b0;
                wb_idx = 2'd0;
                wb_set = '0;
                wb_way = '0;
                for (int k = 0; k < 4; k++) begin
                    if (mc_trk_valid[k] && mc_trk_id[k] == mark_wb.block_id) begin
                        wb_hit = 1'b1;
                        wb_idx = 2'(k);
                        wb_set = mc_trk_set[k];
                        wb_way = mc_trk_way[k];
                    end
                end
                // Install owns the single BRAM write port to clear victim epoch to 0;
                // snooped ways clear `valid[snoop_set][w]` so they cannot hit before next install.
                wb_do        = mark_wb.valid && wb_hit && !invalidate_all && !snoop_s2 && !install &&
                               (mc_epoch_q != {MC_EPOCH_W{1'b1}});
                wb_data      = {mark_wb.code32, mark_wb.marked_end, mark_wb.start, mark_wb.opcode, mark_wb.last};
                hit_mc_raw   = mc_word[hit_way_idx];
                hit_mc_word  = hit_mc_raw[MC_BITS-1:0];
                hit_mc_valid = !sample_mc_stale && (mc_epoch_q != {MC_EPOCH_W{1'b1}}) &&
                               (hit_mc_raw[MC_BITS +: MC_EPOCH_W] == mc_epoch_q);
            end

            for (genvar w = 0; w < WAYS; w++) begin : mc_way
                wire mc_inst_clr = install && (victim == WAY_BITS'(w));
                wire mc_write    = mc_inst_clr || (wb_do && (wb_way == WAY_BITS'(w)));
                wire set_t mc_waddr = mc_inst_clr ? fill_set : wb_set;
                wire [MC_RAM_BITS-1:0] mc_wdata = mc_inst_clr ? '0 : {mc_epoch_q, wb_data};
                sdp_ram #(.WIDTH(MC_RAM_BITS), .ADDR_BITS(SET_BITS), .STYLE("block"), .INIT_ZERO(1'b1)) mc_ram (
                    .clk, .write_enable(mc_write), .write_address(mc_waddr), .write_data(mc_wdata),
                    .read_enable(ram_read_en), .read_address(ram_read_set), .read_data(mc_word[w]));
            end

            // 11/12/13/snoop/fill: maintain mark-cache epoch, response-ID tracker, and resp_marks.
            // Keep `mc_trk_{id,set,way}` resetless (gated by `mc_trk_valid`) to cut control sets.
            always_ff @(posedge clk) begin : mc_state_regs
                if (!reset_n) begin
                    mc_epoch_q      <= MC_EPOCH_W'(1);
                    sample_mc_stale <= 1'b0;
                    mc_trk_valid    <= 4'b0;
                    mc_trk_ptr      <= 2'd0;
                    resp_marks      <= '0;
                end else begin
                    if (read_enable)
                        sample_mc_stale <= (wb_do && (wb_set == read_set)) || (install && (fill_set == read_set));
                    else if ((wb_do && (wb_set == ram_read_set || wb_set == sample_set)) ||
                             (install && (fill_set == ram_read_set || fill_set == sample_set)))
                        sample_mc_stale <= 1'b1;

                    if (accept) begin
                        if (hit) begin
                            resp_marks <= hit_mc_valid ? icache_mark_line_t'({1'b1, hit_mc_word}) : '0;
                            for (int k = 0; k < 4; k++)
                                if (mc_trk_valid[k] && mc_trk_id[k] == req_id[5:0])
                                    mc_trk_valid[k] <= 1'b0;
                            mc_trk_valid[mc_trk_ptr] <= 1'b1;
                            mc_trk_ptr               <= mc_trk_ptr + 2'd1;
                        end
                    end
                    if (miss_active && mem_resp_valid) begin
                        resp_marks <= '0;
                    end
                    if (wb_do && !(accept && hit && (wb_idx == mc_trk_ptr))) begin
                        mc_trk_valid[wb_idx] <= 1'b0;
                    end
                    if (snoop_s2) begin
                        for (int w = 0; w < WAYS; w++) begin
                            if (snoop_way_tag[w] == snoop_tag) begin
                                for (int k = 0; k < 4; k++)
                                    if (mc_trk_valid[k] && mc_trk_set[k] == snoop_set && mc_trk_way[k] == WAY_BITS'(w))
                                        mc_trk_valid[k] <= 1'b0;
                            end
                        end
                    end
                    if (install) begin
                        for (int k = 0; k < 4; k++)
                            if (mc_trk_valid[k] && ((mc_trk_set[k] == fill_set && mc_trk_way[k] == victim) ||
                                                    (mc_trk_id[k] == miss_id[5:0])))
                                mc_trk_valid[k] <= 1'b0;
                        mc_trk_valid[mc_trk_ptr] <= 1'b1;
                        mc_trk_ptr               <= mc_trk_ptr + 2'd1;
                    end
                    if (invalidate_all) begin
                        if (mc_epoch_q != {MC_EPOCH_W{1'b1}})
                            mc_epoch_q <= mc_epoch_q + MC_EPOCH_W'(1);
                        mc_trk_valid    <= 4'b0;
                        sample_mc_stale <= 1'b1;
                    end
                end
            end
            // 12/fill: resetless tracker payload FFs (qualified by `mc_trk_valid`).
            always_ff @(posedge clk) begin : mc_trk_payload
                if (accept && hit) begin
                    mc_trk_id[mc_trk_ptr]  <= req_id[5:0];
                    mc_trk_set[mc_trk_ptr] <= set_of(req_addr);
                    mc_trk_way[mc_trk_ptr] <= hit_way_idx;
                end else if (install) begin
                    mc_trk_id[mc_trk_ptr]  <= miss_id[5:0];
                    mc_trk_set[mc_trk_ptr] <= fill_set;
                    mc_trk_way[mc_trk_ptr] <= victim;
                end
            end
        end else begin : gen_no_mark_cache
            logic unused_mc_wb;
            assign unused_mc_wb = ^mark_wb;
            assign resp_marks   = '0;
        end
    endgenerate

    assign mem_valid = miss_active && !miss_sent;
    assign mem_addr = miss_line;
    assign mem_data = 0;
    assign mem_be = 4'hf;
    assign mem_write = 0;
    assign mem_line = 1;
    assign mem_io = 0;
    assign mem_bypass = miss_bypass;

    // 11 sample ownership, 12 commit, 13 response, and the miss, fill,
    // snoop and replacement state they share.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            for (int s = 0; s < (1 << SET_BITS); s++) begin
                valid[s] <= 0;
            end
            sample_valid <= 0; sample_stale <= 0; sample_set <= 0;
            miss_active <= 0; miss_sent <= 0; miss_cacheable <= 0; miss_no_alloc <= 0; miss_bypass <= 0; miss_poisoned <= 0;
            snoop_s2 <= 0; snoop_set <= 0;
            sb_sab_local_q <= '0;
            sb_sab_wrap_q <= '0;
            dcu_store_valid_local_q <= 1'b0;
            smc_s2_valid_q <= 0; smc_s2_t1_hit_q <= 0;
            resp_valid <= 0;
            ev_hit <= 1'b0; ev_miss <= 1'b0;
`ifndef Z86_HARDWARE
            hits <= 0; misses <= 0; merges <= 0;
`endif
        end else begin
            ev_hit <= 1'b0;
            ev_miss <= 1'b0;
            // 13: the registered response is held until consumed.
            if (resp_valid && resp_ready) resp_valid <= 0;
            // 11: a lookup or replay samples its set; idle cycles with no stalled req drop sample_valid
            // so the unconditional URAM read never exposes an unowned set.
            if (read_enable) begin
                sample_valid <= 1;
                sample_stale <= 0;
                sample_set <= read_set;
            end else if (accept || !req_valid) begin
                sample_valid <= 0;
            end
            // Local FF copy of MOB/DCU store set filters (US5434987) — breaks cross-chip path.
            sb_sab_local_q          <= sb_sab;
            for (int r = 0; r < NST; r++) begin
                sb_sab_set1_q[r] <= sb_sab[r].line0[7:0] + 8'd1;
                sb_sab_wrap_q[r] <= (sb_sab[r].line0[7:0] == 8'hff);
            end
            dcu_store_valid_local_q <= dcu_store_valid;
            dcu_store_set_local_q   <= dcu_store_set;
            // An install, an arriving snoop, or an overlapping SAB/DCU store in the sampled set outdates it.
            if ((install && fill_set == (read_enable ? read_set : sample_set)) ||
                (invalidate_valid && set_of(invalidate_addr) == (read_enable ? read_set : sample_set)) ||
                (sample_valid && !read_enable && sab_conflict))
                sample_stale <= 1;
`ifndef Z86_HARDWARE
            if (replay) merges <= merges + 1;
`endif
            // 12: a hit answers at 13; a miss owns the single fill.
            if (accept) begin
                if (hit) begin
                    ev_hit <= 1'b1;
`ifndef Z86_HARDWARE
                    hits <= hits + 1;
`endif
                    resp_valid <= 1;
                    resp_id <= req_id;
                    {resp_pre, resp_data} <= hit_word;
                end else begin
                    ev_miss <= 1'b1;
`ifndef Z86_HARDWARE
                    misses <= misses + 1;
`endif
                    miss_active <= 1;
                    miss_sent <= 0;
                    miss_cacheable <= cacheable;
                    miss_no_alloc <= cr0_cd;
                    miss_bypass <= req_bypass;
                    miss_poisoned <= 0;
                    miss_line <= {req_addr[31:4], 4'b0};
                    miss_id <= req_id;
                end
            end
            if (mem_valid && mem_ready) miss_sent <= 1;
            // Fill return: answer the owner; install unless poisoned.
            if (miss_active && mem_resp_valid) begin
                miss_active <= 0;
                resp_valid <= 1;
                resp_id <= miss_id;
                resp_data <= mem_resp_data;
                resp_pre <= fill_pre;
            end
            // Snoop logic 455: poison a matching pending fill on arrival,
            // clear matching resident ways on the next clock.
            if (miss_active && fill_line_snooped && !(mem_resp_valid)) miss_poisoned <= 1;
            snoop_s2 <= invalidate_valid;
            snoop_set <= set_of(invalidate_addr);
            snoop_tag <= tag_of(invalidate_addr);
            smc_s2_valid_q  <= smc_probe_valid;
            smc_s2_line_q   <= smc_probe_addr[31:4];
            smc_s2_t1_hit_q <= smc_probe_valid &&
                ((miss_active && miss_line[31:4] == smc_probe_addr[31:4]) ||
                 (req_valid && req_addr[31:4] == smc_probe_addr[31:4]));
            if (snoop_s2)
                for (int w = 0; w < WAYS; w++)
                    if (snoop_way_tag[w] == snoop_tag) valid[snoop_set][w] <= 0;
            if (install) begin
                valid[fill_set][victim] <= 1;
            end
            if (invalidate_all) begin
                for (int s = 0; s < (1 << SET_BITS); s++) valid[s] <= 0;
                sample_stale <= 1;
                snoop_s2 <= 0;
            end
        end
    end

`ifndef SYNTHESIS
    // Simulation checks: a replay never coincides with a new stage-11
    // lookup (the frontend holds both while a commit waits), and a fill
    // answers only an owned miss.
    always_ff @(posedge clk) if (reset_n) begin
        assert (!(replay && lookup_valid)) else $fatal(1, "I-cache replay overlaps a lookup");
        assert (!mem_resp_valid || (miss_active && (miss_sent || (mem_valid && mem_ready))))
        else $fatal(1, "Unowned I-cache fill");
        assert (!(miss_active && mem_resp_valid && resp_valid && !resp_ready))
        else $fatal(1, "I-cache fill would overwrite a held response");
    end
`endif
`ifdef Z86_HARDWARE
    assign hits = 32'd0;
    assign misses = 32'd0;
    assign merges = 32'd0;
`endif
endmodule
