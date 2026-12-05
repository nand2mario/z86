// P6 12 start / 13 complete (C7 §7.3.1–7.3.2; US5574871 Fig. 12).
// Branch Target Buffer: 4-way set-associative (authentic P6: 128 sets = 512 entries when SET_BITS=7).
// When SYNC_READ=1, Stage-11 `lookup_next_pc` reads SDP Block RAMs synchronously for Stage-12
// tag/pattern evaluation (0 LUTRAMs, 0 pattern-table FFs, 1-cycle pipelined JEU training with
// 1-entry read-during-write bypass). SYNC_READ=0 retains combinational LUTRAM reads for fixtures.
module btb_cache
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int SET_BITS  = 4,
    parameter bit SYNC_READ = 0,
    parameter bit GSHARE_EN = 1'b1
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,           // Invalidate all entries and reset shared pattern counters.
    input  logic        enable,          // Test-only prediction disable; tied high in normal CPU runs.

    // Query port for IFU
    input  logic [31:0] lookup_next_pc = 32'd0, // Stage-11 linear address (used when SYNC_READ=1).
    input  logic [10:0] lookup_ghr     = 11'd0, // Stage-11 speculative GHR for BRAM gshare/tournament.
    input  logic [31:0] lookup_pc,              // Linear address of the stage-12 fetch block.
    output btb_block_t  lookup_result,          // Earliest taken branch and matching last-byte marks.

    // Training port for JEU
    input  logic        train,           // Resolved branch update from the execution side.
    input  logic        conditional,     // Selects conditional-history versus always-taken update.
    input  logic [1:0]  train_type = 2'b00, // 00 conditional, 01 return, 10 call, 11 other jump.
    input  logic        actual_taken,
    input  logic        actual_mispredict = 1'b0,
    input  logic [31:0] train_pc,        // Linear address of the branch's last byte.
    input  logic [10:0] train_ghr  = 11'd0, // Checkpointed Stage-11 lookup GHR of the resolving branch.
    input  logic [31:0] actual_target,
    input  logic        rsb_valid = 1'b0, // Empty RSB suppresses return prediction.
    input  logic [31:0] rsb_tos = '0      // Current RSB top supplies a predicted RET target.
);
    localparam int SETS = 1 << SET_BITS;
    localparam int TAG_BITS = 32 - SET_BITS;
    typedef struct packed {
        logic [TAG_BITS-1:0] tag;
        logic [31:0]         target;
        logic [1:0]          kind;
        logic [3:0]          bhr;
    } way_payload_t;
    logic       train_hit;
    logic [3:0] train_history;
    logic [1:0] train_state;

    function automatic logic [TAG_BITS-1:0] tag_of(input logic [31:0] pc);
        return {pc[31:SET_BITS+4], pc[3:0]};
    endfunction

    function automatic logic predict_taken(input logic [1:0] kind, input logic [1:0] state);
        if (kind == 2'b01) return rsb_valid;
        if (kind == 2'b00) return state[1];
        return 1'b1;
    endfunction

    function automatic logic [31:0] predict_target(input logic [1:0] kind, input logic [31:0] stored);
        if (kind == 2'b01) return rsb_tos;
        return stored;
    endfunction

    function automatic logic [1:0] saturate(input logic [1:0] state, input logic taken_outcome);
        if (taken_outcome && state != 2'b11) return state + 2'b01;
        if (!taken_outcome && state != 2'b00) return state - 2'b01;
        return state;
    endfunction

    // 4-way tree-PLRU (US5574871 / C7 §7.3.2): p[0] selects half, p[1] left, p[2] right.
    function automatic logic [2:0] plru_update(input logic [2:0] p, input logic [1:0] w);
        logic [2:0] nxt;
        nxt = p;
        case (w)
            2'd0: begin nxt[0] = 1'b1; nxt[1] = 1'b1; end
            2'd1: begin nxt[0] = 1'b1; nxt[1] = 1'b0; end
            2'd2: begin nxt[0] = 1'b0; nxt[2] = 1'b1; end
            default: begin nxt[0] = 1'b0; nxt[2] = 1'b0; end
        endcase
        return nxt;
    endfunction

    function automatic logic [1:0] plru_victim(input logic [2:0] p);
        return p[0] ? {1'b1, p[2]} : {1'b0, p[1]};
    endfunction

    generate
    if (SYNC_READ) begin : gen_bram
        // 2048-entry (SET_BITS=9 -> 512 sets x 4 ways, 62b <= 72b RAMB36E2, 35b <= 36b RAMB18E2)
        // Block-RAM BTB + 8192-entry BRAM Gshare/Tournament (2048x16b = 4 sub-slots/block by pc[3:2],
        // 2 RAMB36E2s total). Store an 8-bit set epoch inside way[0]'s unused RAMB36E2 bits [69:62]
        // (`0` extra BRAMs, eliminating the 512-bit FF `set_dirty_q` + two 512:1 LUT muxes / -900 LUTs).
        localparam int WAY_WORD_BITS = $bits(way_payload_t) + 1;
        localparam int WAY0_WORD_BITS = WAY_WORD_BITS + 8;
        logic [7:0]          epoch_q;
        logic                scrubbing_q, ever_written_q;
        logic [SET_BITS-1:0] scrub_set_q;
        logic [7:0]          lookup_epoch_raw, train_epoch_raw;
        logic                lookup_set_dirty, s1_set_dirty;
        logic [SET_BITS-1:0] lookup_next_set, lookup_set, train_set, s1_set;
        logic [10:0] lookup_next_gsh_idx, train_gsh_idx;
        logic [10:0] lookup_ghr_q, lookup_gsh_idx_q, train_s1_gsh_idx_q;
        assign lookup_next_set     = lookup_next_pc[SET_BITS+3:4];
        assign lookup_set          = lookup_pc[SET_BITS+3:4];
        assign train_set           = train_pc[SET_BITS+3:4];
        assign lookup_next_gsh_idx = lookup_next_pc[14:4] ^ lookup_ghr;
        assign train_gsh_idx       = train_pc[14:4] ^ train_ghr;

        // 2-stage training pipeline registers and 1-entry read-during-write forwarding state.
        logic        train_s1_valid_q, train_s1_cond_q, train_s1_taken_q, train_s1_mispred_q;
        logic [1:0]  train_s1_type_q;
        logic [31:0] train_s1_pc_q, train_s1_target_q;
        assign s1_set = train_s1_pc_q[SET_BITS+3:4];

        logic                 fwd_valid_q, fwd_cold_q, fwd_pat_we_q, fwd_gsh_we_q;
        logic                 fwd_lookup_set_match_q, fwd_lookup_pat_match_q, fwd_lookup_gsh_match_q;
        logic                 fwd_s1_set_match_q, fwd_s1_pat_match_q, fwd_s1_gsh_match_q;
        logic [SET_BITS-1:0]  fwd_set_q;
        logic [1:0]           fwd_way_q;
        way_payload_t         fwd_payload_q;
        logic [34:0]          fwd_pat_word_q;
        logic [10:0]          fwd_gsh_idx_q;
        logic [15:0]          fwd_gsh_word_q;

        logic [WAY_WORD_BITS-1:0] lookup_word_raw[4], train_word_raw[4];
        logic [3:0]               lookup_valid_eff, s1_valid_eff;
        way_payload_t             lookup_way_eff[4], s1_way_eff[4];
        logic [34:0]              lookup_pat_raw, train_pat_raw, lookup_pat_word_eff, s1_pat_word_eff;
        logic [15:0]              lookup_gsh_raw, train_gsh_raw, lookup_gsh_word_eff, s1_gsh_word_eff;

        logic         s1_cold, s1_hit, s1_do_write, s1_pat_we, s1_pat_mem_we, s1_gsh_we;
        logic [1:0]   s1_way, s1_old_state;
        logic [2:0]   s1_plru_next;
        logic [3:0]   s1_hist, s1_next_bhr;
        way_payload_t s1_new_payload;
        logic [31:0]  s1_new_pat_row;
        logic [34:0]  s1_new_pat_word;
        logic [15:0]  s1_new_gsh_word;

        assign lookup_set_dirty = !scrubbing_q && (fwd_lookup_set_match_q || (lookup_epoch_raw == epoch_q));
        assign s1_set_dirty     = !scrubbing_q && (fwd_s1_set_match_q     || (train_epoch_raw  == epoch_q));

        // Stage 11->12 lookup & JEU training SDP Block RAMs (way[0] carries 8-bit epoch in [WAY0_WORD_BITS-1:WAY_WORD_BITS]).
        for (genvar way = 0; way < 4; way++) begin : bram_way
            wire way_sel = (s1_way == 2'(way));
            wire way_we  = reset_n && !clear && !scrubbing_q && s1_do_write && (way_sel || s1_cold);
            wire [WAY_WORD_BITS-1:0] way_wdata = way_sel ? {1'b1, s1_new_payload} : '0;
            if (way == 0) begin : gen_way0_epoch
                (* ram_style = "block" *) logic [WAY0_WORD_BITS-1:0] lookup_mem[SETS];
                (* ram_style = "block" *) logic [WAY0_WORD_BITS-1:0] train_mem[SETS];
                logic [WAY0_WORD_BITS-1:0] lookup_q, train_q;
                initial begin
                    for (int i = 0; i < SETS; i++) begin
                        lookup_mem[i] = '0;
                        train_mem[i]  = '0;
                    end
                end
                // 11->12 / JEU: single pre-muxed write port for way[0]+epoch SDP Block RAM
                // (combining scrub & training writes avoids multi-branch BRAM inference rejection).
                wire                     w0_we    = scrubbing_q || way_we;
                wire [SET_BITS-1:0]      w0_waddr = scrubbing_q ? scrub_set_q : s1_set;
                wire [WAY0_WORD_BITS-1:0] w0_wdata = scrubbing_q ? '0 : {epoch_q, way_wdata};
                always_ff @(posedge clk) begin : way0_bram_rw
                    if (w0_we) begin
                        lookup_mem[w0_waddr] <= w0_wdata;
                        train_mem[w0_waddr]  <= w0_wdata;
                    end
                    lookup_q <= lookup_mem[lookup_next_set];
                    train_q  <= train_mem[train_set];
                end
                assign lookup_epoch_raw   = lookup_q[WAY0_WORD_BITS-1:WAY_WORD_BITS];
                assign train_epoch_raw    = train_q[WAY0_WORD_BITS-1:WAY_WORD_BITS];
                assign lookup_word_raw[0] = lookup_q[WAY_WORD_BITS-1:0];
                assign train_word_raw[0]  = train_q[WAY_WORD_BITS-1:0];
            end else begin : gen_wayN
                (* ram_style = "block" *) logic [WAY_WORD_BITS-1:0] lookup_mem[SETS];
                (* ram_style = "block" *) logic [WAY_WORD_BITS-1:0] train_mem[SETS];
                logic [WAY_WORD_BITS-1:0] lookup_q, train_q;
                always_ff @(posedge clk) begin : way_bram_rw
                    if (way_we) begin
                        lookup_mem[s1_set] <= way_wdata;
                        train_mem[s1_set]  <= way_wdata;
                    end
                    lookup_q <= lookup_mem[lookup_next_set];
                    train_q  <= train_mem[train_set];
                end
                assign lookup_word_raw[way] = lookup_q;
                assign train_word_raw[way]  = train_q;
            end
            // Stage 12 / JEU s1: bypass only 1-entry forwarding on payload; gate only 1-bit `valid` with epoch match.
            always_comb begin : way_bypass
                logic [WAY_WORD_BITS-1:0] l_w, t_w;
                if (fwd_lookup_set_match_q)
                    l_w = (fwd_way_q == 2'(way)) ? {1'b1, fwd_payload_q} :
                          fwd_cold_q             ? '0 : lookup_word_raw[way];
                else
                    l_w = lookup_word_raw[way];
                lookup_valid_eff[way] = lookup_set_dirty && l_w[WAY_WORD_BITS-1];
                lookup_way_eff[way]   = way_payload_t'(l_w[WAY_WORD_BITS-2:0]);

                if (fwd_s1_set_match_q)
                    t_w = (fwd_way_q == 2'(way)) ? {1'b1, fwd_payload_q} :
                          fwd_cold_q             ? '0 : train_word_raw[way];
                else
                    t_w = train_word_raw[way];
                s1_valid_eff[way] = s1_set_dirty && t_w[WAY_WORD_BITS-1];
                s1_way_eff[way]   = way_payload_t'(t_w[WAY_WORD_BITS-2:0]);
            end
        end

        (* ram_style = "block" *) logic [34:0] lookup_pat_mem[SETS];
        (* ram_style = "block" *) logic [34:0] train_pat_mem[SETS];
        // 11->12 / JEU: synchronous 35-bit pattern + tree-PLRU Block RAM read/write.
        always_ff @(posedge clk) begin : pat_bram_rw
            if (reset_n && !clear && s1_pat_mem_we) begin
                lookup_pat_mem[s1_set] <= s1_new_pat_word;
                train_pat_mem[s1_set]  <= s1_new_pat_word;
            end
            lookup_pat_raw <= lookup_pat_mem[lookup_next_set];
            train_pat_raw  <= train_pat_mem[train_set];
        end

        // 11->12 / JEU: 8192-entry BRAM Gshare + Tournament Chooser (2048x16b = 2 RAMB36E2s).
        // Each 4-bit sub-slot (selected by pc[3:2]) stores {chooser[1:0], gsh_cnt[1:0]},
        // initialized to 4'b0101 (weakly Local, weakly NT) so cold entries defer to Local Yeh-Patt.
        if (GSHARE_EN) begin : gen_gshare
            (* ram_style = "block" *) logic [15:0] lookup_gsh_mem[2048];
            (* ram_style = "block" *) logic [15:0] train_gsh_mem[2048];
            initial begin
                for (int i = 0; i < 2048; i++) begin
                    lookup_gsh_mem[i] = 16'h5555;
                    train_gsh_mem[i]  = 16'h5555;
                end
            end
            always_ff @(posedge clk) begin : gsh_bram_rw
                if (reset_n && !clear && s1_gsh_we) begin
                    lookup_gsh_mem[train_s1_gsh_idx_q] <= s1_new_gsh_word;
                    train_gsh_mem[train_s1_gsh_idx_q]  <= s1_new_gsh_word;
                end
                lookup_gsh_raw <= lookup_gsh_mem[lookup_next_gsh_idx];
                train_gsh_raw  <= train_gsh_mem[train_gsh_idx];
            end
            assign lookup_gsh_word_eff = fwd_lookup_gsh_match_q ? fwd_gsh_word_q : lookup_gsh_raw;
            assign s1_gsh_word_eff     = fwd_s1_gsh_match_q     ? fwd_gsh_word_q : train_gsh_raw;
        end else begin : no_gshare
            assign lookup_gsh_raw      = 16'h5555;
            assign train_gsh_raw       = 16'h5555;
            assign lookup_gsh_word_eff = 16'h5555;
            assign s1_gsh_word_eff     = 16'h5555;
        end
        // Cold sets initialize pattern[0] (bhr=0000) to weakly not-taken (2'b01) and
        // pattern[1..15] to weakly taken (2'b10) so newly allocated not-taken backward
        // branches predict not-taken while newly allocated taken branches predict taken.
        // Lookup only consumes `lookup_pat_word_eff` on `w_hit[way]` (which already requires
        // `lookup_valid_eff[way]` -> `lookup_set_dirty`), so Stage 12 needs no cold-pattern mux.
        assign lookup_pat_word_eff = fwd_lookup_pat_match_q ? fwd_pat_word_q : lookup_pat_raw;
        assign s1_pat_word_eff     = !s1_set_dirty          ? {3'd0, 32'haaaa_aaa9} :
                                     fwd_s1_pat_match_q     ? fwd_pat_word_q : train_pat_raw;

        // Stage 12: parallel 4-way tag/pattern/gshare eval + 2-level binary earliest-taken tree.
        always_comb begin : stage12_lookup_eval
            logic [3:0]  w_tag_hit, w_ge_pc, w_hit, w_earlier, w_taken;
            logic [3:0]  w_end[4];
            logic [1:0]  w_kind[4];
            logic [31:0] w_target[4];
            logic        pick01_1, pick23_3, pick_hi;
            logic        t01_taken, t23_taken;
            logic [3:0]  t01_end, t23_end;
            logic [1:0]  t01_kind, t23_kind;
            logic [31:0] t01_target, t23_target;

            lookup_result = '0;
            lookup_result.valid = 1'b1;
            lookup_result.linear_base = {lookup_pc[31:4], 4'b0};
            lookup_result.ghr = lookup_ghr_q;

            for (int way = 0; way < 4; way++) begin
                automatic logic [1:0] w_loc_st;
                automatic logic [3:0] w_gsh_slot;
                automatic logic [1:0] w_eff_st;
                w_loc_st   = lookup_pat_word_eff[lookup_way_eff[way].bhr*2 +: 2];
                w_gsh_slot = lookup_gsh_word_eff[lookup_way_eff[way].tag[3:2]*4 +: 4];
                w_eff_st   = (GSHARE_EN && w_gsh_slot[3]) ? w_gsh_slot[1:0] : w_loc_st;

                w_tag_hit[way] = enable && lookup_valid_eff[way] &&
                                 (lookup_way_eff[way].tag[TAG_BITS-1:4] == lookup_pc[31:SET_BITS+4]);
                w_ge_pc[way]   = (lookup_way_eff[way].tag[3:0] >= lookup_pc[3:0]);
                w_hit[way]     = w_tag_hit[way] && w_ge_pc[way];
                w_earlier[way] = w_tag_hit[way] && !w_ge_pc[way];
                w_taken[way]   = w_hit[way] && predict_taken(lookup_way_eff[way].kind, w_eff_st);
                w_end[way]     = lookup_way_eff[way].tag[3:0];
                w_kind[way]    = lookup_way_eff[way].kind;
                w_target[way]  = predict_target(lookup_way_eff[way].kind, lookup_way_eff[way].target);
                if (w_hit[way])
                    lookup_result.hit_marks[w_end[way]] = 1'b1;
            end

            pick01_1   = w_taken[1] && (!w_taken[0] || (w_end[1] < w_end[0]));
            t01_taken  = w_taken[0] || w_taken[1];
            t01_end    = pick01_1 ? w_end[1]    : w_end[0];
            t01_kind   = pick01_1 ? w_kind[1]   : w_kind[0];
            t01_target = pick01_1 ? w_target[1] : w_target[0];

            pick23_3   = w_taken[3] && (!w_taken[2] || (w_end[3] < w_end[2]));
            t23_taken  = w_taken[2] || w_taken[3];
            t23_end    = pick23_3 ? w_end[3]    : w_end[2];
            t23_kind   = pick23_3 ? w_kind[3]   : w_kind[2];
            t23_target = pick23_3 ? w_target[3] : w_target[2];

            pick_hi                  = t23_taken && (!t01_taken || (t23_end < t01_end));
            lookup_result.taken      = t01_taken || t23_taken;
            lookup_result.end_offset = lookup_result.taken ? (pick_hi ? t23_end    : t01_end)    : 4'd0;
            lookup_result.kind       = lookup_result.taken ? (pick_hi ? t23_kind   : t01_kind)   : 2'd0;
            lookup_result.target     = lookup_result.taken ? (pick_hi ? t23_target : t01_target) : 32'd0;
            // If no BTB entry sits below lookup_pc[3:0], this result already covers [0..end_offset].
            lookup_result.lookup_offset = (|w_earlier) ? lookup_pc[3:0] : 4'd0;
        end

        // JEU training stage 2: match resident ways, choose tree-PLRU victim, and update BHR/PLRU/pattern/gshare.
        always_comb begin : train_s1_eval
            logic [3:0] s1_old_gsh_slot;
            logic [1:0] s1_old_gsh, s1_old_chs, s1_new_gsh, s1_new_chs;
            s1_cold = !s1_set_dirty;
            s1_hit  = 1'b0;
            s1_way  = plru_victim(s1_pat_word_eff[34:32]);
            s1_hist = 4'd0;
            for (int way = 3; way >= 0; way--)
                if (!s1_valid_eff[way]) s1_way = 2'(way);
            for (int way = 0; way < 4; way++)
                if (s1_valid_eff[way] && s1_way_eff[way].tag == tag_of(train_s1_pc_q)) begin
                    s1_hit  = 1'b1;
                    s1_way  = 2'(way);
                    s1_hist = s1_way_eff[way].bhr;
                end
            s1_next_bhr = !s1_hit ? (train_s1_cond_q ? {3'b0, train_s1_taken_q} : 4'b0) :
                          (train_s1_cond_q ? {s1_hist[2:0], train_s1_taken_q} : s1_hist);
            s1_new_payload = way_payload_t'{
                tag:    tag_of(train_s1_pc_q),
                target: train_s1_target_q,
                kind:   train_s1_type_q,
                bhr:    s1_next_bhr
            };
            // Authentic P6 BTB allocation (US5574871 / C7 §7.3.2): always update hits,
            // unconditional branches, taken branches, and mispredicted not-taken branches
            // (e.g. backward static-taken miss), but never pollute the BTB with cold
            // correctly-predicted not-taken forward conditional branches.
            s1_do_write     = train_s1_valid_q &&
                              (s1_hit || !train_s1_cond_q || train_s1_taken_q || train_s1_mispred_q);
            s1_old_state    = s1_pat_word_eff[s1_hist*2 +: 2];
            s1_pat_we       = s1_do_write && train_s1_cond_q && s1_hit;
            s1_pat_mem_we   = s1_do_write;
            s1_plru_next    = plru_update(s1_pat_word_eff[34:32], s1_way);
            s1_new_pat_row  = s1_pat_word_eff[31:0];
            if (s1_pat_we)
                s1_new_pat_row[s1_hist*2 +: 2] = saturate(s1_old_state, train_s1_taken_q);
            s1_new_pat_word = {s1_plru_next, s1_new_pat_row};

            // Gshare + Tournament update: always train gshare direction on conditional branches;
            // update tournament chooser only when local and gshare disagreed on a BTB hit.
            s1_gsh_we       = GSHARE_EN && train_s1_valid_q && train_s1_cond_q;
            s1_old_gsh_slot = s1_gsh_word_eff[train_s1_pc_q[3:2]*4 +: 4];
            s1_old_gsh      = s1_old_gsh_slot[1:0];
            s1_old_chs      = s1_old_gsh_slot[3:2];
            s1_new_gsh      = saturate(s1_old_gsh, train_s1_taken_q);
            s1_new_chs      = (s1_hit && (s1_old_gsh[1] != s1_old_state[1])) ?
                              saturate(s1_old_chs, (s1_old_gsh[1] == train_s1_taken_q)) : s1_old_chs;
            s1_new_gsh_word = s1_gsh_word_eff;
            s1_new_gsh_word[train_s1_pc_q[3:2]*4 +: 4] = {s1_new_chs, s1_new_gsh};
        end
        assign train_hit     = s1_hit;
        assign train_history = s1_hist;
        assign train_state   = s1_old_state;

        // 11->12 / JEU: training control registers, 8-bit BRAM epoch + wrap scrub, GHR/gshare index capture, and 1-entry bypasses.
        always_ff @(posedge clk) begin : train_ctrl_ff
            if (!reset_n) begin
                epoch_q                <= 8'd1;
                scrubbing_q            <= ever_written_q;
                ever_written_q         <= 1'b0;
                scrub_set_q            <= '0;
                fwd_lookup_set_match_q <= 1'b0;
                fwd_lookup_pat_match_q <= 1'b0;
                fwd_lookup_gsh_match_q <= 1'b0;
                fwd_s1_set_match_q     <= 1'b0;
                fwd_s1_pat_match_q     <= 1'b0;
                fwd_s1_gsh_match_q     <= 1'b0;
                lookup_ghr_q           <= 11'd0;
                lookup_gsh_idx_q       <= 11'd0;
                train_s1_gsh_idx_q     <= 11'd0;
                train_s1_valid_q       <= 1'b0;
                train_s1_cond_q        <= 1'b0;
                train_s1_taken_q       <= 1'b0;
                train_s1_mispred_q     <= 1'b0;
                train_s1_type_q        <= 2'd0;
                train_s1_pc_q          <= 32'd0;
                train_s1_target_q      <= 32'd0;
                fwd_valid_q            <= 1'b0;
                fwd_cold_q             <= 1'b0;
                fwd_pat_we_q           <= 1'b0;
                fwd_gsh_we_q           <= 1'b0;
                fwd_set_q              <= '0;
                fwd_way_q              <= 2'd0;
                fwd_payload_q          <= '0;
                fwd_pat_word_q         <= {3'd0, 32'haaaa_aaa9};
                fwd_gsh_idx_q          <= 11'd0;
                fwd_gsh_word_q         <= 16'h5555;
            end else if (clear) begin
                if (epoch_q == 8'hff) begin
                    epoch_q     <= 8'd1;
                    scrubbing_q <= 1'b1;
                    scrub_set_q <= '0;
                end else if (!scrubbing_q) begin
                    epoch_q <= epoch_q + 8'd1;
                end
                fwd_lookup_set_match_q <= 1'b0;
                fwd_lookup_pat_match_q <= 1'b0;
                fwd_lookup_gsh_match_q <= 1'b0;
                fwd_s1_set_match_q     <= 1'b0;
                fwd_s1_pat_match_q     <= 1'b0;
                fwd_s1_gsh_match_q     <= 1'b0;
                train_s1_valid_q       <= 1'b0;
                fwd_valid_q            <= 1'b0;
                fwd_cold_q             <= 1'b0;
                fwd_pat_we_q           <= 1'b0;
                fwd_gsh_we_q           <= 1'b0;
            end else begin
                automatic logic [SET_BITS-1:0] nxt_s1_set;
                automatic logic [10:0]         nxt_s1_gsh;
                automatic logic                wr_ok;
                nxt_s1_set = train ? train_set : s1_set;
                nxt_s1_gsh = train ? train_gsh_idx : train_s1_gsh_idx_q;
                wr_ok      = !scrubbing_q && s1_do_write;

                if (scrubbing_q) begin
                    scrub_set_q <= scrub_set_q + SET_BITS'(1);
                    if (&scrub_set_q) scrubbing_q <= 1'b0;
                end

                fwd_lookup_set_match_q <= wr_ok                  && (s1_set == lookup_next_set);
                fwd_lookup_pat_match_q <= !scrubbing_q && s1_pat_mem_we && (s1_set == lookup_next_set);
                fwd_lookup_gsh_match_q <= !scrubbing_q && s1_gsh_we     && (train_s1_gsh_idx_q == lookup_next_gsh_idx);
                fwd_s1_set_match_q     <= wr_ok                  && (s1_set == nxt_s1_set);
                fwd_s1_pat_match_q     <= !scrubbing_q && s1_pat_mem_we && (s1_set == nxt_s1_set);
                fwd_s1_gsh_match_q     <= !scrubbing_q && s1_gsh_we     && (train_s1_gsh_idx_q == nxt_s1_gsh);

                lookup_ghr_q      <= lookup_ghr;
                lookup_gsh_idx_q  <= lookup_next_gsh_idx;
                train_s1_valid_q  <= !scrubbing_q && train;
                if (train && !scrubbing_q) begin
                    train_s1_cond_q    <= conditional;
                    train_s1_taken_q   <= actual_taken;
                    train_s1_mispred_q <= actual_mispredict;
                    train_s1_type_q    <= train_type;
                    train_s1_pc_q      <= train_pc;
                    train_s1_target_q  <= actual_target;
                    train_s1_gsh_idx_q <= train_gsh_idx;
                end
                fwd_valid_q  <= wr_ok;
                fwd_cold_q   <= s1_cold;
                fwd_pat_we_q <= !scrubbing_q && s1_pat_mem_we;
                fwd_gsh_we_q <= !scrubbing_q && s1_gsh_we;
                if (wr_ok) begin
                    ever_written_q <= 1'b1;
                    fwd_set_q      <= s1_set;
                    fwd_way_q      <= s1_way;
                    fwd_payload_q  <= s1_new_payload;
                    fwd_pat_word_q <= s1_new_pat_word;
                end
                if (!scrubbing_q && s1_gsh_we) begin
                    fwd_gsh_idx_q  <= train_s1_gsh_idx_q;
                    fwd_gsh_word_q <= s1_new_gsh_word;
                end
            end
        end
    end else begin : gen_lutram
        // Combinational LUTRAM BTB for unit test fixtures (`SYNC_READ=0`).
        logic [3:0] valid[SETS];
        logic [1:0] replacement[SETS];
        way_payload_t lookup_way[4], train_way_read[4];
        logic [1:0] pattern[SETS][16];
        logic [1:0] train_way;

        // Stage 12: asynchronous 4-way BTB tag/target/BHR lookup for the current fetch block.
        always_comb begin
            logic earlier_any_hit;
            lookup_result = '0;
            lookup_result.valid = 1;
            lookup_result.linear_base = {lookup_pc[31:4], 4'b0};
            earlier_any_hit = 1'b0;
            for (int way = 0; way < 4; way++) begin
                if (enable && valid[lookup_pc[SET_BITS+3:4]][way] &&
                        lookup_way[way].tag[TAG_BITS-1:4] == lookup_pc[31:SET_BITS+4]) begin
                    if (lookup_way[way].tag[3:0] >= lookup_pc[3:0]) begin
                        lookup_result.hit_marks[lookup_way[way].tag[3:0]] = 1;
                        if (predict_taken(lookup_way[way].kind,
                                pattern[lookup_pc[SET_BITS+3:4]][lookup_way[way].bhr]) &&
                                (!lookup_result.taken ||
                                 lookup_way[way].tag[3:0] < lookup_result.end_offset)) begin
                            lookup_result.taken = 1;
                            lookup_result.end_offset = lookup_way[way].tag[3:0];
                            lookup_result.kind = lookup_way[way].kind;
                            lookup_result.target = predict_target(lookup_way[way].kind,
                                lookup_way[way].target);
                        end
                    end else begin
                        earlier_any_hit = 1'b1;
                    end
                end
            end
            lookup_result.lookup_offset = earlier_any_hit ? lookup_pc[3:0] : 4'd0;
        end

        // JEU branch resolution: probe resident ways at train_pc and select hit or victim way.
        always_comb begin : select_training_row
            train_hit = 0;
            train_way = replacement[train_pc[SET_BITS+3:4]];
            train_history = 0;
            for (int way = 3; way >= 0; way--)
                if (!valid[train_pc[SET_BITS+3:4]][way]) train_way = 2'(way);
            for (int way = 0; way < 4; way++)
                if (valid[train_pc[SET_BITS+3:4]][way] && train_way_read[way].tag == tag_of(train_pc)) begin
                    train_hit = 1;
                    train_way = 2'(way);
                    train_history = train_way_read[way].bhr;
                end
            train_state = pattern[train_pc[SET_BITS+3:4]][train_history];
        end
        // 12 start / 13 complete would split this; training is JEU-side, not IFU 12.
        always_ff @(posedge clk) begin
            if (!reset_n || clear) begin
                for (int row = 0; row < SETS; row++) begin
                    valid[row] <= 0;
                    replacement[row] <= 0;
                    for (int hist = 0; hist < 16; hist++)
                        pattern[row][hist] <= 2'b10;
                end
            end else if (train) begin
                valid[train_pc[SET_BITS+3:4]][train_way] <= 1;
                if (!train_hit) replacement[train_pc[SET_BITS+3:4]] <= train_way + 1'b1;
                if (conditional && train_hit)
                    pattern[train_pc[SET_BITS+3:4]][train_history] <= saturate(train_state, actual_taken);
            end
        end
        for (genvar way = 0; way < 4; way++) begin : payload_way
            (* ram_style = "distributed" *) logic [$bits(way_payload_t)-1:0] mem[SETS];
            assign lookup_way[way]     = way_payload_t'(mem[lookup_pc[SET_BITS+3:4]]);
            assign train_way_read[way] = way_payload_t'(mem[train_pc[SET_BITS+3:4]]);
            // JEU training write: update selected way's tag, target, branch kind, and 4-bit BHR.
            always_ff @(posedge clk) begin
                if (reset_n && !clear && train && train_way == 2'(way)) begin
                    logic [3:0] next_bhr;
                    next_bhr = !train_hit ? (conditional ? {3'b0, actual_taken} : 4'b0) :
                               (conditional ? {train_history[2:0], actual_taken} : train_way_read[way].bhr);
                    mem[train_pc[SET_BITS+3:4]] <= way_payload_t'{
                        tag:    tag_of(train_pc),
                        target: actual_target,
                        kind:   train_type,
                        bhr:    next_bhr
                    };
                end
            end
        end
    end
    endgenerate
endmodule
