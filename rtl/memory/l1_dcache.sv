// L1 data cache unit: US5721855 Fig. 1 DCU 148 (Fig. 28 tag array 2820, L1
// data cache 2830, DCU buffer 2840); Shen & Lipasti §7.6.2.
// P6: 8 KiB, 2-way, 32-byte lines, VIPT, write-back, non-blocking with four
// 256-bit fill buffers (US5623628; Papworth 1996), secondary misses joining an
// active fill buffer (US5826109), one-cycle replacement with victim writeback
// buffering (US5526510), and STA.ALLOC full-line write-allocate coalescing
// (US5630075).
//
// z86 v19 M4 (doc/specification/cache.md): 8 KiB, 2-way, 32-byte (256-bit)
// lines, 128 sets (a[11:5], inside the 4 KiB page offset), VIPT, write-back
// with write-allocate, 64-bit aligned-qword MOB <-> DCU cacheable path, four
// 256-bit fill buffers with zero-read STA.ALLOC coalescing (FB_COAL) and safe
// RFO fallback, duplicate LUTRAM snoop tags, targeted line clean/invalidate
// for IFU SMC and BBL coherent DMA, and full dirty sweep on flush/halt.
module l1_dcache
    import z86_pkg::*;
#(
    parameter bit          L2              = 0,
    parameter int          SIZE_KIB        = L1D_KIB,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000,
    parameter bit          QUALIFIED_WRITE = 0
) (
    input  logic         clk,
    input  logic         reset_n,
    input  logic         cpu_reset_n,
    input  logic         req_valid,
    output logic         req_ready,
    input  logic [31:0]  req_addr,
    input  logic [31:0]  req_id,
    input  logic         req_write,
    input  logic         req_bypass,
    input  logic         req_io,
    input  logic         cr0_cd,
    input  logic         req_wide,
    input  logic         req_alloc,
    input  logic [63:0]  req_data,
    input  logic [7:0]   req_be,
    // Stage-41 VIPT speculative set pre-read hint (US5721855 Fig. 29: parallel DTLB + L1D)
    // and 1-cycle-early load-hit wakeup (tag-only, off BRAM data path) for 3-cycle load-to-use.
    input  logic         vipt_probe_valid = 1'b0,
    input  logic [6:0]   vipt_probe_set   = 7'd0,
    input  logic         vipt_probe_bank  = 1'b0,
    input  logic [3:0]   req_lb_idx       = 4'd0,
    input  logic         vipt_wake_hint   = 1'b0,
    input  logic [31:0]  vipt_wake_addr   = 32'd0,
    input  logic [31:0]  vipt_wake_id     = 32'd0,
    // Even/odd addr[3] banked L1D parallel senior-store fast-write port (FULL profile):
    // commits a cache-hit senior store directly into the non-colliding even/odd BRAM bank
    // on the same clock as a VIPT load hit, strictly off `direct_valid`/STLF cones.
    input  logic         st_req_valid     = 1'b0,
    output logic         st_req_ready,
    input  logic [31:0]  st_req_addr      = 32'd0,
    input  logic [63:0]  st_req_data      = 64'd0,
    input  logic [7:0]   st_req_be        = 8'd0,
    input  logic         st_req_wide      = 1'b0,
    input  logic         st_req_rev_dword = 1'b0,
    input  logic         d_held_valid     = 1'b0,
    input  logic         d_held_write     = 1'b0,
    input  logic [31:0]  d_held_addr      = 32'd0,
    output logic         hit_wake_valid,
    output logic         hit_wake_vipt,
    output logic [31:0]  hit_wake_id,
    output logic [3:0]   hit_wake_idx,
    output logic         vipt_fast_hit_out,
    output logic [31:0]  vipt_fast_data32_out,
    output logic         resp_valid,
    input  logic         resp_ready,
    output logic [31:0]  resp_id,
    output logic [3:0]   resp_slot_fast,
    output logic [3:0][3:0] resp_slot_rep,
    output logic [127:0] resp_data,
    input  logic         invalidate_all,
    input  logic         invalidate_valid,
    input  logic [31:0]  invalidate_addr,
    // Targeted line clean/invalidate (IFU SMC or BBL coherent DMA) and dirty flush.
    input  logic         clean_req_valid,
    input  logic [31:0]  clean_req_addr,
    input  logic         clean_req_inv,
    output logic         clean_busy,
    input  logic         flush_req,
    input  logic         flush_invalidate,
    output logic         dirty_empty,
    // Stage-43 CPU store snoop (for L1I SMC) and ordered architectural write trace.
    output logic         cpu_store_snoop_valid,
    output logic [31:0]  cpu_store_snoop_addr,
    output logic [1:0]   cpu_write_valid,
    output logic [31:0]  cpu_write_addr[2],
    output logic [31:0]  cpu_write_data[2],
    output logic [3:0]   cpu_write_be[2],
    output logic         cpu_write_io,
    output logic         cpu_write_walker,
    output logic         mem_valid,
    input  logic         mem_ready,
    output logic [31:0]  mem_addr,
    output logic [31:0]  mem_data,
    output logic [127:0] mem_wline,
    output logic [3:0]   mem_be,
    output logic         mem_write,
    output logic         mem_line,
    output logic         mem_io,
    output logic         mem_bypass,
    output logic [3:0]   mem_id,
    input  logic         mem_posted,      // this accepted write completes now
    input  logic         mem_resp_valid,
    input  logic [3:0]   mem_resp_id,
    input  logic [127:0] mem_resp_data,
    output logic [31:0]  hits,
    output logic [31:0]  misses,
    output logic [31:0]  merges,          // loads joining a fill buffer
    output logic [31:0]  writebacks,
    output logic [31:0]  alloc_coalesced,
    output logic         ev_hit,
    output logic         ev_miss,
    output logic         ev_writeback,
    output logic         ev_alloc_coalesced,
    output logic         outbound_empty,  // every outbound fill/WB/UC entry completed
    output logic         store_pipe_busy, // Stage-43 store currently in flight (before L1I snoop settles)
    output logic         dcu_store_valid, // Registered Stage-43 memory store valid for one-way SAB filter
    output logic [27:0]  dcu_store_set,   // Registered Stage-43 store line address addr[31:4]
    output logic [3:0]   debug_state
);
    localparam int WAYS      = (SIZE_KIB <= 8) ? 2 : 4;
    localparam int WAY_BITS  = $clog2(WAYS);
    localparam int SET_BITS  = 7;                    // 128 sets * 32B * (2|4) ways = 8|16 KiB VIPT
    localparam int TAG_BITS  = 32 - SET_BITS - 5;    // 20-bit tag a[31:12]
    localparam int LINE_BITS = 32 - 5;               // 27-bit line address a[31:5]
    localparam int FBS       = DCU_FBS;
    localparam int RECORDS   = DCU_RECORDS;
    localparam int QUEUE     = DCU_QUEUE;
    localparam int Q_BITS    = $clog2(QUEUE);

    typedef logic [SET_BITS-1:0]      set_t;
    typedef logic [TAG_BITS-1:0]      tag_t;
    typedef logic [LINE_BITS-1:0]     line_addr_t;
    typedef logic [WAY_BITS-1:0]      way_t;
    typedef logic [$clog2(FBS)-1:0]   fb_idx_t;
    typedef logic [$clog2(RECORDS)-1:0] rec_idx_t;
    typedef logic [Q_BITS-1:0]        q_idx_t;
    wire q_idx_t q_resp_id = q_idx_t'(mem_resp_id);

    function automatic logic [2:0] plru_update(input logic [2:0] p, input way_t w);
        return plru4_update(p, 2'(w), WAYS == 2);
    endfunction
    function automatic way_t plru_victim(input logic [2:0] p);
        return way_t'(plru4_victim(p, WAYS == 2));
    endfunction
    function automatic way_t way_lsb(input logic [WAYS-1:0] vec);
        way_t res;
        res = '0;
        for (int w = WAYS - 1; w >= 0; w--)
            if (vec[w]) res = way_t'(w);
        return res;
    endfunction
    function automatic way_t way_msb(input logic [WAYS-1:0] vec);
        way_t res;
        res = '0;
        for (int w = 0; w < WAYS; w++)
            if (vec[w]) res = way_t'(w);
        return res;
    endfunction

    function automatic set_t set_of(input logic [31:0] a);
        return a[SET_BITS+4:5];
    endfunction
    function automatic tag_t tag_of(input logic [31:0] a);
        return a[31:SET_BITS+5];
    endfunction
    function automatic line_addr_t line_of(input logic [31:0] a);
        return a[31:5];
    endfunction
    function automatic logic [63:0] extract_line_word(
        input logic [255:0] line,
        input logic [31:0]  a,
        input logic         wide
    );
        if (wide) return line[a[4:3]*64 +: 64];
        else      return {32'd0, line[a[4:2]*32 +: 32]};
    endfunction
    function automatic logic [31:0] store_lanes(
        input logic [7:0]  be,
        input logic [31:0] a,
        input logic        wide
    );
        if (wide) return 32'(be) << {a[4:3], 3'b000};
        else      return 32'(be[3:0]) << {a[4:2], 2'b00};
    endfunction
    function automatic logic [255:0] store_bytes_rep(
        input logic [63:0] data,
        input logic        wide
    );
        if (wide) return {4{data}};
        else      return {8{data[31:0]}};
    endfunction

    // Consumer records: every accepted request until its response is taken.
    // Pack record_id to 27 bits ({id[31:29], id[23:0]}), trimming constant-zero [28:24].
    typedef enum logic [2:0] {R_FREE, R_PIPE, R_FILL, R_OUT, R_READY, R_RETRY} record_t;
    function automatic logic [26:0] pack_rec_id(input logic [31:0] id);
        return {id[31:29], id[23:0]};
    endfunction
    function automatic logic [31:0] unpack_rec_id(input logic [26:0] pid);
        return {pid[26:24], 5'd0, pid[23:0]};
    endfunction
    record_t record [RECORDS];
    (* ram_style = "distributed" *) logic [26:0]  record_id    [RECORDS];
    (* ram_style = "distributed" *) logic [31:0]  record_addr  [RECORDS];
    (* ram_style = "distributed" *) logic [63:0]  rec_fast_ram [RECORDS];
    (* ram_style = "distributed" *) logic [31:0]  rec_unc_ram  [RECORDS];
    logic [1:0]  record_src  [RECORDS];
    (* extract_reset = "no" *) logic [7:0]  record_be   [RECORDS];
    logic        record_write[RECORDS];
    logic        record_wide [RECORDS];
    logic        record_alloc[RECORDS];
    (* extract_reset = "no" *) logic [2:0]  record_word [RECORDS]; // a[4:2] DWORD index within 32-byte line
    fb_idx_t     record_fb   [RECORDS];
    logic [3:0]  record_lb_idx[RECORDS];
    logic [RECORDS-1:0] record_ready_q;
    logic               ready_found_q;

    // Fill buffers (DCU buffer 2840): 32-byte line, stores merged under a 32-bit byte mask.
    // Data payload lives in single-write-port byte-enabled distributed LUTRAMs below.
    typedef enum logic [2:0] {FB_FREE, FB_COAL, FB_PENDING, FB_ARRIVED, FB_FILLED} fill_t;
    fill_t       fb          [FBS];
    line_addr_t  fb_line     [FBS];
    logic [255:0] fb_rd_fill, fb_rd_load, fb_rd_install, fb_rd_done;
    (* extract_reset = "no" *) logic [31:0] fb_written  [FBS];
    logic        fb_dirty    [FBS];
    logic [1:0]  fb_sub_req  [FBS];
    logic [1:0]  fb_sub_got  [FBS];
    logic [3:0]  fb_coal_age [FBS];
    logic        fb_poisoned [FBS];
    way_t        fb_way      [FBS];
    // Critical-word-first direct fill-return bypass & 1-cycle-early miss wakeup metadata
    // (4-entry FF table indexed by 2-bit fill_fb; cuts L2/DRAM pointer-chase latency by 2 clocks).
    logic [FBS-1:0] fb_first_valid_q;
    (* extract_reset = "no" *) rec_idx_t    fb_first_rec_q   [FBS];
    (* extract_reset = "no" *) logic [31:0] fb_first_id_q    [FBS];
    (* extract_reset = "no" *) logic [3:0]  fb_first_lb_idx_q[FBS];
    (* extract_reset = "no" *) logic [2:0]  fb_first_word_q  [FBS];
    (* extract_reset = "no" *) logic        fb_first_wide_q  [FBS];

    // Outbound queue to the EBL, in program order. Even/odd bank split allows
    // enqueueing a 2-subline fill or writeback pair in a single clock with 1W1R LUTRAMs.
    typedef enum logic [1:0] {Q_FILL, Q_WB, Q_UNCACHED_READ, Q_UNCACHED_WRITE} out_t;
    out_t             q_kind     [QUEUE];
    logic             q_io       [QUEUE];
    rec_idx_t         q_record   [QUEUE];
    fb_idx_t          q_fb       [QUEUE];
    logic             q_sub      [QUEUE];
    logic             q_uncached [QUEUE];
    logic             q_bypass   [QUEUE];
    (* ram_style = "distributed" *) logic [31:0]  q_addr_even [QUEUE/2];
    (* ram_style = "distributed" *) logic [31:0]  q_addr_odd  [QUEUE/2];
    (* ram_style = "distributed" *) logic [31:0]  q_data_even [QUEUE/2];
    (* ram_style = "distributed" *) logic [31:0]  q_data_odd  [QUEUE/2];
    (* ram_style = "distributed" *) logic [3:0]   q_be_even   [QUEUE/2];
    (* ram_style = "distributed" *) logic [3:0]   q_be_odd    [QUEUE/2];
    logic [127:0]     q_wline_even_rd, q_wline_odd_rd;
    logic             evict_just_enq_q;
    q_idx_t           evict_s0_q, next_q_issue;
    logic [QUEUE-1:0] q_sent, q_done;
    q_idx_t           q_head, q_tail, q_issue;
    logic [4:0]       q_count, q_unissued;

    // Tag/state/data arrays. `lru_ram` is a 3-bit tree-PLRU distributed LUTRAM (128x3b).
    // `dirty` lives in 1-write-port (`vd_set`) per-way distributed LUTRAMs below: every
    // `valid` 0->1 install (`dirty_install` / `clean_install`) writes `vd_dirty_we = 1`
    // on the same clock edge, and every `dirty` read is qualified by `valid`.
    logic [WAYS-1:0] valid [1<<SET_BITS];
    logic [WAYS-1:0] dirty_clean_rd, dirty_inst_rd, dirty_sweep_rd, dirty_vd_rd, dirty_inv_rd;
`ifndef SYNTHESIS
    logic [WAYS-1:0] dirty_dbg [1<<SET_BITS];
`endif
    (* ram_style = "distributed" *) logic [2:0] lru_ram [1<<SET_BITS];
    logic [4:0]      q_wb_count_q;
    logic [9:0]      dirty_line_count_q;
    logic [255:0]    way_data       [WAYS];
    tag_t            way_tag        [WAYS];
    tag_t            snoop_inv_tag  [WAYS];
    tag_t            snoop_clean_tag[WAYS];

    // Stage 43 register and single retry-store write payload.
    logic           b_valid, b_write, b_uncached, b_bypass, b_cd, b_io, b_wide, b_alloc;
    logic [WAYS-1:0] b_ways;
    rec_idx_t       b_record;
    logic [3:0]     b_lb_idx;
    (* extract_reset = "no" *) logic [31:0]    b_id;
    logic [31:0]    b_addr;
    (* extract_reset = "no" *) logic [63:0]    b_data;
    (* extract_reset = "no" *) logic [7:0]     b_be;
    (* extract_reset = "no" *) logic [63:0]    retry_data_q;

    // 2-step dirty-line read/evict/clean state, plus 1-cycle registered clean-evict
    // request severing BBL `clean_req_addr -> clean_tag_ram -> evict_read_go -> req_ready -> MOB`.
    logic       evict_reading;
    set_t       evict_set_q;
    way_t       evict_way_q;
    logic       evict_inv_q;
    logic       evict_for_install_q;
    fb_idx_t    evict_fb_q;
    set_t       sweep_set_q;
    logic       clean_evict_req_q;
    logic       clean_evict_inv_q;
    set_t       clean_evict_set_q;
    way_t       clean_evict_way_q;

    // Registered response stage (0-cycle bypass on Stage-43 hit/store completion).
    logic        resp_valid_q;
    (* max_fanout = 24, extract_reset = "no" *) logic [31:0] resp_id_q;
    // Dedicated low-fanout (~20 loads) copy of `resp_id_q[19:16]` for load_buffer's
    // `any_row_wait_will_complete` plus 4 physical replicas splitting the ~1,000-load
    // LB data-RAM, LB wait-entry mux, LB publish/MOB, and SB response muxes across hierarchy.
    (* dont_touch = "true" *) logic [3:0]       resp_slot_fast_q;
    (* dont_touch = "true" *) logic [3:0][3:0]  resp_slot_rep_q;
    (* extract_reset = "no" *) logic [63:0] resp_data_q;
    // Stage-41 -> Stage-42 VIPT pre-read tracking for 1-cycle paged L1D hit bypass.
    logic            vipt_read_valid_q;
    logic            vipt_read_bank_q;
    logic            vipt_read_other_clean_q;
    set_t            vipt_read_set_q;
    logic [WAYS-1:0] vipt_read_ways_q;

    // Snoop / targeted clean / dirty-flush combinational probes via duplicate LUTRAM tags.
    set_t inv_set, clean_set;
    logic [WAYS-1:0] inv_way_match, clean_way_hit, clean_way_need;
    logic clean_fb_busy, clean_pipe_busy, q_wb_pending;
    logic any_array_dirty, any_fb_active, any_fb_dirty;
    assign inv_set   = set_of(invalidate_addr);
    assign clean_set = set_of(clean_req_addr);

    // Snoop invalidation probe (kept in its own always_comb so d_snoop_valid
    // never shares a sensitivity node with clean_busy or dirty_empty).
    always_comb begin : snoop_inv_probe
        for (int w = 0; w < WAYS; w++) begin
            inv_way_match[w] = invalidate_valid && valid[inv_set][w] &&
                               snoop_inv_tag[w] == tag_of(invalidate_addr);
        end
    end

    // Non-pipelined coherence/flush status probes across snoop tags, FBs, and registered WB/dirty counts.
    always_comb begin : coherence_probes
        for (int w = 0; w < WAYS; w++) begin
            clean_way_hit[w] = clean_req_valid && valid[clean_set][w] &&
                               snoop_clean_tag[w] == tag_of(clean_req_addr);
            clean_way_need[w] = clean_way_hit[w] && (dirty_clean_rd[w] || clean_req_inv);
        end
        clean_fb_busy = 1'b0;
        any_fb_active = 1'b0;
        any_fb_dirty  = 1'b0;
        for (int k = 0; k < FBS; k++) begin
            if (fb[k] != FB_FREE) begin
                any_fb_active = 1'b1;
                if (fb_dirty[k]) any_fb_dirty = 1'b1;
                if (clean_req_valid && fb_line[k] == line_of(clean_req_addr) &&
                    (fb_dirty[k] || clean_req_inv))
                    clean_fb_busy = 1'b1;
            end
        end
        clean_pipe_busy = clean_req_valid && b_valid && b_write && !b_uncached &&
                          line_of(b_addr) == line_of(clean_req_addr);
        q_wb_pending    = (q_wb_count_q != 5'd0);
        any_array_dirty = (dirty_line_count_q != 10'd0);
    end
    assign clean_busy  = clean_req_valid &&
                         (clean_pipe_busy || clean_fb_busy || (|clean_way_need) || clean_evict_req_q || evict_reading || q_wb_pending);
    assign dirty_empty = !any_array_dirty && !any_fb_dirty && !(b_valid && b_write && !b_uncached) &&
                         !evict_reading && !q_wb_pending;

    // 43: tag and fill-buffer comparison.
    logic [WAYS-1:0] hit_way;
    logic [255:0]    hit_line;
    logic [FBS-1:0]  fb_match, fb_ready_busy;
    fb_idx_t         fb_index, fb_free_index;
    logic            fb_any_match, fb_any_free, fb_ge2_free;
    logic [FBS-1:0]  fb_slot_free;
    // Stage 43: compare physical tag against Stage-42 ways and active 32B fill buffers.
    always_comb begin : stage43_compare
        hit_line = '0;
        for (int w = 0; w < WAYS; w++) begin
            hit_way[w] = b_ways[w] && way_tag[w] == tag_of(b_addr) &&
                         !(invalidate_valid && line_of(invalidate_addr) == line_of(b_addr));
            if (hit_way[w]) hit_line = way_data[w];
        end
        fb_any_match  = 1'b0;
        fb_index      = '0;
        fb_free_index = '0;
        for (int k = FBS - 1; k >= 0; k--) begin
            fb_ready_busy[k] = 1'b0;
            for (int r = 0; r < RECORDS; r++) begin
                if (record_ready_q[r] && record_src[r] == 2'd2 && record_fb[r] == fb_idx_t'(k))
                    fb_ready_busy[k] = 1'b1;
            end
            fb_match[k] = fb[k] != FB_FREE && fb_line[k] == line_of(b_addr);
            if (fb_match[k]) begin
                fb_any_match = 1'b1;
                fb_index     = fb_idx_t'(k);
            end
            fb_slot_free[k] = (fb[k] == FB_FREE) && !fb_ready_busy[k];
            if (fb_slot_free[k])
                fb_free_index = fb_idx_t'(k);
        end
        fb_any_free = |fb_slot_free;
        fb_ge2_free = |(fb_slot_free & (fb_slot_free - FBS'(1)));
    end

    wire b_load   = b_valid && cpu_reset_n && !b_write && !b_uncached;
    wire b_store  = b_valid && b_write && !b_uncached;
    wire b_hit    = |hit_way;
    wire b_fb_data = fb_any_match &&
                     (fb[fb_index] == FB_ARRIVED || fb[fb_index] == FB_FILLED ||
                      (fb[fb_index] == FB_PENDING && fb_sub_got[fb_index][b_addr[4]]));

    // Load decisions (Stage 43): CR0.CD=1 serves hits normally and routes misses unallocated.
    wire b_cd_load_miss = b_load && b_cd && !b_hit && !fb_any_match;
    wire load_answer   = b_load && !b_hit && fb_any_match && !fb_poisoned[fb_index] && b_fb_data;
    wire load_hit      = b_load && (b_hit || load_answer);
    wire load_join     = b_load && !b_hit && fb_any_match && !fb_poisoned[fb_index] && !b_fb_data;
    wire load_allocate = b_load && !b_cd && !b_hit && !fb_any_match && fb_any_free;
    wire load_retry    = b_load && !b_hit && !load_answer && !load_join && !load_allocate && !b_cd_load_miss;

    // Fill return identity (mutually exclusive with non-hit FB store writes so fb_data stays 1-write-port LUTRAM).
    wire       fill_return = mem_resp_valid && q_kind[q_resp_id] == Q_FILL;
    wire fb_idx_t fill_fb  = q_fb[q_resp_id];
    wire       fill_sub    = q_sub[q_resp_id];

    // Store decisions (Stage 43): write-back hit, FB merge, STA.ALLOC zero-read
    // coalescing start, write-allocate RFO miss, or rare poisoned-FB/clean/fill-beat retry.
    wire clean_store_conflict = clean_req_valid && line_of(b_addr) == line_of(clean_req_addr);
    wire store_fb_conflict    = clean_store_conflict || fill_return;
    wire way_t store_hit_way  = way_msb(hit_way);
    wire store_fb         = b_store && !store_fb_conflict && fb_any_match && !fb_poisoned[fb_index] &&
                            !fb_ready_busy[fb_index];
    wire store_line_write = b_store && !clean_store_conflict && (b_hit || (store_fb && fb[fb_index] == FB_FILLED));
    wire way_t store_way  = b_hit ? store_hit_way : fb_way[fb_index];
    wire b_cd_store_miss  = b_store && b_cd && !clean_store_conflict && !b_hit && !fb_any_match;
    wire b_cd_miss        = b_cd_load_miss || b_cd_store_miss;
    wire store_coal_start = b_store && !b_cd && !store_fb_conflict && !b_hit && !fb_any_match && fb_any_free &&
                            (!cpu_reset_n || (b_alloc && b_wide && b_addr[4:0] == 5'd0 && b_be == 8'hff));
    wire store_rfo_alloc  = b_store && !b_cd && !store_fb_conflict && !b_hit && !fb_any_match && fb_any_free && !store_coal_start;
    wire store_retry      = b_store && (clean_store_conflict || (!b_hit && !store_fb && !store_coal_start && !store_rfo_alloc && !b_cd_store_miss));

    wire [31:0]  store_lanes_vec = store_lanes(b_be, b_addr, b_wide);
    wire [255:0] store_bytes_vec = store_bytes_rep(b_data, b_wide);
    wire         coal_store_completes = store_fb && fb[fb_index] == FB_COAL &&
                                        ((fb_written[fb_index] | store_lanes_vec) == 32'hffff_ffff);
    wire uncached_enqueue = b_valid && cpu_reset_n && (b_uncached || b_cd_miss);
    wire stage43_enqueues = load_allocate || store_rfo_alloc || uncached_enqueue;

    // Install / victim-evict / targeted-clean / dirty-sweep selection.
    // Pre-register next-cycle arrived FB candidate + set index (`install_cand_*_q`) so
    // `lru_ram[install_set]`, `valid[install_set]`, and `dirty[install_set]` read directly
    // from FFs without cascading `fb -> find_install_fb -> fb_line[install_fb]` (KV260 #12/#17).
    logic       install_cand_valid_q, next_install_found;
    fb_idx_t    install_cand_fb_q,    next_install_fb;
    set_t       install_cand_set_q;
    logic       install_found;
    fb_idx_t    install_fb;
    assign install_found = install_cand_valid_q;
    assign install_fb    = install_cand_fb_q;
    wire set_t install_set = install_cand_set_q;
    way_t victim;
    // Stage 43/install: select lowest invalid way first, else tree-PLRU victim.
    always_comb begin : choose_victim
        victim = plru_victim(lru_ram[install_set]);
        for (int w = WAYS - 1; w >= 0; w--)
            if (!valid[install_set][w]) victim = way_t'(w);
    end
    wire install_snooped = invalidate_all ||
        (invalidate_valid && line_of(invalidate_addr) == fb_line[install_fb]) ||
        (!fb_dirty[install_fb] && clean_req_valid && clean_req_inv &&
         line_of(clean_req_addr) == fb_line[install_fb]);
    wire victim_is_dirty = valid[install_set][victim] && dirty_inst_rd[victim];

    // Targeted clean on a clean way (clean_req_inv == 1, dirty == 0) clears valid directly;
    // dirty ways (from clean_req, flush_req sweep, or dirty install victim) use the 2-step evict read.
    wire [WAYS-1:0] clean_hit_dirty_vec = clean_way_hit & dirty_clean_rd;
    wire clean_hit_dirty = |clean_hit_dirty_vec;
    wire way_t clean_hit_dirty_way = way_lsb(clean_hit_dirty_vec);
    wire sweep_ready      = flush_req && !any_fb_active && !b_valid && any_array_dirty;
    wire [WAYS-1:0] sweep_hit_dirty_vec = sweep_ready ? (valid[sweep_set_q] & dirty_sweep_rd) : '0;
    wire sweep_hit_dirty  = |sweep_hit_dirty_vec;
    wire way_t sweep_hit_dirty_way = way_lsb(sweep_hit_dirty_vec);
    // Omit combinational `invalidate_valid` from `install_need_evict` so BBL/L2 snoop
    // never feeds `evict_read_go -> req_ready -> MOB/store_queue`; a same-cycle snoop
    // still poisons/frees the FB (lines 1470-1475) and suppresses `dirty_install` next cycle.
    wire install_need_evict = install_found && !fb_poisoned[install_fb] && !invalidate_all && victim_is_dirty;

    logic evict_want, evict_read_go, evict_inv_sel, evict_for_install_sel;
    way_t evict_way_sel;
    set_t evict_set_sel;
    // Non-pipelined control: arbitrate 2-step dirty-line read (clean_req > install victim > flush sweep).
    always_comb begin : select_evict_source
        evict_want            = 1'b0;
        evict_set_sel         = clean_set;
        evict_way_sel         = '0;
        evict_inv_sel         = 1'b0;
        evict_for_install_sel = 1'b0;
        if (clean_evict_req_q) begin
            evict_want    = 1'b1;
            evict_set_sel = clean_evict_set_q;
            evict_way_sel = clean_evict_way_q;
            evict_inv_sel = clean_evict_inv_q;
        end else if (install_need_evict) begin
            evict_want            = 1'b1;
            evict_set_sel         = install_set;
            evict_way_sel         = victim;
            evict_inv_sel         = 1'b0;
            evict_for_install_sel = 1'b1;
        end else if (sweep_hit_dirty) begin
            evict_want    = 1'b1;
            evict_set_sel = sweep_set_q;
            evict_way_sel = sweep_hit_dirty_way;
            evict_inv_sel = invalidate_all || flush_invalidate;
        end
    end

    // Stage 42: choose the next request (replay first, else new request) when
    // the read port is not claimed by a dirty eviction/clean read.
    logic free_found, retry_found, store_retry_pending, replay_go, accept, uncached_outstanding, uncached_queued;
    rec_idx_t free_record, retry_record;
    wire q_has_room       = (q_count <= 5'((QUEUE > 8) ? (QUEUE - 6) : (QUEUE - 4)));
    wire q_has_evict_room = (q_count <= 5'(QUEUE - 2));
    // Give clean-victim FB installs priority over store admit/replay so a
    // clean_store_conflict R_RETRY store (e.g. SB16 DMA reading a line while
    // CPU writes to it) cannot ping-pong into Stage 43 and starve FB_ARRIVED
    // installation forever.
    wire clean_install_want = !evict_reading && install_found &&
                              (!victim_is_dirty || fb_poisoned[install_fb] || install_snooped);
    // Stage 42: scan consumer records and arbitrate replay vs new request admission.
    always_comb begin : stage42_admit
        logic retry_clean_conflict;
        free_found          = 1'b0;
        free_record         = '0;
        retry_found         = 1'b0;
        retry_record        = '0;
        store_retry_pending = 1'b0;
        for (int r = RECORDS - 1; r >= 0; r--) begin
            if (record[r] == R_FREE) begin
                free_found  = 1'b1;
                free_record = rec_idx_t'(r);
            end
            if (record[r] == R_RETRY) begin
                retry_found  = 1'b1;
                retry_record = rec_idx_t'(r);
                if (record_write[r]) begin
                    store_retry_pending = 1'b1;
                end
            end
        end
        // Prefer any retrying store over retrying loads so stores stay ordered.
        for (int r = RECORDS - 1; r >= 0; r--) begin
            if (record[r] == R_RETRY && record_write[r])
                retry_record = rec_idx_t'(r);
        end
        retry_clean_conflict = clean_req_valid && record_write[retry_record] &&
                               (line_of(record_addr[retry_record]) == line_of(clean_req_addr));
        evict_read_go = reset_n && (cpu_reset_n || L2) && !evict_reading && evict_want && !b_store && q_has_evict_room;
        replay_go     = reset_n && cpu_reset_n && !evict_reading && !evict_read_go && retry_found &&
                        !(clean_install_want && record_write[retry_record]) && !retry_clean_conflict &&
                        fb_any_free && !invalidate_all && !flush_req && q_has_room &&
                        !(L2 && (uncached_queued || (b_valid && (b_uncached || b_cd))));
    end
    // Stage 42: compute request admission separately from retry scan so `replay_go`
    // and `retry_record` have zero block-level sensitivity to `req_valid`/`req_write`.
    always_comb begin : stage42_req_ready
        req_ready     = reset_n && cpu_reset_n && !evict_reading && !evict_read_go && !invalidate_all &&
                        !flush_req && !replay_go && !store_retry_pending && !store_retry &&
                        !(clean_install_want && (QUALIFIED_WRITE ? req_write : 1'b1)) &&
                        free_found && ((b_valid && !b_uncached) ? fb_ge2_free : fb_any_free) && q_has_room &&
                        !(L2 && (uncached_queued || (b_valid && (b_uncached || b_cd))));
        accept        = req_valid && req_ready;
    end

    // Stage 42 parallel fast senior-store hit check (even/odd addr[3] banked L1D on FULL):
    // uses mirrored LUTRAM tags + pure registered hazard checks (completely off `direct_valid`/STLF).
    wire set_t       st_set = set_of(st_req_addr);
    wire set_t       wake_tag_set = b_valid ? set_of(b_addr) : vipt_read_set_q;
    tag_t            st_tag_rd[WAYS];
    tag_t            wake_tag_rd[WAYS];
    logic            wake_tag_dirty_q;
    logic [WAYS-1:0] st_hit_way;
    logic            st_fb_any_match;
    // Stage 42: compare fast senior-store address against mirrored tags and active fill buffers.
    always_comb begin : st_fast_tag_compare
        for (int w = 0; w < WAYS; w++)
            st_hit_way[w] = valid[st_set][w] && (st_tag_rd[w] == tag_of(st_req_addr));
        st_fb_any_match = 1'b0;
        for (int k = 0; k < FBS; k++)
            if (fb[k] != FB_FREE && fb_line[k] == line_of(st_req_addr))
                st_fb_any_match = 1'b1;
    end
    wire way_t st_hit_idx = way_msb(st_hit_way);
    wire st_bank_conflict_probe = vipt_probe_valid && (vipt_probe_set == st_set) && (vipt_probe_bank == st_req_addr[3]);
    wire st_bank_conflict_wake  = vipt_wake_hint && (set_of(vipt_wake_addr) == st_set) && (vipt_wake_addr[3] == st_req_addr[3]);
    wire st_bank_conflict_held  = d_held_valid && (d_held_write || ((set_of(d_held_addr) == st_set) && (d_held_addr[3] == st_req_addr[3])));
    wire st_bank_conflict_retry = replay_go && (record_write[retry_record] || (set_of(record_addr[retry_record]) == st_set));
    wire st_fast_ready_raw = L1D_VIPT_FAST_HIT_EN && reset_n && cpu_reset_n &&
                       l2_cacheable(st_req_addr, CACHEABLE_LIMIT) && (|st_hit_way) && !st_fb_any_match &&
                       !install_found && !store_line_write && !evict_reading && !evict_read_go &&
                       !clean_req_valid && !flush_req && !invalidate_all &&
                       !(invalidate_valid && line_of(invalidate_addr) == line_of(st_req_addr)) &&
                       !b_store && !store_retry_pending && !store_retry &&
                       !st_bank_conflict_probe && !st_bank_conflict_wake &&
                       !st_bank_conflict_held && !st_bank_conflict_retry;
    wire st_fast_hit = st_req_valid && st_fast_ready_raw;
    // Keep `st_req_valid` off `st_req_ready` so store_queue `fragment_valid` evaluates
    // in parallel with L1D tag/hazard checks (MOB qualifies `sb_fast_accept = d_st_req_valid && d_st_req_ready`).
    assign st_req_ready = st_fast_ready_raw;
    wire [31:0]  st_fast_lanes_vec = store_lanes(st_req_be, st_req_addr, st_req_wide);
    wire [255:0] st_fast_bytes_vec = store_bytes_rep(st_req_data, st_req_wide);

    // Stage-43 CPU store snoop & ordered architectural write trace.
    // Register `st_fast_hit` by 1 cycle (`st_fast_snoop_q`, aligned with Stage-43 `b_store`)
    // to sever the 39-level `store_queue -> d_st_req_valid -> st_fast_hit -> icache -> isb` path.
    logic        st_fast_snoop_q;
    logic [31:0] st_fast_snoop_addr_q;
    // Stage 42 -> 43: register parallel fast senior-store L1I snoop pulse/address.
    always_ff @(posedge clk) begin : st_fast_snoop_pipe
        if (!reset_n || invalidate_all) begin
            st_fast_snoop_q      <= 1'b0;
            st_fast_snoop_addr_q <= 32'd0;
        end else if (st_fast_hit) begin
            st_fast_snoop_q      <= 1'b1;
            st_fast_snoop_addr_q <= st_req_addr;
        end else if (!b_store) begin
            st_fast_snoop_q      <= 1'b0;
        end
    end
    assign cpu_store_snoop_valid = reset_n && !invalidate_all && (b_store || st_fast_snoop_q);
    assign cpu_store_snoop_addr  = b_store ? b_addr : st_fast_snoop_addr_q;
    // Stage 43: report committed CPU stores in strict MOB program order
    // (`b_id[20]` / `st_req_rev_dword` reverses low/high DWORD order for descending coalesced qword stores).
    always_comb begin : cpu_write_trace_comb
        logic        rev_dw, w_wide;
        logic [31:0] w_addr;
        logic [63:0] w_data;
        logic [7:0]  w_be;
        w_wide = st_fast_hit ? st_req_wide      : b_wide;
        w_addr = st_fast_hit ? st_req_addr      : b_addr;
        w_data = st_fast_hit ? st_req_data      : b_data;
        w_be   = st_fast_hit ? st_req_be        : b_be;
        rev_dw = w_wide && (st_fast_hit ? st_req_rev_dword : ((b_id[31:30] == 2'b01) && b_id[20]));
        cpu_write_valid = 2'b00;
        cpu_write_addr[0] = w_wide ? {w_addr[31:3], rev_dw, 2'b00} : {w_addr[31:2], 2'b00};
        cpu_write_addr[1] = {w_addr[31:3], !rev_dw, 2'b00};
        cpu_write_data[0] = rev_dw ? w_data[63:32] : w_data[31:0];
        cpu_write_data[1] = rev_dw ? w_data[31:0]  : w_data[63:32];
        cpu_write_be[0]   = rev_dw ? w_be[7:4]     : w_be[3:0];
        cpu_write_be[1]   = rev_dw ? w_be[3:0]     : w_be[7:4];
        cpu_write_io      = st_fast_hit ? 1'b0 : b_io;
        cpu_write_walker  = st_fast_hit ? 1'b0 : b_id[31];
        if (reset_n && !invalidate_all && (st_fast_hit || (b_valid && b_write && !store_retry))) begin
            if (w_wide) begin
                cpu_write_valid[0] = rev_dw ? (|w_be[7:4]) : (|w_be[3:0]);
                cpu_write_valid[1] = rev_dw ? (|w_be[3:0]) : (|w_be[7:4]);
            end else begin
                cpu_write_valid[0] = |w_be[3:0];
            end
        end
    end

    wire a_valid        = accept || replay_go;
    wire a_write        = replay_go ? record_write[retry_record] : req_write;
    wire [31:0] a_addr  = replay_go ? record_addr[retry_record] : req_addr;
    // Stage 41 VIPT pre-read uses the otherwise-idle BRAM read port on pure registered
    // `vipt_probe_valid`/`vipt_probe_set` (guaranteed mutually exclusive with `accept`,
    // keeping late `retry_selection -> load_forwarding -> req_valid` off BRAM ADDRARDADDR).
    wire set_t read_set = evict_read_go    ? evict_set_sel :
                          replay_go        ? set_of(record_addr[retry_record]) :
                          vipt_probe_valid ? vipt_probe_set : set_of(req_addr);
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && cpu_reset_n) begin
        assert (!(accept && vipt_probe_valid))
            else $fatal(1, "L1D vipt_probe_valid overlapped with accepted req_valid");
    end
`endif
    // Keep BRAM/LUTRAM read port enabled every cycle: unused cycles have b_valid=0
    // and evict_reading=0 next clock, severing ROB/MOB req_valid from BRAM ENARDEN.
    wire ram_read_en    = 1'b1;

    // Clean-victim 1-clock install vs dirty-victim Step-2 install (on evict_reading).
    // When QUALIFIED_WRITE=1 (z86 core), req_write is already gated by a registered store/PMH owner
    // (never asserted for direct loads), keeping arrival_forwarding/req_valid off clean_install_slot.
    // Defer clean_install_slot by 1 cycle whenever a ready FB load drains so fb_byte shares
    // read port 2 between do_install and ready_select (cutting READ_PORTS from 4 to 3).
    rec_idx_t    ready_select;
    wire ready_src_is_fb     = ready_found_q && (record_src[ready_select] == 2'd2);
    wire ready_fb_draining   = (!resp_valid_q || resp_ready) && ready_src_is_fb;
    wire stage42_store_admit = (replay_go && record_write[retry_record]) ||
                               (QUALIFIED_WRITE ? (req_ready && req_write) : (accept && req_write));
    wire clean_install_slot = !evict_reading && install_found &&
                              (!victim_is_dirty || fb_poisoned[install_fb] || invalidate_all) &&
                              !b_store && !stage42_store_admit && !ready_fb_draining;
    wire clean_install      = clean_install_slot && !fb_poisoned[install_fb] && !install_snooped;
    wire dirty_install_snooped = invalidate_all ||
        (invalidate_valid && line_of(invalidate_addr) == fb_line[evict_fb_q]) ||
        (!fb_dirty[evict_fb_q] && clean_req_valid && clean_req_inv &&
         line_of(clean_req_addr) == fb_line[evict_fb_q]);
    wire dirty_install      = evict_reading && evict_for_install_q &&
                              fb[evict_fb_q] == FB_ARRIVED &&
                              !fb_poisoned[evict_fb_q] && !dirty_install_snooped;
    wire do_install         = clean_install || dirty_install;
    wire fb_idx_t do_install_fb  = dirty_install ? evict_fb_q : install_fb;
    wire set_t do_install_set = dirty_install ? evict_set_q : install_set;
    wire way_t do_install_way = dirty_install ? evict_way_q : victim;

    wire [255:0] shared_way_write_data = do_install ? fb_rd_install :
                                         st_fast_hit ? st_fast_bytes_vec : store_bytes_vec;
    wire [127:0] shared_wr_even_data   = {shared_way_write_data[191:128], shared_way_write_data[63:0]};
    wire [127:0] shared_wr_odd_data    = {shared_way_write_data[255:192], shared_way_write_data[127:64]};
    generate
        for (genvar w = 0; w < WAYS; w++) begin : way
            wire install_way = do_install && do_install_way == way_t'(w);
            wire [31:0] write_enable = install_way ? 32'hffff_ffff :
                (store_line_write && store_way == way_t'(w)) ? store_lanes_vec :
                (st_fast_hit && st_hit_idx == way_t'(w)) ? st_fast_lanes_vec : 32'd0;
            wire set_t write_set = install_way ? do_install_set :
                                   st_fast_hit ? st_set : set_of(b_addr);
            wire tag_t install_tag = fb_line[do_install_fb][LINE_BITS-1:SET_BITS];
            if (L1D_VIPT_FAST_HIT_EN) begin : banked_data
                // Even (addr[3]==0: bytes 0..7, 16..23) and Odd (addr[3]==1: bytes 8..15, 24..31)
                // 16B SDP BRAM banks: same 4 RAMB36E2/way as a monolithic 32B array, enabling
                // simultaneous same-line VIPT load + opposite-bank senior store with 0 collision.
                logic [127:0] way_even_rd, way_odd_rd;
                wire [15:0] we_even = {write_enable[23:16], write_enable[7:0]};
                wire [15:0] we_odd  = {write_enable[31:24], write_enable[15:8]};
                sdp_ram_be #(.BYTES(16), .ADDR_BITS(SET_BITS), .STYLE("block")) data_even (
                    .clk, .write_enable(we_even), .write_address(write_set), .write_data(shared_wr_even_data),
                    .read_enable(ram_read_en), .read_address(read_set), .read_data(way_even_rd));
                sdp_ram_be #(.BYTES(16), .ADDR_BITS(SET_BITS), .STYLE("block")) data_odd (
                    .clk, .write_enable(we_odd), .write_address(write_set), .write_data(shared_wr_odd_data),
                    .read_enable(ram_read_en), .read_address(read_set), .read_data(way_odd_rd));
                assign way_data[w] = {way_odd_rd[127:64], way_even_rd[127:64], way_odd_rd[63:0], way_even_rd[63:0]};
            end else begin : flat_data
                sdp_ram_be #(.BYTES(32), .ADDR_BITS(SET_BITS), .STYLE("block")) data (
                    .clk, .write_enable, .write_address(write_set), .write_data(shared_way_write_data),
                    .read_enable(ram_read_en), .read_address(read_set), .read_data(way_data[w]));
            end
            sdp_ram #(.WIDTH(TAG_BITS), .ADDR_BITS(SET_BITS), .STYLE(L1D_TAG_BRAM ? "block" : "distributed")) tag (
                .clk, .write_enable(install_way), .write_address(do_install_set),
                .write_data(install_tag),
                .read_enable(ram_read_en), .read_address(read_set), .read_data(way_tag[w]));
            // Stage 43/install: mirror resident tags into per-way 1-D LUTRAMs
            // (1 write port + 1 async read port each) for 0-cycle snoop/clean/fast-store probes.
            (* ram_style = "distributed" *) tag_t inv_tag_ram   [1<<SET_BITS];
            (* ram_style = "distributed" *) tag_t clean_tag_ram [1<<SET_BITS];
            always_ff @(posedge clk) begin
                if (install_way) begin
                    inv_tag_ram[do_install_set]   <= install_tag;
                    clean_tag_ram[do_install_set] <= install_tag;
                end
            end
            assign snoop_inv_tag[w]   = inv_tag_ram[inv_set];
            assign snoop_clean_tag[w] = clean_tag_ram[clean_set];
            if (L1D_VIPT_FAST_HIT_EN) begin : fast_st_tag
                (* ram_style = "distributed" *) tag_t st_tag_ram [1<<SET_BITS];
                always_ff @(posedge clk) begin
                    if (install_way) st_tag_ram[do_install_set] <= install_tag;
                end
                assign st_tag_rd[w]   = st_tag_ram[st_set];
                assign wake_tag_rd[w] = L1D_TAG_BRAM ? st_tag_ram[wake_tag_set] : way_tag[w];
            end else begin : no_fast_st_tag
                assign st_tag_rd[w]   = '0;
                assign wake_tag_rd[w] = way_tag[w];
            end
        end
    endgenerate

    // FB_COAL fallback to RFO: if a load joins, clean/flush requests the line,
    // or coal_age reaches 8 idle cycles before all 32 bytes are written.
    logic       coal_fallback_found, coal_fallback_go;
    fb_idx_t    coal_fallback_fb;
    logic cpu_reset_d;
    wire  warm_cpu_drop = cpu_reset_d && !cpu_reset_n;
    // Stage 43: detect incomplete STA.ALLOC coalescing buffers needing RFO fill reads.
    always_comb begin : detect_coal_fallback
        coal_fallback_found = 1'b0;
        coal_fallback_fb    = '0;
        for (int k = FBS - 1; k >= 0; k--) begin
            if (fb[k] == FB_COAL &&
                !(store_fb && fb_index == fb_idx_t'(k) && ((fb_written[k] | store_lanes_vec) == 32'hffff_ffff)) &&
                ((load_join && fb_index == fb_idx_t'(k)) ||
                 (clean_req_valid && line_of(clean_req_addr) == fb_line[k]) ||
                 flush_req || invalidate_all ||
                 (invalidate_valid && line_of(invalidate_addr) == fb_line[k]) ||
                 (fb_coal_age[k] >= 4'd8))) begin
                coal_fallback_found = 1'b1;
                coal_fallback_fb    = fb_idx_t'(k);
            end
        end
        coal_fallback_go = coal_fallback_found && (cpu_reset_n || L2) && !warm_cpu_drop &&
                           !evict_reading && !stage43_enqueues && q_has_room;
    end
    wire [31:0] coal_eff_written = fb_written[coal_fallback_fb] |
        ((store_fb && fb_index == coal_fallback_fb) ? store_lanes_vec : 32'd0);
    wire coal_sub0_full = &coal_eff_written[15:0];
    wire coal_sub1_full = &coal_eff_written[31:16];

    // Fill return: merge returned 16-byte subline with store bytes in fb_data LUTRAM.
    wire head_valid  = q_count != 0;
    logic [127:0] fill_half;
    wire [1:0]    fill_next_got = fb_sub_got[fill_fb] | (2'b01 << fill_sub);
    wire          fill_completes_line = fill_return && (fill_next_got == 2'b11);
    // Stage 43/fill: merge 16-byte fill beat with buffered store bytes (`store_fb` is mutually exclusive with `fill_return`).
    always_comb begin : merge_fill_beat
        fill_half = mem_resp_data;
        for (int b = 0; b < 16; b++) begin
            int lb;
            lb = int'(fill_sub) * 16 + b;
            if (fb_written[fill_fb][lb])
                fill_half[b*8 +: 8] = fb_rd_fill[lb*8 +: 8];
        end
    end

    // Single-write-port byte-enabled fill buffers (`mw_1w_nr_ram`: registers for FBS<=2,
    // distributed LUTRAM for FBS>2) with 3 read ports: fill, load, and shared install/done
    // (do_install and ready_drain_ok with record_src==2 never overlap). Replicate fb_wr_idx
    // across 4x 8-byte groups to break the fo=2,048 LUTRAM write-address VHFN.
    wire          fb_store_we = b_valid && (store_coal_start || store_rfo_alloc || store_fb);
    wire          fb_wr_en    = fill_return || fb_store_we;
    wire fb_idx_t fb_wr_idx_raw = fill_return ? fill_fb : (store_fb ? fb_index : fb_free_index);
    (* keep = "true", max_fanout = 256 *) fb_idx_t fb_wr_idx_grp[4];
    for (genvar g = 0; g < 4; g++) begin : fb_wr_idx_rep
        assign fb_wr_idx_grp[g] = fb_wr_idx_raw;
    end
    wire [31:0]   fb_wr_be    = fill_return ? (fill_sub ? 32'hffff_0000 : 32'h0000_ffff) : store_lanes_vec;
    wire [255:0]  fb_wr_data  = fill_return ? {fill_half, fill_half} : store_bytes_vec;
    fb_idx_t      fb_raddr[3];
    assign fb_raddr[0] = fill_fb;
    assign fb_raddr[1] = fb_index;
    assign fb_raddr[2] = do_install ? do_install_fb : record_fb[ready_select];
    for (genvar b = 0; b < 32; b++) begin : fb_byte
        logic [7:0] fb_byte_rd[3];
        mw_1w_nr_ram #(
            .DEPTH      (FBS),
            .WIDTH      (8),
            .READ_PORTS (3)
        ) u_fb_ram (
            .clk,
            .we    (fb_wr_en && fb_wr_be[b]),
            .waddr (fb_wr_idx_grp[b / 8]),
            .wdata (fb_wr_data[b*8 +: 8]),
            .raddr (fb_raddr),
            .rdata (fb_byte_rd)
        );
        assign fb_rd_fill   [b*8 +: 8] = fb_byte_rd[0];
        assign fb_rd_load   [b*8 +: 8] = fb_byte_rd[1];
        assign fb_rd_install[b*8 +: 8] = fb_byte_rd[2];
        assign fb_rd_done   [b*8 +: 8] = fb_byte_rd[2];
    end

    // Single outbound-queue enqueue mux: strictly at most one of
    // {evict_reading, stage43_enqueues, coal_fallback_go} fires per clock.
    logic [1:0]   enq_count;
    out_t         enq_kind  [2];
    logic [31:0]  enq_addr  [2];
    logic [31:0]  enq_data  [2];
    logic [3:0]   enq_be    [2];
    logic [127:0] enq_wline [2];
    logic         enq_io    [2];
    rec_idx_t     enq_rec   [2];
    fb_idx_t      enq_fb    [2];
    logic         enq_sub   [2];
    logic         enq_unc   [2];
    logic         enq_bypass[2];
    // Stage 43/outbound: format 1 or 2 outbound queue entries for EBL/BBL.
    always_comb begin : format_outbound_enqueue
        logic first_sub;
        first_sub = 1'b0;
        enq_count = 2'd0;
        for (int i = 0; i < 2; i++) begin
            enq_kind[i]   = Q_FILL;
            enq_addr[i]   = 32'd0;
            enq_data[i]   = 32'd0;
            enq_be[i]     = 4'hf;
            enq_wline[i]  = 128'd0;
            enq_io[i]     = 1'b0;
            enq_rec[i]    = '0;
            enq_fb[i]     = '0;
            enq_sub[i]    = 1'b0;
            enq_unc[i]    = 1'b0;
            enq_bypass[i] = 1'b0;
        end
        if (evict_reading) begin
            enq_count    = 2'd2;
            enq_kind[0]  = Q_WB;
            enq_addr[0]  = {way_tag[evict_way_q], evict_set_q, 5'h00};
            enq_wline[0] = way_data[evict_way_q][127:0];
            enq_sub[0]   = 1'b0;
            enq_kind[1]  = Q_WB;
            enq_addr[1]  = {way_tag[evict_way_q], evict_set_q, 5'h10};
            enq_wline[1] = way_data[evict_way_q][255:128];
            enq_sub[1]   = 1'b1;
        end else if (load_allocate || store_rfo_alloc) begin
            first_sub   = load_allocate ? b_addr[4] : 1'b0;
            enq_count   = 2'd2;
            enq_kind[0] = Q_FILL;
            enq_addr[0] = {line_of(b_addr), first_sub, 4'b0000};
            enq_fb[0]   = fb_free_index;
            enq_sub[0]  = first_sub;
            enq_kind[1] = Q_FILL;
            enq_addr[1] = {line_of(b_addr), !first_sub, 4'b0000};
            enq_fb[1]   = fb_free_index;
            enq_sub[1]  = !first_sub;
        end else if (uncached_enqueue) begin
            enq_count     = 2'd1;
            enq_kind[0]   = b_write ? Q_UNCACHED_WRITE : Q_UNCACHED_READ;
            enq_addr[0]   = b_addr;
            enq_data[0]   = b_data[31:0];
            enq_be[0]     = b_be[3:0];
            enq_io[0]     = b_io;
            enq_rec[0]    = b_record;
            enq_unc[0]    = 1'b1;
            enq_bypass[0] = b_bypass;
        end else if (coal_fallback_go) begin
            if (!coal_sub0_full && !coal_sub1_full) begin
                enq_count   = 2'd2;
                enq_kind[0] = Q_FILL;
                enq_addr[0] = {fb_line[coal_fallback_fb], 5'h00};
                enq_fb[0]   = coal_fallback_fb;
                enq_sub[0]  = 1'b0;
                enq_kind[1] = Q_FILL;
                enq_addr[1] = {fb_line[coal_fallback_fb], 5'h10};
                enq_fb[1]   = coal_fallback_fb;
                enq_sub[1]  = 1'b1;
            end else if (!coal_sub0_full) begin
                enq_count   = 2'd1;
                enq_kind[0] = Q_FILL;
                enq_addr[0] = {fb_line[coal_fallback_fb], 5'h00};
                enq_fb[0]   = coal_fallback_fb;
                enq_sub[0]  = 1'b0;
            end else if (!coal_sub1_full) begin
                enq_count   = 2'd1;
                enq_kind[0] = Q_FILL;
                enq_addr[0] = {fb_line[coal_fallback_fb], 5'h10};
                enq_fb[0]   = coal_fallback_fb;
                enq_sub[0]  = 1'b1;
            end
        end
    end

    // Outbound queue presentation to EBL.
    assign outbound_empty  = (q_count == 5'd0) && !evict_reading;
    assign store_pipe_busy = b_valid && b_write;
    assign dcu_store_valid = (b_valid && b_write && !b_io) || st_fast_hit;
    assign dcu_store_set   = st_fast_hit ? st_req_addr[31:4] : b_addr[31:4];
    assign debug_state    = {q_count != 5'd0, evict_reading, any_array_dirty, any_fb_active};
    // Non-pipelined outbound control: track in-flight and queued uncached operations.
    // Under L2, allowing a second uncached op into the outbound queue behind an in-flight
    // uncached op can head-of-line-block younger dirty Q_WB evictions needed to satisfy
    // BBL's coherent clean handshake (`d_clean_busy`), causing a deadlock.
    always_comb begin : check_uncached_inflight
        uncached_outstanding = 1'b0;
        uncached_queued      = 1'b0;
        for (int e = 0; e < QUEUE; e++) begin
            automatic q_idx_t rel_e = q_idx_t'(e) - q_head;
            uncached_outstanding |= q_sent[e] && !q_done[e] && q_uncached[e];
            uncached_queued      |= ({{(5-Q_BITS){1'b0}}, rel_e} < q_count) && !q_done[e] && q_uncached[e];
        end
    end
    wire issue_pending = (q_unissued != 5'd0);
    wire [31:0]  issue_addr  = q_issue[0] ? q_addr_odd[q_issue[Q_BITS-1:1]]  : q_addr_even[q_issue[Q_BITS-1:1]];
    wire [31:0]  issue_data  = q_issue[0] ? q_data_odd[q_issue[Q_BITS-1:1]]  : q_data_even[q_issue[Q_BITS-1:1]];
    wire [3:0]   issue_be    = q_issue[0] ? q_be_odd[q_issue[Q_BITS-1:1]]    : q_be_even[q_issue[Q_BITS-1:1]];
    wire [127:0] issue_wline = q_issue[0] ? q_wline_odd_rd : q_wline_even_rd;

    assign mem_valid = (cpu_reset_n || L2) && !warm_cpu_drop && issue_pending &&
                       !(evict_just_enq_q && q_issue == evict_s0_q) &&
                       !q_sent[q_issue] && !q_done[q_issue] &&
                       (!q_uncached[q_issue] ? (L2 || !uncached_outstanding) :
                                               (!uncached_outstanding && q_issue == q_head));

    // Stage 43/outbound: compute next outbound queue issue pointer to drive synchronous BRAM read ports.
    always_comb begin : compute_next_q_issue
        if (!reset_n) begin
            next_q_issue = '0;
        end else if (warm_cpu_drop) begin
            next_q_issue = (head_valid && q_done[q_head]) ? (q_head + q_idx_t'(1)) : q_head;
        end else if ((mem_valid && mem_ready) || (issue_pending && (q_sent[q_issue] || q_done[q_issue]))) begin
            next_q_issue = q_issue + q_idx_t'(1);
        end else begin
            next_q_issue = q_issue;
        end
    end
    assign mem_id    = 4'(q_issue);
    assign mem_addr  = (q_kind[q_issue] == Q_FILL || q_kind[q_issue] == Q_WB) ?
                       {issue_addr[31:4], 4'b0} : issue_addr;
    assign mem_data  = issue_data;
    assign mem_wline = issue_wline;
    assign mem_be    = (q_kind[q_issue] == Q_FILL || q_kind[q_issue] == Q_WB) ? 4'hf : issue_be;
    assign mem_write = (q_kind[q_issue] == Q_WB || q_kind[q_issue] == Q_UNCACHED_WRITE);
    assign mem_line   = (q_kind[q_issue] == Q_FILL || q_kind[q_issue] == Q_WB);
    assign mem_io     = q_io[q_issue];
    assign mem_bypass = q_bypass[q_issue];

    // Registered response stage: 0-cycle Stage-43 bypass when idle, else R_READY drain.
    // Track per-record R_READY bits (`record_ready_q`) and their OR (`ready_found_q`)
    // directly in FFs so `dcu_wake_stage43 -> hit_wake_valid -> mob -> RS` sees 0 LUTs
    // of `record[0..15] == R_READY` reduction.
    logic [RECORDS-1:0] record_is_ready;
    logic     ready_found;
    assign record_is_ready = record_ready_q;
    assign ready_found     = ready_found_q;
    // Stage 43/81: select waiting R_READY record for the registered DCU response port.
    always_comb begin : select_response_record
        ready_select = '0;
        for (int r = RECORDS - 1; r >= 0; r--)
            if (record_is_ready[r]) begin
                ready_select = rec_idx_t'(r);
            end
    end
    wire out_slot_free     = !resp_valid_q || resp_ready;
    wire ready_drain_ok    = ready_found && !(dirty_install && ready_src_is_fb);
    wire stage43_store_ok  = b_valid && b_write && !store_retry && !b_io;
    wire stage43_fast_done = b_valid && (load_hit || stage43_store_ok);
    wire bypass_to_resp    = out_slot_free && !ready_found && stage43_fast_done;
    // Stage 41/42 VIPT pre-read fast hit: when Stage 41 pre-read the matching set on an
    // idle BRAM port and no Stage-43 op/install/snoop conflicts, compare tags directly
    // against `way_tag` and bypass Stage 43 to return hit data 1 cycle earlier.
    wire vipt_probe_go = L1D_VIPT_FAST_HIT_EN && !evict_reading && !evict_read_go && !a_valid && vipt_probe_valid && cpu_reset_n &&
                         !invalidate_all && !(invalidate_valid && inv_set == vipt_probe_set) &&
                         !(clean_req_valid && clean_req_inv && clean_set == vipt_probe_set) &&
                         !(do_install && do_install_set == vipt_probe_set) &&
                         !(store_line_write && set_of(b_addr) == vipt_probe_set && (b_addr[3] == vipt_probe_bank));
    wire vipt_set_ok   = L1D_VIPT_FAST_HIT_EN && vipt_read_valid_q && (vipt_read_set_q == set_of(req_addr)) &&
                         (vipt_read_other_clean_q || (vipt_read_bank_q == req_addr[3])) &&
                         !b_valid && !ready_found && out_slot_free && !replay_go && !do_install &&
                         !invalidate_all && !(invalidate_valid && line_of(invalidate_addr) == line_of(req_addr)) &&
                         !(clean_req_valid && clean_req_inv && line_of(clean_req_addr) == line_of(req_addr));
    logic [WAYS-1:0] vipt_hit_way;
    way_t            vipt_hit_idx;
    logic [255:0]    vipt_hit_line;
    always_comb begin : stage42_vipt_compare
        vipt_hit_idx  = '0;
        vipt_hit_line = way_data[0];
        for (int w = 0; w < WAYS; w++) begin
            vipt_hit_way[w] = vipt_set_ok && vipt_read_ways_q[w] && (way_tag[w] == tag_of(req_addr));
            if (vipt_hit_way[w]) begin
                vipt_hit_idx  = way_t'(w);
                vipt_hit_line = way_data[w];
            end
        end
    end
    wire vipt_fast_hit = L1D_VIPT_FAST_HIT_EN && accept && !req_write && !req_bypass && !req_io &&
                         l2_cacheable(req_addr, CACHEABLE_LIMIT) && (|vipt_hit_way);
    // Stage 43/fill: critical-word-first direct fill-return bypass into resp_valid_q
    // (avoids 1-cycle R_READY detour through fb_byte LUTRAM on demand misses).
    // Gate on registered `!b_valid && !vipt_read_valid_q` (same condition as `dcu_wake_fill`)
    // so late 4-way VIPT tag-compare / `stage43_fast_done` cones never fan onto `record[*]`/`resp_data_q`.
    wire fill_first_hit     = fill_return && cpu_reset_n && fb_first_valid_q[fill_fb] &&
                              (record[fb_first_rec_q[fill_fb]] == R_FILL) &&
                              (fb_first_word_q[fill_fb][2] == fill_sub);
    wire fill_bypass_to_resp = fill_first_hit && out_slot_free && !ready_found &&
                               !b_valid && !vipt_read_valid_q;
    logic [63:0] fill_bypass_data;
    // Stage 43/fill: extract 32/64-bit load word directly from returning 16-byte fill_half.
    always_comb begin : extract_fill_bypass_data
        logic [31:0] fw[4];
        logic [1:0]  w_off;
        for (int i = 0; i < 4; i++) fw[i] = fill_half[i*32 +: 32];
        w_off = fb_first_word_q[fill_fb][1:0];
        fill_bypass_data = {
            fb_first_wide_q[fill_fb] ? fw[{w_off[1], 1'b1}] : 32'd0,
            fw[{w_off[1], (!fb_first_wide_q[fill_fb] && w_off[0])}]
        };
    end
    // Stage 42/43: share one 256b->64b extract_line_word mux between mutually-exclusive
    // `b_valid` (Stage 43) and `!b_valid` (Stage 42 VIPT fast hit), keyed off registered `b_valid`.
    wire [255:0] fast_extract_line = (L1D_VIPT_FAST_HIT_EN && !b_valid) ? vipt_hit_line : (b_hit ? hit_line : fb_rd_load);
    wire [31:0]  fast_extract_addr = (L1D_VIPT_FAST_HIT_EN && !b_valid) ? req_addr      : b_addr;
    wire         fast_extract_wide = (L1D_VIPT_FAST_HIT_EN && !b_valid) ? req_wide      : b_wide;
    wire [63:0]  shared_fast_data  = extract_line_word(fast_extract_line, fast_extract_addr, fast_extract_wide);
    wire [63:0]  stage43_fast_data = load_hit ? shared_fast_data : 64'd0;
    wire [63:0]  vipt_fast_data    = L1D_VIPT_FAST_HIT_EN ? shared_fast_data : 64'd0;
    logic [63:0] ready_record_data;
    // Stage 43/81: single read port across fast-hit, uncached, and completed-FB storage.
    always_comb begin : read_ready_payload
        logic [255:0] done_line;
        logic [31:0]  done_dwords[8];
        logic [2:0]   rw;
        logic         rwide;
        done_line = fb_rd_done;
        for (int w = 0; w < 8; w++) done_dwords[w] = done_line[w*32 +: 32];
        rw    = record_word[ready_select];
        rwide = record_wide[ready_select];
        case (record_src[ready_select])
            2'd1:    ready_record_data = {32'd0, rec_unc_ram[ready_select]};
            2'd2:    ready_record_data = {
                rwide ? done_dwords[{rw[2:1], 1'b1}] : 32'd0,
                done_dwords[{rw[2:1], (!rwide && rw[0])}]
            };
            default: ready_record_data = rec_fast_ram[ready_select];
        endcase
    end
    assign resp_valid     = cpu_reset_n && resp_valid_q;
    assign resp_id        = resp_id_q;
    assign resp_slot_fast = resp_slot_fast_q;
    assign resp_slot_rep  = resp_slot_rep_q;
    assign resp_data      = {64'd0, resp_data_q};
    // Stage 42/43 -> 31H: speculative 1-cycle-early load-hit wakeup for L1D hits
    // (strictly local FFs + LUTRAM way_tag; omits miss-return `ready_select` priority
    // encoder and 16-way `record_id`/`record_lb_idx` mux so `hit_wake_idx` comes
    // directly from registered `b_lb_idx`, preserving 3-cycle load-to-use on all hits).
    logic b_tag_hit_raw, vipt_wake_tag_hit;
    logic [31:0] vipt_wake_dword;
    // Stage 42 -> 43: guard LUTRAM wake-tag mirror against same-set prior-cycle install
    // so early wakeup compares 0.15 ns LUTRAM tags instead of 0.84 ns RAMB18E2 Tco.
    always_ff @(posedge clk) begin : wake_tag_dirty_ff
        if (!reset_n || invalidate_all)
            wake_tag_dirty_q <= 1'b0;
        else
            wake_tag_dirty_q <= L1D_VIPT_FAST_HIT_EN && L1D_TAG_BRAM && do_install && (do_install_set == read_set);
    end
    // Stage 42/43 -> 31H/32: tag compare for early wakeup + aligned 32-bit VIPT
    // fast-hit bypass keyed purely from registered `vipt_wake_addr` + LUTRAM `wake_tag_rd`.
    always_comb begin : wake_tag_compare
        b_tag_hit_raw     = 1'b0;
        vipt_wake_tag_hit = 1'b0;
        vipt_wake_dword   = 32'd0;
        for (int w = 0; w < WAYS; w++) begin
            if (!wake_tag_dirty_q && b_ways[w] && (wake_tag_rd[w] == tag_of(b_addr))) b_tag_hit_raw = 1'b1;
            if (!wake_tag_dirty_q && L1D_VIPT_FAST_HIT_EN && vipt_read_ways_q[w] && (wake_tag_rd[w] == tag_of(vipt_wake_addr))) begin
                vipt_wake_tag_hit = 1'b1;
                vipt_wake_dword   = way_data[w][vipt_wake_addr[4:2]*32 +: 32];
            end
        end
    end
    assign vipt_fast_data32_out = vipt_wake_dword;
    wire dcu_wake_stage43 = cpu_reset_n && out_slot_free && !ready_found &&
                            b_load && b_tag_hit_raw && !b_id[31];
    wire dcu_wake_vipt    = L1D_VIPT_FAST_HIT_EN && cpu_reset_n && out_slot_free && !ready_found && !b_valid &&
                            vipt_wake_hint && vipt_read_valid_q &&
                            (vipt_read_other_clean_q || (vipt_read_bank_q == vipt_wake_addr[3])) &&
                            l2_cacheable(vipt_wake_addr, CACHEABLE_LIMIT) &&
                            (vipt_read_set_q == set_of(vipt_wake_addr)) &&
                            vipt_wake_tag_hit;
    // Stage 42 -> 32: decouple speculative load bypass validation from late `d_req.valid`/`accept`
    // by evaluating purely off registered `vipt_wake_addr` + local L1D coherence guards.
    assign vipt_fast_hit_out = dcu_wake_vipt && !do_install && !replay_go && !invalidate_all &&
                               !(invalidate_valid && line_of(invalidate_addr) == line_of(vipt_wake_addr)) &&
                               !(clean_req_valid && clean_req_inv && line_of(clean_req_addr) == line_of(vipt_wake_addr));
    // `dcu_wake_stage43` requires `b_valid == 1`, `dcu_wake_vipt` requires
    // `!b_valid && vipt_read_valid_q`, and `dcu_wake_fill` requires
    // `!b_valid && !vipt_read_valid_q` (strict subset of `fill_bypass_to_resp`),
    // so all three wake muxes depend purely on registered state off tag/req cones.
    wire dcu_wake_fill    = fill_first_hit && out_slot_free && !ready_found &&
                            !b_valid && !vipt_read_valid_q && !fb_first_id_q[fill_fb][31];
    assign hit_wake_valid = dcu_wake_stage43 || dcu_wake_vipt || dcu_wake_fill;
    assign hit_wake_vipt  = !b_valid && vipt_read_valid_q;
    assign hit_wake_id    = b_valid ? b_id :
                            (vipt_read_valid_q ? vipt_wake_id : fb_first_id_q[fill_fb]);
    // `hit_wake_idx` is only consumed when `!hit_wake_vipt` (`dcu_wake_stage43` or `dcu_wake_fill`);
    // registered `b_lb_idx` / `fb_first_lb_idx_q[fill_fb]` keeps `ready_select` and AGU off RS BRAM ADDR.
    assign hit_wake_idx   = b_valid ? b_lb_idx : fb_first_lb_idx_q[fill_fb];
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && cpu_reset_n && hit_wake_valid) begin
            assert (hit_wake_vipt == (!dcu_wake_stage43 && !dcu_wake_fill && dcu_wake_vipt) &&
                    hit_wake_id == (dcu_wake_stage43 ? b_id :
                                    dcu_wake_vipt    ? vipt_wake_id : fb_first_id_q[fill_fb]))
                else $fatal(1, "l1_dcache registered hit_wake mux diverged from wake select");
        end
        if (reset_n && cpu_reset_n && dcu_wake_fill) begin
            assert (fill_bypass_to_resp)
                else $fatal(1, "l1_dcache dcu_wake_fill fired without fill_bypass_to_resp");
        end
        if (reset_n && cpu_reset_n && L1D_VIPT_FAST_HIT_EN && vipt_fast_hit &&
            (req_addr[31:3] == vipt_wake_addr[31:3])) begin
            assert (vipt_fast_data32_out == (vipt_wake_addr[2] ? vipt_fast_data[63:32] : vipt_fast_data[31:0]))
                else $fatal(1, "l1_dcache VIPT fast 32-bit bypass diverged from vipt_fast_data");
        end
        if (reset_n && cpu_reset_n && st_fast_hit && accept && !req_write && !vipt_fast_hit) begin
            assert (!(set_of(req_addr) == st_set && req_addr[3] == st_req_addr[3]))
                else $fatal(1, "l1_dcache st_fast_hit collided with same-set same-bank load read");
        end
    end
`endif

    // Single-write-port LUTRAM payload writes (no reset): consumer records and
    // even/odd outbound banks (`s1 = s0 + 1` guarantees `s1[0] == ~s0[0]`).
    wire q_idx_t s0 = q_tail;
    wire q_idx_t s1 = q_tail + q_idx_t'(1);
    wire               even_we    = (enq_count >= 2'd1 && !s0[0]) || (enq_count == 2'd2 &&  s0[0]);
    wire               odd_we     = (enq_count >= 2'd1 &&  s0[0]) || (enq_count == 2'd2 && !s0[0]);
    wire [Q_BITS-2:0]  even_idx   = !s0[0] ? s0[Q_BITS-1:1] : s1[Q_BITS-1:1];
    wire [31:0]        even_addr  = !s0[0] ? enq_addr[0]  : enq_addr[1];
    wire [31:0]        even_data  = !s0[0] ? enq_data[0]  : enq_data[1];
    wire [3:0]         even_be    = !s0[0] ? enq_be[0]    : enq_be[1];
    wire [127:0]       even_wline = !s0[0] ? enq_wline[0] : enq_wline[1];
    wire [Q_BITS-2:0]  odd_idx    =  s0[0] ? s0[Q_BITS-1:1] : s1[Q_BITS-1:1];
    wire [31:0]        odd_addr   =  s0[0] ? enq_addr[0]  : enq_addr[1];
    wire [31:0]        odd_data   =  s0[0] ? enq_data[0]  : enq_data[1];
    wire [3:0]         odd_be     =  s0[0] ? enq_be[0]    : enq_be[1];
    wire [127:0]       odd_wline  =  s0[0] ? enq_wline[0] : enq_wline[1];
    sdp_ram #(
        .WIDTH    (128),
        .ADDR_BITS(Q_BITS - 1),
        .STYLE    (L1D_TAG_BRAM ? "block" : "distributed")
    ) q_wline_even_ram (
        .clk          (clk),
        .write_enable (evict_reading),
        .write_address(even_idx),
        .write_data   (even_wline),
        .read_enable  (1'b1),
        .read_address (next_q_issue[Q_BITS-1:1]),
        .read_data    (q_wline_even_rd)
    );
    sdp_ram #(
        .WIDTH    (128),
        .ADDR_BITS(Q_BITS - 1),
        .STYLE    (L1D_TAG_BRAM ? "block" : "distributed")
    ) q_wline_odd_ram (
        .clk          (clk),
        .write_enable (evict_reading),
        .write_address(odd_idx),
        .write_data   (odd_wline),
        .read_enable  (1'b1),
        .read_address (next_q_issue[Q_BITS-1:1]),
        .read_data    (q_wline_odd_rd)
    );
    // Stage 43/outbound: track same-cycle empty-queue Q_WB write/read row overlap so synchronous BRAM reads settle cleanly.
    always_ff @(posedge clk) begin : track_evict_enq_ram
        if (!reset_n) begin
            evict_just_enq_q <= 1'b0;
            evict_s0_q       <= '0;
        end else begin
            evict_just_enq_q <= evict_reading;
            evict_s0_q       <= s0;
        end
    end
`ifndef SYNTHESIS
    logic [127:0] sim_q_wline [QUEUE];
    // Stage 43/outbound simulation check: verify synchronous `q_wline_*_ram` matches exact per-slot writeback data.
    always_ff @(posedge clk) begin : check_q_wline_ram
        if (evict_reading) begin
            sim_q_wline[s0] <= enq_wline[0];
            sim_q_wline[s1] <= enq_wline[1];
        end
        if (reset_n && mem_valid && q_kind[q_issue] == Q_WB) begin
            assert (issue_wline == sim_q_wline[q_issue])
                else $fatal(1, "l1_dcache sdp_ram issue_wline diverged at q_issue=%0d", q_issue);
        end
    end
`endif
    // Stage 42/43: write consumer record payloads and single-port even/odd LUTRAM banks.
    // Speculatively write `record_id`/`record_addr` into the guaranteed-R_FREE slot
    // whenever `free_found` holds so late `d_req_valid` (MOB store-forward) never
    // drives the 64-bit LUTRAM WE net.
    always_ff @(posedge clk) begin
        if (free_found) begin
            record_id[free_record]   <= pack_rec_id(req_id);
            record_addr[free_record] <= req_addr;
        end
        if (b_valid && load_hit && !bypass_to_resp)
            rec_fast_ram[b_record] <= stage43_fast_data;
        if (mem_resp_valid && (q_kind[q_resp_id] == Q_UNCACHED_READ || q_kind[q_resp_id] == Q_UNCACHED_WRITE))
            rec_unc_ram[q_record[q_resp_id]] <= mem_resp_data[31:0];
        if (even_we) begin
            q_addr_even[even_idx]  <= even_addr;
            q_data_even[even_idx]  <= even_data;
            q_be_even[even_idx]    <= even_be;
        end
        if (odd_we) begin
            q_addr_odd[odd_idx]    <= odd_addr;
            q_data_odd[odd_idx]    <= odd_data;
            q_be_odd[odd_idx]      <= odd_be;
        end
    end

    // Stage 43/control: unify mutually exclusive non-snoop valid/dirty updates onto one 7-bit set index.
    set_t            vd_set;
    logic [WAYS-1:0] vd_valid_we, vd_valid_val, vd_dirty_we, vd_dirty_val;
    always_comb begin : unify_vd_write
        vd_set       = evict_set_q;
        vd_valid_we  = '0;
        vd_valid_val = '0;
        vd_dirty_we  = '0;
        vd_dirty_val = '0;
        if (evict_reading) begin
            vd_set = evict_set_q;
            if (dirty_install) begin
                vd_valid_we[evict_way_q]  = 1'b1;
                vd_valid_val[evict_way_q] = 1'b1;
                vd_dirty_we[evict_way_q]  = 1'b1;
                vd_dirty_val[evict_way_q] = fb_dirty[evict_fb_q];
            end else begin
                vd_valid_we[evict_way_q]  = evict_inv_q;
                vd_valid_val[evict_way_q] = 1'b0;
                vd_dirty_we[evict_way_q]  = 1'b1;
                vd_dirty_val[evict_way_q] = 1'b0;
            end
        end else if (clean_install) begin
            vd_set = install_set;
            vd_valid_we[victim]  = 1'b1;
            vd_valid_val[victim] = 1'b1;
            vd_dirty_we[victim]  = 1'b1;
            vd_dirty_val[victim] = fb_dirty[install_fb];
        end else if (store_line_write) begin
            vd_set = set_of(b_addr);
            vd_dirty_we[store_way]  = 1'b1;
            vd_dirty_val[store_way] = 1'b1;
        end else if (st_fast_hit) begin
            vd_set = st_set;
            vd_dirty_we[st_hit_idx]  = 1'b1;
            vd_dirty_val[st_hit_idx] = 1'b1;
        end else if (clean_req_valid && clean_req_inv && !b_store && !clean_install_slot) begin
            vd_set = clean_set;
            for (int w = 0; w < WAYS; w++) begin
                if (clean_way_hit[w] && !dirty_clean_rd[w]) begin
                    vd_valid_we[w]  = 1'b1;
                    vd_valid_val[w] = 1'b0;
                end
            end
        end
    end

    // Stage 43/control: single-write-port (`vd_set`) per-way 5-read distributed LUTRAMs for `dirty` bits.
    set_t dirty_raddr[5];
    assign dirty_raddr[0] = clean_set;
    assign dirty_raddr[1] = install_set;
    assign dirty_raddr[2] = sweep_set_q;
    assign dirty_raddr[3] = vd_set;
    assign dirty_raddr[4] = inv_set;
    for (genvar w = 0; w < WAYS; w++) begin : gen_dirty_ram
        logic [0:0] dirty_rd[5];
        mw_1w_nr_ram #(
            .DEPTH      (1 << SET_BITS),
            .WIDTH      (1),
            .READ_PORTS (5),
            .INIT_ZERO  (1'b1)
        ) u_dirty_ram (
            .clk,
            .we    (reset_n && vd_dirty_we[w]),
            .waddr (vd_set),
            .wdata (vd_dirty_val[w]),
            .raddr (dirty_raddr),
            .rdata (dirty_rd)
        );
        assign dirty_clean_rd[w] = dirty_rd[0][0];
        assign dirty_inst_rd[w]  = dirty_rd[1][0];
        assign dirty_sweep_rd[w] = dirty_rd[2][0];
        assign dirty_vd_rd[w]    = dirty_rd[3][0];
        assign dirty_inv_rd[w]   = dirty_rd[4][0];
    end
`ifndef SYNTHESIS
    initial for (int s = 0; s < (1 << SET_BITS); s++) dirty_dbg[s] = '0;
    always_ff @(posedge clk) begin
        if (reset_n) begin
            for (int w = 0; w < WAYS; w++)
                if (vd_dirty_we[w]) dirty_dbg[vd_set][w] <= vd_dirty_val[w];
        end
    end
`endif

    // Unified single-write-port distributed LUTRAM update for 3-bit per-set tree-PLRU
    // (`do_install` > Stage-43 hit > registered 1-cycle-delayed Stage-42 VIPT hit).
    logic       vipt_lru_we_q;
    way_t       vipt_lru_way_q;
    set_t       vipt_lru_set_q;
    logic       lru_we;
    way_t       lru_wway;
    logic [2:0] lru_wval;
    set_t       lru_wset;
    always_comb begin : unify_lru_write
        lru_we   = 1'b0;
        lru_wset = do_install_set;
        lru_wway = do_install_way;
        if (do_install) begin
            lru_we   = 1'b1;
            lru_wset = do_install_set;
            lru_wway = do_install_way;
        end else if (b_valid && b_hit && !b_uncached) begin
            lru_we   = 1'b1;
            lru_wset = set_of(b_addr);
            lru_wway = store_hit_way;
        end else if (st_fast_hit) begin
            lru_we   = 1'b1;
            lru_wset = st_set;
            lru_wway = st_hit_idx;
        end else if (vipt_lru_we_q) begin
            lru_we   = 1'b1;
            lru_wset = vipt_lru_set_q;
            lru_wway = vipt_lru_way_q;
        end
        lru_wval = plru_update(lru_ram[lru_wset], lru_wway);
    end
    // 42->43: latch VIPT fast-hit PLRU way off `lru_ram` WE/addr and commit unified tree-PLRU write.
    always_ff @(posedge clk) begin : lru_ram_write
        if (!reset_n) begin
            vipt_lru_we_q  <= 1'b0;
            vipt_lru_set_q <= '0;
            vipt_lru_way_q <= '0;
        end else begin
            vipt_lru_we_q  <= cpu_reset_n && !replay_go && vipt_fast_hit;
            vipt_lru_set_q <= set_of(req_addr);
            vipt_lru_way_q <= vipt_hit_idx;
            if (lru_we) lru_ram[lru_wset] <= lru_wval;
        end
    end
    initial for (int s = 0; s < (1 << SET_BITS); s++) lru_ram[s] = 3'b000;

    // Main state machine: Stage 42 -> 43 registers, FB/record/queue lifetimes,
    // dirty victim eviction, targeted clean/invalidate, and snoop handling.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            for (int r = 0; r < RECORDS; r++) begin
                record[r]       <= R_FREE;
                record_src[r]   <= 2'd0;
                record_write[r] <= 1'b0;
                record_wide[r]  <= 1'b0;
                record_alloc[r] <= 1'b0;
                record_fb[r]    <= '0;
            end
            for (int k = 0; k < FBS; k++) begin
                fb[k]          <= FB_FREE;
                fb_line[k]     <= '0;
                fb_dirty[k]    <= 1'b0;
                fb_sub_req[k]  <= 2'b00;
                fb_sub_got[k]  <= 2'b00;
                fb_coal_age[k] <= 4'd0;
                fb_poisoned[k] <= 1'b0;
                fb_way[k]      <= '0;
            end
            for (int s = 0; s < (1 << SET_BITS); s++) begin
                valid[s] <= '0;
            end
            q_wb_count_q       <= 5'd0;
            dirty_line_count_q <= 10'd0;
            record_ready_q     <= '0;
            ready_found_q      <= 1'b0;
            for (int e = 0; e < QUEUE; e++) begin
                q_kind[e]     <= Q_FILL;
                q_io[e]       <= 1'b0;
                q_record[e]   <= '0;
                q_fb[e]       <= '0;
                q_sub[e]      <= 1'b0;
                q_uncached[e] <= 1'b0;
                q_bypass[e]   <= 1'b0;
            end
            q_head <= '0; q_tail <= '0; q_issue <= '0; q_count <= 5'd0; q_unissued <= 5'd0;
            q_sent <= '0; q_done <= '0;
            b_valid <= 1'b0; b_write <= 1'b0; b_uncached <= 1'b0; b_bypass <= 1'b0; b_cd <= 1'b0;
            b_io <= 1'b0; b_wide <= 1'b0; b_alloc <= 1'b0;
            b_ways <= '0; b_record <= '0;
            b_addr <= 32'd0;
            evict_reading <= 1'b0; evict_set_q <= '0; evict_way_q <= '0;
            evict_inv_q <= 1'b0; evict_for_install_q <= 1'b0; evict_fb_q <= '0;
            clean_evict_req_q <= 1'b0; clean_evict_inv_q <= 1'b0;
            clean_evict_set_q <= '0; clean_evict_way_q <= '0;
            install_cand_valid_q <= 1'b0; install_cand_fb_q <= '0; install_cand_set_q <= '0;
            sweep_set_q <= '0;
            resp_valid_q <= 1'b0; resp_slot_fast_q <= 4'd0; resp_slot_rep_q <= '0;
            vipt_read_valid_q <= 1'b0; vipt_read_bank_q <= 1'b0; vipt_read_other_clean_q <= 1'b0;
            vipt_read_set_q <= '0; vipt_read_ways_q <= '0;
            fb_first_valid_q <= '0;
            cpu_reset_d <= 1'b0;
            ev_hit <= 1'b0; ev_miss <= 1'b0;
            ev_writeback <= 1'b0; ev_alloc_coalesced <= 1'b0;
`ifndef Z86_HARDWARE
            hits <= 32'd0; misses <= 32'd0; merges <= 32'd0;
            writebacks <= 32'd0; alloc_coalesced <= 32'd0;
`endif
        end else begin
            logic [4:0] count_next, unissued_next;
            logic [RECORDS-1:0] rr_next;
            count_next    = q_count;
            unissued_next = q_unissued;
            rr_next       = record_ready_q;
            cpu_reset_d <= cpu_reset_n;
            ev_hit             <= vipt_fast_hit || st_fast_hit || (b_valid && (load_hit || store_line_write));
            ev_miss            <= b_valid && (load_allocate || store_rfo_alloc);
            ev_writeback       <= evict_reading;
            ev_alloc_coalesced <= b_valid && store_fb && coal_store_completes;

            // Advance FB_COAL idle age counters.
            for (int k = 0; k < FBS; k++) begin
                if (fb[k] == FB_COAL && fb_coal_age[k] < 4'd8)
                    fb_coal_age[k] <= fb_coal_age[k] + 4'd1;
            end

            // Advance dirty-sweep cursor across clean sets when flush_req is active.
            if (sweep_ready && !sweep_hit_dirty && !evict_reading)
                sweep_set_q <= sweep_set_q + 7'd1;

            // 2-step evict read latch.
            evict_reading <= evict_read_go;
            if (evict_read_go) begin
                evict_set_q         <= evict_set_sel;
                evict_way_q         <= evict_way_sel;
                evict_inv_q         <= evict_inv_sel;
                evict_for_install_q <= evict_for_install_sel;
                evict_fb_q          <= install_fb;
            end
            // 1-cycle registered clean-evict trigger (severs BBL clean_req_addr from req_ready).
            if (!clean_req_valid || invalidate_all || evict_read_go || evict_reading ||
                (invalidate_valid && inv_set == clean_set)) begin
                clean_evict_req_q <= 1'b0;
            end else begin
                clean_evict_req_q <= clean_hit_dirty && !clean_pipe_busy && !clean_fb_busy;
                clean_evict_inv_q <= clean_req_inv;
                clean_evict_set_q <= clean_set;
                clean_evict_way_q <= clean_hit_dirty_way;
            end
`ifndef Z86_HARDWARE
            if (evict_reading) begin
                writebacks <= writebacks + 32'd1;
            end
`endif

            // Unified non-snoop valid array update (one 7-bit set decode across all 128 sets).
            for (int w = 0; w < WAYS; w++) begin
                if (vd_valid_we[w]) valid[vd_set][w] <= vd_valid_val[w];
            end

            // Stage 41 -> Stage 42 VIPT pre-read state.
            vipt_read_valid_q <= vipt_probe_go;
            if (vipt_probe_go) begin
                vipt_read_set_q         <= vipt_probe_set;
                vipt_read_bank_q        <= vipt_probe_bank;
                vipt_read_other_clean_q <= !(store_line_write && set_of(b_addr) == vipt_probe_set) &&
                                           !(st_fast_hit && st_set == vipt_probe_set);
                vipt_read_ways_q        <= valid[vipt_probe_set];
            end

            // Stage 42 -> Stage 43.
            // Preload `b_*` and `record_*[free_record]` payloads off late `accept && !vipt_fast_hit`
            // (free slots and `b_valid=0` payloads are dead), keeping `req_valid` on just `b_valid`
            // and `record[free_record] <= R_PIPE`.
            b_valid <= a_valid && !vipt_fast_hit;
            b_ways  <= valid[set_of(a_addr)] &
                ((invalidate_valid && inv_set == set_of(a_addr)) ? ~inv_way_match : {WAYS{1'b1}});
            if (replay_go) begin
                record[retry_record] <= R_PIPE;
                rr_next[retry_record] = 1'b0;
                b_record   <= retry_record;
                b_lb_idx   <= record_lb_idx[retry_record];
                b_id       <= unpack_rec_id(record_id[retry_record]);
                b_addr     <= record_addr[retry_record];
                b_write    <= record_write[retry_record];
                b_data     <= retry_data_q;
                b_be       <= record_be[retry_record];
                b_wide     <= record_wide[retry_record];
                b_alloc    <= record_alloc[retry_record];
                b_uncached <= 1'b0;
                b_bypass   <= 1'b0;
                b_cd       <= cr0_cd;
                b_io       <= 1'b0;
            end else begin
                if (req_ready) begin
                    record_word[free_record]   <= req_addr[4:2];
                    record_write[free_record]  <= req_write;
                    record_wide[free_record]   <= req_wide;
                    record_alloc[free_record]  <= req_alloc;
                    record_be[free_record]     <= req_be;
                    record_lb_idx[free_record] <= req_lb_idx;
                end
                b_record   <= free_record;
                b_lb_idx   <= req_lb_idx;
                b_id       <= req_id;
                b_addr     <= req_addr;
                b_write    <= req_write;
                b_data     <= req_data;
                b_be       <= req_be;
                b_wide     <= req_wide;
                b_alloc    <= req_alloc;
                b_io       <= req_io;
                b_bypass   <= req_bypass;
                b_cd       <= cr0_cd;
                b_uncached <= req_bypass || req_io || !l2_cacheable(req_addr, CACHEABLE_LIMIT);
                if (accept && !vipt_fast_hit) begin
                    record[free_record] <= R_PIPE;
                    rr_next[free_record] = 1'b0;
                end
            end
`ifndef Z86_HARDWARE
            if (vipt_fast_hit || st_fast_hit || (b_valid && (load_hit || store_line_write)))
                hits <= hits + 32'(vipt_fast_hit) + 32'(st_fast_hit) +
                        32'(b_valid && (load_hit || store_line_write));
`endif

            // Stage 43 decisions.
            if (b_valid) begin
                if (load_hit) begin
                    if (bypass_to_resp) begin
                        record[b_record] <= R_FREE;
                        rr_next[b_record] = 1'b0;
                    end else begin
                        record[b_record]     <= R_READY;
                        rr_next[b_record]     = 1'b1;
                        record_src[b_record] <= 2'd0;
                    end
                end
                if (load_join) begin
`ifndef Z86_HARDWARE
                    merges <= merges + 32'd1;
`endif
                    record[b_record]    <= R_FILL;
                    rr_next[b_record]    = 1'b0;
                    record_fb[b_record] <= fb_index;
                end
                if (load_allocate) begin
`ifndef Z86_HARDWARE
                    misses <= misses + 32'd1;
`endif
                    record[b_record]             <= R_FILL;
                    rr_next[b_record]             = 1'b0;
                    record_fb[b_record]          <= fb_free_index;
                    fb[fb_free_index]            <= FB_PENDING;
                    fb_line[fb_free_index]       <= line_of(b_addr);
                    fb_written[fb_free_index]    <= 32'd0;
                    fb_dirty[fb_free_index]      <= 1'b0;
                    fb_sub_req[fb_free_index]    <= 2'b11;
                    fb_sub_got[fb_free_index]    <= 2'b00;
                    fb_coal_age[fb_free_index]   <= 4'd0;
                    fb_poisoned[fb_free_index]   <= 1'b0;
                    fb_first_valid_q[fb_free_index]  <= 1'b1;
                    fb_first_rec_q[fb_free_index]    <= b_record;
                    fb_first_id_q[fb_free_index]     <= b_id;
                    fb_first_lb_idx_q[fb_free_index] <= b_lb_idx;
                    fb_first_word_q[fb_free_index]   <= b_addr[4:2];
                    fb_first_wide_q[fb_free_index]   <= b_wide;
                end
                if (load_retry || store_retry) begin
                    record[b_record] <= R_RETRY;
                    rr_next[b_record] = 1'b0;
                    if (store_retry) retry_data_q <= b_data;
                end

                // Cacheable stores (when not retrying) and non-I/O uncached stores
                // complete at Stage 43 (posted); port I/O stores wait for EBL bus done.
                if (stage43_store_ok) begin
                    record[b_record] <= bypass_to_resp ? R_FREE : R_READY;
                    rr_next[b_record] = !bypass_to_resp;
                end
                if (!b_write && (b_uncached || b_cd_load_miss)) begin
                    record[b_record] <= R_OUT;
                    rr_next[b_record] = 1'b0;
                end
                if (b_write && b_io) begin
                    record[b_record] <= R_OUT;
                    rr_next[b_record] = 1'b0;
                end

                if (store_line_write) begin
                    // hits counted centrally above across vipt_fast_hit, st_fast_hit, load_hit, store_line_write.
                end
                if (store_coal_start) begin
                    fb[fb_free_index]          <= FB_COAL;
                    fb_line[fb_free_index]     <= line_of(b_addr);
                    fb_written[fb_free_index]  <= store_lanes_vec;
                    fb_dirty[fb_free_index]    <= 1'b1;
                    fb_sub_req[fb_free_index]  <= 2'b00;
                    fb_sub_got[fb_free_index]  <= 2'b00;
                    fb_coal_age[fb_free_index] <= cpu_reset_n ? 4'd0 : 4'd8;
                    fb_poisoned[fb_free_index] <= 1'b0;
                    fb_first_valid_q[fb_free_index] <= 1'b0;
                end else if (store_rfo_alloc) begin
`ifndef Z86_HARDWARE
                    misses <= misses + 32'd1;
`endif
                    fb[fb_free_index]          <= FB_PENDING;
                    fb_line[fb_free_index]     <= line_of(b_addr);
                    fb_written[fb_free_index]  <= store_lanes_vec;
                    fb_dirty[fb_free_index]    <= 1'b1;
                    fb_sub_req[fb_free_index]  <= 2'b11;
                    fb_sub_got[fb_free_index]  <= 2'b00;
                    fb_coal_age[fb_free_index] <= 4'd0;
                    fb_poisoned[fb_free_index] <= 1'b0;
                    fb_first_valid_q[fb_free_index] <= 1'b0;
                end else if (store_fb) begin
                    logic [31:0] next_written;
                    next_written = fb_written[fb_index] | store_lanes_vec;
                    fb_written[fb_index]  <= next_written;
                    fb_dirty[fb_index]    <= 1'b1;
                    fb_coal_age[fb_index] <= 4'd0;
                    if (coal_store_completes) begin
                        fb[fb_index]         <= fb_poisoned[fb_index] ? FB_FREE : FB_ARRIVED;
                        fb_sub_got[fb_index] <= 2'b11;
`ifndef Z86_HARDWARE
                        alloc_coalesced      <= alloc_coalesced + 32'd1;
`endif
                        for (int r = 0; r < RECORDS; r++) begin
                            if (record[r] == R_FILL && record_fb[r] == fb_index) begin
                                record[r]     <= R_READY;
                                rr_next[r]     = 1'b1;
                                record_src[r] <= 2'd2;
                            end
                        end
                    end
                end
            end

            // Incomplete STA.ALLOC coalescing fallback -> RFO fill reads.
            if (coal_fallback_go) begin
                fb_sub_req[coal_fallback_fb] <= {~coal_sub1_full, ~coal_sub0_full};
                fb_sub_got[coal_fallback_fb] <= {coal_sub1_full, coal_sub0_full};
                if (coal_sub0_full && coal_sub1_full)
                    fb[coal_fallback_fb] <= fb_poisoned[coal_fallback_fb] ? FB_FREE : FB_ARRIVED;
                else
                    fb[coal_fallback_fb] <= FB_PENDING;
            end

            // Outbound queue metadata enqueue (1 or 2 entries).
            if (enq_count >= 2'd1) begin
                q_kind[s0]     <= enq_kind[0];
                q_io[s0]       <= enq_io[0];
                q_record[s0]   <= enq_rec[0];
                q_fb[s0]       <= enq_fb[0];
                q_sub[s0]      <= enq_sub[0];
                q_uncached[s0] <= enq_unc[0];
                q_bypass[s0]   <= enq_bypass[0];
                q_sent[s0]     <= 1'b0;
                q_done[s0]     <= 1'b0;
            end
            if (enq_count == 2'd2) begin
                q_kind[s1]     <= enq_kind[1];
                q_io[s1]       <= enq_io[1];
                q_record[s1]   <= enq_rec[1];
                q_fb[s1]       <= enq_fb[1];
                q_sub[s1]      <= enq_sub[1];
                q_uncached[s1] <= enq_unc[1];
                q_bypass[s1]   <= enq_bypass[1];
                q_sent[s1]     <= 1'b0;
                q_done[s1]     <= 1'b0;
            end
            if (enq_count != 2'd0) begin
                q_tail        <= q_tail + q_idx_t'(enq_count);
                count_next    = count_next + 5'(enq_count);
                unissued_next = unissued_next + 5'(enq_count);
            end

            // Outbound issue, posted completion, response completion, and head retirement.
            if (mem_valid && mem_ready) begin
                q_sent[q_issue] <= 1'b1;
                if (mem_write && mem_posted) q_done[q_issue] <= 1'b1;
                q_issue       <= q_issue + q_idx_t'(1);
                unissued_next = unissued_next - 5'd1;
            end else if (issue_pending && (q_sent[q_issue] || q_done[q_issue])) begin
                q_issue       <= q_issue + q_idx_t'(1);
                unissued_next = unissued_next - 5'd1;
            end
            if (mem_resp_valid) begin
                q_done[q_resp_id] <= 1'b1;
                if (q_kind[q_resp_id] == Q_UNCACHED_READ || q_kind[q_resp_id] == Q_UNCACHED_WRITE) begin
                    record[q_record[q_resp_id]]     <= R_READY;
                    rr_next[q_record[q_resp_id]]     = 1'b1;
                    record_src[q_record[q_resp_id]] <= 2'd1;
                end
            end
            if (head_valid && q_done[q_head]) begin
                q_head         <= q_head + q_idx_t'(1);
                q_sent[q_head] <= 1'b0;
                q_done[q_head] <= 1'b0;
                count_next     = count_next - 5'd1;
            end
            q_count    <= count_next;
            q_unissued <= unissued_next;

            // Fill beat arrival: update subline; wake any waiting loads whose
            // 16-byte critical subline just arrived (early restart), and mark
            // FB_ARRIVED once both 16B halves are present.
            if (fill_return) begin
                fb_sub_got[fill_fb] <= fill_next_got;
                if (fill_completes_line || fb_first_word_q[fill_fb][2] == fill_sub)
                    fb_first_valid_q[fill_fb] <= 1'b0;
                for (int r = 0; r < RECORDS; r++) begin
                    if (record[r] == R_FILL && record_fb[r] == fill_fb &&
                        (fill_completes_line || record_word[r][2] == fill_sub)) begin
                        if (fill_bypass_to_resp && (rec_idx_t'(r) == fb_first_rec_q[fill_fb])) begin
                            record[r]  <= R_FREE;
                            rr_next[r]  = 1'b0;
                        end else begin
                            record[r]     <= R_READY;
                            rr_next[r]     = 1'b1;
                            record_src[r] <= 2'd2;
                        end
                    end
                end
                if (load_join && fb_index == fill_fb &&
                    (fill_completes_line || b_addr[4] == fill_sub)) begin
                    record[b_record]     <= R_READY;
                    rr_next[b_record]     = 1'b1;
                    record_fb[b_record]  <= fill_fb;
                    record_src[b_record] <= 2'd2;
                end
                if (fill_completes_line) begin
                    logic snoop_now;
                    snoop_now = fb_poisoned[fill_fb] || invalidate_all ||
                        (invalidate_valid && line_of(invalidate_addr) == fb_line[fill_fb]) ||
                        (!fb_dirty[fill_fb] && clean_req_valid && clean_req_inv &&
                         line_of(clean_req_addr) == fb_line[fill_fb]);
                    fb[fill_fb] <= snoop_now ? FB_FREE : FB_ARRIVED;
                end
            end

            // Install lifecycle (clean victim 1-clock or dirty victim Step 2).
            for (int k = 0; k < FBS; k++)
                if (fb[k] == FB_FILLED) fb[k] <= FB_FREE;
            if (clean_install_slot) begin
                fb[install_fb]     <= clean_install ? FB_FILLED : FB_FREE;
                fb_way[install_fb] <= victim;
            end else if (evict_reading && evict_for_install_q && fb[evict_fb_q] == FB_ARRIVED) begin
                fb[evict_fb_q]     <= dirty_install ? FB_FILLED : FB_FREE;
                fb_way[evict_fb_q] <= evict_way_q;
            end
            install_cand_valid_q <= next_install_found;
            install_cand_fb_q    <= next_install_fb;
            install_cand_set_q   <= fb_line[next_install_fb][SET_BITS-1:0];

            // Track pending outbound Q_WB entries in a 5-bit counter (replaces 16-entry combinational scan).
            q_wb_count_q <= q_wb_count_q + (evict_reading ? 5'd2 : 5'd0) -
                ((mem_valid && mem_ready && mem_write && mem_posted && q_kind[q_issue] == Q_WB) ? 5'd1 : 5'd0) -
                ((mem_resp_valid && q_kind[q_resp_id] == Q_WB) ? 5'd1 : 5'd0);

            // Track total dirty resident cache lines in a 10-bit counter (up to 512 lines).
            if (invalidate_all) begin
                dirty_line_count_q <= 10'd0;
            end else begin
                logic [9:0] dirty_next;
                dirty_next = dirty_line_count_q;
                for (int w = 0; w < WAYS; w++) begin
                    logic old_d, new_v, new_d;
                    old_d = valid[vd_set][w] && dirty_vd_rd[w];
                    new_v = (invalidate_valid && inv_set == vd_set && inv_way_match[w]) ? 1'b0 :
                            (vd_valid_we[w] ? vd_valid_val[w] : valid[vd_set][w]);
                    new_d = (invalidate_valid && inv_set == vd_set && inv_way_match[w]) ? 1'b0 :
                            (vd_dirty_we[w] ? vd_dirty_val[w] : dirty_vd_rd[w]);
                    dirty_next = dirty_next + 10'(new_v && new_d) - 10'(old_d);
                    if (invalidate_valid && inv_set != vd_set && inv_way_match[w] &&
                        valid[inv_set][w] && dirty_inv_rd[w])
                        dirty_next = dirty_next - 10'd1;
                end
                dirty_line_count_q <= dirty_next;
            end

            // Snoop invalidation: poison matching fill buffers and clear only
            // tag-matching ways (preserving dirty lines in the opposite way).
            if (invalidate_valid || invalidate_all) begin
                for (int k = 0; k < FBS; k++) begin
                    if (fb[k] != FB_FREE &&
                        (invalidate_all || fb_line[k] == line_of(invalidate_addr))) begin
                        if (fb[k] == FB_ARRIVED || fb[k] == FB_FILLED) fb[k] <= FB_FREE;
                        else fb_poisoned[k] <= 1'b1;
                    end
                end
            end
            if (invalidate_valid) begin
                for (int w = 0; w < WAYS; w++) begin
                    if (inv_way_match[w]) begin
                        valid[inv_set][w] <= 1'b0;
                    end
                end
            end
            if (invalidate_all) begin
                for (int s = 0; s < (1 << SET_BITS); s++) begin
                    valid[s] <= '0;
                end
            end

            // Response ownership (cleared across warm CPU reset while preserving dirty arrays).
            // Load `resp_id_q`/`resp_data_q` whenever `out_slot_free` so late `vipt_fast_hit`
            // (`req_valid`) never fans onto the 96-bit response payload CE.
            if (!cpu_reset_n) begin
                for (int r = 0; r < RECORDS; r++) record[r] <= R_FREE;
                rr_next = '0;
                fb_first_valid_q <= '0;
                resp_valid_q <= 1'b0;
            end else if (out_slot_free) begin
                logic [31:0] ready_rec_id;
                ready_rec_id = unpack_rec_id(record_id[ready_select]);
                resp_valid_q <= ready_drain_ok || bypass_to_resp || vipt_fast_hit || fill_bypass_to_resp;
                resp_id_q        <= ready_drain_ok ? ready_rec_id :
                                    bypass_to_resp ? b_id :
                                    vipt_fast_hit  ? req_id : fb_first_id_q[fill_fb];
                resp_slot_fast_q <= ready_drain_ok ? ready_rec_id[19:16] :
                                    bypass_to_resp ? b_id[19:16] :
                                    vipt_fast_hit  ? req_id[19:16] : fb_first_id_q[fill_fb][19:16];
                for (int c = 0; c < 4; c++) begin
                    resp_slot_rep_q[c] <= ready_drain_ok ? ready_rec_id[19:16] :
                                          bypass_to_resp ? b_id[19:16] :
                                          vipt_fast_hit  ? req_id[19:16] : fb_first_id_q[fill_fb][19:16];
                end
                resp_data_q  <= ready_drain_ok ? (record_write[ready_select] ? 64'd0 : ready_record_data) :
                                bypass_to_resp ? stage43_fast_data :
                                vipt_fast_hit  ? vipt_fast_data : fill_bypass_data;
                if (ready_drain_ok) begin
                    record[ready_select] <= R_FREE;
                    rr_next[ready_select] = 1'b0;
                end
            end
            record_ready_q <= rr_next;
            ready_found_q  <= |rr_next;
            if (warm_cpu_drop) begin
                q_issue    <= (head_valid && q_done[q_head]) ? (q_head + q_idx_t'(1)) : q_head;
                q_unissued <= count_next;
                for (int i = 0; i < QUEUE; i++) begin
                    automatic q_idx_t rel_i = q_idx_t'(i) - q_head;
                    if ({{(5-Q_BITS){1'b0}}, rel_i} < q_count &&
                        !(head_valid && q_done[q_head] && q_idx_t'(i) == q_head)) begin
                        if (q_kind[i] != Q_WB) begin
                            q_sent[i] <= 1'b1;
                            q_done[i] <= 1'b1;
                        end else if (!L2 && !q_done[i]) begin
                            q_sent[i] <= 1'b0;
                        end
                    end
                end
                for (int k = 0; k < FBS; k++) begin
                    if (fb[k] == FB_PENDING) begin
                        if (!fb_dirty[k]) begin
                            fb[k] <= FB_FREE;
                        end else begin
                            fb[k]          <= FB_COAL;
                            fb_sub_req[k]  <= 2'b00;
                            fb_sub_got[k]  <= 2'b00;
                            fb_coal_age[k] <= 4'd8;
                        end
                    end
                end
            end
        end
    end

    // Stage 43/install: compute next-cycle arrived FB candidate (`fb_line[k]` is already registered
    // on FB allocation cycles earlier, so `install_cand_set_q` updates with 0 added cycles).
    always_comb begin : next_install_cand_comb
        logic [FBS-1:0] fb_next_arrived;
        next_install_found = 1'b0;
        next_install_fb    = '0;
        for (int k = 0; k < FBS; k++) begin
            logic stays_arr, enters_arr, snooped_k;
            stays_arr  = (fb[k] == FB_ARRIVED) &&
                         !(clean_install_slot && install_fb == fb_idx_t'(k)) &&
                         !(evict_reading && evict_for_install_q && evict_fb_q == fb_idx_t'(k));
            enters_arr = (b_valid && store_fb && coal_store_completes && !fb_poisoned[fb_index] &&
                          fb_index == fb_idx_t'(k)) ||
                         (coal_fallback_go && coal_sub0_full && coal_sub1_full &&
                          !fb_poisoned[coal_fallback_fb] && coal_fallback_fb == fb_idx_t'(k)) ||
                         (fill_return && fill_completes_line && !fb_poisoned[fill_fb] &&
                          !(!fb_dirty[fill_fb] && clean_req_valid && clean_req_inv &&
                            line_of(clean_req_addr) == fb_line[fill_fb]) &&
                          fill_fb == fb_idx_t'(k));
            snooped_k  = invalidate_all || (invalidate_valid && fb_line[k] == line_of(invalidate_addr));
            fb_next_arrived[k] = (stays_arr || enters_arr) && !snooped_k;
        end
        for (int k = FBS - 1; k >= 0; k--) begin
            if (fb_next_arrived[k]) begin
                next_install_found = 1'b1;
                next_install_fb    = fb_idx_t'(k);
            end
        end
    end

`ifndef SYNTHESIS
    // Simulation checks: queue capacity, single enqueue source, owned answers,
    // single data-array writer per clock, and non-duplicate residency.
    always_ff @(posedge clk) if (reset_n) begin
        begin
            logic    ref_inst_found;
            fb_idx_t ref_inst_fb;
            ref_inst_found = 1'b0;
            ref_inst_fb    = '0;
            for (int k = FBS - 1; k >= 0; k--)
                if (fb[k] == FB_ARRIVED) begin
                    ref_inst_found = 1'b1;
                    ref_inst_fb    = fb_idx_t'(k);
                end
            assert (install_found == ref_inst_found &&
                    (!install_found || (install_fb == ref_inst_fb && install_set == fb_line[install_fb][SET_BITS-1:0])))
                else $fatal(1, "D-cache install_cand_q (%b/%0d/%0h) diverged from fb scan (%b/%0d/%0h)",
                            install_found, install_fb, install_set,
                            ref_inst_found, ref_inst_fb, fb_line[ref_inst_fb][SET_BITS-1:0]);
        end
        for (int r = 0; r < RECORDS; r++)
            assert (record_ready_q[r] == (record[r] == R_READY))
                else $fatal(1, "D-cache record_ready_q[%0d] diverged from record state", r);
        assert (ready_found_q == (|record_ready_q))
            else $fatal(1, "D-cache ready_found_q diverged from record_ready_q");
        assert (32'(q_count) + 32'(enq_count) - 32'(head_valid && q_done[q_head]) <= QUEUE)
            else $fatal(1, "D-cache outbound queue overflow");
        assert (q_unissued <= q_count &&
                q_idx_t'(q_head + q_idx_t'(q_count)) == q_tail &&
                q_idx_t'(q_issue + q_idx_t'(q_unissued)) == q_tail)
            else $fatal(1, "D-cache outbound queue pointer invariant violated head=%0d issue=%0d tail=%0d count=%0d unissued=%0d",
                        q_head, q_issue, q_tail, q_count, q_unissued);
        assert ((int'(evict_reading) + int'(stage43_enqueues) + int'(coal_fallback_go)) <= 1)
            else $fatal(1, "D-cache multiple outbound enqueue sources");
        assert (!(mem_valid && mem_ready && q_sent[q_issue]))
            else $fatal(1, "D-cache re-issued already-sent slot id=%0d head=%0d tail=%0d count=%0d sent=%04x done=%04x kind=%0d",
                        q_issue, q_head, q_tail, q_count, q_sent, q_done, q_kind[q_issue]);
        assert (!mem_resp_valid || (q_sent[q_resp_id] && !q_done[q_resp_id]) ||
                (mem_valid && mem_ready && mem_id == mem_resp_id))
            else $fatal(1, "Unowned D-cache response id=%0d head=%0d issue=%0d tail=%0d count=%0d sent=%04x done=%04x kind=%0d",
                        mem_resp_id, q_head, q_issue, q_tail, q_count, q_sent, q_done, q_kind[q_resp_id]);
        assert (!(do_install && store_line_write))
            else $fatal(1, "D-cache data array has two writers");
        assert (!(b_valid && b_hit && fb_any_match && !b_uncached))
            else $fatal(1, "D-cache line is both resident and in a fill buffer");
        assert (!(fill_return && fb_store_we))
            else $fatal(1, "D-cache fill buffer has two simultaneous writers");
        assert (!(fb_wr_en && fb_ready_busy[fb_wr_idx_raw] && !(fill_return && fb[fill_fb] == FB_PENDING)))
            else $fatal(1, "D-cache overwrote fill buffer while R_READY consumer still active");
        assert (!(do_install && out_slot_free && ready_drain_ok && ready_src_is_fb))
            else $fatal(1, "D-cache shared fb_byte port 2 conflict between do_install and ready_select");
        assert (!(accept && (req_id[28:24] != 5'd0)))
            else $fatal(1, "D-cache req_id[28:24] non-zero: %h", req_id);
        assert (!(coal_fallback_go && coal_sub0_full && coal_sub1_full))
            else $fatal(1, "D-cache coal_fallback_go fired on an already-full FB_COAL");
        assert (!QUALIFIED_WRITE || !req_write || req_valid)
            else $fatal(1, "D-cache QUALIFIED_WRITE asserted req_write without req_valid");
        begin
            logic [4:0] ref_wb_cnt;
            logic [9:0] ref_dirty_cnt;
            ref_wb_cnt    = 5'd0;
            ref_dirty_cnt = 10'd0;
            for (int i = 0; i < QUEUE; i++) begin
                automatic q_idx_t rel_i = q_idx_t'(i) - q_head;
                if ({{(5-Q_BITS){1'b0}}, rel_i} < q_count && !q_done[i] && q_kind[i] == Q_WB)
                    ref_wb_cnt = ref_wb_cnt + 5'd1;
            end
            for (int s = 0; s < (1 << SET_BITS); s++)
                for (int w = 0; w < WAYS; w++)
                    if (valid[s][w] && dirty_dbg[s][w]) ref_dirty_cnt = ref_dirty_cnt + 10'd1;
            assert (q_wb_count_q == ref_wb_cnt)
                else $fatal(1, "D-cache q_wb_count_q=%0d diverged from ref=%0d", q_wb_count_q, ref_wb_cnt);
            assert (dirty_line_count_q == ref_dirty_cnt)
                else $fatal(1, "D-cache dirty_line_count_q=%0d diverged from ref=%0d", dirty_line_count_q, ref_dirty_cnt);
        end
    end
`endif
`ifdef Z86_HARDWARE
    assign hits = 32'd0;
    assign misses = 32'd0;
    assign merges = 32'd0;
    assign writebacks = 32'd0;
    assign alloc_coalesced = 32'd0;
`endif
endmodule
