// Stages 91–92 retirement pointer and ready-prefix lookahead:
// Shen & Lipasti §§7.2.3, 7.5.1.1–7.5.1.2 and US5721855 Figs. 16–17.
// Scans consecutive ROB entries from the retirement pointer, supporting up to
// three ready bounded macros (1+1+1, 2+1, 1+2, 1+1, or 1..16-uop macro) and up
// to three non-exclusive streamed MSROM uops per clock. All decisions enter the
// registered descriptor queue before stage-92 result reads or stage-93 events.
module retire_scan
    import z86_pkg::*;
#(
    parameter bit USE_COMPACT_FAULT = 1'b0,
    parameter bit STORE_FULL_MACRO  = 1'b1
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              restart_identity,
    input  uop_tag_t          restart_tag,
    input  logic [5:0]        restart_slot,
    input  logic              stop,
    output uop_tag_t          query_tag,
    output logic [5:0]        query_slot,
    output logic [5:0]        query_slot1,
    output logic [5:0]        query_slot2,
    input  macro_descriptor_t query_macro,
    input  macro_descriptor_t query_macro1,
    input  macro_descriptor_t query_macro2 = '0,
    input  logic              stream_valid,
    input  logic              stream_eom,
    input  logic              stream_vec_enable = 1'b0,
    input  logic [2:0]        stream_valid_vec = '0,
    input  logic [2:0]        stream_eom_vec = '0,
    input  logic [2:0]        stream_exclusive_vec = 3'b111,
    input  logic [2:0]        stream_fl3_vec = '0,
    input  logic [15:0]       uop_done,
    input  logic [15:0]       uop_has_fault = '0,
    input  logic [7:0]        uop_fault[16],
    output logic [3:0]        fault0_offset,
    input  logic [7:0]        uop_fault0 = 8'd0,
    input  logic [7:0]        uop_fault1 = 8'd0,
    input  logic [7:0]        uop_fault2 = 8'd0,
    output logic              pending,

    // 92/93: ROB slots and streaming flags for head+0..head+2 so macro_table
    // serves full descriptors directly when STORE_FULL_MACRO == 0.
    output logic [5:0]        queued_slot0,
    output logic [5:0]        queued_slot1,
    output logic [5:0]        queued_slot2,
    output logic [5:0]        next_queued_slot0,
    output logic [5:0]        next_queued_slot1,
    output logic [5:0]        next_queued_slot2,
    output logic [2:0]        queued_stream,

    // 93: registered head (and second entry) for ordered fault, pairing and release.
    output logic              queued_valid,
    output macro_descriptor_t queued_macro,
    output uop_tag_t          queued_tag,
    output logic [4:0]        queued_count,
    output logic              queued_eom,
    output logic [7:0]        queued_fault,
    output logic [3:0]        queued_fault_offset,
    output logic              queued1_valid,
    output macro_descriptor_t queued1_macro,
    output uop_tag_t          queued1_tag,
    output logic [4:0]        queued1_count,
    output logic              queued1_eom,
    output logic [7:0]        queued1_fault,

    // Stage 92: read offers come only from registered preflight decisions.
    output logic              candidate_valid,
    input  logic              candidate_ready,
    input  logic              candidate1_ready,
    input  logic              candidate2_ready = 1'b0,
    output macro_descriptor_t candidate_macro,
    output uop_tag_t          candidate_tag,
    output logic [4:0]        candidate_count,
    output logic              candidate_eom,
    output logic [7:0]        candidate_fault,
    output logic              candidate1_valid,
    output macro_descriptor_t candidate1_macro,
    output uop_tag_t          candidate1_tag,
    output logic [4:0]        candidate1_count,
    output logic              candidate1_eom,
    output logic [7:0]        candidate1_fault,
    output logic              candidate2_valid,
    output macro_descriptor_t candidate2_macro,
    output uop_tag_t          candidate2_tag,
    output logic [4:0]        candidate2_count,
    output logic              candidate2_eom,
    output logic [7:0]        candidate2_fault,
    output logic              candidate3_valid,
    output macro_descriptor_t candidate3_macro,
    output uop_tag_t          candidate3_tag,
    output logic [4:0]        candidate3_count,
    output logic              candidate3_eom,
    output logic [7:0]        candidate3_fault,
    output logic              candidate4_valid,
    output macro_descriptor_t candidate4_macro,
    output uop_tag_t          candidate4_tag,
    output logic [4:0]        candidate4_count,
    output logic              candidate4_eom,
    output logic [7:0]        candidate4_fault
);
    localparam int DEPTH = 8;
    // Compact 3-bit per-entry macro attributes (`valid` = `used > k`, `closed` = `!streaming`,
    // `count` = `streaming ? 0 : queue_count[k]`, tags derived from `head_tag_q` prefix sums,
    // fault code/offset stored once in scalar `first_fault_*_q` since scan halts on first fault).
    typedef struct packed {
        logic streaming, serial, flags_state;
    } compact_macro_t;
    logic [5:0] queue_slot[DEPTH];
    (* extract_reset = "no" *) uop_tag_t queue_tag[DEPTH];
    compact_macro_t queue_cmacro[DEPTH];
    logic [4:0] queue_count[DEPTH], read_count, second_count;
    logic queue_eom[DEPTH];
    logic queue_has_fault[DEPTH];
`ifndef SYNTHESIS
    uop_tag_t head_tag_q;
`endif
    logic [7:0] first_fault_code_q, read_fault, second_fault;
    logic [3:0] first_fault_offset_q, read_fault_offset, second_fault_offset;
    logic fault_seen_q;
    logic [$clog2(DEPTH)-1:0] head, tail;
    logic [$clog2(DEPTH+1)-1:0] used;
    logic watching, read0, issue, issue1, issue2, pop, pop1, pop2, probe_pending;
    logic bounded_ready;
    macro_descriptor_t second_macro;
    logic [5:0] second_slot;
    logic [2:0] s_valid, s_eom, s_excl, s_fl3;
    logic [4:0] stream_chunk_count;
    logic [15:0] lane_faulted;
    logic read_has_fault, second_has_fault;
    logic [7:0] third_fault;

    function automatic compact_macro_t pack_compact_macro(input macro_descriptor_t m);
        return '{
            streaming:   m.streaming,
            serial:      m.serial,
            flags_state: m.flags_state
        };
    endfunction

    function automatic macro_descriptor_t unpack_compact_macro(
        input logic valid_v, input compact_macro_t c, input logic [4:0] cnt_v, input uop_tag_t tag_v);
        macro_descriptor_t m;
        m = '0;
        if (valid_v) begin
            m.valid       = 1'b1;
            m.closed      = !c.streaming;
            m.streaming   = c.streaming;
            m.serial      = c.serial;
            m.flags_state = c.flags_state;
            m.count       = c.streaming ? 5'd0 : cnt_v;
            m.tag         = tag_v;
        end
        return m;
    endfunction

    // 91: derive 1-bit per-lane fault mask so preflight and priority scans never
    // depend on 16x8-bit fault codes.
    always_comb begin : derive_lane_faulted
        if (USE_COMPACT_FAULT) begin
            lane_faulted = uop_has_fault;
        end else begin
            for (int lane = 0; lane < 16; lane++)
                lane_faulted[lane] = (uop_fault[lane] != 8'd0);
        end
    end

    function automatic logic window_ready(
        input macro_descriptor_t m,
        input uop_tag_t tag,
        input logic [4:0] offset,
        input logic [15:0] done,
        input logic [15:0] has_fault
    );
        logic all_done, fault_ready, older_done, in_lane;
        logic [4:0] last;
        all_done = m.count != 0 && offset + m.count <= 5'd16;
        fault_ready = 0;
        older_done = 1;
        last = offset + m.count;
        for (int lane = 0; lane < 16; lane++) begin
            in_lane = 5'(lane) >= offset && 5'(lane) < last;
            // 91 preflight: share the completed older prefix across faults.
            // An unfinished older uop blocks every later fault, even when a
            // younger result has already reported one (C7 7.5.1.2).
            older_done &= 5'(lane) < offset || done[lane];
            fault_ready |= in_lane && older_done && has_fault[lane];
            all_done &= !in_lane || done[lane];
        end
        return m.closed && m.tag == tag && (all_done || fault_ready);
    endfunction

    assign s_valid = stream_vec_enable ? stream_valid_vec : {2'b00, stream_valid};
    assign s_eom   = stream_vec_enable ? stream_eom_vec   : {2'b00, stream_eom};
    assign s_excl  = stream_vec_enable ? stream_exclusive_vec : 3'b111;
    assign s_fl3   = stream_vec_enable ? stream_fl3_vec   : 3'b000;

    // 91: coalesce up to RETIRE_LANES ready non-exclusive, non-EOM, fault-free streamed uops;
    // a [Fl3] checkpoint may terminate a 2- or 3-wide chunk so REP triads retire full-width.
    always_comb begin : stream_chunk_select
        stream_chunk_count = 5'd1;
        if (RETIRE_LANES >= 2 &&
            s_valid[0] && uop_done[0] && !lane_faulted[0] && !s_eom[0] && !s_excl[0] && !s_fl3[0]) begin
            if (s_valid[1] && uop_done[1] && !lane_faulted[1] && !s_eom[1] && !s_excl[1]) begin
                stream_chunk_count = (RETIRE_LANES >= 3 && !s_fl3[1] && s_valid[2] && uop_done[2] &&
                    !lane_faulted[2] && !s_eom[2] && !s_excl[2]) ? 5'd3 : 5'd2;
            end
        end
    end

    // 91: compute earliest fault index in [0..15] directly from (uop_done & lane_faulted)
    // in parallel with macro_table read_count, breaking the macro_table -> fault_offset -> fault_bank0
    // serial chain while preserving exact first_has_fault / first_fault_offset semantics.
    logic [15:0] done_fault_mask;
    logic        any_done_fault;
    logic [3:0]  first_done_fault_idx;
    always_comb begin : first_fault_tree
        logic [3:0] g_any;
        logic [1:0] g_idx[4];
        done_fault_mask = uop_done & lane_faulted;
        for (int g = 0; g < 4; g++) begin
            logic [3:0] nib;
            nib = done_fault_mask[g*4 +: 4];
            g_any[g] = |nib;
            if (nib[0])      g_idx[g] = 2'd0;
            else if (nib[1]) g_idx[g] = 2'd1;
            else if (nib[2]) g_idx[g] = 2'd2;
            else             g_idx[g] = 2'd3;
        end
        any_done_fault = |g_any;
        if (g_any[0])      first_done_fault_idx = {2'd0, g_idx[0]};
        else if (g_any[1]) first_done_fault_idx = {2'd1, g_idx[1]};
        else if (g_any[2]) first_done_fault_idx = {2'd2, g_idx[2]};
        else               first_done_fault_idx = {2'd3, g_idx[3]};
    end

    assign read_count = query_macro.streaming ? stream_chunk_count : query_macro.count;
    assign read_has_fault = any_done_fault && ({1'b0, first_done_fault_idx} < read_count);
    assign read_fault_offset = read_has_fault ? first_done_fault_idx : 4'd0;
    assign fault0_offset = first_done_fault_idx;
    assign read_fault = read_has_fault ?
        (USE_COMPACT_FAULT ? uop_fault0 : uop_fault[first_done_fault_idx]) : 8'd0;
    assign bounded_ready = window_ready(query_macro, query_tag, 5'd0, uop_done, lane_faulted);
    assign watching = query_macro.valid &&
        (query_macro.streaming ? s_valid[0] : query_macro.closed);
    logic [$clog2(DEPTH)-1:0] h0, h1, h2, h3, h4;
    logic pop_cleared_fault_c;
    assign h0 = head;
    assign h1 = head + 3'd1;
    assign h2 = head + 3'd2;
    assign h3 = head + 3'd3;
    assign h4 = head + 3'd4;
    assign pop_cleared_fault_c = (pop && queue_has_fault[h0]) ||
                                 (pop1 && queue_has_fault[h1]) ||
                                 (pop2 && queue_has_fault[h2]);
    // 91: allow fault-free macros to push even when fault_seen_q is set (blocking only
    // a second faulting macro so first_fault_code_q stays intact), removing late
    // Stage-93 retirement_start -> pop_cleared_fault_c from Stage-91 read0/tail_we.
    assign read0 = reset_n && !stop && (!fault_seen_q || !read_has_fault) && used < 4'(DEPTH) && watching;
    assign issue = read0 && (query_macro.streaming ? uop_done[0] : bounded_ready);

    (* max_fanout = 32 *) logic [5:0] query_slot_q, query_slot1_q, query_slot2_q;
    logic [5:0] step_slots, next_qslot;
    assign query_slot  = query_slot_q;
    assign query_slot1 = query_slot1_q;
    assign query_slot2 = query_slot2_q;
    assign step_slots  = 6'(read_count) + (issue1 ? 6'(second_count) : 6'd0) + (issue2 ? 6'd1 : 6'd0);
    assign next_qslot  = rob_add_wrap(query_slot_q, step_slots);

    // 91: multi-macro preflight for 1+1, 1+2, 2+1, and 1+1+1 using parallel +1/+2 lookups.
    always_comb begin : multi_macro_preflight
        logic can_follow0, ok1_at1, ok1_at2, ok2_at2;
        second_macro = '0;
        second_slot = query_slot1_q;
        second_count = 5'd1;
        second_fault = 8'd0;
        second_has_fault = 1'b0;
        second_fault_offset = 4'd0;
        third_fault = lane_faulted[2] ? (USE_COMPACT_FAULT ? uop_fault2 : uop_fault[2]) : 8'd0;
        issue1 = 1'b0;
        issue2 = 1'b0;

        can_follow0 = issue && !fault_seen_q && !query_macro.streaming && !read_has_fault &&
            !query_macro.serial && !query_macro.flags_state;

        ok1_at1 = (RETIRE_LANES >= 2) && query_macro.count == 5'd1 &&
            query_macro1.valid && query_macro1.closed && !query_macro1.streaming &&
            !query_macro1.serial && !query_macro1.flags_state &&
            query_macro1.tag == (query_tag + 16'd1) &&
            uop_done[1] &&
            (query_macro1.count == 5'd1 ||
             ((RETIRE_LANES >= 3) && query_macro1.count == 5'd2 && (uop_done[2] || lane_faulted[1])));

        ok1_at2 = (RETIRE_LANES >= 3) && query_macro.count == 5'd2 &&
            query_macro2.valid && query_macro2.closed && !query_macro2.streaming &&
            !query_macro2.serial && !query_macro2.flags_state &&
            query_macro2.count == 5'd1 &&
            query_macro2.tag == (query_tag + 16'd2) &&
            uop_done[2];

        if (can_follow0 && used <= 4'(DEPTH - 2)) begin
            if (ok1_at1) begin
                issue1 = 1'b1;
                second_macro = query_macro1;
                second_slot = query_slot1_q;
                second_count = query_macro1.count;
                if (lane_faulted[1]) begin
                    second_has_fault = 1'b1;
                    second_fault = USE_COMPACT_FAULT ? uop_fault1 : uop_fault[1];
                    second_fault_offset = 4'd0;
                end else if (query_macro1.count == 5'd2 && uop_done[2]) begin
                    second_has_fault = lane_faulted[2];
                    second_fault = lane_faulted[2] ? (USE_COMPACT_FAULT ? uop_fault2 : uop_fault[2]) : 8'd0;
                    second_fault_offset = lane_faulted[2] ? 4'd1 : 4'd0;
                end
            end else if (ok1_at2) begin
                issue1 = 1'b1;
                second_macro = query_macro2;
                second_slot = query_slot2_q;
                second_count = 5'd1;
                second_has_fault = lane_faulted[2];
                second_fault = lane_faulted[2] ? (USE_COMPACT_FAULT ? uop_fault2 : uop_fault[2]) : 8'd0;
                second_fault_offset = 4'd0;
            end
        end

        ok2_at2 = (RETIRE_LANES >= 3) && issue1 && query_macro.count == 5'd1 && query_macro1.count == 5'd1 &&
            !second_has_fault && used <= 4'(DEPTH - 3) &&
            query_macro2.valid && query_macro2.closed && !query_macro2.streaming &&
            !query_macro2.serial && !query_macro2.flags_state &&
            query_macro2.count == 5'd1 &&
            query_macro2.tag == (query_tag + 16'd2) &&
            uop_done[2];
        if (ok2_at2) issue2 = 1'b1;
    end

    // 92 -> 93 boundary: registered lookahead descriptors and slot indices,
    // plus Stage-91L/92L next-cycle head+0..2 ROB slots for macro_table sync BRAM reads.
    assign queued_slot0  = queue_slot[head];
    assign queued_slot1  = queue_slot[$clog2(DEPTH)'(head + 1'b1)];
    assign queued_slot2  = queue_slot[head + 3'd2];
    always_comb begin : calc_next_queued_slots
        logic [$clog2(DEPTH)-1:0] nh, i0, i1, i2, t0, t1, t2;
        logic [2:0] pop_cnt;
        pop_cnt = pop2 ? 3'd3 : pop1 ? 3'd2 : pop ? 3'd1 : 3'd0;
        nh = (clear || restart_identity) ? '0 : (head + pop_cnt);
        i0 = nh;
        i1 = nh + 3'd1;
        i2 = nh + 3'd2;
        t0 = tail;
        t1 = tail + 3'd1;
        t2 = tail + 3'd2;
        next_queued_slot0 = (issue  && i0 == t0) ? query_slot_q :
                            (issue1 && i0 == t1) ? second_slot  :
                            (issue2 && i0 == t2) ? query_slot2_q : queue_slot[i0];
        next_queued_slot1 = (issue  && i1 == t0) ? query_slot_q :
                            (issue1 && i1 == t1) ? second_slot  :
                            (issue2 && i1 == t2) ? query_slot2_q : queue_slot[i1];
        next_queued_slot2 = (issue  && i2 == t0) ? query_slot_q :
                            (issue1 && i2 == t1) ? second_slot  :
                            (issue2 && i2 == t2) ? query_slot2_q : queue_slot[i2];
    end
    assign queued_stream = {
        queue_cmacro[head + 3'd2].streaming,
        queue_cmacro[$clog2(DEPTH)'(head + 1'b1)].streaming,
        queue_cmacro[head].streaming
    };

    // 92: pre-registered per-entry tags from `queue_tag` (zero Stage-92/93 prefix-sum
    // CARRY8 chains on `retire_scan -> retire_data -> RAT -> RS`).
    // When !STORE_FULL_MACRO && RETIRE_LANES == 1, retirement consumes at most head+0..1,
    // pruning candidate2..4 8:1 queue muxes.
    localparam bit NEED_CAND2_4 = STORE_FULL_MACRO || (RETIRE_LANES >= 2);
    logic [4:0] c0, c1, c2, c3, c4;
    uop_tag_t   t_cand0, t_cand1, t_cand2, t_cand3, t_cand4;
    assign c0 = queue_count[h0];
    assign c1 = queue_count[h1];
    assign c2 = NEED_CAND2_4 ? queue_count[h2] : 5'd0;
    assign c3 = NEED_CAND2_4 ? queue_count[h3] : 5'd0;
    assign c4 = NEED_CAND2_4 ? queue_count[h4] : 5'd0;
    assign t_cand0 = queue_tag[h0];
    assign t_cand1 = queue_tag[h1];
    assign t_cand2 = NEED_CAND2_4 ? queue_tag[h2] : 16'd0;
    assign t_cand3 = NEED_CAND2_4 ? queue_tag[h3] : 16'd0;
    assign t_cand4 = NEED_CAND2_4 ? queue_tag[h4] : 16'd0;

    if (STORE_FULL_MACRO) begin : gen_full_macro_queue
        macro_descriptor_t queue_context[DEPTH];
        assign queued_macro     = queue_context[h0];
        assign queued1_macro    = queue_context[h1];
        assign candidate_macro  = queue_context[h0];
        assign candidate1_macro = queue_context[h1];
        assign candidate2_macro = queue_context[h2];
        assign candidate3_macro = queue_context[h3];
        assign candidate4_macro = queue_context[h4];
        // 92: full-descriptor storage (unit testbenches without macro_table).
        always_ff @(posedge clk) begin
            if (!reset_n || clear || restart_identity) begin
                queue_context <= '{default: '0};
            end else begin
                if (issue)  queue_context[tail] <= query_macro;
                if (issue1) queue_context[$clog2(DEPTH)'(tail + 1'b1)] <= second_macro;
                if (issue2) queue_context[tail + 3'd2] <= query_macro2;
            end
        end
    end else begin : gen_slot_macro_queue
        // In full CPU (rob.sv), macro_table provides full descriptors for head+0..2;
        // candidate3/4 carry compact prefetch metadata (streaming/serial/flags_state/tag).
        assign queued_macro     = unpack_compact_macro(used >= 4'd1, queue_cmacro[h0], c0, t_cand0);
        assign queued1_macro    = unpack_compact_macro(used >= 4'd2, queue_cmacro[h1], c1, t_cand1);
        assign candidate_macro  = queued_macro;
        assign candidate1_macro = queued1_macro;
        assign candidate2_macro = NEED_CAND2_4 ? unpack_compact_macro(used >= 4'd3, queue_cmacro[h2], c2, t_cand2) : '0;
        assign candidate3_macro = NEED_CAND2_4 ? unpack_compact_macro(used >= 4'd4, queue_cmacro[h3], c3, t_cand3) : '0;
        assign candidate4_macro = NEED_CAND2_4 ? unpack_compact_macro(used >= 4'd5, queue_cmacro[h4], c4, t_cand4) : '0;
    end

    assign queued_valid = used != 0;
    assign queued_tag = t_cand0;
    assign queued_count = c0;
    assign queued_eom = queue_eom[h0];
    assign queued_fault = queue_has_fault[h0] ? first_fault_code_q : 8'd0;
    assign queued_fault_offset = queue_has_fault[h0] ? first_fault_offset_q : 4'd0;

    assign queued1_valid = used >= 2;
    assign queued1_tag = t_cand1;
    assign queued1_count = c1;
    assign queued1_eom = queue_eom[h1];
    assign queued1_fault = queue_has_fault[h1] ? first_fault_code_q : 8'd0;

    assign candidate_valid = used != 0;
    assign candidate_tag = t_cand0;
    assign candidate_count = c0;
    assign candidate_eom = queue_eom[h0];
    assign candidate_fault = queue_has_fault[h0] ? first_fault_code_q : 8'd0;
    assign pop = candidate_valid && candidate_ready;
    assign pop1 = candidate1_valid && candidate1_ready && pop;
    assign pop2 = NEED_CAND2_4 && candidate2_valid && candidate2_ready && pop1;
    assign pending = used != 0 || probe_pending;

    assign candidate1_valid = used >= 2;
    assign candidate1_tag = t_cand1;
    assign candidate1_count = c1;
    assign candidate1_eom = queue_eom[h1];
    assign candidate1_fault = queue_has_fault[h1] ? first_fault_code_q : 8'd0;

    assign candidate2_valid = NEED_CAND2_4 && (used >= 3);
    assign candidate2_tag = t_cand2;
    assign candidate2_count = c2;
    assign candidate2_eom = NEED_CAND2_4 && queue_eom[h2];
    assign candidate2_fault = (NEED_CAND2_4 && queue_has_fault[h2]) ? first_fault_code_q : 8'd0;

    assign candidate3_valid = NEED_CAND2_4 && (used >= 4);
    assign candidate3_tag = t_cand3;
    assign candidate3_count = c3;
    assign candidate3_eom = NEED_CAND2_4 && queue_eom[h3];
    assign candidate3_fault = (NEED_CAND2_4 && queue_has_fault[h3]) ? first_fault_code_q : 8'd0;

    assign candidate4_valid = NEED_CAND2_4 && (used >= 5);
    assign candidate4_tag = t_cand4;
    assign candidate4_count = c4;
    assign candidate4_eom = NEED_CAND2_4 && queue_eom[h4];
    assign candidate4_fault = (NEED_CAND2_4 && queue_has_fault[h4]) ? first_fault_code_q : 8'd0;

    // 91 cursor feedback / 92 control pointers (reset/clear/restart only on pointers,
    // keeping high-fanout clear/restart off the 8-entry payload arrays).
    always_ff @(posedge clk) begin : scan_control
        if (!reset_n) begin
            query_tag <= uop_tag_t'(1);
`ifndef SYNTHESIS
            head_tag_q <= uop_tag_t'(1);
`endif
            query_slot_q  <= 6'd0;
            query_slot1_q <= 6'd1;
            query_slot2_q <= 6'd2;
            head <= 0;
            tail <= 0;
            used <= 0;
            probe_pending <= 0;
            fault_seen_q <= 1'b0;
            first_fault_code_q <= 8'd0;
            first_fault_offset_q <= 4'd0;
        end else if (clear || restart_identity) begin
            query_tag <= restart_identity ? uop_tag_t'(1) : restart_tag;
`ifndef SYNTHESIS
            head_tag_q <= restart_identity ? uop_tag_t'(1) : restart_tag;
`endif
            query_slot_q  <= restart_slot;
            query_slot1_q <= rob_add_wrap(restart_slot, 6'd1);
            query_slot2_q <= rob_add_wrap(restart_slot, 6'd2);
            head <= 0;
            tail <= 0;
            used <= 0;
            probe_pending <= 0;
            fault_seen_q <= 1'b0;
            first_fault_code_q <= 8'd0;
            first_fault_offset_q <= 4'd0;
        end else begin
            automatic logic [3:0] push_n, pop_n;
`ifndef SYNTHESIS
            automatic logic [6:0] pop_slots;
            pop_slots = (pop ? 7'(c0) : 7'd0) + (pop1 ? 7'(c1) : 7'd0) + (pop2 ? 7'(c2) : 7'd0);
`endif
            push_n = 4'(issue) + 4'(issue1) + 4'(issue2);
            pop_n  = 4'(pop) + 4'(pop1) + 4'(pop2);
            probe_pending <= read0 && !issue;
            if (issue) begin
                query_tag <= query_tag + uop_tag_t'(step_slots);
                query_slot_q  <= next_qslot;
                query_slot1_q <= rob_add_wrap(next_qslot, 6'd1);
                query_slot2_q <= rob_add_wrap(next_qslot, 6'd2);
                tail <= tail + 3'(push_n);
            end
            if (pop) begin
                head <= head + 3'(pop_n);
`ifndef SYNTHESIS
                head_tag_q <= head_tag_q + uop_tag_t'(pop_slots);
`endif
            end
`ifndef SYNTHESIS
            if (used != 0)
                assert (queue_tag[h0] == head_tag_q)
                    else $fatal(1, "retire_scan queue_tag[%0d]=%0d diverged from head_tag_q=%0d", h0, queue_tag[h0], head_tag_q);
            if (used >= 2)
                assert (queue_tag[h1] == head_tag_q + {11'd0, c0})
                    else $fatal(1, "retire_scan queue_tag[%0d]=%0d diverged from head+c0=%0d", h1, queue_tag[h1], head_tag_q + {11'd0, c0});
`endif
            if (issue && read_has_fault) begin
                fault_seen_q         <= 1'b1;
                first_fault_code_q   <= read_fault;
                first_fault_offset_q <= read_fault_offset;
            end else if (issue1 && second_has_fault) begin
                fault_seen_q         <= 1'b1;
                first_fault_code_q   <= second_fault;
                first_fault_offset_q <= second_fault_offset;
            end else if (issue2 && third_fault != 8'd0) begin
                fault_seen_q         <= 1'b1;
                first_fault_code_q   <= third_fault;
                first_fault_offset_q <= 4'd0;
            end else if (pop_cleared_fault_c) begin
                fault_seen_q <= 1'b0;
            end
            used <= used + push_n - pop_n;
            assert (int'(used) + int'(push_n) - int'(pop_n) <= DEPTH)
                else $fatal(1, "Retirement lookahead overflow");
        end
    end

    // 92: compact 16-bit payload queue arrays (static power-on reset only; `used == 0` gates clear/restart).
    always_ff @(posedge clk) begin : scan_payload
        if (!reset_n) begin
            queue_slot <= '{default: '0};
            queue_tag <= '{default: '0};
            queue_cmacro <= '{default: '0};
            queue_count <= '{default: 0};
            queue_eom <= '{default: 0};
            queue_has_fault <= '{default: 1'b0};
        end else if (!clear && !restart_identity) begin
            if (issue) begin
                queue_slot[tail] <= query_slot_q;
                queue_tag[tail] <= query_tag;
                queue_cmacro[tail] <= pack_compact_macro(query_macro);
                queue_count[tail] <= read_count;
                queue_eom[tail] <= !query_macro.streaming || (read_count == 5'd1 && s_eom[0]);
                queue_has_fault[tail] <= read_has_fault;
            end
            if (issue1) begin
                queue_slot[$clog2(DEPTH)'(tail + 1'b1)] <= second_slot;
                queue_tag[$clog2(DEPTH)'(tail + 1'b1)] <= query_tag + {11'd0, read_count};
                queue_cmacro[$clog2(DEPTH)'(tail + 1'b1)] <= pack_compact_macro(second_macro);
                queue_count[$clog2(DEPTH)'(tail + 1'b1)] <= second_count;
                queue_eom[$clog2(DEPTH)'(tail + 1'b1)] <= 1'b1;
                queue_has_fault[$clog2(DEPTH)'(tail + 1'b1)] <= second_has_fault;
            end
            if (issue2) begin
                queue_slot[tail + 3'd2] <= query_slot2_q;
                queue_tag[tail + 3'd2] <= query_tag + 16'd2;
                queue_cmacro[tail + 3'd2] <= pack_compact_macro(query_macro2);
                queue_count[tail + 3'd2] <= 5'd1;
                queue_eom[tail + 3'd2] <= 1'b1;
                queue_has_fault[tail + 3'd2] <= (third_fault != 8'd0);
            end
        end
    end
endmodule
