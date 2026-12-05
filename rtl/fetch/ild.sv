// IFU instruction length decoder: US5721855 Fig. 4 ILD 465 with its valid
// bits 460, stage 13. P6 IFU marking: C7 §7.3.3/Fig. 7.10; US5758116 Figs. 3B,
// 7, 12; US5630083 Fig. 8. Marks return to the ISB 410, which owns the
// valid-bit storage. Full 16-byte/clock stage-13 predecoder: 16 parallel raw
// length positions and 16 one-hot move# carry cells mark an entire 16-byte
// fetch block in one clock. Selection captures a byte payload, not only an
// index; live fill identities qualify publication outside the marking cone.
// The scan owner runs ahead of decode and hands off back-to-back into the next
// resident 16-byte buffer at 16 bytes/clock without waiting for decode.
module ild
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter bit HAS_PREDECODE = 0
) (
    input  logic clk,
    input  logic reset_n,
    input  logic init_valid,
    input  logic redirect_valid,
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_base_p16_in,
    input  logic code32,
    input  logic a20_enable,
    input  fetch_state_t state_view,
    input  logic response_valid,
    input  logic [31:0] response_id,
    input  logic [127:0] response_data,
    input  ild_byte_pre_t [15:0] response_pre = '0,
    input  logic response_marks_hit,
    output logic mark_busy,
    output logic carry_active,
    output fetch_mark_result_t result,
    output icache_mark_wb_t mark_wb
);
    localparam int LINES = FETCH_LINES;

    function automatic logic [31:0] raw_linear_of(
        input logic [31:0] offset,
        input logic [31:0] base,
        input logic        is_code32
    );
        return base + fetch_offset_mask(offset, is_code32);
    endfunction

    function automatic logic [31:0] successor_block_pc(
        input logic [31:0] offset,
        input logic [31:0] base,
        input logic        is_code32
    );
        return fetch_successor_block_pc(offset, base, is_code32);
    endfunction

    function automatic logic [LINES-1:0] half_holding(input fetch_line_t [LINES-1:0] lines,
                                                     input logic [31:0] base);
        logic found;
        half_holding = '0;
        found = 0;
        for (int line = 0; line < LINES; line++) begin
            if (!found && lines[line].valid && lines[line].base == base) begin
                half_holding[line] = 1;
                found = 1;
            end
        end
    endfunction

    // 13H: evaluate 32-bit `cs_base + offset` and 27-bit `[31:21],[19:4]` line-tag
    // matches (`keep`) before gating bit 20 with top-level input `a20_enable`.
    logic [LINES-1:0] target_no_a20, target_carry_no_a20, mark_no_a20, mark_carry_no_a20, res_no_a20, res_carry_no_a20, handoff_no_a20;
    (* keep = "true" *) logic [31:0] target_raw_lin, target_carry_raw_lin, mark_raw_lin, mark_carry_raw_lin, res_raw_lin, res_carry_raw_lin, handoff_raw_lin;

    function automatic logic [127:0] data_of(input fetch_line_t [LINES-1:0] lines,
                                            input logic [LINES-1:0] select);
        data_of = '0;
        for (int line = 0; line < LINES; line++)
            if (select[line]) data_of |= lines[line].data;
    endfunction

    function automatic ild_byte_pre_t [15:0] pre_of(input fetch_line_t [LINES-1:0] lines,
                                                    input logic [LINES-1:0] select);
        pre_of = '0;
        for (int line = 0; line < LINES; line++)
            if (select[line]) pre_of |= lines[line].pre;
    endfunction

    function automatic logic [4:0] count_of(input fetch_line_t [LINES-1:0] lines,
                                           input logic [LINES-1:0] select);
        logic unused_lines;
        unused_lines = lines[0].valid;
        return (|select) ? 5'd16 : 5'd0;
    endfunction

    function automatic logic [31:0] id_of(input fetch_line_t [LINES-1:0] lines,
                                         input logic [LINES-1:0] select);
        id_of = '0;
        for (int line = 0; line < LINES; line++)
            if (select[line]) id_of |= lines[line].id;
    endfunction

    // 13H/13L: 6-bit monotonic line-ID suffix suffices across <=4 resident ISB halves
    // (same invariant checked in isb.sv), avoiding a 32-bit equality tree on capture/handoff.
    function automatic logic still_holds(input fetch_line_t [LINES-1:0] lines,
                                        input logic [LINES-1:0] select,
                                        input logic [31:0] identity);
        still_holds = 0;
        for (int line = 0; line < LINES; line++)
            if (select[line] && lines[line].valid && (lines[line].id[5:0] == identity[5:0]))
                still_holds = 1;
    endfunction

    localparam int SCAN_BYTES = ILD_SCAN_BYTES;
    localparam bit SPEC_TARGET = ILD_SPEC_TARGET_EN && (SCAN_BYTES == 16);

    fetch_state_t byte_view;
    fetch_mark_select_t selection;
    (* extract_reset = "no" *) fetch_mark_select_t owner_q;
    (* extract_reset = "no" *) fetch_mark_result_t result_q;
    fetch_ild_carry_t carry_q, result_carry_q, scan_carry_q, scan_exit;
    (* extract_reset = "no" *) logic [127:0] bytes_hi_q;
    (* extract_reset = "no" *) logic [223:0] rem_bytes_q;
    logic [255:0] capture_view, handoff_view, pre_view;
    ild_byte_pre_t [15:0] eff_response_pre;
    (* extract_reset = "no" *) ild_byte_pre_t [15:0] pre_hi_q;
    (* extract_reset = "no" *) ild_byte_pre_t [27:0] rem_pre_q;
    ild_byte_pre_t [31:0] capture_pre, handoff_pre, pre_view_pre;
    assign eff_response_pre = HAS_PREDECODE ? response_pre : ild_predecode_line(response_data);
    logic [5:0] count_q, rem_count_q, capture_count, handoff_count, pre_count, raw_marked_to, marked_to, progress;
    logic [4:0] block_count_q, capture_block_count, handoff_block_count;
    logic [3:0] offset_q;
    logic [1:0] chunk_q;
    logic chunk_continue;
    (* extract_reset = "no" *) logic [31:0] scan_pc_q, blocked_pc_q, result_next_pc_q, wait_carry_pc_q, wait_carry_id_q;
    logic [LINES-1:0] wait_carry_sel_q;
    logic first_q, pause_q, blocked_q, wait_carry_q, use_result_pc, target_second_q, owner_rescan_q;
    logic owner_mc_ok_q, owner_code32_q, result_mc_ok_q, result_code32_q;
    logic [SCAN_BYTES-1:0] pre_pfx;
    (* extract_reset = "no" *) logic [SCAN_BYTES-1:0] pos_pfx_q;
    logic [4:0]  pre_avail[SCAN_BYTES];
    (* extract_reset = "no" *) logic [4:0]  pos_avail_q[SCAN_BYTES];
    logic [SCAN_BYTES-1:0] pre_usable;
    (* extract_reset = "no" *) logic [SCAN_BYTES-1:0] pos_usable_q;
    logic [SCAN_BYTES-1:0] pre_diag;
    (* extract_reset = "no" *) logic [SCAN_BYTES-1:0] pos_diag_q;
    logic [SCAN_BYTES-1:0] pre_over;
    (* extract_reset = "no" *) logic [SCAN_BYTES-1:0] pos_over_q;
    logic [5:0]  pre_op_end[SCAN_BYTES];
    (* extract_reset = "no" *) logic [5:0]  pos_op_end_q[SCAN_BYTES];
    logic [15:0] pre_load[SCAN_BYTES];
    (* extract_reset = "no" *) logic [15:0] pos_load_q[SCAN_BYTES];
    logic [31:0] effective_mark_pc;
    logic [31:0] target_linear, target_line;
    logic [LINES-1:0] target_sel, target_carry_sel, seq_block_sel, seq_carry_sel, handoff_carry_sel;
    logic [LINES-1:0] mark_block_sel, mark_carry_sel, res_block_sel, res_carry_sel;
    logic [3:0] mark_start_off, res_start_off, seq_start_off;
    logic target_start_marked, target_next_safe;
    logic target_ready, choose_target;
    (* max_fanout = 32 *) logic capture_raw, capture;
    logic owner_live, next_live, scan_valid, terminal, finish, handoff, handoff_slot, target_handoff_slot;
    logic [31:0] following_pc, handoff_pc, handoff_next_base;
    instruction_byte_mark_t [15:0] raw_block_marks, block_marks;
    logic [15:0] block_mask;

    // 13: overlay same-edge cache fill response onto registered ISB lines using
    // 6-bit id match (decoupled from late `response_marks_hit` -> `capture` only).
    always_comb begin
        byte_view = state_view;
        if (response_valid) begin
            for (int line = 0; line < LINES; line++) begin
                if (state_view.lines[line].pending && state_view.lines[line].id[5:0] == response_id[5:0]) begin
                    byte_view.lines[line].valid = 1;
                    byte_view.lines[line].data = response_data;
                    byte_view.lines[line].pre = eff_response_pre;
                    byte_view.lines[line].marks_cached = 1'b0;
                    byte_view.target_mark_attempted = 0;
                end
            end
        end
    end

    // Result publication and a new capture may share an edge. Predict only
    // the cursor update whose original PC still matches, as the ISB does.
    // Precompute line lookups for both registered PCs (`state_view.mark_pc` and
    // `result_next_pc_q`) in parallel with `still_holds` so `pre_view` skips
    // serial 32-bit `effective_mark_pc -> successor -> line_of -> half_holding`.
    logic [31:0] cs_base_p16;
    (* extract_reset = "no" *) logic [31:0] res_raw_lin_q, res_carry_raw_lin_q;
    assign cs_base_p16 = cs_base_p16_in;

    assign use_result_pc = result_q.valid && !result_q.target &&
        still_holds(state_view.lines, result_q.block_sel, result_q.block_id) &&
        eq32_no_carry(state_view.mark_pc, result_q.block_pc);
    assign effective_mark_pc    = use_result_pc ? result_next_pc_q : state_view.mark_pc;
    assign target_raw_lin       = state_view.target_raw_lin;
    assign target_carry_raw_lin = state_view.target_next_raw_lin;
    assign mark_raw_lin         = state_view.mark_raw_lin;
    assign mark_carry_raw_lin   = state_view.mark_next_raw_lin;
    assign res_raw_lin          = res_raw_lin_q;
    assign res_carry_raw_lin  = res_carry_raw_lin_q;
    assign target_linear      = target_raw_lin;
    assign target_line        = a20(target_raw_lin, a20_enable) & 32'hffff_fff0;

    // 13H: 3-bit LUT6 slice equality avoids inferring a 4-stage CARRY8 comparator chain.
    function automatic logic eq27_no_a20(input logic [31:0] a, input logic [31:0] b);
        logic [8:0] eq_s;
        eq_s[0] = (a[6:4]   == b[6:4]);
        eq_s[1] = (a[9:7]   == b[9:7]);
        eq_s[2] = (a[12:10] == b[12:10]);
        eq_s[3] = (a[15:13] == b[15:13]);
        eq_s[4] = (a[19:16] == b[19:16]);
        eq_s[5] = (a[23:21] == b[23:21]);
        eq_s[6] = (a[26:24] == b[26:24]);
        eq_s[7] = (a[29:27] == b[29:27]);
        eq_s[8] = (a[31:30] == b[31:30]);
        return (&eq_s[4:0]) && (&eq_s[8:5]);
    endfunction

    function automatic logic [LINES-1:0] match_lines_no_a20(
        input fetch_line_t [LINES-1:0] lines,
        input logic [31:0] raw
    );
        logic [LINES-1:0] m;
        for (int line = 0; line < LINES; line++)
            m[line] = lines[line].valid && eq27_no_a20(lines[line].base, raw);
        return m;
    endfunction

    function automatic logic [LINES-1:0] finish_half_holding(
        input fetch_line_t [LINES-1:0] lines,
        input logic [LINES-1:0] match_other,
        input logic raw_bit20,
        input logic en_a20
    );
        logic found;
        finish_half_holding = '0;
        found = 0;
        for (int line = 0; line < LINES; line++) begin
            if (!found && match_other[line] && (lines[line].base[20] == (en_a20 && raw_bit20))) begin
                finish_half_holding[line] = 1'b1;
                found = 1'b1;
            end
        end
    endfunction

    (* keep = "true" *) logic [LINES-1:0] mark_m_k, mark_c_m_k, res_m_k, res_c_m_k;
    logic [LINES-1:0] target_m_k, target_c_m_k, handoff_m_k;
    assign mark_m_k     = match_lines_no_a20(byte_view.lines, mark_raw_lin);
    assign mark_c_m_k   = match_lines_no_a20(byte_view.lines, mark_carry_raw_lin);
    assign res_m_k      = match_lines_no_a20(byte_view.lines, res_raw_lin);
    assign res_c_m_k    = match_lines_no_a20(byte_view.lines, res_carry_raw_lin);
    assign mark_no_a20         = mark_m_k;
    assign mark_carry_no_a20   = mark_c_m_k;
    assign res_no_a20          = res_m_k;
    assign res_carry_no_a20    = res_c_m_k;
    assign mark_block_sel   = finish_half_holding(byte_view.lines, mark_no_a20,         mark_raw_lin[20],         a20_enable);
    assign mark_carry_sel   = finish_half_holding(byte_view.lines, mark_carry_no_a20,   mark_carry_raw_lin[20],   a20_enable);
    assign res_block_sel    = finish_half_holding(byte_view.lines, res_no_a20,          res_raw_lin[20],          a20_enable);
    assign res_carry_sel    = finish_half_holding(byte_view.lines, res_carry_no_a20,    res_carry_raw_lin[20],    a20_enable);
    assign seq_block_sel    = use_result_pc ? res_block_sel : mark_block_sel;
    assign seq_carry_sel    = use_result_pc ? res_carry_sel : mark_carry_sel;
    assign mark_start_off   = state_view.mark_raw_lin[3:0];
    assign res_start_off    = cs_base[3:0] + result_next_pc_q[3:0];
    assign seq_start_off    = use_result_pc ? res_start_off : mark_start_off;
    if (SPEC_TARGET) begin : gen_spec_target_sel
        (* keep = "true" *) logic [31:0] active_head_raw, active_next_raw;
        (* keep = "true" *) logic head_eq_other, next_eq_other, tcarry_head_eq_other, tcarry_next_eq_other;
        (* keep = "true" *) logic [LINES-1:0] target_m_spec_k, target_c_m_spec_k;
        (* keep = "true" *) logic choose_target_pre;
        (* max_fanout = 24 *) logic choose_target_k;
        assign active_head_raw      = raw_linear_of(state_view.pc, cs_base, code32);
        assign active_next_raw      = fast_succ_from_pc(state_view.pc, cs_base, cs_base_p16, code32);
        assign head_eq_other        = eq27_no_a20(target_raw_lin, active_head_raw);
        assign next_eq_other        = eq27_no_a20(target_raw_lin, active_next_raw);
        assign tcarry_head_eq_other = eq27_no_a20(target_carry_raw_lin, active_head_raw);
        assign tcarry_next_eq_other = eq27_no_a20(target_carry_raw_lin, active_next_raw);
        assign target_m_spec_k      = match_lines_no_a20(byte_view.lines, target_raw_lin);
        assign target_c_m_spec_k    = match_lines_no_a20(byte_view.lines, target_carry_raw_lin);
        assign target_m_k           = target_m_spec_k;
        assign target_c_m_k         = target_c_m_spec_k;
        assign target_no_a20        = target_m_k;
        assign target_carry_no_a20  = target_c_m_k;
        assign target_sel           = finish_half_holding(byte_view.lines, target_no_a20,       target_raw_lin[20],       a20_enable);
        assign target_carry_sel     = finish_half_holding(byte_view.lines, target_carry_no_a20, target_carry_raw_lin[20], a20_enable);
        assign target_next_safe =
            !(tcarry_head_eq_other && (!a20_enable || target_carry_raw_lin[20] == active_head_raw[20])) &&
            !(tcarry_next_eq_other && (!a20_enable || target_carry_raw_lin[20] == active_next_raw[20]));
        // 13: check whether the predicted target landing byte already carries a
        // start mark; a late-arriving target+16 fill requests one rescan via FF
        // `state_view.target_next_rescan`, keeping `|marks` off `choose_target_pre`.
        always_comb begin : check_target_start_marked
            target_start_marked = 0;
            for (int line = 0; line < LINES; line++)
                if (target_sel[line]) begin
                    if (result_q.valid && result_q.block_sel[line] &&
                            byte_view.lines[line].id[5:0] == result_q.block_id[5:0]) begin
                        if (result_q.block_mask[target_linear[3:0]] &&
                                result_q.marks[target_linear[3:0]].start)
                            target_start_marked = 1;
                    end else if (byte_view.lines[line].marks[target_linear[3:0]].start)
                        target_start_marked = 1;
                end
        end
        assign target_ready = |target_sel && {1'b0, target_linear[3:0]} < count_of(byte_view.lines, target_sel);
        assign choose_target_pre = state_view.target_valid && target_ready &&
            (!target_start_marked || (state_view.target_next_rescan && (|target_carry_sel))) &&
            !byte_view.target_mark_attempted &&
            !(result_q.valid && result_q.target && result_q.done && result_q.target_epoch == state_view.target_epoch);
        assign choose_target_k = choose_target_pre &&
            !(head_eq_other && (!a20_enable || target_raw_lin[20] == active_head_raw[20])) &&
            !(next_eq_other && (!a20_enable || target_raw_lin[20] == active_next_raw[20]));
        assign choose_target = choose_target_k;
`ifndef SYNTHESIS
        always_ff @(posedge clk) if (reset_n && !init_valid && !redirect_valid) begin
            assert (active_next_raw == raw_linear_of(successor_block_pc(state_view.pc, cs_base, code32), cs_base, code32))
                else $fatal(1, "active_next_raw diverged from successor_block_pc");
        end
`endif
    end else begin : no_spec_target_sel
        assign target_m_k          = '0;
        assign target_c_m_k        = '0;
        assign target_no_a20       = '0;
        assign target_carry_no_a20 = '0;
        assign target_sel          = '0;
        assign target_carry_sel    = '0;
        assign target_next_safe    = 1'b0;
        assign target_start_marked = 1'b0;
        assign target_ready        = 1'b0;
        assign choose_target       = 1'b0;
    end
    // 13: select next 16-byte sequential or target block and optional lookahead half.
    // Compute sequential and target line matches in parallel before muxing on choose_target.
    always_comb begin
        selection = '0;
        selection.target = choose_target;
        selection.block_pc = choose_target ? state_view.target_pc : effective_mark_pc;
        selection.target_epoch = state_view.target_epoch;
        selection.start_offset = choose_target ? target_linear[3:0] : seq_start_off;
        selection.block_sel = choose_target ? target_sel : seq_block_sel;
        // Carry bytes are read-only during target_line marking so split
        // instructions crossing into target+16 decode cleanly; target handoff
        // below separately gates writing marks into target+16 on target_next_safe.
        selection.carry_sel = choose_target ? target_carry_sel : seq_carry_sel;
        selection.block_id = id_of(byte_view.lines, selection.block_sel);
        selection.carry_id = id_of(byte_view.lines, selection.carry_sel);
        selection.carry_in = choose_target ? '0 :
            (use_result_pc && result_q.marked_bytes != 6'd0) ?
                (result_carry_q.valid ? result_carry_q : '0) :
                (carry_q.valid && carry_q.pc == effective_mark_pc ? carry_q : '0);
        selection.valid = |selection.block_sel &&
            {1'b0, selection.start_offset} < count_of(byte_view.lines, selection.block_sel);
    end
    logic wait_carry_active, cached_tail_wait_carry;
    assign wait_carry_active = wait_carry_q && effective_mark_pc == wait_carry_pc_q &&
        seq_carry_sel == '0 && still_holds(byte_view.lines, wait_carry_sel_q, wait_carry_id_q);
    // 13H: a line pre-marked by the L1I mark cache with marks_self_only=1 has already
    // marked every complete instruction strictly inside bytes 0..15; its trailing split
    // instruction cannot finish without carry bytes, so stay idle until seq_carry_sel arrives.
    always_comb begin : check_cached_tail_wait
        cached_tail_wait_carry = 1'b0;
        if (L1I_MARK_CACHE_EN && (SCAN_BYTES == 16) && seq_carry_sel == '0) begin
            for (int line = 0; line < LINES; line++)
                if (seq_block_sel[line] && byte_view.lines[line].marks_cached &&
                        byte_view.lines[line].marks_self_only)
                    cached_tail_wait_carry = 1'b1;
        end
    end
    assign capture_raw = !owner_q.valid && !pause_q && selection.valid &&
        (choose_target || ((!blocked_q || effective_mark_pc != blocked_pc_q) &&
                           !wait_carry_active && !cached_tail_wait_carry));
    assign capture = capture_raw && !(response_valid && response_marks_hit);

    assign capture_block_count = count_of(byte_view.lines, selection.block_sel);
    assign capture_count = {1'b0, capture_block_count} +
        (capture_block_count == 5'd16 ?
         {1'b0, count_of(byte_view.lines, selection.carry_sel)} : 6'd0);
    assign capture_view = {data_of(byte_view.lines, selection.carry_sel),
        data_of(byte_view.lines, selection.block_sel)};
    assign capture_pre  = {pre_of(byte_view.lines, selection.carry_sel),
        pre_of(byte_view.lines, selection.block_sel)};

    assign target_handoff_slot = SPEC_TARGET && owner_q.valid && owner_q.target && !target_second_q &&
        count_q > 6'd16 && (owner_q.carry_sel != owner_q.block_sel);
    assign handoff_slot = (SCAN_BYTES == 16) && ((owner_q.valid && !owner_q.target && count_q > 6'd16) || target_handoff_slot);
    (* extract_reset = "no" *) logic [31:0] scan_base_pc_q, handoff_pc_q, handoff_raw_lin_q;
    logic [31:0] capture_handoff_pc, capture_handoff_raw_lin, next_handoff_pc;
    logic [31:0] mark_base_pc, res_base_pc, target_base_pc, capture_base_pc;
    logic [31:0] mark_handoff_pc, res_handoff_pc, mark_handoff_raw_lin, res_handoff_raw_lin;
    // 13H: precompute sequential mark_pc and result_next_pc_q base/handoff addresses in parallel
    // with `use_result_pc` / `choose_target` so neither signal feeds a 32-bit CARRY8 chain.
    assign mark_base_pc            = state_view.mark_pc  - {28'd0, mark_start_off};
    assign res_base_pc             = result_next_pc_q    - {28'd0, res_start_off};
    assign target_base_pc          = state_view.target_pc - {28'd0, target_linear[3:0]};
    assign capture_base_pc         = choose_target ? target_base_pc : (use_result_pc ? res_base_pc : mark_base_pc);
    assign mark_handoff_pc         = fetch_offset_mask(mark_base_pc + 32'd16, code32);
    assign res_handoff_pc          = fetch_offset_mask(res_base_pc  + 32'd16, code32);
    assign mark_handoff_raw_lin    = fast_succ_raw_lin(mark_handoff_pc, cs_base, mark_carry_raw_lin, code32);
    assign res_handoff_raw_lin     = fast_succ_raw_lin(res_handoff_pc,  cs_base, res_carry_raw_lin,  code32);
    assign capture_handoff_pc      = use_result_pc ? res_handoff_pc      : mark_handoff_pc;
    assign capture_handoff_raw_lin = use_result_pc ? res_handoff_raw_lin : mark_handoff_raw_lin;
    assign next_handoff_pc         = fetch_offset_mask(handoff_pc_q + 32'd16, code32);
    assign handoff_pc              = handoff_pc_q;
    assign handoff_raw_lin         = handoff_raw_lin_q;
`ifndef SYNTHESIS
    // 13: simulation check that single-increment `fast_succ_raw_lin` and pre-registered `res_*`/`handoff_raw_lin_q`
    // match 3-adder `raw_linear_of(successor_block_pc(...))`.
    always_ff @(posedge clk) if (reset_n && !init_valid && !redirect_valid) begin
        if (mark_block_sel != '0) begin
            assert (mark_raw_lin == raw_linear_of(state_view.mark_pc, cs_base, code32) &&
                    mark_carry_raw_lin == raw_linear_of(successor_block_pc(state_view.mark_pc, cs_base, code32), cs_base, code32))
                else $fatal(1, "Pre-registered mark_raw_lin diverged from mark_pc");
        end
        if (use_result_pc) begin
            assert (res_raw_lin_q       == raw_linear_of(result_next_pc_q, cs_base, code32) &&
                    res_carry_raw_lin_q == raw_linear_of(successor_block_pc(result_next_pc_q, cs_base, code32), cs_base, code32))
                else $fatal(1, "Pre-registered res_carry_raw_lin_q diverged from result_next_pc_q");
        end
        if (owner_q.valid && !owner_q.target) begin
            assert (handoff_pc_q == fetch_offset_mask(scan_base_pc_q + 32'd16, code32) &&
                    handoff_raw_lin_q == raw_linear_of(successor_block_pc(fetch_offset_mask(scan_base_pc_q + 32'd16, code32), cs_base, code32), cs_base, code32))
                else $fatal(1, "Pre-registered handoff_raw_lin_q diverged from scan_base_pc_q");
        end
        for (int line = 0; line < LINES; line++) begin
            if (result_q.valid && result_q.block_sel[line] && state_view.lines[line].valid)
                assert ((state_view.lines[line].id[5:0] == result_q.block_id[5:0]) ===
                        (state_view.lines[line].id == result_q.block_id))
                    else $fatal(1, "ild 6-bit result_q.block_id alias");
            if (owner_q.valid && owner_q.block_sel[line] && state_view.lines[line].valid)
                assert ((state_view.lines[line].id[5:0] == owner_q.block_id[5:0]) ===
                        (state_view.lines[line].id == owner_q.block_id))
                    else $fatal(1, "ild 6-bit owner_q.block_id alias");
            if (owner_q.valid && owner_q.carry_sel[line] && state_view.lines[line].valid)
                assert ((state_view.lines[line].id[5:0] == owner_q.carry_id[5:0]) ===
                        (state_view.lines[line].id == owner_q.carry_id))
                    else $fatal(1, "ild 6-bit owner_q.carry_id alias");
        end
    end
`endif
    if (SCAN_BYTES == 16) begin : gen_handoff_16
        (* keep = "true" *) logic [LINES-1:0] handoff_m_16_k;
        assign handoff_m_16_k    = match_lines_no_a20(byte_view.lines, handoff_raw_lin);
        assign handoff_m_k       = handoff_m_16_k;
        assign handoff_no_a20    = handoff_m_k;
        assign handoff_next_base = a20(handoff_raw_lin, a20_enable) & 32'hffff_fff0;
        assign handoff_carry_sel = owner_q.target ? '0 :
            finish_half_holding(byte_view.lines, handoff_no_a20, handoff_raw_lin[20], a20_enable);
        assign handoff_block_count = 5'(count_q - 6'd16);
        assign handoff_count = {1'b0, handoff_block_count} +
            (handoff_block_count == 5'd16 ?
             {1'b0, count_of(byte_view.lines, handoff_carry_sel)} : 6'd0);
        assign handoff_view = {data_of(byte_view.lines, handoff_carry_sel), bytes_hi_q};
        assign handoff_pre  = {pre_of(byte_view.lines, handoff_carry_sel), pre_hi_q};
    end else begin : no_handoff_16
        assign handoff_m_k         = '0;
        assign handoff_no_a20      = '0;
        assign handoff_next_base   = 32'd0;
        assign handoff_carry_sel   = '0;
        assign handoff_block_count = 5'd0;
        assign handoff_count       = 6'd0;
        assign handoff_view        = 256'd0;
        assign handoff_pre         = '0;
    end

    // 13H: predecode candidate raw lengths on the capture/handoff window before
    // the 13H/13L register cut; when SCAN_BYTES == 4 (or 8), shift capture to the
    // starting chunk and predecode the next chunk from rem_bytes_q while scanning.
    logic [255:0] cap_shifted_view;
    ild_byte_pre_t [31:0] cap_shifted_pre;
    logic [5:0] cap_shifted_count;
    generate
        if (SCAN_BYTES == 16) begin : gen_pre_16
            assign cap_shifted_view  = capture_view;
            assign cap_shifted_pre   = capture_pre;
            assign cap_shifted_count = capture_count;
            assign pre_view     = owner_q.valid ? handoff_view : capture_view;
            assign pre_view_pre = HAS_PREDECODE ? (owner_q.valid ? handoff_pre : capture_pre) :
                                  {ild_predecode_line(pre_view[255:128]), ild_predecode_line(pre_view[127:0])};
            assign pre_count    = owner_q.valid ? handoff_count : capture_count;
        end else if (SCAN_BYTES == 8) begin : gen_pre_8
            logic cap_hi;
            assign cap_hi            = selection.start_offset[3];
            assign cap_shifted_view  = cap_hi ? {64'd0, capture_view[255:64]} : capture_view;
            assign cap_shifted_pre   = cap_hi ? {{8{ild_byte_pre_t'('0)}}, capture_pre[31:8]} : capture_pre;
            assign cap_shifted_count = cap_hi ? ((capture_count > 6'd8) ? (capture_count - 6'd8) : 6'd0) : capture_count;
            assign pre_view     = owner_q.valid ? {64'd0, rem_bytes_q[191:0]} : cap_shifted_view;
            if (HAS_PREDECODE) begin : gen_pre8_has_pre
                assign pre_view_pre = owner_q.valid ? {{8{ild_byte_pre_t'('0)}}, rem_pre_q[23:0]} : cap_shifted_pre;
            end else begin : gen_pre8_calc
                // Only bytes [22:0] (CLASSIFIED_BYTES + 1 = 23) are ever read by ild_predecode(8).
                ild_byte_pre_t [15:0] hi_pre8;
                assign hi_pre8 = ild_predecode_line({72'd0, pre_view[183:128]});
                assign pre_view_pre = {{9{ild_byte_pre_t'('0)}}, hi_pre8[6:0], ild_predecode_line(pre_view[127:0])};
            end
            assign pre_count    = owner_q.valid ? rem_count_q : cap_shifted_count;
        end else begin : gen_pre_4
            logic [1:0] cap_ch;
            assign cap_ch = selection.start_offset[3:2];
            // 13H: align 4-byte starting chunk directly from `capture_view` / `capture_pre`.
            always_comb begin : shift_cap_4
                case (cap_ch)
                    2'd1: begin
                        cap_shifted_view  = {32'd0, capture_view[255:32]};
                        cap_shifted_pre   = {{4{ild_byte_pre_t'('0)}}, capture_pre[31:4]};
                        cap_shifted_count = (capture_count > 6'd4) ? (capture_count - 6'd4) : 6'd0;
                    end
                    2'd2: begin
                        cap_shifted_view  = {64'd0, capture_view[255:64]};
                        cap_shifted_pre   = {{8{ild_byte_pre_t'('0)}}, capture_pre[31:8]};
                        cap_shifted_count = (capture_count > 6'd8) ? (capture_count - 6'd8) : 6'd0;
                    end
                    2'd3: begin
                        cap_shifted_view  = {96'd0, capture_view[255:96]};
                        cap_shifted_pre   = {{12{ild_byte_pre_t'('0)}}, capture_pre[31:12]};
                        cap_shifted_count = (capture_count > 6'd12) ? (capture_count - 6'd12) : 6'd0;
                    end
                    default: begin
                        cap_shifted_view  = capture_view;
                        cap_shifted_pre   = capture_pre;
                        cap_shifted_count = capture_count;
                    end
                endcase
            end
            assign pre_view     = owner_q.valid ? {32'd0, rem_bytes_q} : cap_shifted_view;
            if (HAS_PREDECODE) begin : gen_pre4_has_pre
                assign pre_view_pre = owner_q.valid ? {{4{ild_byte_pre_t'('0)}}, rem_pre_q} : cap_shifted_pre;
            end else begin : gen_pre4_calc
                // Only bytes [18:0] (CLASSIFIED_BYTES + 1 = 19) are ever read by ild_predecode(4),
                // pruning 13 bytes of duplicate 256-entry predecode tables and rem_pre_q FFs.
                ild_byte_pre_t [15:0] hi_pre4;
                assign hi_pre4 = ild_predecode_line({104'd0, pre_view[151:128]});
                assign pre_view_pre = {{13{ild_byte_pre_t'('0)}}, hi_pre4[2:0], ild_predecode_line(pre_view[127:0])};
            end
            assign pre_count    = owner_q.valid ? rem_count_q : cap_shifted_count;
        end
    endgenerate
    ild_predecode #(.SCAN_BYTES(SCAN_BYTES)) predecoder (
        .view                (pre_view),
        .view_pre            (pre_view_pre),
        .view_count          (pre_count),
        .dbit                (code32),
        .byte_is_prefix_lo   (pre_pfx),
        .position_available  (pre_avail),
        .position_usable     (pre_usable),
        .position_diagnosable(pre_diag),
        .position_over       (pre_over),
        .position_opcode_end (pre_op_end),
        .position_load       (pre_load)
    );

    // 13L: propagate one-hot move# across registered 13H predecoded positions.
    assign scan_valid = owner_q.valid && {1'b0, offset_q} < block_count_q;
    ild_chain #(.SCAN_BYTES(SCAN_BYTES)) scanner (
        .start_offset        ((SCAN_BYTES == 16) ? offset_q :
                              (SCAN_BYTES == 8)  ? {1'b0, offset_q[2:0]} : {2'b00, offset_q[1:0]}),
        .start_valid         (scan_valid),
        .entry               (scan_carry_q),
        .byte_is_prefix      (pos_pfx_q),
        .position_available  (pos_avail_q),
        .position_usable     (pos_usable_q),
        .position_diagnosable(pos_diag_q),
        .position_over       (pos_over_q),
        .position_opcode_end (pos_op_end_q),
        .position_load       (pos_load_q),
        .byte_marks          (raw_block_marks),
        .marked_to           (raw_marked_to),
        .exit                (scan_exit)
    );
    assign marked_to = (SCAN_BYTES == 16) ? raw_marked_to :
                       (SCAN_BYTES == 8)  ? ((chunk_q[0] ? 6'd8 : 6'd0) + raw_marked_to) :
                                            ({2'd0, chunk_q, 2'd0} + raw_marked_to);
    always_comb begin : place_chunk_marks
        block_marks = '0;
        if (SCAN_BYTES == 16) begin
            block_marks = raw_block_marks;
        end else if (SCAN_BYTES == 8) begin
            if (chunk_q[0]) block_marks[15:8] = raw_block_marks[7:0];
            else            block_marks[7:0]  = raw_block_marks[7:0];
        end else begin
            case (chunk_q)
                2'd0: block_marks[3:0]   = raw_block_marks[3:0];
                2'd1: block_marks[7:4]   = raw_block_marks[3:0];
                2'd2: block_marks[11:8]  = raw_block_marks[3:0];
                2'd3: block_marks[15:12] = raw_block_marks[3:0];
            endcase
        end
    end
    assign next_live = still_holds(state_view.lines, owner_q.carry_sel, owner_q.carry_id);
    // Evicting the lookahead carry block does not invalidate captured bytes of block_sel;
    // handoff below still requires next_live before stepping into carry_sel.
    assign owner_live = still_holds(state_view.lines, owner_q.block_sel, owner_q.block_id);
    assign progress = marked_to - {2'd0, offset_q};
    logic [31:0] scan_base_raw_lin, following_raw_lin, following_carry_raw_lin;
    logic        wraps16_follow;
    // 13L: pre-add `scan_base_raw_lin` ahead of `marked_to` so `following_raw_lin` traverses
    // one 32-bit CARRY8 adder instead of two (`scan_base_pc_q + marked_to -> + cs_base`).
    assign scan_base_raw_lin       = raw_linear_of(scan_base_pc_q, cs_base, code32);
    assign wraps16_follow          = !code32 && (scan_base_pc_q[15:5] == 11'h7ff) &&
                                     (({2'b00, scan_base_pc_q[4:0]} + {1'b0, marked_to}) >= 7'd32);
    assign following_pc            = fetch_offset_mask(scan_base_pc_q + {26'd0, marked_to}, code32);
    assign following_raw_lin       = (wraps16_follow ? cs_base : scan_base_raw_lin) +
                                     (wraps16_follow ? {27'd0, 5'(scan_base_pc_q[4:0] + marked_to[4:0])}
                                                     : {26'd0, marked_to});
    assign following_carry_raw_lin = marked_to[4] ? handoff_raw_lin_q
        : fast_succ_from_pc(scan_base_pc_q, cs_base, cs_base_p16, code32);
`ifndef SYNTHESIS
    // 13L simulation check: single-adder `following_raw_lin` matches `raw_linear_of(following_pc)`.
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid && !redirect_valid && owner_q.valid) begin
            assert (following_raw_lin == raw_linear_of(following_pc, cs_base, code32))
                else $fatal(1, "ild single-adder following_raw_lin=%h diverged from %h",
                            following_raw_lin, raw_linear_of(following_pc, cs_base, code32));
        end
    end
`endif
    assign terminal = scan_exit.stop && !scan_exit.valid;
    assign chunk_continue = (SCAN_BYTES == 8) ?
                            (!chunk_q[0] && owner_q.valid && scan_valid && owner_live &&
                             !terminal && (raw_marked_to == 6'd8) && (block_count_q > 5'd8)) :
                            (SCAN_BYTES == 4) ?
                            ((chunk_q != 2'd3) && owner_q.valid && scan_valid && owner_live &&
                             !terminal && (raw_marked_to == 6'd4) && (block_count_q > {1'b0, chunk_q + 2'd1, 2'd0})) :
                            1'b0;
    // A 16-byte pass scans the entire owned block in one clock; an 8-byte pass finishes
    // unless chunk 0 reached byte 8 with bytes 8..15 still remaining in the block.
    assign finish = (SCAN_BYTES == 16) ? 1'b1 : !chunk_continue;
    assign handoff = (SCAN_BYTES == 16) && handoff_slot && scan_valid && owner_live && marked_to == 6'd16 &&
        !terminal && next_live && (owner_q.target ? target_next_safe : !choose_target);
    assign block_mask = (16'hffff << offset_q) &
        (marked_to == 6'd16 ? 16'hffff : ~(16'hffff << marked_to[3:0]));

    // 13H/13L: register 13H predecoded positions, 13L mark publication, carry state, and back-to-back handoff.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || redirect_valid) begin
`ifndef SYNTHESIS
            owner_q <= '0;
            result_q <= '0;
            blocked_pc_q <= 0;
            wait_carry_pc_q <= 0;
            wait_carry_id_q <= 0;
            bytes_hi_q <= 0;
            pre_hi_q <= '0;
            rem_bytes_q <= '0;
            rem_pre_q <= '0;
            scan_pc_q <= 0;
            scan_base_pc_q <= 0;
            handoff_pc_q <= 0;
            handoff_raw_lin_q <= 0;
            result_next_pc_q <= 0;
            res_raw_lin_q <= 0;
            res_carry_raw_lin_q <= 0;
            pos_pfx_q <= '0;
            pos_usable_q <= '0;
            pos_diag_q <= '0;
            pos_over_q <= '0;
            for (int at = 0; at < SCAN_BYTES; at++) begin
                pos_avail_q[at] <= '0;
                pos_op_end_q[at] <= '0;
                pos_load_q[at] <= '0;
            end
`else
            owner_q.valid <= 1'b0;
            result_q.valid <= 1'b0;
            result_q.has_block_marks <= 1'b0;
            result_q.marked_bytes <= 6'd0;
`endif
            carry_q <= '0;
            result_carry_q <= '0;
            scan_carry_q <= '0;
            first_q <= 0;
            target_second_q <= 0;
            owner_rescan_q <= 0;
            owner_mc_ok_q <= 1'b0;
            owner_code32_q <= 1'b0;
            result_mc_ok_q <= 1'b0;
            result_code32_q <= 1'b0;
            pause_q <= 0;
            blocked_q <= 0;
            wait_carry_q <= 0;
            wait_carry_sel_q <= '0;
            rem_count_q <= 6'd0;
            chunk_q <= 2'd0;
            count_q <= 0;
            block_count_q <= 0;
            offset_q <= 0;
        end else begin
`ifndef SYNTHESIS
            result_q <= '0;
`else
            result_q.valid <= 1'b0;
            result_q.has_block_marks <= 1'b0;
            result_q.marked_bytes <= 6'd0;
`endif
            pause_q <= 0;
            // Commit sequential exit carry only when ISB accepts the publishing
            // result (still_holds && mark_pc matches); otherwise an eviction on
            // the scan edge would discard the split-instruction carry into mark_pc.
            if (use_result_pc && result_q.marked_bytes != 6'd0)
                carry_q <= result_carry_q;
            if (blocked_q && effective_mark_pc != blocked_pc_q) blocked_q <= 0;
            if (wait_carry_q && !wait_carry_active) wait_carry_q <= 0;
            if (capture_raw) begin
                owner_q <= selection;
                owner_q.valid <= capture;
                if (SCAN_BYTES == 16) begin
                    bytes_hi_q <= capture_view[255:128];
                    pre_hi_q <= capture_pre[31:16];
                end else if (SCAN_BYTES == 8) begin
                    rem_bytes_q <= {32'd0, capture_view[255:64]};
                    rem_pre_q <= {{4{ild_byte_pre_t'('0)}}, capture_pre[31:8]};
                    rem_count_q <= (capture_count > 6'd8) ? (capture_count - 6'd8) : 6'd0;
                    chunk_q <= {1'b0, selection.start_offset[3]};
                end else begin
                    rem_bytes_q <= cap_shifted_view[255:32];
                    rem_pre_q <= cap_shifted_pre[31:4];
                    rem_count_q <= (cap_shifted_count > 6'd4) ? (cap_shifted_count - 6'd4) : 6'd0;
                    chunk_q <= selection.start_offset[3:2];
                end
                block_count_q <= capture_block_count;
                count_q <= capture_count;
                offset_q <= selection.start_offset;
                scan_pc_q <= selection.block_pc;
                scan_base_pc_q <= capture_base_pc;
                handoff_pc_q <= capture_handoff_pc;
                handoff_raw_lin_q <= capture_handoff_raw_lin;
                scan_carry_q <= selection.carry_in;
                first_q <= 1;
                target_second_q <= 0;
                owner_rescan_q <= choose_target && state_view.target_next_rescan;
                owner_code32_q <= code32;
                owner_mc_ok_q  <= 1'b1;
                for (int line = 0; line < LINES; line++)
                    if (selection.block_sel[line] && byte_view.lines[line].marks_cached)
                        owner_mc_ok_q <= 1'b0;
                pos_pfx_q <= pre_pfx;
                pos_usable_q <= pre_usable;
                pos_diag_q <= pre_diag;
                pos_over_q <= pre_over;
                for (int at = 0; at < SCAN_BYTES; at++) begin
                    pos_avail_q[at] <= pre_avail[at];
                    pos_op_end_q[at] <= pre_op_end[at];
                    pos_load_q[at] <= pre_load[at];
                end
            end else if (owner_q.valid) begin
                first_q <= handoff_slot;
                result_q.valid <= scan_valid && owner_live;
                result_q.target <= owner_q.target;
                result_q.restart <= first_q;
                result_q.done <= owner_q.target ? !handoff : finish;
                result_q.rescan <= owner_rescan_q || target_second_q;
                result_q.block_sel <= owner_q.block_sel;
                result_q.block_id <= owner_q.block_id;
                result_q.block_pc <= owner_q.target ? owner_q.block_pc : scan_pc_q;
                result_q.target_epoch <= owner_q.target_epoch;
                result_q.has_block_marks <= |block_mask;
                result_q.block_mask <= block_mask;
                result_q.marks <= block_marks;
                result_q.marked_bytes <= progress;
                result_mc_ok_q        <= owner_mc_ok_q;
                result_code32_q       <= owner_code32_q;
                result_next_pc_q <= following_pc;
                res_raw_lin_q <= following_raw_lin;
                res_carry_raw_lin_q <= following_carry_raw_lin;
                if (scan_valid && owner_live && progress != 0) begin
                    scan_carry_q <= scan_exit;
                    if (!owner_q.target) begin
                        result_carry_q <= scan_exit;
                        result_carry_q.pc <= following_pc;
                    end
                    scan_pc_q <= following_pc;
                end
                if (chunk_continue) begin
                    if (SCAN_BYTES == 8) begin
                        chunk_q  <= 2'd1;
                        offset_q <= 4'd8;
                    end else begin
                        chunk_q     <= chunk_q + 2'd1;
                        offset_q    <= {chunk_q + 2'd1, 2'd0};
                        rem_bytes_q <= {32'd0, rem_bytes_q[223:32]};
                        rem_pre_q   <= {{4{ild_byte_pre_t'('0)}}, rem_pre_q[27:4]};
                        rem_count_q <= (rem_count_q > 6'd4) ? (rem_count_q - 6'd4) : 6'd0;
                    end
                    pos_pfx_q <= pre_pfx;
                    pos_usable_q <= pre_usable;
                    pos_diag_q <= pre_diag;
                    pos_over_q <= pre_over;
                    for (int at = 0; at < SCAN_BYTES; at++) begin
                        pos_avail_q[at] <= pre_avail[at];
                        pos_op_end_q[at] <= pre_op_end[at];
                        pos_load_q[at] <= pre_load[at];
                    end
                end
                if (finish) begin
                    owner_q.valid <= 0;
                    // Hold sequential re-capture until the next block arrives when a
                    // split instruction stops at marked_to < 16 without carry_sel.
                    if (!handoff && !owner_q.target && scan_valid && owner_live &&
                            count_q <= 6'd16 && marked_to < 6'd16 && !terminal) begin
                        wait_carry_q <= 1;
                        wait_carry_pc_q <= following_pc;
                        wait_carry_sel_q <= owner_q.block_sel;
                        wait_carry_id_q <= owner_q.block_id;
                    end else if (!handoff && owner_live && progress == 6'd0) begin
                        pause_q <= 1;
                    end
                    if (terminal && !owner_q.target && owner_live) begin
                        blocked_q <= 1;
                        blocked_pc_q <= following_pc;
                    end
                end
                // A released owner's data is dead: capture reloads every field.
                if (handoff) owner_q.valid <= 1;
                if (handoff_slot) begin
                    owner_q.block_sel <= owner_q.carry_sel;
                    owner_q.block_id <= owner_q.carry_id;
                    if (!owner_q.target) owner_q.block_pc <= handoff_pc;
                    owner_q.carry_sel <= handoff_carry_sel;
                    owner_q.carry_id <= id_of(byte_view.lines, handoff_carry_sel);
                    target_second_q <= owner_q.target;
                    owner_code32_q  <= code32;
                    owner_mc_ok_q   <= 1'b1;
                    for (int line = 0; line < LINES; line++)
                        if (owner_q.carry_sel[line] && byte_view.lines[line].marks_cached)
                            owner_mc_ok_q <= 1'b0;
                    bytes_hi_q <= handoff_view[255:128];
                    pre_hi_q <= handoff_pre[31:16];
                    count_q <= handoff_count;
                    block_count_q <= handoff_block_count;
                    offset_q <= 0;
                    scan_base_pc_q <= handoff_pc;
                    handoff_pc_q <= next_handoff_pc;
                    handoff_raw_lin_q <= fast_succ_raw_lin(next_handoff_pc, cs_base, handoff_raw_lin_q, code32);
                    pos_pfx_q <= pre_pfx;
                    pos_usable_q <= pre_usable;
                    pos_diag_q <= pre_diag;
                    pos_over_q <= pre_over;
                    for (int at = 0; at < SCAN_BYTES; at++) begin
                        pos_avail_q[at] <= pre_avail[at];
                        pos_op_end_q[at] <= pre_op_end[at];
                        pos_load_q[at] <= pre_load[at];
                    end
                end
            end
        end
    end

    assign result = result_q;
    assign mark_busy = owner_q.valid || capture || (result_q.valid && result_q.marked_bytes != 0);
    assign carry_active = owner_q.valid || result_q.valid || carry_q.valid || result_carry_q.valid || scan_carry_q.valid;

    // 13L->L1I: extract self-contained complete instruction marks [first_start .. last_end]
    // from registered `result_q` for L1I BRAM mark-cache writeback (0 dependency on L-16/L+16).
    generate
        if (L1I_MARK_CACHE_EN && (SCAN_BYTES == 16)) begin : gen_mark_wb
            always_comb begin : build_mark_wb
                logic [15:0] m_start, m_opcode, m_last;
                logic        any_diag, has_start, has_last;
                logic [3:0]  first_start, last_end;
                m_start   = 16'd0;
                m_opcode  = 16'd0;
                m_last    = 16'd0;
                any_diag  = 1'b0;
                has_start = 1'b0;
                has_last  = 1'b0;
                first_start = 4'd15;
                last_end    = 4'd0;
                for (int bi = 0; bi < 16; bi++) begin
                    if (result_q.block_mask[bi]) begin
                        m_start[bi]  = result_q.marks[bi].start;
                        m_opcode[bi] = result_q.marks[bi].opcode;
                        m_last[bi]   = result_q.marks[bi].last;
                        if (result_q.marks[bi].unknown || result_q.marks[bi].overlength)
                            any_diag = 1'b1;
                    end
                end
                for (int bi = 15; bi >= 0; bi--) begin
                    if (m_start[bi]) begin
                        has_start   = 1'b1;
                        first_start = 4'(bi);
                    end
                end
                for (int bi = 0; bi < 16; bi++) begin
                    if (m_last[bi]) begin
                        has_last = 1'b1;
                        last_end = 4'(bi);
                    end
                end
                mark_wb = '0;
                if (result_q.valid && result_q.has_block_marks && result_mc_ok_q &&
                        !any_diag && has_start && has_last && (first_start <= last_end)) begin
                    mark_wb.valid      = 1'b1;
                    mark_wb.block_id   = result_q.block_id[5:0];
                    mark_wb.code32     = result_code32_q;
                    mark_wb.marked_end = {1'b0, last_end} + 5'd1;
                    for (int bi = 0; bi < 16; bi++) begin
                        if (bi >= int'(first_start) && bi <= int'(last_end)) begin
                            mark_wb.start[bi]  = m_start[bi];
                            mark_wb.opcode[bi] = m_opcode[bi];
                            mark_wb.last[bi]   = m_last[bi];
                        end
                    end
                end
            end
        end else begin : gen_no_mark_wb
            assign mark_wb = '0;
        end
    endgenerate
endmodule


// Shen & Lipasti §7.3.1, Fig. 7.6; US5758116 Fig. 3A: ILD precedes
// semantic translation. Narrow implementation: one boundary from an aligned
// Stage-13H per-position predecoder (US5758116 Figs. 3A, 4): consumes 7-bit
// fill-time L1I byte predecode (`view_pre`), builds compact 13-bit per-byte
// raw-instruction descriptors once per window byte, and selects one 13-bit
// descriptor per candidate start after prefix stripping (replacing 16 copies of
// the 256-entry 1-byte/0F opcode tables and 16x 32-bit 15:1 opcode muxes).
module ild_predecode
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int SCAN_BYTES = 16
) (
    input  logic [255:0]          view,
    input  ild_byte_pre_t [31:0]  view_pre,
    input  logic [5:0]            view_count,
    input  logic                  dbit,
    output logic [SCAN_BYTES-1:0] byte_is_prefix_lo,
    output logic [4:0]            position_available[SCAN_BYTES],
    output logic [SCAN_BYTES-1:0] position_usable,
    output logic [SCAN_BYTES-1:0] position_diagnosable,
    output logic [SCAN_BYTES-1:0] position_over,
    output logic [5:0]            position_opcode_end[SCAN_BYTES],
    output logic [15:0]           position_load[SCAN_BYTES]
);
    localparam int CLASSIFIED_BYTES = SCAN_BYTES + 14;
    typedef struct packed {
        logic       is_0f;
        logic       recognized;
        logic       modrm;
        logic       sib32;
        logic [3:0] len_a0_o0; // 1..9  (raw length for address32=0, operand32=0)
        logic [3:0] len_a1_o0; // 1..11 (raw length for address32=1, operand32=0)
        logic       osz_add2;  // +2 bytes when operand32=1
    } ild_raw_info_t;

    logic [CLASSIFIED_BYTES-1:0] byte_is_prefix, byte_is_p66, byte_is_p67;
    ild_raw_info_t               raw_info[CLASSIFIED_BYTES];
    logic [287:0] padded_view;
    ild_byte_pre_t [33:0] padded_pre;
    assign padded_view = {32'd0, view};
    assign padded_pre  = {14'd0, view_pre};

    for (genvar j = 0; j < CLASSIFIED_BYTES; j++) begin : byte_pre_info
        ild_op1_t p0;
        ild_op2_t p1;
        assign p0 = view_pre[j].op1;
        assign p1 = padded_pre[j + 1].op2;
        assign byte_is_prefix[j] = (p0 >= ILD_OP1_PFX_OTH);
        assign byte_is_p66[j]    = (p0 == ILD_OP1_PFX_66);
        assign byte_is_p67[j]    = (p0 == ILD_OP1_PFX_67);

        // 13H: compute compact 13-bit raw-instruction length descriptor once per window byte.
        always_comb begin : byte_raw_info
            logic        is_0f, recognized, modrm, sib32, imm_asz_add2, osz_add2;
            logic [7:0]  modrm_b, sib_b;
            logic [2:0]  disp16, disp32, imm_a0_o0;
            logic [3:0]  base_end;
            is_0f   = (p0 == ILD_OP1_ESC0F);
            modrm_b = is_0f ? padded_view[(j + 2)*8 +: 8] : padded_view[(j + 1)*8 +: 8];
            sib_b   = is_0f ? padded_view[(j + 3)*8 +: 8] : padded_view[(j + 2)*8 +: 8];

            recognized   = is_0f ? (p1 != ILD_OP2_UNREC) : 1'b1;
            modrm        = is_0f ? (p1 == ILD_OP2_MODRM || p1 == ILD_OP2_M_IMM8) :
                                   (p0 >= ILD_OP1_M_NONE && p0 <= ILD_OP1_M_F7);
            sib32        = modrm && (modrm_b[7:6] != 2'd3) && (modrm_b[2:0] == 3'd4);

            disp16 = 3'd0;
            disp32 = 3'd0;
            if (modrm) begin
                if (modrm_b[7:6] == 2'd1) begin
                    disp16 = 3'd1;
                    disp32 = 3'd1;
                end else if (modrm_b[7:6] == 2'd2) begin
                    disp16 = 3'd2;
                    disp32 = 3'd4;
                end else if (modrm_b[7:6] == 2'd0) begin
                    if (modrm_b[2:0] == 3'd6) disp16 = 3'd2;
                    if (sib32 ? (sib_b[2:0] == 3'd5) : (modrm_b[2:0] == 3'd5)) disp32 = 3'd4;
                end
            end

            imm_a0_o0    = 3'd0;
            imm_asz_add2 = 1'b0;
            osz_add2     = 1'b0;
            if (is_0f) begin
                if (p1 == ILD_OP2_IMMV) begin
                    imm_a0_o0 = 3'd2;
                    osz_add2  = 1'b1;
                end else if (p1 == ILD_OP2_M_IMM8) begin
                    imm_a0_o0 = 3'd1;
                end
            end else begin
                case (p0)
                    ILD_OP1_IMM8, ILD_OP1_M_IMM8: imm_a0_o0 = 3'd1;
                    ILD_OP1_IMM16:                imm_a0_o0 = 3'd2;
                    ILD_OP1_IMM24:                imm_a0_o0 = 3'd3;
                    ILD_OP1_IMMV, ILD_OP1_M_IMMV: begin
                        imm_a0_o0 = 3'd2;
                        osz_add2  = 1'b1;
                    end
                    ILD_OP1_MOFFS: begin
                        imm_a0_o0    = 3'd2;
                        imm_asz_add2 = 1'b1;
                    end
                    ILD_OP1_PTR: begin
                        imm_a0_o0 = 3'd4;
                        osz_add2  = 1'b1;
                    end
                    ILD_OP1_M_F6: if (modrm_b[5:3] <= 3'd1) imm_a0_o0 = 3'd1;
                    ILD_OP1_M_F7: if (modrm_b[5:3] <= 3'd1) begin
                        imm_a0_o0 = 3'd2;
                        osz_add2  = 1'b1;
                    end
                    default: ;
                endcase
            end

            base_end = is_0f ? 4'd2 : 4'd1;
            raw_info[j].is_0f      = is_0f;
            raw_info[j].recognized = recognized;
            raw_info[j].modrm      = modrm;
            raw_info[j].sib32      = sib32;
            raw_info[j].len_a0_o0  = base_end + {3'd0, modrm} + {1'd0, disp16} + {1'd0, imm_a0_o0};
            raw_info[j].len_a1_o0  = base_end + {3'd0, modrm} + {3'd0, sib32} + {1'd0, disp32} +
                                     {1'd0, imm_a0_o0} + (imm_asz_add2 ? 4'd2 : 4'd0);
            raw_info[j].osz_add2   = osz_add2;
        end
    end
    assign byte_is_prefix_lo = byte_is_prefix[SCAN_BYTES-1:0];

    // 13H: 4-stage Kogge-Stone doubling-stride prefix tree (d = 1, 2, 4, 8)
    // replaces 16x 15-way raw_info crossbars (~2.2k LUTs) with O(N log N) 2:1 muxes in 4 LUT levels.
    localparam int KS0_N = SCAN_BYTES + 15;
    localparam int KS1_N = SCAN_BYTES + 14;
    localparam int KS2_N = SCAN_BYTES + 12;
    localparam int KS3_N = SCAN_BYTES + 8;
    localparam int KS4_N = SCAN_BYTES;

    logic [KS0_N-1:0] ks0_allp, ks0_p66, ks0_p67;
    ild_raw_info_t    ks0_info[KS0_N];
    logic [KS1_N-1:0] ks1_allp, ks1_p66, ks1_p67, ks1_run;
    ild_raw_info_t    ks1_info[KS1_N];
    logic [KS2_N-1:0] ks2_allp, ks2_p66, ks2_p67;
    logic [1:0]       ks2_run[KS2_N];
    ild_raw_info_t    ks2_info[KS2_N];
    logic [KS3_N-1:0] ks3_allp, ks3_p66, ks3_p67;
    logic [2:0]       ks3_run[KS3_N];
    ild_raw_info_t    ks3_info[KS3_N];
    logic [KS4_N-1:0] ks4_allp, ks4_p66, ks4_p67;
    logic [3:0]       ks4_run[KS4_N];
    ild_raw_info_t    ks4_info[KS4_N];

    for (genvar j = 0; j < KS0_N; j++) begin : ks_stage0
        if (j < CLASSIFIED_BYTES) begin : active
            assign ks0_allp[j] = byte_is_prefix[j];
            assign ks0_p66[j]  = byte_is_p66[j];
            assign ks0_p67[j]  = byte_is_p67[j];
            assign ks0_info[j] = raw_info[j];
        end else begin : pad
            assign ks0_allp[j] = 1'b0;
            assign ks0_p66[j]  = 1'b0;
            assign ks0_p67[j]  = 1'b0;
            assign ks0_info[j] = '0;
        end
    end
    for (genvar j = 0; j < KS1_N; j++) begin : ks_stage1
        assign ks1_allp[j] = ks0_allp[j] && ks0_allp[j + 1];
        assign ks1_p66[j]  = ks0_allp[j] ? (ks0_p66[j] | ks0_p66[j + 1]) : ks0_p66[j];
        assign ks1_p67[j]  = ks0_allp[j] ? (ks0_p67[j] | ks0_p67[j + 1]) : ks0_p67[j];
        assign ks1_run[j]  = ks0_allp[j];
        assign ks1_info[j] = ks0_allp[j] ? ks0_info[j + 1] : ks0_info[j];
    end
    for (genvar j = 0; j < KS2_N; j++) begin : ks_stage2
        assign ks2_allp[j] = ks1_allp[j] && ks1_allp[j + 2];
        assign ks2_p66[j]  = ks1_allp[j] ? (ks1_p66[j] | ks1_p66[j + 2]) : ks1_p66[j];
        assign ks2_p67[j]  = ks1_allp[j] ? (ks1_p67[j] | ks1_p67[j + 2]) : ks1_p67[j];
        assign ks2_run[j]  = ks1_allp[j] ? {1'b1, ks1_run[j + 2]} : {1'b0, ks1_run[j]};
        assign ks2_info[j] = ks1_allp[j] ? ks1_info[j + 2] : ks1_info[j];
    end
    for (genvar j = 0; j < KS3_N; j++) begin : ks_stage3
        assign ks3_allp[j] = ks2_allp[j] && ks2_allp[j + 4];
        assign ks3_p66[j]  = ks2_allp[j] ? (ks2_p66[j] | ks2_p66[j + 4]) : ks2_p66[j];
        assign ks3_p67[j]  = ks2_allp[j] ? (ks2_p67[j] | ks2_p67[j + 4]) : ks2_p67[j];
        assign ks3_run[j]  = ks2_allp[j] ? {1'b1, ks2_run[j + 4]} : {1'b0, ks2_run[j]};
        assign ks3_info[j] = ks2_allp[j] ? ks2_info[j + 4] : ks2_info[j];
    end
    for (genvar j = 0; j < KS4_N; j++) begin : ks_stage4
        assign ks4_allp[j] = ks3_allp[j] && ks3_allp[j + 8];
        assign ks4_p66[j]  = ks3_allp[j] ? (ks3_p66[j] | ks3_p66[j + 8]) : ks3_p66[j];
        assign ks4_p67[j]  = ks3_allp[j] ? (ks3_p67[j] | ks3_p67[j + 8]) : ks3_p67[j];
        assign ks4_run[j]  = ks3_allp[j] ? {1'b1, ks3_run[j + 8]} : {1'b0, ks3_run[j]};
        assign ks4_info[j] = ks3_allp[j] ? ks3_info[j + 8] : ks3_info[j];
    end

    for (genvar at = 0; at < SCAN_BYTES; at++) begin : positions
        logic [3:0] run;
        logic operand32, address32, all_15_pfx, prefixed, run_overlength;
        ild_raw_info_t sel_info;
        logic [4:0] opcode_available, raw_length;
        logic raw_known, raw_complete, raw_sib;
        logic [2:0] raw_opcode_end;
        logic [5:0] position_total;

        assign position_available[at] = view_count > 6'(at) ?
            (view_count - 6'(at) > 6'd15 ? 5'd15 : 5'(view_count - 6'(at))) : 5'd0;

        // 15 bytes [at .. at+14] are all prefixes iff ks4_allp[at] or ks4_run[at] == 15.
        assign all_15_pfx     = ks4_allp[at] || (ks4_run[at] == 4'd15);
        assign run            = all_15_pfx ? 4'd0 : ks4_run[at];
        assign sel_info       = all_15_pfx ? '0   : ks4_info[at];
        assign operand32      = dbit ^ ks4_p66[at];
        assign address32      = dbit ^ ks4_p67[at];
        assign run_overlength = all_15_pfx && (position_available[at] >= 5'd15);
        assign prefixed       = !all_15_pfx && ({1'b0, run} < position_available[at]);
        assign opcode_available = position_available[at] > {1'b0, run} ?
            position_available[at] - {1'b0, run} : 5'd0;

        assign raw_opcode_end = sel_info.is_0f ? 3'd2 : 3'd1;
        assign raw_sib        = address32 && sel_info.sib32;
        assign raw_length     = {1'b0, address32 ? sel_info.len_a1_o0 : sel_info.len_a0_o0} +
                                (operand32 && sel_info.osz_add2 ? 5'd2 : 5'd0);
        assign raw_known      = sel_info.recognized &&
                                ({2'd0, raw_opcode_end} + {4'd0, sel_info.modrm} + {4'd0, raw_sib} <= opcode_available);
        assign raw_complete   = raw_known && (raw_length <= opcode_available);

        assign position_opcode_end[at] = {2'd0, run} + {3'd0, raw_opcode_end};
        assign position_total = {2'd0, run} + {1'b0, raw_length};
        assign position_over[at] = run_overlength || (prefixed && position_total > 6'd15);
        assign position_usable[at] = prefixed && raw_complete && !position_over[at];
        assign position_diagnosable[at] = prefixed && !sel_info.recognized &&
            !sel_info.modrm && {2'd0, raw_opcode_end} <= opcode_available;
        assign position_load[at] = position_total == 6'd0 ? 16'd1 :
            16'd1 << (position_total - 6'd1);
    end
endmodule

// Stage-13L one-hot move# propagation chain (US5758116 Figs. 3B, 12): consumes
// predecoded position properties and resolves all SCAN_BYTES marks in one pass.
// For SCAN_BYTES == 16, uses 4-nibble carry-select lookahead (4 parallel 4-byte
// speculative slices per nibble + 3 nibble-level one-hot mux hops, ~8 LUT levels
// vs. 24+ levels for a 16-byte serial ripple chain).
module ild_chain
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int SCAN_BYTES   = 16,
    parameter bit CARRY_SELECT = 1'b1
) (
    input  logic [3:0]                    start_offset,
    input  logic                          start_valid,
    input  fetch_ild_carry_t              entry,
    input  logic [SCAN_BYTES-1:0]         byte_is_prefix,
    input  logic [4:0]                    position_available[SCAN_BYTES],
    input  logic [SCAN_BYTES-1:0]         position_usable,
    input  logic [SCAN_BYTES-1:0]         position_diagnosable,
    input  logic [SCAN_BYTES-1:0]         position_over,
    input  logic [5:0]                    position_opcode_end[SCAN_BYTES],
    input  logic [15:0]                   position_load[SCAN_BYTES],
    output instruction_byte_mark_t [15:0] byte_marks,
    output logic [5:0]                    marked_to,
    output fetch_ild_carry_t              exit
);
    generate
        if (SCAN_BYTES == 16 && CARRY_SELECT) begin : gen_csel16
            typedef struct packed {
                logic [15:0] move_out;
                logic        stopped_out;
                logic [1:0]  stop_off;
                logic [3:0]  starts;
                logic [3:0]  lasts;
            } ild_nib_t;

            ild_nib_t nib_spec[4][4];

            // 13L: precompute all 4 speculative first-start entries (s = 0..3)
            // for each 4-byte nibble in parallel (max 4 serial byte steps).
            // Defer diagnostic/marked_to arithmetic to a single post-mux evaluator.
            for (genvar g = 0; g < 4; g++) begin : nib_pre_g
                for (genvar s = 0; s < 4; s++) begin : nib_pre_s
                    always_comb begin : eval_nib_slice
                        logic [15:0] mv;
                        logic        stp;
                        ild_nib_t    r;
                        int          at;
                        r    = '0;
                        mv   = 16'd1;
                        stp  = 1'b0;
                        at   = 0;
                        for (int i = s; i < 4; i++) begin
                            at = g * 4 + i;
                            if (!stp) begin
                                if (mv[0]) begin
                                    if (position_available[at] == 5'd0) begin
                                        stp        = 1'b1;
                                        r.stop_off = 2'(i);
                                    end else if (position_over[at]) begin
                                        r.starts[i] = 1'b1;
                                        r.lasts[i]  = 1'b1;
                                        r.stop_off  = 2'(i);
                                        stp         = 1'b1;
                                    end else if (position_diagnosable[at]) begin
                                        r.starts[i] = 1'b1;
                                        r.stop_off  = 2'(i);
                                        stp         = 1'b1;
                                    end else if (!position_usable[at]) begin
                                        stp        = 1'b1;
                                        r.stop_off = 2'(i);
                                    end else begin
                                        r.starts[i] = 1'b1;
                                        mv          = position_load[at];
                                        r.lasts[i]  = mv[0];
                                    end
                                end else begin
                                    mv         = {1'b0, mv[15:1]};
                                    r.lasts[i] = mv[0];
                                end
                            end
                        end
                        r.move_out    = mv;
                        r.stopped_out = stp;
                        nib_spec[g][s] = r;
                    end
                end
            end

            // 13L: propagate carry across 4 nibbles via one-hot move[3:0] selects,
            // compute diagnostic/marked_to once on the resolved stop_at, plus
            // parallel 4-nibble prefix-run lookahead for opcode & exit.begun.
            always_comb begin : csel_combine
                logic [15:0] mv_in[5];
                logic [4:0]  stp_in;
                logic [3:0]  stop_at_in[5];
                logic [15:0] instruction_start;
                logic [15:0] raw_last;
                logic [3:0]  nib_all_pfx, nib_gen_pfx, in_pfx_in;
                logic [15:0] in_pfx_at;
                logic [15:0] mv_s, cur_mv;
                logic        stp_s, active_g, hit_start, p;
                logic [1:0]  r0, hit_s;
                logic [2:0]  rem;
                logic [3:0]  pre_lasts, stop_at;
                logic [5:0]  stop_dend;
                logic        stop_dunk, stop_dover;
                ild_nib_t    sel;
                int          at;

                byte_marks        = '0;
                instruction_start = 16'd0;
                raw_last          = 16'd0;
                marked_to         = {2'd0, start_offset};
                exit              = '0;
                stp_in            = 5'd0;
                nib_all_pfx       = 4'd0;
                nib_gen_pfx       = 4'd0;
                in_pfx_in         = 4'd0;
                in_pfx_at         = 16'd0;
                mv_s              = 16'd0;
                cur_mv            = 16'd0;
                stp_s             = 1'b0;
                active_g          = 1'b0;
                hit_start         = 1'b0;
                p                 = 1'b0;
                r0                = 2'd0;
                hit_s             = 2'd0;
                rem               = 3'd0;
                pre_lasts         = 4'd0;
                stop_at           = 4'd0;
                stop_dend         = 6'd0;
                stop_dunk         = 1'b0;
                stop_dover        = 1'b0;
                sel               = '0;
                at                = 0;
                for (int k = 0; k < 5; k++) begin
                    mv_in[k]      = 16'd0;
                    stop_at_in[k] = 4'd0;
                end
                mv_in[0]      = entry.valid ? entry.move : 16'd1;
                stp_in[0]     = !start_valid;
                stop_at_in[0] = start_offset;

                if (entry.stop) begin
                    // Split rejected-opcode tail: shift-only until move hits bit 0 (no new starts).
                    mv_s  = mv_in[0];
                    stp_s = stp_in[0];
                    for (int idx = 0; idx < 16; idx++) begin
                        if (!stp_s && (4'(idx) >= start_offset)) begin
                            mv_s = {1'b0, mv_s[15:1]};
                            if (mv_s[0]) begin
                                raw_last[idx] = 1'b1;
                                exit.stop     = 1'b1;
                                marked_to     = 6'(idx) + 6'd1;
                                stp_s         = 1'b1;
                            end
                        end
                    end
                    if (!stp_s) begin
                        marked_to  = 6'd16;
                        exit.move  = mv_s;
                        exit.valid = !mv_s[0];
                        exit.stop  = 1'b1;
                    end
                    stp_in[4] = stp_s;
                end else begin
                    for (int g = 0; g < 4; g++) begin
                        r0       = (start_offset[3:2] == 2'(g)) ? start_offset[1:0] : 2'd0;
                        rem      = 3'd4 - {1'b0, r0};
                        cur_mv   = mv_in[g];
                        active_g = !stp_in[g] && (2'(g) >= start_offset[3:2]);

                        mv_in[g + 1]      = cur_mv;
                        stp_in[g + 1]     = stp_in[g];
                        stop_at_in[g + 1] = stop_at_in[g];

                        pre_lasts = 4'b0000;
                        hit_start = 1'b0;
                        hit_s     = 2'd0;
                        sel       = '0;
                        if (active_g) begin
                            if (cur_mv[0]) begin
                                hit_start = 1'b1;
                                hit_s     = r0;
                            end else if ((r0 <= 2'd2) && cur_mv[1]) begin
                                hit_start     = 1'b1;
                                hit_s         = r0 + 2'd1;
                                pre_lasts[r0] = 1'b1;
                            end else if ((r0 <= 2'd1) && cur_mv[2]) begin
                                hit_start            = 1'b1;
                                hit_s                = r0 + 2'd2;
                                pre_lasts[r0 + 2'd1] = 1'b1;
                            end else if ((r0 == 2'd0) && cur_mv[3]) begin
                                hit_start    = 1'b1;
                                hit_s        = 2'd3;
                                pre_lasts[2] = 1'b1;
                            end

                            if (hit_start) begin
                                sel = nib_spec[g][hit_s];
                                mv_in[g + 1]                = sel.move_out;
                                stp_in[g + 1]               = sel.stopped_out;
                                stop_at_in[g + 1]           = {2'(g), sel.stop_off};
                                instruction_start[g*4 +: 4] = sel.starts;
                                raw_last[g*4 +: 4]          = sel.lasts | pre_lasts;
                            end else begin
                                mv_in[g + 1]       = cur_mv >> rem;
                                stp_in[g + 1]      = 1'b0;
                                raw_last[g*4 + 3]  = cur_mv[{1'b0, rem}];
                            end
                        end
                    end

                    if (!stp_in[4]) begin
                        marked_to  = 6'd16;
                        exit.move  = mv_in[4];
                        exit.valid = !mv_in[4][0];
                        exit.stop  = 1'b0;
                    end else if (!start_valid) begin
                        marked_to = {2'd0, start_offset};
                    end else begin
                        stop_at = stop_at_in[4];
                        if (position_available[stop_at] == 5'd0) begin
                            marked_to = {2'd0, stop_at};
                        end else if (position_over[stop_at]) begin
                            stop_dover = 1'b1;
                            exit.stop  = 1'b1;
                            marked_to  = {2'd0, stop_at} + 6'd1;
                        end else if (position_diagnosable[stop_at]) begin
                            stop_dunk = 1'b1;
                            exit.stop = 1'b1;
                            stop_dend = {2'd0, stop_at} + position_opcode_end[stop_at];
                            marked_to = (stop_dend > 6'd16) ? 6'd16 : stop_dend;
                            if (stop_dend <= 6'd16)
                                raw_last[4'(stop_dend - 6'd1)] = 1'b1;
                            else begin
                                exit.move  = 16'd1 << (stop_dend - 6'd16);
                                exit.valid = 1'b1;
                            end
                        end else begin
                            marked_to = {2'd0, stop_at};
                        end
                    end
                end

                // 13L: 4-nibble parallel prefix-run lookahead for opcode & exit.begun.
                for (int g = 0; g < 4; g++) begin
                    nib_all_pfx[g] = &byte_is_prefix[g*4 +: 4];
                    p = 1'b0;
                    for (int i = 0; i < 4; i++) begin
                        if (instruction_start[g*4 + i]) p = 1'b1;
                        p = p && byte_is_prefix[g*4 + i];
                    end
                    nib_gen_pfx[g] = p;
                end
                in_pfx_in[0] = entry.valid && entry.begun;
                in_pfx_in[1] = nib_gen_pfx[0] || (in_pfx_in[0] && nib_all_pfx[0]);
                in_pfx_in[2] = nib_gen_pfx[1] ||
                               (nib_gen_pfx[0] && nib_all_pfx[1]) ||
                               (in_pfx_in[0] && nib_all_pfx[0] && nib_all_pfx[1]);
                in_pfx_in[3] = nib_gen_pfx[2] ||
                               (nib_gen_pfx[1] && nib_all_pfx[2]) ||
                               (nib_gen_pfx[0] && nib_all_pfx[1] && nib_all_pfx[2]) ||
                               (in_pfx_in[0] && nib_all_pfx[0] && nib_all_pfx[1] && nib_all_pfx[2]);

                for (int g = 0; g < 4; g++) begin
                    p = in_pfx_in[g];
                    for (int i = 0; i < 4; i++) begin
                        at = g * 4 + i;
                        if (instruction_start[at]) p = 1'b1;
                        in_pfx_at[at]          = p;
                        byte_marks[at].start   = instruction_start[at];
                        byte_marks[at].last    = raw_last[at];
                        byte_marks[at].opcode  = p && !byte_is_prefix[at];
                        p                      = p && byte_is_prefix[at];
                    end
                end

                if ((!stp_in[4] || exit.valid) && in_pfx_at[15] && byte_is_prefix[15]) begin
                    exit.begun = 1'b1;
                    if (!stp_in[4]) exit.valid = 1'b1;
                end
                if (!entry.stop && stop_dunk)  byte_marks[stop_at].unknown    = 1'b1;
                if (!entry.stop && stop_dover) byte_marks[stop_at].overlength = 1'b1;
            end

`ifndef SYNTHESIS
            // Simulation-only bit-exact equivalence check against serial reference chain.
            always_comb begin : check_csel16_equiv
                instruction_byte_mark_t [15:0] ref_marks;
                logic [5:0]                    ref_mto;
                fetch_ild_carry_t              ref_exit;
                logic [15:0]                   ref_mv, ref_istart, ref_ipfx_at;
                logic                          ref_run, ref_stp, ref_ipfx, ref_dunk, ref_dover;
                logic [4:0]                    ref_dfirst;
                ref_marks   = '0;
                ref_istart  = '0;
                ref_mto     = {2'd0, start_offset};
                ref_exit    = '0;
                ref_mv      = entry.valid ? entry.move : 16'd1;
                ref_run     = 1'b0;
                ref_stp     = !start_valid;
                ref_dfirst  = 5'd0;
                ref_dunk    = 1'b0;
                ref_dover   = 1'b0;
                ref_ipfx    = entry.valid && entry.begun;
                ref_ipfx_at = '0;
                for (int at = 0; at < 16; at++) begin
                    if (6'(at) == {2'd0, start_offset}) ref_run = 1'b1;
                    if (ref_run && !ref_stp) begin
                        if (ref_mv[0]) begin
                            if (position_available[at] == 5'd0) begin
                                ref_stp = 1'b1;
                                ref_mto = 6'(at);
                            end else if (position_over[at]) begin
                                ref_istart[at] = 1'b1;
                                ref_dfirst     = 5'(at);
                                ref_dover      = 1'b1;
                                ref_exit.stop  = 1'b1;
                                ref_marks[at].last = 1'b1;
                                ref_mto        = 6'(at) + 6'd1;
                                ref_stp        = 1'b1;
                            end else if (position_diagnosable[at]) begin
                                ref_istart[at] = 1'b1;
                                ref_dfirst     = 5'(at);
                                ref_dunk       = 1'b1;
                                ref_exit.stop  = 1'b1;
                                if (6'(at) + position_opcode_end[at] <= 6'd16)
                                    ref_marks[5'(6'(at) + position_opcode_end[at] - 6'd1)].last = 1'b1;
                                else begin
                                    ref_exit.move  = 16'd1 << (6'(at) + position_opcode_end[at] - 6'd16);
                                    ref_exit.valid = 1'b1;
                                end
                                ref_mto = 6'(at) + position_opcode_end[at] > 6'd16 ?
                                    6'd16 : 6'(at) + position_opcode_end[at];
                                ref_stp = 1'b1;
                            end else if (!position_usable[at]) begin
                                ref_stp = 1'b1;
                                ref_mto = 6'(at);
                            end else begin
                                ref_istart[at]     = 1'b1;
                                ref_mv             = position_load[at];
                                ref_marks[at].last = ref_mv[0];
                            end
                        end else begin
                            ref_mv             = {1'b0, ref_mv[15:1]};
                            ref_marks[at].last = ref_mv[0];
                            if (entry.stop && ref_mv[0]) begin
                                ref_exit.stop = 1'b1;
                                ref_mto       = 6'(at) + 6'd1;
                                ref_stp       = 1'b1;
                            end
                        end
                    end
                    ref_marks[at].start = ref_istart[at];
                    if (ref_istart[at]) ref_ipfx = 1'b1;
                    ref_ipfx_at[at] = ref_ipfx;
                    if (ref_ipfx && !byte_is_prefix[at]) ref_marks[at].opcode = 1'b1;
                    ref_ipfx = ref_ipfx && byte_is_prefix[at];
                end
                if (!ref_stp) begin
                    ref_mto        = 6'd16;
                    ref_exit.move  = ref_mv;
                    ref_exit.valid = !ref_mv[0];
                    ref_exit.stop  = entry.stop;
                end
                if ((!ref_stp || ref_exit.valid) && ref_ipfx_at[15] && byte_is_prefix[15]) begin
                    ref_exit.begun = 1'b1;
                    if (!ref_stp) ref_exit.valid = 1'b1;
                end
                if (ref_dunk)  ref_marks[ref_dfirst].unknown    = 1'b1;
                if (ref_dover) ref_marks[ref_dfirst].overlength = 1'b1;
                if (start_valid) begin
                    assert final (byte_marks === ref_marks && marked_to === ref_mto && exit === ref_exit)
                        else $fatal(1, "ild_chain 4-nibble carry-select diverged from serial reference: off=%0d entry=%h mto=%0d/%0d exit=%h/%h",
                                    start_offset, entry, marked_to, ref_mto, exit, ref_exit);
                end
            end
`endif
        end else begin : gen_ripple
            logic [15:0] instruction_start;

            // 13L: propagate one-hot move# across predecoded positions and form byte marks.
            // Track prefix-run state (`in_pfx`) in a 1-bit recurrence alongside `move` instead
            // of a 16x16 `span_all_pfx` matrix.
            always_comb begin
                logic [15:0] move;
                logic running, stopped, starts_here, in_pfx;
                logic [4:0] diagnostic_first;
                logic diagnostic_unknown, diagnostic_over;
                logic [SCAN_BYTES-1:0] in_pfx_at;
                byte_marks = '0;
                instruction_start = '0;
                marked_to = {2'd0, start_offset};
                exit = '0;
                move = entry.valid ? entry.move : 16'd1;
                running = 1'b0;
                stopped = !start_valid;
                starts_here = 1'b0;
                diagnostic_first = 0;
                diagnostic_unknown = 0;
                diagnostic_over = 0;
                in_pfx = entry.valid && entry.begun;
                in_pfx_at = '0;
                for (int at = 0; at < SCAN_BYTES; at++) begin
                    if (6'(at) == {2'd0, start_offset}) running = 1'b1;
                    if (running && !stopped) begin
                        starts_here = move[0];
                        if (starts_here) begin
                            if (position_available[at] == 5'd0) begin
                                stopped = 1'b1;
                                marked_to = 6'(at);
                            end else if (position_over[at]) begin
                                instruction_start[at] = 1'b1;
                                diagnostic_first = 5'(at);
                                diagnostic_over = 1'b1;
                                exit.stop = 1'b1;
                                byte_marks[at].last = 1'b1;
                                marked_to = 6'(at) + 6'd1;
                                stopped = 1'b1;
                            end else if (position_diagnosable[at]) begin
                                instruction_start[at] = 1'b1;
                                diagnostic_first = 5'(at);
                                diagnostic_unknown = 1'b1;
                                exit.stop = 1'b1;
                                if (6'(at) + position_opcode_end[at] <= 6'(SCAN_BYTES))
                                    byte_marks[5'(6'(at) + position_opcode_end[at] - 6'd1)].last = 1'b1;
                                else begin
                                    exit.move = 16'd1 << (6'(at) + position_opcode_end[at] - 6'(SCAN_BYTES));
                                    exit.valid = 1'b1;
                                end
                                marked_to = 6'(at) + position_opcode_end[at] > 6'(SCAN_BYTES) ?
                                    6'(SCAN_BYTES) : 6'(at) + position_opcode_end[at];
                                stopped = 1'b1;
                            end else if (!position_usable[at]) begin
                                stopped = 1'b1;
                                marked_to = 6'(at);
                            end else begin
                                instruction_start[at] = 1'b1;
                                move = position_load[at];
                                byte_marks[at].last = move[0];
                            end
                        end else begin
                            move = {1'b0, move[15:1]};
                            byte_marks[at].last = move[0];
                            if (entry.stop && move[0]) begin
                                exit.stop = 1'b1;
                                marked_to = 6'(at) + 6'd1;
                                stopped = 1'b1;
                            end
                        end
                    end
                    byte_marks[at].start = instruction_start[at];
                    if (instruction_start[at]) in_pfx = 1'b1;
                    in_pfx_at[at] = in_pfx;
                    if (in_pfx && !byte_is_prefix[at]) byte_marks[at].opcode = 1'b1;
                    in_pfx = in_pfx && byte_is_prefix[at];
                end
                if (!stopped) begin
                    marked_to = 6'(SCAN_BYTES);
                    exit.move = move;
                    exit.valid = !move[0];
                    exit.stop = entry.stop;
                end
                if ((!stopped || exit.valid) && in_pfx_at[SCAN_BYTES - 1] && byte_is_prefix[SCAN_BYTES - 1]) begin
                    exit.begun = 1'b1;
                    if (!stopped) exit.valid = 1'b1;
                end
                if (diagnostic_unknown) byte_marks[diagnostic_first].unknown = 1'b1;
                if (diagnostic_over) byte_marks[diagnostic_first].overlength = 1'b1;
            end
        end
    endgenerate
endmodule
