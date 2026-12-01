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
    parameter bit HAS_CS_BASE_P16 = 0,
    parameter bit HAS_PREDECODE = 0
) (
    input  logic clk,
    input  logic reset_n,
    input  logic init_valid,
    input  logic redirect_valid,
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_base_p16_in = 32'd0,
    input  logic code32,
    input  logic a20_enable,
    input  fetch_state_t state_view,
    input  logic response_valid,
    input  logic [31:0] response_id,
    input  logic [127:0] response_data,
    input  ild_byte_pre_t [15:0] response_pre = '0,
    output logic mark_busy,
    output fetch_mark_result_t result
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
        count_of = '0;
        for (int line = 0; line < LINES; line++)
            if (select[line]) count_of |= lines[line].count;
    endfunction

    function automatic logic [31:0] id_of(input fetch_line_t [LINES-1:0] lines,
                                         input logic [LINES-1:0] select);
        id_of = '0;
        for (int line = 0; line < LINES; line++)
            if (select[line]) id_of |= lines[line].id;
    endfunction

    // 13H: 2-LUT-level 32-bit equality avoids 4-stage CARRY8 comparator chains.
    function automatic logic eq32_no_carry(input logic [31:0] a, input logic [31:0] b);
        logic [10:0] eq_s;
        eq_s[0]  = (a[2:0]   == b[2:0]);
        eq_s[1]  = (a[5:3]   == b[5:3]);
        eq_s[2]  = (a[8:6]   == b[8:6]);
        eq_s[3]  = (a[11:9]  == b[11:9]);
        eq_s[4]  = (a[14:12] == b[14:12]);
        eq_s[5]  = (a[17:15] == b[17:15]);
        eq_s[6]  = (a[20:18] == b[20:18]);
        eq_s[7]  = (a[23:21] == b[23:21]);
        eq_s[8]  = (a[26:24] == b[26:24]);
        eq_s[9]  = (a[29:27] == b[29:27]);
        eq_s[10] = (a[31:30] == b[31:30]);
        return (&eq_s[5:0]) && (&eq_s[10:6]);
    endfunction

    function automatic logic still_holds(input fetch_line_t [LINES-1:0] lines,
                                        input logic [LINES-1:0] select,
                                        input logic [31:0] identity);
        still_holds = 0;
        for (int line = 0; line < LINES; line++)
            if (select[line] && lines[line].valid && eq32_no_carry(lines[line].id, identity))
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
    logic target_ready, choose_target, capture;
    logic owner_live, next_live, scan_valid, terminal, finish, handoff, handoff_slot, target_handoff_slot;
    logic [31:0] following_pc, handoff_pc, handoff_next_base;
    instruction_byte_mark_t [15:0] raw_block_marks, block_marks;
    logic [15:0] block_mask;

    // 13: overlay same-edge cache fill response onto registered ISB lines for capture.
    always_comb begin
        byte_view = state_view;
        if (response_valid) begin
            for (int line = 0; line < LINES; line++) begin
                if (state_view.lines[line].pending && state_view.lines[line].id == response_id) begin
                    byte_view.lines[line].valid = 1;
                    byte_view.lines[line].data = response_data;
                    byte_view.lines[line].pre = eff_response_pre;
                    byte_view.lines[line].count = 16;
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
    // 13H: compute raw linear address of the next 16-byte block in a single 28-bit increment
    // instead of 3 serial 32-bit adders (`cs_base + mask(pc) -> pc + 16 - lin[3:0] -> cs_base + succ`),
    // handling 16-bit `0xffff -> 0x0000` IP wrap and arbitrary byte-aligned `cs_base` identically.
    function automatic logic [31:0] fast_succ_raw_lin(
        input logic [31:0] pc,
        input logic [31:0] base,
        input logic [31:0] cur_raw_lin,
        input logic        is_code32
    );
        logic wraps16;
        logic [27:0] wrap_hi;
        wraps16 = !is_code32 && (pc[15:4] == 12'hfff) && (pc[3:0] >= cur_raw_lin[3:0]);
        wrap_hi = (base[3:0] == 4'd0) ? base[31:4] : (base[31:4] + 28'd1);
        return {wraps16 ? wrap_hi : (cur_raw_lin[31:4] + 28'd1), 4'b0000};
    endfunction

    // 13H: single-adder parallel successor from `base_p16 = base + 16` so `mark_carry_raw_lin`
    // and `active_next_raw` never chain a second CARRY8 tree behind `raw_linear_of`.
    function automatic logic [31:0] fast_succ_from_pc(
        input logic [31:0] pc,
        input logic [31:0] base,
        input logic [31:0] base_p16,
        input logic        is_code32
    );
        logic [3:0] low4;
        logic wraps16;
        logic [27:0] wrap_hi;
        logic [31:0] seq_next;
        low4     = base[3:0] + pc[3:0];
        wraps16  = !is_code32 && (pc[15:4] == 12'hfff) && (pc[3:0] >= low4);
        wrap_hi  = (base[3:0] == 4'd0) ? base[31:4] : base_p16[31:4];
        seq_next = base_p16 + fetch_offset_mask(pc, is_code32);
        return {wraps16 ? wrap_hi : seq_next[31:4], 4'b0000};
    endfunction

    logic [31:0] cs_base_p16;
    (* extract_reset = "no" *) logic [31:0] res_raw_lin_q, res_carry_raw_lin_q;
    assign cs_base_p16 = HAS_CS_BASE_P16 ? cs_base_p16_in : (cs_base + 32'd16);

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
                            byte_view.lines[line].id == result_q.block_id) begin
                        if (result_q.block_mask[target_linear[3:0]] &&
                                result_q.marks[target_linear[3:0]].start)
                            target_start_marked = 1;
                    end else if (byte_view.lines[line].marks[target_linear[3:0]].start)
                        target_start_marked = 1;
                end
        end
        assign target_ready = |target_sel && {1'b0, target_linear[3:0]} < count_of(byte_view.lines, target_sel);
        assign choose_target_pre = state_view.target_valid && target_ready &&
            (!target_start_marked || state_view.target_next_rescan) &&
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
    logic wait_carry_active;
    assign wait_carry_active = wait_carry_q && effective_mark_pc == wait_carry_pc_q &&
        seq_carry_sel == '0 && still_holds(byte_view.lines, wait_carry_sel_q, wait_carry_id_q);
    assign capture = !owner_q.valid && !pause_q && selection.valid &&
        (choose_target || ((!blocked_q || effective_mark_pc != blocked_pc_q) && !wait_carry_active));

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
            if (capture) begin
                owner_q <= selection;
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
endmodule


// Shen & Lipasti §7.3.1, Fig. 7.6; US5758116 Fig. 3A: ILD precedes
// semantic translation. Narrow implementation: one boundary from an aligned
// window. Used by independent IFU candidate ILDs and decoder validation;
// id_input_buffer steers stored byte marks instead of instantiating ILDs.
// No classifier or microcode dependency.
// Grammar is legacy x86 with 16-bit defaults; unknown escape forms stay unknown
// rather than guessing a boundary. Legality/privilege remain decoder concerns.
// The prefix run arrives as an input so that a caller decoding many positions
// of one block can classify each byte once instead of once per position.
module instruction_length_core
    import z86_pkg::*;
(
    input  logic [119:0]        bytes_in,
    input  logic [4:0]          available,
    input  prefixes_t           prefixes,
    output logic                known,
    output logic                complete,
    output logic                overlength,
    output logic [4:0]          length,
    output instruction_format_t format
);
    logic [7:0] opcode, modrm, sib;
    logic escaped, modrm_present, sib_present;
    logic [5:0] position, total;
    logic [2:0] immediate_bytes, displacement_bytes, operand_bytes;

    function automatic logic [7:0] byte_at(input logic [5:0] offset);
        return offset < 15 ? 8'(bytes_in >> (offset * 8)) : 8'd0;
    endfunction

    // 13: decode legacy x86 instruction boundary from aligned candidate bytes.
    always_comb begin
        known = prefixes.present;
        complete = 0;
        overlength = prefixes.overlength;
        position = {2'd0, prefixes.opcode_offset};
        opcode = byte_at(position);
        position = position + 6'd1;
        escaped = opcode == 8'h0f;
        operand_bytes = prefixes.operand32 ? 3'd4 : 3'd2;
        immediate_bytes = 0;
        displacement_bytes = 0;
        modrm_present = 0;
        sib_present = 0;
        modrm = 0;
        sib = 0;
        format = '0;
        if (escaped) begin
            opcode = byte_at(position);
            known = known && position < {1'b0, available};
            position = position + 6'd1;
            // Explicit legacy map. Unlisted/reserved encodings are not sized.
            if (opcode inside {8'h00, 8'h01, 8'h02, 8'h03,
                    8'h20, 8'h21, 8'h22, 8'h23, 8'h24, 8'h26,
                    8'ha3, 8'ha4, 8'ha5, 8'hab, 8'hac, 8'had, 8'haf,
                    8'hb0, 8'hb1, 8'hb2, 8'hb3, 8'hb4, 8'hb5, 8'hb6, 8'hb7,
                    8'hba, 8'hbb, 8'hbc, 8'hbd, 8'hbe, 8'hbf, 8'hc0, 8'hc1, 8'hc7} ||
                    opcode[7:4] inside {4'h4, 4'h9}) begin
                modrm_present = 1;
                if (opcode inside {8'ha4, 8'hac, 8'hba}) immediate_bytes = 1;
            end else if (opcode[7:4] == 4'h8) begin
                immediate_bytes = operand_bytes;
            end else if (!(opcode inside {8'h06, 8'h08, 8'h09, 8'h0b, 8'hff,
                    8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h35,
                    8'ha0, 8'ha1, 8'ha2, 8'ha8, 8'ha9, 8'haa} ||
                    opcode[7:3] == 5'b11001)) begin
                known = 0;
            end
        end else begin
            modrm_present = (opcode < 8'h40 && !opcode[2]) ||
                opcode[7:4] == 4'h8 || opcode[7:3] == 5'b11011 ||
                opcode inside {8'h62, 8'h63, 8'h69, 8'h6b, 8'hc0, 8'hc1,
                    8'hc4, 8'hc5, 8'hc6, 8'hc7, 8'hd0, 8'hd1, 8'hd2, 8'hd3,
                    8'hf6, 8'hf7, 8'hfe, 8'hff};
            if ((opcode < 8'h40 && opcode[2:0] == 4) ||
                    opcode[7:4] == 4'h7 || opcode[7:3] == 5'b10110 ||
                    opcode inside {8'h6a, 8'h6b, 8'h80, 8'h82, 8'h83, 8'ha8,
                        8'hc0, 8'hc1, 8'hc6, 8'hcd, 8'hd4, 8'hd5,
                        8'he0, 8'he1, 8'he2, 8'he3, 8'he4, 8'he5, 8'he6, 8'he7, 8'heb})
                immediate_bytes = 1;
            if ((opcode < 8'h40 && opcode[2:0] == 5) ||
                    opcode[7:3] == 5'b10111 ||
                    opcode inside {8'h68, 8'h69, 8'h81, 8'ha9, 8'hc7, 8'he8, 8'he9})
                immediate_bytes = operand_bytes;
            if (opcode inside {8'ha0, 8'ha1, 8'ha2, 8'ha3})
                immediate_bytes = prefixes.address32 ? 3'd4 : 3'd2;
            if (opcode inside {8'hc2, 8'hca}) immediate_bytes = 2;
            if (opcode == 8'hc8) immediate_bytes = 3;
            if (opcode inside {8'h9a, 8'hea}) immediate_bytes = operand_bytes + 3'd2;
        end
        format.opcode_end = position[4:0];
        if (modrm_present) begin
            modrm = byte_at(position);
            known = known && position < {1'b0, available};
            position = position + 6'd1;
            sib_present = prefixes.address32 && modrm[7:6] != 3 && modrm[2:0] == 4;
            if (sib_present) begin
                sib = byte_at(position);
                known = known && position < {1'b0, available};
                position = position + 6'd1;
            end
            if (modrm[7:6] == 1) displacement_bytes = 1;
            if (modrm[7:6] == 2) displacement_bytes = prefixes.address32 ? 3'd4 : 3'd2;
            if (modrm[7:6] == 0) begin
                if (!prefixes.address32 && modrm[2:0] == 6) displacement_bytes = 2;
                if (prefixes.address32 && (sib_present ? sib[2:0] == 5 : modrm[2:0] == 5))
                    displacement_bytes = 4;
            end
            if (!escaped && opcode inside {8'hf6, 8'hf7} && modrm[5:3] <= 1)
                immediate_bytes = opcode[0] ? operand_bytes : 3'd1;
        end
        total = position + {3'd0, displacement_bytes} + {3'd0, immediate_bytes};
        length = total > 15 ? 5'd15 : total[4:0];
        overlength = overlength || (known && total > 15) ||
            (prefixes.present && position > 15) ||
            (!prefixes.present && available == 15);
        complete = known && !overlength && total <= {1'b0, available};
        format.prefixes = prefixes;
        format.opcode = opcode;
        format.escaped = escaped;
        format.has_modrm = modrm_present;
        format.has_sib = sib_present;
        format.displacement_bytes = displacement_bytes;
        format.immediate_offset = 5'(position + {3'd0, displacement_bytes});
    end
endmodule

// One position, scanning its own prefix run. Decode validation and the
// decoder's own length checks use this; the block decoder below shares one
// prefix pre-decode across its sixteen positions and drives the core directly.
module instruction_length
    import z86_pkg::*;
(
    input  logic [119:0]        bytes_in,
    input  logic [4:0]          available,
    input  logic                dbit,
    output logic                known,
    output logic                complete,
    output logic                overlength,
    output logic [4:0]          length,
    output instruction_format_t format
);
    prefixes_t prefixes;
    always_comb begin
        prefixes = scan_prefixes(bytes_in, available);
        prefixes.operand32 = dbit ^ prefixes.operand32;
        prefixes.address32 = dbit ^ prefixes.address32;
    end
    instruction_length_core core (
        .bytes_in,
        .available,
        .prefixes,
        .known,
        .complete,
        .overlength,
        .length,
        .format
    );
endmodule

// One PLA (US5758116 Fig. 4): the length of a *raw* instruction — one that
// "either has no prefix bytes or has had its prefix bytes stripped off" —
// beginning at byte 0 of a four-byte window. Four bytes suffice because "the
// first four bytes of a raw instruction along with DBIT information determine
// the length of that instruction": the displacement and immediate bytes are
// sized by the opcode, ModR/M and SIB rather than read. Prefixes never reach
// here; the carry chain strips them and reports their effect as sticky flags.
//
// The published PLA sizes the instruction under DBIT's default operand and
// address sizes, and when a 66 or 67 prefix turns out to precede a matching
// length-varying opcode the fast chain aborts and a slow chain re-runs four
// bytes per clock. z86 emits the length under all four override combinations
// instead. That keeps the decode independent of the chain, which is what lets
// several of these run in parallel, and costs a four-way select at the cell
// rather than a multi-clock fallback. It is an authored divergence.
//
// `available` counts the real bytes from this position, which can exceed the
// four-byte decode window: the window decides the grammar, the count decides
// whether the instruction's remaining bytes have arrived.
module raw_length
    import z86_pkg::*;
(
    input  logic [31:0] bytes_in,        // four bytes from the first opcode byte
    input  logic [4:0]  available,       // real bytes from the first opcode byte
    input  logic        operand32,
    input  logic        address32,
    output logic [4:0]  length,          // raw instruction length, prefixes excluded
    output logic        known,
    output logic        complete,
    output logic [2:0]  opcode_end,
    output logic        has_modrm,
    output logic        recognized
);
    logic [7:0] first, second, third, fourth, opcode, modrm, sib;
    logic escaped, modrm_present, sib_present;
    logic [2:0] base_end, displacement_bytes, immediate_bytes, operand_bytes;
    logic [2:0] immediate_base;
    logic operand_immediate, operand_immediate_plus_two, address_immediate;
    logic [5:0] total;
    logic [4:0] fixed_end;

    assign first  = bytes_in[7:0];
    assign second = bytes_in[15:8];
    assign third  = bytes_in[23:16];
    assign fourth = bytes_in[31:24];
    assign escaped = first == 8'h0f;
    assign opcode = escaped ? second : first;
    assign base_end = escaped ? 3'd2 : 3'd1;
    assign modrm = escaped ? third : second;
    assign sib = escaped ? fourth : third;
    assign opcode_end = base_end;
    assign has_modrm = modrm_present;
    assign operand_bytes = operand32 ? 3'd4 : 3'd2;

    // 13: per-position length PLA for carry-chain ILD block.
    always_comb begin
        modrm_present = 0;
        recognized = 1;
        immediate_base = 0;
        operand_immediate = 0;
        operand_immediate_plus_two = 0;
        address_immediate = 0;
        if (escaped) begin
            if (opcode inside {8'h00, 8'h01, 8'h02, 8'h03,
                    8'h20, 8'h21, 8'h22, 8'h23, 8'h24, 8'h26,
                    8'ha3, 8'ha4, 8'ha5, 8'hab, 8'hac, 8'had, 8'haf,
                    8'hb0, 8'hb1, 8'hb2, 8'hb3, 8'hb4, 8'hb5, 8'hb6, 8'hb7,
                    8'hba, 8'hbb, 8'hbc, 8'hbd, 8'hbe, 8'hbf, 8'hc0, 8'hc1, 8'hc7} ||
                    opcode[7:4] inside {4'h4, 4'h9}) begin
                modrm_present = 1;
                if (opcode inside {8'ha4, 8'hac, 8'hba}) immediate_base = 1;
            end else if (opcode[7:4] == 4'h8) begin
                operand_immediate = 1;
            end else if (!(opcode inside {8'h06, 8'h08, 8'h09, 8'h0b, 8'hff,
                    8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h35,
                    8'ha0, 8'ha1, 8'ha2, 8'ha8, 8'ha9, 8'haa} ||
                    opcode[7:3] == 5'b11001)) begin
                recognized = 0;
            end
        end else begin
            modrm_present = (opcode < 8'h40 && !opcode[2]) ||
                opcode[7:4] == 4'h8 || opcode[7:3] == 5'b11011 ||
                opcode inside {8'h62, 8'h63, 8'h69, 8'h6b, 8'hc0, 8'hc1,
                    8'hc4, 8'hc5, 8'hc6, 8'hc7, 8'hd0, 8'hd1, 8'hd2, 8'hd3,
                    8'hf6, 8'hf7, 8'hfe, 8'hff};
            if ((opcode < 8'h40 && opcode[2:0] == 4) ||
                    opcode[7:4] == 4'h7 || opcode[7:3] == 5'b10110 ||
                    opcode inside {8'h6a, 8'h6b, 8'h80, 8'h82, 8'h83, 8'ha8,
                        8'hc0, 8'hc1, 8'hc6, 8'hcd, 8'hd4, 8'hd5,
                        8'he0, 8'he1, 8'he2, 8'he3, 8'he4, 8'he5, 8'he6, 8'he7, 8'heb})
                immediate_base = 1;
            if ((opcode < 8'h40 && opcode[2:0] == 5) ||
                    opcode[7:3] == 5'b10111 ||
                    opcode inside {8'h68, 8'h69, 8'h81, 8'ha9, 8'hc7, 8'he8, 8'he9})
                operand_immediate = 1;
            if (opcode inside {8'ha0, 8'ha1, 8'ha2, 8'ha3}) address_immediate = 1;
            if (opcode inside {8'hc2, 8'hca}) immediate_base = 2;
            if (opcode == 8'hc8) immediate_base = 3;
            if (opcode inside {8'h9a, 8'hea}) operand_immediate_plus_two = 1;
        end

        sib_present = modrm_present && address32 && modrm[7:6] != 3 && modrm[2:0] == 4;
        displacement_bytes = 0;
        if (modrm_present) begin
            if (modrm[7:6] == 1) displacement_bytes = 1;
            if (modrm[7:6] == 2) displacement_bytes = address32 ? 3'd4 : 3'd2;
            if (modrm[7:6] == 0) begin
                if (!address32 && modrm[2:0] == 6) displacement_bytes = 2;
                if (address32 && (sib_present ? sib[2:0] == 5 : modrm[2:0] == 5))
                    displacement_bytes = 4;
            end
        end
        immediate_bytes = immediate_base;
        if (operand_immediate) immediate_bytes = operand_bytes;
        if (address_immediate) immediate_bytes = address32 ? 3'd4 : 3'd2;
        if (operand_immediate_plus_two) immediate_bytes = operand_bytes + 3'd2;
        if (!escaped && opcode inside {8'hf6, 8'hf7} && modrm[5:3] <= 1)
            immediate_bytes = opcode[0] ? operand_bytes : 3'd1;

        fixed_end = {2'd0, base_end} + 5'(modrm_present) + 5'(sib_present) +
            {2'd0, displacement_bytes};
        total = {1'b0, fixed_end} + {3'd0, immediate_bytes};
        length = total > 6'd15 ? 5'd15 : total[4:0];
        // Every byte the grammar had to read must be inside the window.
        known = recognized &&
            {2'd0, base_end} + 5'(modrm_present) + 5'(sib_present) <= available;
        complete = known && total <= {1'b0, available};
    end
endmodule

// Stage-13H per-position predecoder (US5758116 Figs. 3A, 4): consumes 7-bit
// fill-time L1I byte predecode (`view_pre`), builds compact 13-bit per-byte
// raw-instruction descriptors once per window byte, and selects one 13-bit
// descriptor per candidate start after prefix stripping (replacing 16 copies of
// the 256-entry 1-byte/0F opcode tables and 16x 32-bit 15:1 opcode muxes).
module ild_predecode
    import z86_pkg::*;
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
module ild_chain
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int SCAN_BYTES = 16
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
endmodule

// Combinational wrapper composing ild_predecode + ild_chain for unit/reference
// harnesses (tb_ild_block, tb_instruction_buffer, tb_decode_interface).
module ild_block
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter int SCAN_BYTES = 16
)
(
    input  logic [255:0]                  view,
    input  logic [5:0]                    view_count,
    input  logic [3:0]                    start_offset,
    input  logic                          start_valid,
    input  logic                          dbit,
    input  fetch_ild_carry_t              entry,
    output instruction_byte_mark_t [15:0] byte_marks,
    output logic [5:0]                    marked_to,
    output fetch_ild_carry_t              exit
);
    logic [SCAN_BYTES-1:0] byte_is_prefix_lo;
    logic [4:0]            position_available[SCAN_BYTES];
    logic [SCAN_BYTES-1:0] position_usable, position_diagnosable, position_over;
    logic [5:0]            position_opcode_end[SCAN_BYTES];
    logic [15:0]           position_load[SCAN_BYTES];
    ild_byte_pre_t [31:0]  view_pre;
    assign view_pre = {ild_predecode_line(view[255:128]), ild_predecode_line(view[127:0])};

    ild_predecode #(.SCAN_BYTES(SCAN_BYTES)) predecode (
        .view,
        .view_pre,
        .view_count,
        .dbit,
        .byte_is_prefix_lo,
        .position_available,
        .position_usable,
        .position_diagnosable,
        .position_over,
        .position_opcode_end,
        .position_load
    );
    ild_chain #(.SCAN_BYTES(SCAN_BYTES)) chain (
        .start_offset,
        .start_valid,
        .entry,
        .byte_is_prefix(byte_is_prefix_lo),
        .position_available,
        .position_usable,
        .position_diagnosable,
        .position_over,
        .position_opcode_end,
        .position_load,
        .byte_marks,
        .marked_to,
        .exit
    );
endmodule
