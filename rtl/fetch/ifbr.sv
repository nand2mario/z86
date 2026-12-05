// IFU instruction buffer and rotator: US5721855 Fig. 4 IFBR 470, stage 14
// (Shen & Lipasti §7.3.3/Figs. 7.6, 7.10;
// US5630083 Figs. 8–10): rotate resident bytes and their registered ILD
// marks into the instruction buffer. No extra byte-copy register is inserted.
module ifbr
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter bit HAS_ALT_PC        = 1'b0,
    parameter bit HAS_PARALLEL_PCS  = 1'b0,
    parameter bit HAS_CS_BASE_ROT   = 1'b0,
    parameter bit ALL_LINES_FULL16  = 1'b0,
    parameter bit REDIRECT_USES_SEL = 1'b0
) (
    input  fetch_state_t state_view,             // Registered ISB bytes, ILD marks and captured BTB records.
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_base_rot = 32'd0,
    input  logic [31:0] cs_base_p16,
    input  logic        code32,
    input  logic        a20_enable,
    input  logic        init_valid,
    input  logic        redirect_valid,          // Correction edge may invalidate the old mark grammar.
    input  logic [31:0] redirect_pc,
    input  logic        prepared_target_select,  // ID/BAC selects a line already prepared by IFU.
    input  logic [31:0] prepared_target_pc,
    input  logic        retain_blocks,           // Same-CS correction may reuse resident bytes.
    input  logic        return_pin_refresh = 1'b0,
    input  logic        return_pin_defer = 1'b0,
    input  logic        return_pin_valid = 1'b0,
    input  logic [31:0] return_pin_pc = 32'd0,
    input  logic        alt_select = 1'b0,       // Late hold_sequential mux after parallel PC block resolution.
    input  logic [31:0] alt_pc = 32'd0,
    input  logic        alt_redirect_valid = 1'b0,
    input  logic        adv_select = 1'b0,       // Late ID advance_cursor_valid mux (off 6 CARRY8s).
    input  logic [31:0] adv_pc = 32'd0,
    input  logic        adv_redirect_valid = 1'b0,
    output marked_instruction_window_t marked_window // Rotated bytes, marks and two BTB block records.
);
    localparam int LINES = FETCH_LINES;
    localparam int SLOT_BITS = (LINES > 1) ? $clog2(LINES) : 1;
    // Stage 14 rotates registered bytes and marks. A registered ID/BAC
    // decision may select the target that the BTB already prepared in the
    // ISB (C7 §7.3.3.2); backend corrections enter through the
    // stage-11 PC register instead. ID steers its own captured window
    // (US5630083 Figs. 8-9; US5721855 Fig. 5).
    // When HAS_ALT_PC=1, resolve the 6-CARRY8 block-address matches for the
    // sequential/BAC PC and `alt_pc` (`hold_target`) in parallel so late
    // `alt_select` (`prefetch_rotate_select`) only drives a 2:1 mux on the
    // resolved block indices instead of sitting ahead of 6 chained CARRY8s.
    typedef struct packed {
        logic [31:0]          pc;
        logic [31:0]          linear_head;
        logic [31:0]          linear_next;
        logic [3:0]           shift_amt;
        logic                 wrap16;
        logic                 low_carry;
        logic                 hit_h0;
        logic [SLOT_BITS-1:0] idx_h0;
        logic                 hit_h1;
        logic [SLOT_BITS-1:0] idx_h1;
        logic                 hit_next;
        logic [SLOT_BITS-1:0] idx_next;
        logic [LINES-1:0]     align_match;
        logic                 align_self_only;
        logic                 align_last15;
        logic [LINES-1:0]     target_match;
        logic                 target_self_only;
        logic                 target_last15;
        logic                 target_start;
        logic [1:0]           target_epoch;
    } pc_resolve_t;

    logic [31:0] eff_cs_base_p16;
    assign eff_cs_base_p16 = cs_base_p16;

    logic                 hit_w0, hit_w1;
    logic [SLOT_BITS-1:0] idx_w0, idx_w1;
    // 14: resolve CS-base 16-bit wrap blocks once (shared across candidates and rotator).
    always_comb begin : resolve_wrap_blocks
        logic [31:0] addr_w0, addr_w1;
        addr_w0 = a20({cs_base[31:4], 4'b0000}, a20_enable);
        addr_w1 = a20({eff_cs_base_p16[31:4], 4'b0000}, a20_enable);
        hit_w0 = 1'b0; idx_w0 = '0;
        hit_w1 = 1'b0; idx_w1 = '0;
        for (int line = 0; line < LINES; line++) begin
            if (state_view.lines[line].valid) begin
                if (state_view.lines[line].base[31:4] == addr_w0[31:4]) begin
                    hit_w0 = 1'b1; idx_w0 = SLOT_BITS'(line);
                end
                if (state_view.lines[line].base[31:4] == addr_w1[31:4]) begin
                    hit_w1 = 1'b1; idx_w1 = SLOT_BITS'(line);
                end
            end
        end
    end

    localparam int CANDS = HAS_PARALLEL_PCS ? 3 : (HAS_ALT_PC ? 2 : 1);
    logic [31:0] cand_pc[CANDS];
    pc_resolve_t cand_res[CANDS], sel_res;
    if (HAS_PARALLEL_PCS) begin : gen_parallel_pcs
        assign cand_pc[0] = state_view.pc;
        assign cand_pc[1] = adv_pc;
        assign cand_pc[2] = alt_pc;
    end else begin : gen_legacy_pcs
        assign cand_pc[0] = prepared_target_select ? prepared_target_pc : state_view.pc;
        if (HAS_ALT_PC) begin : gen_alt_pc
            assign cand_pc[1] = alt_pc;
        end
    end
    for (genvar c = 0; c < CANDS; c++) begin : resolve_candidates
        // 14: resolve covering block indices and mark-boundary match in parallel per PC candidate.
        always_comb begin : resolve_one_pc
            pc_resolve_t r;
            logic [31:0] linear_head_p16, addr_h0, addr_h1, offset_masked;
            logic [4:0]  low_sum;
            logic        wraps16_next;
            r = '0;
            r.pc            = cand_pc[c];
            offset_masked   = fetch_offset_mask(cand_pc[c], code32);
            r.linear_head   = cs_base + offset_masked;
            linear_head_p16 = eff_cs_base_p16 + offset_masked;
            r.linear_next   = fast_succ_linear(cand_pc[c], cs_base, eff_cs_base_p16,
                                               r.linear_head, linear_head_p16, code32);
            r.shift_amt     = r.linear_head[3:0];
            low_sum         = {1'b0, cs_base[3:0]} + {1'b0, cand_pc[c][3:0]};
            r.low_carry     = low_sum[4];
            r.wrap16        = !code32 && (cand_pc[c][15:4] == 12'hfff);
            wraps16_next    = r.wrap16 && (cand_pc[c][3:0] >= r.linear_head[3:0]);
            addr_h0         = a20({r.linear_head[31:4], 4'b0000}, a20_enable);
            addr_h1         = a20({linear_head_p16[31:4], 4'b0000}, a20_enable);
            for (int line = 0; line < LINES; line++) begin
                if (state_view.lines[line].valid) begin
                    if (state_view.lines[line].base[31:4] == addr_h0[31:4]) begin
                        r.hit_h0 = 1'b1;
                        r.idx_h0 = SLOT_BITS'(line);
                        r.align_match[line] = 1'b1;
                        r.align_self_only   = state_view.lines[line].marks_self_only;
                        r.align_last15      = state_view.lines[line].marks[15].last;
                        if (state_view.lines[line].marks[r.shift_amt].start) begin
                            r.target_start      = 1'b1;
                            r.target_epoch      = state_view.lines[line].mark_epoch;
                            r.target_self_only  = state_view.lines[line].marks_self_only;
                            r.target_last15     = state_view.lines[line].marks[15].last;
                            r.target_match[line]= 1'b1;
                        end
                    end
                    if (state_view.lines[line].base[31:4] == addr_h1[31:4]) begin
                        r.hit_h1 = 1'b1;
                        r.idx_h1 = SLOT_BITS'(line);
                    end
                end
            end
            r.hit_next = wraps16_next ? ((cs_base[3:0] == 4'd0) ? hit_w0 : hit_w1) : r.hit_h1;
            r.idx_next = wraps16_next ? ((cs_base[3:0] == 4'd0) ? idx_w0 : idx_w1) : r.idx_h1;
            cand_res[c] = r;
        end
    end

    logic use_alt, eff_redirect_valid;
    assign use_alt = HAS_ALT_PC && alt_select;
    // 14: select pre-resolved PC candidate using late BAC/ID/hold controls (off 6 CARRY8s).
    if (HAS_PARALLEL_PCS) begin : gen_parallel_pc_sel
        always_comb begin : select_resolved_pc
            if (alt_select) begin
                sel_res            = cand_res[2];
                eff_redirect_valid = alt_redirect_valid;
            end else if (adv_select) begin
                sel_res            = cand_res[1];
                eff_redirect_valid = adv_redirect_valid;
            end else begin
                sel_res            = cand_res[0];
                eff_redirect_valid = 1'b0;
            end
        end
    end else begin : gen_legacy_pc_sel
        always_comb begin : select_resolved_pc
            eff_redirect_valid = use_alt ? alt_redirect_valid : redirect_valid;
            sel_res            = use_alt ? cand_res[CANDS-1] : cand_res[0];
        end
    end

    logic [31:0] align_pc;
    logic [31:0] pc;
    logic [127:0] bytes_out;
    logic [4:0] available;
    assign align_pc = sel_res.pc;
    assign pc = align_pc;

    logic [LINES-1:0] line_valid;
    logic [31:0] line_base[LINES];
    logic [4:0] line_count[LINES];
    localparam int MARK_BITS = $bits(instruction_byte_mark_t);
    localparam int BYTE_BITS = 8 + MARK_BITS;
    logic [16 * BYTE_BITS - 1:0] line_payload[LINES], rotated_payload;
    logic [1:0] rotation_mark_epoch;
    logic rotation_marks_valid;
    logic [LINES-1:0] rotation_line_marks_ok;
    // 14: verify whether redirect target already starts on a marked boundary and
    // enforce boundary continuity (`head.marks[15].last == next.marks[0].start`)
    // across 16-byte line pairs so stale/offset-0 continuation marks can never
    // corrupt a split instruction crossing byte 15 -> byte 0.
    always_comb begin : resolve_mark_validity
        logic [31:0] target_address;
        logic target_self_only, align_self_only, target_last15, align_last15, head_last15, skip_wrap_chk;
        logic [LINES-1:0] target_match_line, align_match_line;
        target_address = 32'd0;
        align_match_line = sel_res.align_match;
        align_self_only  = sel_res.align_self_only;
        align_last15     = sel_res.align_last15;
        rotation_mark_epoch = state_view.mark_epoch;
        rotation_marks_valid = !eff_redirect_valid;
        target_self_only = 1'b0;
        target_last15    = 1'b0;
        target_match_line = '0;
        if (HAS_ALT_PC || REDIRECT_USES_SEL) begin
            if (eff_redirect_valid && sel_res.target_start) begin
                rotation_mark_epoch  = sel_res.target_epoch;
                rotation_marks_valid = 1'b1;
                target_self_only     = sel_res.target_self_only;
                target_last15        = sel_res.target_last15;
                target_match_line    = sel_res.target_match;
            end
        end else begin
            target_address = a20(cs_base + fetch_offset_mask(redirect_pc, code32), a20_enable);
            if (redirect_valid)
                for (int line = 0; line < LINES; line++)
                    if (state_view.lines[line].valid && state_view.lines[line].base[31:4] == target_address[31:4] &&
                            state_view.lines[line].marks[target_address[3:0]].start) begin
                        rotation_mark_epoch = state_view.lines[line].mark_epoch;
                        rotation_marks_valid = 1'b1;
                        target_self_only = state_view.lines[line].marks_self_only;
                        target_last15    = state_view.lines[line].marks[15].last;
                        target_match_line[line] = 1'b1;
                    end
        end
        head_last15   = eff_redirect_valid ? target_last15 : align_last15;
        skip_wrap_chk = sel_res.wrap16 && (cs_base[3:0] != 4'd0);
        for (int line = 0; line < LINES; line++) begin
            logic cont_boundary_ok;
            cont_boundary_ok = skip_wrap_chk ||
                ((state_view.lines[line].marks[0].start == head_last15) &&
                 (head_last15 || !state_view.lines[line].marks_cached));
            rotation_line_marks_ok[line] = rotation_marks_valid &&
                (state_view.lines[line].mark_epoch == rotation_mark_epoch) &&
                (!eff_redirect_valid ?
                    (align_match_line[line] || (!align_self_only && !state_view.lines[line].marks_self_only && state_view.lines[line].marks_from_zero && cont_boundary_ok)) :
                    (target_match_line[line] || (!target_self_only && !state_view.lines[line].marks_self_only && state_view.lines[line].marks_from_zero && cont_boundary_ok)));
        end
    end
    for (genvar line = 0; line < LINES; line++) begin : rotator_inputs
        assign line_valid[line] = state_view.lines[line].valid;
        assign line_base[line] = state_view.lines[line].base;
        assign line_count[line] = state_view.lines[line].valid ? 5'd16 : 5'd0;
        for (genvar byte_index = 0; byte_index < 16; byte_index++) begin : marked_bytes
            assign line_payload[line][byte_index * BYTE_BITS +: BYTE_BITS] =
                {state_view.lines[line].data[byte_index * 8 +: 8],
                 rotation_line_marks_ok[line] ?
                    state_view.lines[line].marks[byte_index] : instruction_byte_mark_t'('0)};
        end
    end
    logic [127:0] rotated_bytes;
    logic [4:0] rotated_available;
    logic window_blind;
    instruction_rotator #(
        .SLOTS(LINES),
        .BYTE_BITS(BYTE_BITS),
        .USE_PRE_RESOLVED(1'b1),
        .ALL_LINES_FULL16(ALL_LINES_FULL16)
    ) rotator (
        .pc(align_pc),
        .cs_base(HAS_CS_BASE_ROT ? cs_base_rot : cs_base),
        .code32,
        .a20_enable,
        .buffer_valid(line_valid),
        .buffer_address(line_base),
        .buffer_data(line_payload),
        .buffer_count(line_count),
        .pre_shift_amt(sel_res.shift_amt),
        .pre_wrap16(sel_res.wrap16),
        .pre_low_carry(sel_res.low_carry),
        .pre_hits({hit_w1, hit_w0, sel_res.hit_h1, sel_res.hit_h0}),
        .pre_idxs({idx_w1, idx_w0, sel_res.idx_h1, sel_res.idx_h0}),
        .bytes_out(rotated_payload),
        .available(rotated_available)
    );
    // An event or far redirect changes CS.base on this edge, so the lines'
    // logical mapping is not yet known here. Publish an empty window rather
    // than let ID extend a prefix rotated under the old base.
    assign window_blind = init_valid || (eff_redirect_valid && !retain_blocks);
    assign bytes_out = window_blind ? 128'd0 : rotated_bytes;
    assign available = window_blind ? 5'd0 : rotated_available;

    // 14: unpack rotated marks/faults and attach stage-12 BTB block predictions
    // using the already-resolved block indices (zero duplicate 32-bit adders/compares).
    always_comb begin : build_marked_window
        logic        pf_h0, pf_h1, pf_w0, pf_w1;
        logic [3:0]  err_h0, err_h1, err_w0, err_w1;
        marked_window = '0;
        marked_window.pc = align_pc;
        marked_window.count = available;
        marked_window.bytes = bytes_out;

        pf_h0  = (!window_blind && sel_res.hit_h0) ? state_view.lines[sel_res.idx_h0].page_fault : 1'b0;
        err_h0 = (!window_blind && sel_res.hit_h0) ? state_view.lines[sel_res.idx_h0].pf_error   : 4'd0;
        pf_h1  = (!window_blind && sel_res.hit_h1) ? state_view.lines[sel_res.idx_h1].page_fault : 1'b0;
        err_h1 = (!window_blind && sel_res.hit_h1) ? state_view.lines[sel_res.idx_h1].pf_error   : 4'd0;
        pf_w0  = (!window_blind && hit_w0)         ? state_view.lines[idx_w0].page_fault         : 1'b0;
        err_w0 = (!window_blind && hit_w0)         ? state_view.lines[idx_w0].pf_error           : 4'd0;
        pf_w1  = (!window_blind && hit_w1)         ? state_view.lines[idx_w1].page_fault         : 1'b0;
        err_w1 = (!window_blind && hit_w1)         ? state_view.lines[idx_w1].pf_error           : 4'd0;

        if (!window_blind) begin
            if (sel_res.hit_h0 &&
                    btb_result_covers(state_view.lines[sel_res.idx_h0].prediction, sel_res.linear_head)) begin
                marked_window.predictions[0] = btb_slice_for_pc(
                    state_view.lines[sel_res.idx_h0].prediction, sel_res.linear_head);
                if (eff_redirect_valid && marked_window.predictions[0].kind == 2'b01) begin
                    if (return_pin_refresh) begin
                        marked_window.predictions[0].taken = return_pin_valid;
                        marked_window.predictions[0].target = return_pin_pc;
                        marked_window.predictions[0].rsb_spec_applied = 1'b0;
                    end else if (return_pin_defer) begin
                        marked_window.predictions[0].taken = 1'b0;
                        marked_window.predictions[0].rsb_spec_applied = 1'b0;
                    end else begin
                        marked_window.predictions[0].valid = 1'b0;
                    end
                end
            end
            if (sel_res.hit_next &&
                    btb_result_covers(state_view.lines[sel_res.idx_next].prediction, sel_res.linear_next)) begin
                marked_window.predictions[1] = btb_slice_for_pc(
                    state_view.lines[sel_res.idx_next].prediction, sel_res.linear_next);
                if (eff_redirect_valid && marked_window.predictions[1].kind == 2'b01) begin
                    if (return_pin_refresh) begin
                        marked_window.predictions[1].taken = return_pin_valid;
                        marked_window.predictions[1].target = return_pin_pc;
                        marked_window.predictions[1].rsb_spec_applied = 1'b0;
                    end else if (return_pin_defer) begin
                        marked_window.predictions[1].taken = 1'b0;
                        marked_window.predictions[1].rsb_spec_applied = 1'b0;
                    end else begin
                        marked_window.predictions[1].valid = 1'b0;
                    end
                end
            end
        end

        for (int byte_index = 0; byte_index < 16; byte_index++) begin
            logic [4:0] j;
            logic       b_pf;
            logic [3:0] b_err;
            marked_window.marks[byte_index] = window_blind ? '0 :
                instruction_byte_mark_t'(rotated_payload[byte_index * BYTE_BITS +: MARK_BITS]);
            j = {1'b0, sel_res.shift_amt} + 5'(byte_index);
            if (!sel_res.wrap16) begin
                b_pf  = j[4] ? pf_h1  : pf_h0;
                b_err = j[4] ? err_h1 : err_h0;
            end else if (sel_res.low_carry) begin
                if (j[4]) begin
                    b_pf = pf_w1; b_err = err_w1;
                end else if (j[3:0] < cs_base[3:0]) begin
                    b_pf = pf_h0; b_err = err_h0;
                end else begin
                    b_pf = pf_w0; b_err = err_w0;
                end
            end else begin
                if (!j[4]) begin
                    b_pf = pf_h0; b_err = err_h0;
                end else if (j[3:0] < cs_base[3:0]) begin
                    b_pf = pf_h1; b_err = err_h1;
                end else begin
                    b_pf = pf_w0; b_err = err_w0;
                end
            end
            marked_window.page_fault[byte_index] = (!window_blind && 5'(byte_index) < available) ? b_pf  : 1'b0;
            marked_window.pf_error[byte_index]   = (!window_blind && 5'(byte_index) < available) ? b_err : 4'd0;
        end
    end
    for (genvar byte_index = 0; byte_index < 16; byte_index++) begin : unpack_bytes
        assign rotated_bytes[byte_index * 8 +: 8] =
            rotated_payload[byte_index * BYTE_BITS + MARK_BITS +: 8];
    end

endmodule
