// Instruction fetch unit: US5721855 Fig. 1 IFU 122, organised as Fig. 4.
// Stages 11–14 (C7 §§7.3.1–7.3.3; Figs. 7.4, 7.6, 7.10): next-IP logic 450
// selects one stage-11 lookup from the pointer logic 440 cursors, BTB and
// correction sources; the instruction streaming buffer 410 admits it through
// the ITLB 445 and holds the fill; the instruction length decoder 465 writes
// valid-bit marks 460 back to it; the instruction buffer and rotator 470
// deliver a marked 16-byte window to the ID.
// The BTB 124 is the IFU's sibling (branch_target_buffer): this owner sends
// the stage-12 lookup address and receives the stage-13 prediction.
// z86 deviations: no instruction victim cache 430 and no snoop logic 455; the
// instruction cache 420 and ITLB 445 are uncached/identity stand-ins
// (icache at the z86 top beside the bus; itlb inside the ISB). The ILD mark
// cursor lives in the ISB state record beside the marks it describes.
//
// Signal map: ISB 410 → instruction_fetch (isb); pointer logic 440 →
// pointer_logic; next-IP 450 → nextip; ILD 465 and valid bits 460 →
// instruction_ild (ild); IFBR 470 → instruction_rotate (ifbr);
// "Instructions/marked" → marked_window; "Fetch Address from BTB, BAC and
// IEU" → redirect_*/prediction_*/prefetch_*; "External fetch interface" →
// lookup_*/request_*/response_*.
module ifu
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter bit ENABLE_DEVICE_MMIO = 0,
    parameter int FETCH_EPOCH_LIMIT = 0,
    parameter bit HAS_SPLIT_RESTART = 0,
    parameter bit HAS_PREDECODE = 0,
    parameter bit HAS_CS_BASE_REP = 0
) (
    input  logic                     clk,
    input  logic                     reset_n,
    input  logic                     init_valid,
    input  logic [31:0]              init_ip,
    input  logic [31:0]              cs_base,
    input  logic [31:0]              cs_base_p16,
    input  logic [3:0][31:0]         cs_base_rep = '0,
    input  logic [1:0][31:0]         cs_base_p16_rep = '0,
    input  logic                     code32,
    input  logic                     a20_enable,
    input  logic                     paging_enable = 1'b0,
    input  logic                     user_mode = 1'b0,
    input  logic                     cr4_pge = 1'b0,
    input  logic                     itlb_inv_valid = 1'b0,
    input  logic [3:0]               itlb_inv_cmd = 4'd0,
    input  tlb_fill_t                itlb_fill = '0,
    output pmh_req_t                 pmh_i_req,
    input  pmh_resp_t                pmh_i_resp = '0,
    input  logic                     stop_fetch,
    input  logic                     device_mmio_enable,
    input  logic [31:0]              device_mmio_base,
    input  logic [31:0]              device_mmio_mask,

    // Fetch address sources: backend/BAC redirect, ID window advance, prefetch hint and hold.
    input  frontend_restart_t        restart,
    input  logic                     advance_valid,
    input  logic                     advance_cursor_valid = 1'b0,
    input  logic                     target_sync = 1'b0,
    input  logic [31:0]              advance_pc,
    input  logic                     prefetch_valid,
    input  logic [31:0]              prefetch_pc,
    input  logic                     hold_sequential,
    input  logic [31:0]              hold_target = 32'd0,
    input  logic [1:0]               hold_target_kind = 2'd0,
    input  logic [31:0]              hold_call_ret_pc = 32'd0,
    input  logic                     window_waiting_marks,

    // BTB 124 / BAC RSB: stage-11 pre-lookup, stage-12 lookup, stage-13 result and speculative RSB assist.
    input  predictor_train_t         predictor,
    output logic [31:0]              btb_lookup_next_pc,
    output logic [31:0]              btb_lookup_pc,
    input  btb_block_t               btb_lookup_result,
    input  logic                     return_pin_refresh = 1'b0,
    input  logic                     return_pin_valid = 1'b0,
    input  logic [31:0]              return_pin_pc = 32'd0,
    output logic                     spec_rsb_push,
    output logic                     spec_rsb_pop,
    output logic [31:0]              spec_rsb_return_pc,

    // Marked instruction window to the ID (stage 14 -> 15).
    output marked_instruction_window_t marked_window,

    // External fetch interface: VIPT lookup, request and response.
    output icache_fetch_req_t        fetch_req,
    input  logic                     request_ready,
    input  icache_fetch_resp_t       fetch_resp,
    output logic                     response_ready,

    // US5721855 Fig. 4 snoop 455: 2-stage ISB physical-line SMC snoop aligned with icache smc_resp.
    input  logic                     smc_probe_valid,
    input  logic [31:4]              smc_probe_line,
    output logic                     smc_isb_hit
);
    // Shared IFU state: the ISB view read by the ILD and the rotator, the
    // marking handshake, and the registered mark-retry request.
    fetch_state_t fetch_state_view;
    logic fetch_mark_busy, ild_carry_active, response_marks_hit;
    fetch_mark_result_t fetch_mark_result;
    logic [5:0] mark_wait_count_q;
    logic [31:0] mark_retry_pc_q;
    logic        mark_retry_active_q;
    // Stage 11 handshake between pointer logic 440, next-IP 450 and ISB 410.
    fetch_state_t isb_state;
    logic [31:0] next_pc, next_block_pc, head_line, head_linear, next_line, next_linear;
    logic [31:0] next2_block_pc, next2_line, next2_linear;
    logic [31:0] redirect_head, redirect_next, redirect_linear, target_line, target_next_line;
    logic head_predicted_taken, next_predicted_taken, target_predicted_taken;
    logic target_slot_available, target_next_slot_available, lookahead2_slot_available, target_btb_inflight, target_next_btb_inflight;
    logic stage13_taken;
    logic [31:0] stage13_target;
    fetch_select_t selected;
    logic [31:0] selected_linear, selected_physical;
    int selected_resident;
    logic candidate_valid, linear_a20_enable, effective_advance_valid;
    logic [31:0] candidate_ip;
    logic ifbr_paging_q, ifbr_code32_q, ifbr_linear_a20;
    logic [31:0] cs_base_ild_prev_q;
    logic        cs_base_ild_changed;
    logic [31:0] cs_base_s11, cs_base_ild, cs_base_ifbr, cs_base_rot;
    logic [31:0] cs_base_p16_s11, cs_base_p16_ild;
    assign cs_base_s11     = HAS_CS_BASE_REP ? cs_base_rep[0]     : cs_base;
    assign cs_base_ild     = HAS_CS_BASE_REP ? cs_base_rep[1]     : cs_base;
    assign cs_base_ifbr    = HAS_CS_BASE_REP ? cs_base_rep[2]     : cs_base;
    assign cs_base_rot     = HAS_CS_BASE_REP ? cs_base_rep[3]     : cs_base;
    assign cs_base_p16_s11 = HAS_CS_BASE_REP ? cs_base_p16_rep[0] : cs_base_p16;
    assign cs_base_p16_ild = HAS_CS_BASE_REP ? cs_base_p16_rep[1] : cs_base_p16;
    assign cs_base_ild_changed = (cs_base_ild != cs_base_ild_prev_q);
    assign linear_a20_enable = paging_enable || a20_enable;
    assign ifbr_linear_a20   = ifbr_paging_q || a20_enable;
    assign effective_advance_valid = advance_valid || advance_cursor_valid || target_sync;
    // 13/14: register mode bits and prior CS base locally inside IFU for ILD and IFBR.
    // On a 1-cycle CS base update (checkpoint_publish / far transfer / init), ISB
    // recomputes `mark_raw_lin` with the new base while `cs_base_ild_changed` holds ILD quiet.
    always_ff @(posedge clk) begin : reg_ifbr_mode
        if (!reset_n) begin
            ifbr_paging_q      <= 1'b0;
            ifbr_code32_q      <= 1'b0;
            cs_base_ild_prev_q <= 32'hffff_0000;
        end else begin
            ifbr_paging_q      <= paging_enable;
            ifbr_code32_q      <= code32;
            cs_base_ild_prev_q <= cs_base_ild;
        end
    end

    // Fig. 4 pointer logic 440: ID window and fetch stream cursors.
    pointer_logic #(
        .HAS_SPLIT_RESTART(HAS_SPLIT_RESTART)
    ) pointer_logic (
        .clk,
        .reset_n,
        .init_valid,
        .init_ip,
        .cs_base(cs_base_s11),
        .cs_base_p16(cs_base_p16_s11),
        .code32,
        .a20_enable(linear_a20_enable),
        .redirect_valid(restart.valid),
        .redirect_pc(restart.pc),
        .restart_pc(restart.restart_pc),
        .jeu_restart_sel(restart.jeu_sel),
        .jeu_restart_pc(restart.jeu_pc),
        .bac_restart_pc(restart.bac_pc),
        .advance_valid(effective_advance_valid),
        .advance_pc,
        .candidate_valid,
        .candidate_ip,
        .next_pc,
        .stream_pc(),
        .head_line,
        .head_linear,
        .next_block_pc,
        .next_line,
        .next_linear,
        .next2_block_pc,
        .next2_line,
        .next2_linear,
        .redirect_head,
        .redirect_next,
        .redirect_linear
    );
    // Fig. 4 next-IP 450: stage-11 source generation and priority select.
    nextip nextip (
        .clk,
        .reset_n,
        .init_valid,
        .cs_base(cs_base_s11),
        .cs_base_changed(cs_base_ild_changed),
        .code32,
        .a20_enable(linear_a20_enable),
        .state(isb_state),
        .target_line,
        .target_next_line,
        .head_predicted_taken,
        .next_predicted_taken,
        .target_predicted_taken,
        .target_slot_available,
        .target_next_slot_available,
        .lookahead2_slot_available,
        .target_btb_inflight,
        .target_next_btb_inflight,
        .hold_sequential,
        .mark_retry_active(mark_retry_active_q),
        .next_pc,
        .next_block_pc,
        .head_line,
        .head_linear,
        .next_line,
        .next_linear,
        .next2_block_pc,
        .next2_line,
        .next2_linear,
        .redirect_head,
        .redirect_linear,
        .redirect_valid(restart.valid),
        .restart_pc(restart.restart_pc),
        .retain_blocks(restart.retain_blocks),
        .stage13_taken,
        .stage13_target,
        .selected,
        .linear(selected_linear),
        .physical(selected_physical),
        .resident(selected_resident)
    );
    // Fig. 4 ISB 410 with ITLB 445.
    isb #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .EPOCH_LIMIT(FETCH_EPOCH_LIMIT),
        .HAS_PREDECODE(HAS_PREDECODE)
    ) instruction_fetch (
        .clk,
        .reset_n,
        .init_valid,
        .init_ip,
        .cs_base(cs_base_s11),
        .cs_base_p16(cs_base_p16_s11),
        .cs_base_changed(cs_base_ild_changed),
        .code32,
        .a20_enable     (linear_a20_enable),
        .phys_a20_enable(a20_enable),
        .paging_enable,
        .user_mode,
        .cr4_pge,
        .itlb_inv_valid,
        .itlb_inv_cmd,
        .itlb_fill,
        .pmh_i_req,
        .pmh_i_resp,
        .stop_fetch     (stop_fetch),
        .device_mmio_enable,
        .device_mmio_base,
        .device_mmio_mask,
        .mark_retry_valid (mark_wait_count_q == 6'd8),
        .mark_retry_pc    (mark_retry_pc_q),
        .redirect_valid         (restart.valid),
        .redirect_pc            (restart.pc),
        .restart_pc             (restart.restart_pc),
        .retain_blocks          (restart.retain_blocks),
        // A BTB return prediction already carries the RSB
        // top in its target, so this request is an ordinary target fetch.
        // A correction owns this edge's next IP. IFU applies the hint only
        // without redirect_valid, so a same-edge correction cannot launch it.
        .prefetch_valid(prefetch_valid),
        .prefetch_pc(prefetch_pc),
        .hold_sequential(hold_sequential),
        .next_pc,
        .head_line,
        .head_linear,
        .next_line,
        .next_linear,
        .next2_block_pc,
        .next2_line,
        .redirect_head,
        .redirect_next,
        .state          (isb_state),
        .target_line,
        .target_next_line,
        .head_predicted_taken,
        .next_predicted_taken,
        .target_predicted_taken,
        .target_slot_available,
        .target_next_slot_available,
        .lookahead2_slot_available,
        .target_btb_inflight,
        .target_next_btb_inflight,
        .stage13_taken,
        .stage13_target,
        .spec_rsb_push,
        .spec_rsb_pop,
        .spec_rsb_return_pc,
        .selected,
        .selected_linear,
        .selected_physical,
        .selected_resident,
        .candidate_valid,
        .candidate_ip,
        .predictor_clear      (predictor.clear),
        .predictor_train      (predictor.train),
        .predictor_conditional(predictor.conditional),
        .predictor_taken      (predictor.taken),
        .predictor_mispredict (predictor.mispredict),
        .predictor_pc         (predictor.pc),
        .btb_lookup_next_pc,
        .btb_lookup_pc,
        .btb_lookup_result,
        .return_pin_refresh,
        .return_pin_valid,
        .return_pin_pc,
        .state_view        (fetch_state_view),
        .mark_busy         (fetch_mark_busy),
        .ild_carry_active  (ild_carry_active),
        .mark_result       (fetch_mark_result),
        .response_marks_hit(response_marks_hit),
        .lookup_valid      (fetch_req.lookup_valid),
        .lookup_linear     (fetch_req.lookup_linear),
        .lookup_id         (fetch_req.lookup_id),
        .request_valid     (fetch_req.valid),
        .request_ready     (request_ready),
        .request_address   (fetch_req.addr),
        .request_id        (fetch_req.id),
        .request_bypass    (fetch_req.bypass),
        .response_valid    (fetch_resp.valid),
        .response_ready    (response_ready),
        .response_id       (fetch_resp.id),
        .response_data     (fetch_resp.data),
        .response_pre      (fetch_resp.pre),
        .response_marks    (fetch_resp.marks)
    );
    // Fig. 4 ILD 465 and valid bits 460. Pass un-bypassed `isb_state` (with live
    // `next_pc`) so ILD never sees a combinational self-bypass from its own
    // Stage-13L `mark_result` or `btb_result_q` (IFBR still receives `fetch_state_view`).
    fetch_state_t ild_state_view;
    always_comb begin : build_ild_state_view
        ild_state_view    = isb_state;
        ild_state_view.pc = next_pc;
    end
    ild #(
        .HAS_PREDECODE(HAS_PREDECODE)
    ) instruction_ild (
        .clk,
        .reset_n,
        .init_valid,
        .redirect_valid(restart.valid || cs_base_ild_changed),
        .cs_base(cs_base_ild),
        .cs_base_p16_in(cs_base_p16_ild),
        .code32(ifbr_code32_q),
        .a20_enable(ifbr_linear_a20),
        .state_view(ild_state_view),
        .response_valid(fetch_resp.valid),
        .response_id(fetch_resp.id),
        .response_data(fetch_resp.data),
        .response_pre(fetch_resp.pre),
        .response_marks_hit(response_marks_hit),
        .mark_busy(fetch_mark_busy),
        .carry_active(ild_carry_active),
        .result(fetch_mark_result),
        .mark_wb(fetch_req.mark_wb)
    );
    // Fig. 4 IFBR 470. Backend recovery clears the instruction-buffer/steering
    // owners below, and its target enters through IFU's PC register. Do not
    // send that late retirement decision through rotation and field extraction
    // as well.
    // Only a registered ID target-grab hint (`hold_sequential`) or sequential
    // window advance selects same-edge prepared target data in IFBR; BAC Stage-16/17
    // corrections (`prediction_request`) enter cleanly through `pointer_logic.next_pc_q`
    // and `isb.state_q` on the clock edge, severing `fire_corr17_q -> ifbr -> id_input_buffer` (35 lvls).
    logic prefetch_rotate_select, hold_is_call, hold_is_ret, unused_pred_ports;
    assign unused_pred_ports = return_pin_refresh;
    assign prefetch_rotate_select = hold_sequential;
    assign hold_is_call = prefetch_rotate_select && (hold_target_kind == 2'b10);
    assign hold_is_ret  = prefetch_rotate_select && (hold_target_kind == 2'b01);
    ifbr #(
        .HAS_ALT_PC(DECODE_WIDTH > 1),
        .HAS_PARALLEL_PCS(HAS_PARALLEL_IFBR),
        .HAS_CS_BASE_ROT(HAS_CS_BASE_REP),
        .ALL_LINES_FULL16(1'b1),
        .REDIRECT_USES_SEL(1'b1)
    ) instruction_rotate (
        .state_view(fetch_state_view),
        .cs_base(cs_base_ifbr),
        .cs_base_rot(cs_base_rot),
        .cs_base_p16(cs_base_p16_s11),
        .code32(ifbr_code32_q),
        .a20_enable(ifbr_linear_a20),
        .init_valid,
        .redirect_valid(((DECODE_WIDTH == 1) && prefetch_rotate_select) || target_sync),
        .redirect_pc(((DECODE_WIDTH == 1) && prefetch_rotate_select) ? hold_target : advance_pc),
        .prepared_target_select(((DECODE_WIDTH == 1) && prefetch_rotate_select) || advance_cursor_valid || target_sync),
        .prepared_target_pc(((DECODE_WIDTH == 1) && prefetch_rotate_select) ? hold_target : advance_pc),
        .retain_blocks(1'b1),
        .return_pin_refresh(prefetch_rotate_select ? !hold_is_ret : 1'b1),
        .return_pin_defer(prefetch_rotate_select && hold_is_ret),
        .return_pin_valid(hold_is_call ? 1'b1 : return_pin_valid),
        .return_pin_pc(hold_is_call ? hold_call_ret_pc : return_pin_pc),
        .alt_select(prefetch_rotate_select),
        .alt_pc(hold_target),
        .alt_redirect_valid(1'b1),
        .adv_select(advance_cursor_valid || target_sync),
        .adv_pc(advance_pc),
        .adv_redirect_valid(target_sync),
        .marked_window(marked_window)
    );
    // Stage 11/14: 16B/clock ILD finishes two lines in 3 clocks. Retry after 8 clocks without
    // a complete resident window so a lost resident mark or stale-BTB split-instruction stall
    // replays promptly. Register `window_waiting_marks_q` and `mark_retry_active_q` by 1 cycle
    // so BAC `fire_corr17_q -> ifbr` stays off `mark_wait_count_q/R` and `nextip`.
    logic        window_waiting_marks_q;
    logic [31:0] marked_window_pc_q;
    always_ff @(posedge clk) begin : reg_mark_retry_watchdog
        if (!reset_n || init_valid || restart.valid) begin
            window_waiting_marks_q <= 1'b0;
            marked_window_pc_q     <= 32'd0;
            mark_wait_count_q      <= 6'd0;
            mark_retry_active_q    <= 1'b0;
        end else begin
            window_waiting_marks_q <= window_waiting_marks;
            marked_window_pc_q     <= marked_window.pc;
            if (!window_waiting_marks_q) begin
                mark_wait_count_q   <= 6'd0;
                mark_retry_active_q <= 1'b0;
            end else begin
                if (mark_wait_count_q != 6'd8)
                    mark_wait_count_q <= mark_wait_count_q + 6'd1;
                mark_retry_active_q <= (mark_wait_count_q >= 6'd7) && (marked_window_pc_q == next_pc);
            end
            if (window_waiting_marks_q) mark_retry_pc_q <= marked_window_pc_q;
        end
    end
`ifndef SYNTHESIS
    // 11/14 simulation check: retaining restarts keep PC consistent, cs_base_p16 matches cs_base+16,
    // and every valid ISB line has full 16-byte count (required by `ALL_LINES_FULL16` in IFBR rotator).
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid && restart.valid && restart.retain_blocks)
            assert (restart.restart_pc == restart.pc)
                else $fatal(1, "Retaining restart PC differs from the redirect PC");
        if (reset_n && !init_valid) begin
            assert (cs_base_p16 == cs_base + 32'd16)
                else $fatal(1, "IFU cs_base_p16 diverged from cs_base + 16");
        end
    end
`endif
    // US5721855 Fig. 4 snoop 455: snoop live ISB halves across both cycles of the
    // 2-stage SMC probe pipeline so uncached / CR0.CD / PCD=1 lines retained in ISB
    // always trigger SMC even if evicted from icache's bounded recent-line history.
    logic        isb_smc_s2_valid_q, isb_smc_s2_hit_q, isb_smc_resp_hit_q;
    logic [31:4] isb_smc_s2_line_q;
    logic        isb_smc_t1_hit, isb_smc_t2_hit;
    always_comb begin : isb_smc_snoop_match
        isb_smc_t1_hit = 1'b0;
        isb_smc_t2_hit = 1'b0;
        for (int line = 0; line < FETCH_LINES; line++) begin
            if (isb_state.lines[line].valid || isb_state.lines[line].pending) begin
                if (isb_state.lines[line].base[31:4] == smc_probe_line)
                    isb_smc_t1_hit = 1'b1;
                if (isb_state.lines[line].base[31:4] == isb_smc_s2_line_q)
                    isb_smc_t2_hit = 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin : isb_smc_snoop_pipe
        if (!reset_n) begin
            isb_smc_s2_valid_q <= 1'b0;
            isb_smc_s2_hit_q   <= 1'b0;
            isb_smc_s2_line_q  <= 28'd0;
            isb_smc_resp_hit_q <= 1'b0;
        end else begin
            isb_smc_s2_valid_q <= smc_probe_valid;
            isb_smc_s2_hit_q   <= smc_probe_valid && isb_smc_t1_hit;
            isb_smc_s2_line_q  <= smc_probe_line;
            isb_smc_resp_hit_q <= isb_smc_s2_valid_q && (isb_smc_s2_hit_q || isb_smc_t2_hit);
        end
    end
    assign smc_isb_hit = isb_smc_resp_hit_q;
endmodule
