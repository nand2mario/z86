// Instruction decoder: US5721855 Fig. 1 ID 126, organised as Fig. 8.
// Stages 15–16 (Shen & Lipasti §7.3.3/Fig. 7.10; US5630083; US5673427).
// IFU supplies marked macroinstruction bytes to one retained 16-byte buffer.
// 4-1-1 parallel decode: one full lane (D0) and two simple lanes (D1, D2) feed
// the six-entry ID queue, presenting up to three Auops/clk to RAT/ALLOC.
// z86 deviations: the issue template 830 has two decoders, not four. The MS
// (Fig. 1 block 128, ms.sv) is this owner's sibling, and its lane ROMs hold
// the XLAT 870 rows too, so the translate PLA is a ROM row selected by the
// field locator rather than a separate PLA; decoder 840 reaches it through
// the ms_* ports.
//
// Signal map: ID input buffer 810 → instruction_window (id_input_buffer);
// instruction steering 820 → its instruction_steer lanes (decode_window);
// decoder 840 → full_decoder, with field locator 865 (field_locator), XLAT
// 870 (microsequencer's lane ROMs) and alias mux 875 (alias_mux); decoder 845
// → simple_decoder; ID output queue 860 → output_queue (id_output_queue).
module id
    import z86_pkg::*;
    import z86_fetch_pkg::*;
    import z86_uop_pkg::*;
    import z86_microcode_image_pkg::*;
#(
    parameter int DECODE_WIDTH = z86_pkg::DECODE_WIDTH,
    parameter bit GSHARE_EN    = z86_pkg::GSHARE_EN,
    parameter bit LOOP_PRED_EN = z86_pkg::LOOP_PRED_EN
) (
    input  logic clk,
    input  logic reset_n,
    input  logic clear,
    input  logic stream_clear,
    input  logic micro_redirect_valid = 1'b0,
    input  logic assist_freeze = 1'b0,
    input  logic queue_clear,
    input  logic stop_decode,

    // IFU-facing interface: marked macroinstruction bytes in; next-window
    // requests, prefetch hints and sequential-fetch hold back to IFU.
    input  marked_instruction_window_t fetch_window,
    input  logic [31:0] cs_base,
    input  logic [31:0] cs_limit,
    input  logic        code32,
    input  logic        stack32,
    input  logic        pe_mode,
    input  logic        vm86_mode,
    input  logic        sasz_sync_valid,
    input  logic        sasz_sync_stack32,
    input  logic        cs_base_sync_valid,
    input  logic [31:0] cs_base_sync_value,
    output logic        fetch_request_valid,
    output logic        fetch_cursor_valid,
    output logic        fetch_target_sync,
    output logic [31:0] fetch_request_pc,
    output logic        waiting_for_marks,
    output logic        prefetch_valid,
    output logic [31:0] prefetch_pc,
    output logic        hold_sequential,
    output logic [31:0] hold_target,
    output logic [1:0]  hold_target_kind,
    output logic [31:0] hold_call_ret_pc,

    // RAT/ALLOC-facing interface: up to RENAME_LANES ordered Auops and their macro
    // headers/B/E markers. Consume is a contiguous prefix; unconsumed heads
    // remain resident. Recovery may finish an already open macro's tail.
    output logic [RENAME_LANES-1:0] valid,
    output logic [RENAME_LANES-1:0] raw_valid,
    input  logic [RENAME_LANES-1:0] consume,
    output uop_t                    ops[RENAME_LANES],
    output rat_predec_t             rat_predec[RENAME_LANES],
    output macro_info_t             info[RENAME_LANES],
    output logic [RENAME_LANES-1:0] first,
    output logic [RENAME_LANES-1:0] last,
    output logic [31:0]             feedback_token[RENAME_LANES],
    input  logic        recovery_active,
    output logic        stream_active,
    output logic        idq_empty,

    // BAC-facing interface: stage-15 facts out, stage-16 addresses and
    // stage-17 header completion back. Redirect replaces only the byte window;
    // branch/older Auops remain in the queue. busy holds younger acceptance.
    input  logic             prediction_enabled,
    input  logic             redirect_valid,
    input  logic [31:0]      redirect_pc,
    output logic             branch_primary_valid,
    output bac_request_t     branch_primary,
    output logic             branch_secondary_valid,
    output bac_request_t     branch_secondary,
    output logic             early_loop_taken,
    input  logic             bac_busy,
    input  logic             bac_address_valid,
    input  logic             bac_address_present,
    input  logic             bac_address_secondary,
    input  bac_result_t      bac_address,
    input  logic             bac_result_valid,
    input  logic             bac_result_present = 1'b0,
    input  logic             bac_result_secondary,
    input  bac_result_t      bac_result,
    input  logic [4:0]       rsb_used,
    input  predictor_train_t predictor,
    input  logic             rsb_restore,
    input  logic [10:0]      ghr_restore_val = 11'd0,
    output logic [10:0]      spec_ghr,
    input  logic             return_pin_valid = 1'b0,
    input  logic [31:0]      return_pin_pc = 32'd0,
    input  logic             ret_fast_valid = 1'b0,
    input  logic [31:0]      ret_fast_pc = 32'd0,

    // Event sideband: a retirement-selected assist enters as an MS flow.
    input  logic        event_inject_valid,
    output logic        event_inject_ready,
    input  logic [7:0]  event_vector,
    input  logic [31:0] event_saved_ip,
    input  logic [4:0]  event_length,

    // MS 128 (Fig. 1 sibling, ms.sv) <-> decoder 840: stage-15 row request,
    // stage-16 registered row and acceptance report; sequence_clear
    // discards the MS flow with decoder 0's lookup owner.
    output logic                       ms_clear,
    output logic                       ms_lookup_valid,
    input  logic                       ms_lookup_ready,
    output z86_uop_alias_pkg::ms_lookup_t  ms_lookup,
    output logic                       ms_lookup_streaming,
    output logic                       ms_entry_valid,
    input  logic                       ms_row_valid,
    output logic                       ms_row_ready,
    input  z86_uop_alias_pkg::ms_row_t     ms_row,
    input  logic                       ms_spec_microbr = 1'b0,
    input  logic                       ms_spec_pred_taken = 1'b0,
    input  logic                       ms_enter_eom_hold = 1'b0,
    input  logic                       ms_eom_hold_release = 1'b0,
    output logic                       ms_accept_supported,
    output logic [1:0]                 ms_accept_loop_command,
    input  logic [15:0]                ms_stop_target,
    input  logic [15:0]                ms_stop_fallthrough,
    output logic [5:0]                 pmu_id_events
);
    decode_window_t decode_window;
    logic advance_valid;
    logic [31:0] advance_pc;
    logic [4:0] advance_length, len01, len012;
    logic [4:0] primary_advance_length;
    logic full_pair_eligible, pair_selected, pair_issue, pair2_selected, pair2_issue;
    logic macro_valid, macro_ready, stream_valid, stream_ready;
    uop_t macro_uops[6];
    logic [31:0] macro_feedback_token;
    logic [5:0] macro_mask;
    logic [2:0] macro_slots;
    localparam int IDQ_DEPTH = 8;
    logic [$clog2(IDQ_DEPTH):0] stream_used;
    logic [5:0][1:0] macro_flow;
    logic [4:0] macro_index;
    logic macro_first, macro_last;
    macro_info_t macro_info, pair_info, pair2_info;
    logic input_grab_valid, grabbed_valid, block_taken, block_taken_q;
    logic [4:0] input_grab_end_offset;
    logic [1:0] input_grab_kind, grabbed_kind;
    logic [31:0] input_grab_target, grabbed_target, grabbed_call_ret_pc, block_target;
    (* extract_reset = "no" *) logic [31:0] block_target_q;
    logic [4:0] window_available;
    logic window_taken_ahead;
    logic [31:0] window_taken_target;
    assign window_available = decode_window.count > decode_window.lanes[0].offset ?
        decode_window.count - decode_window.lanes[0].offset : 5'd0;
    // The hint comes from IFBR's stored block results against its cursor, not
    // from the steered lane's exact prediction: the IFU needs only the target
    // to prefetch, and taking it from `lanes[0].prediction` put the steered
    // instruction length on the ID -> IFU path.
    // No clear/redirect term: IFU is the only consumer, and on any frontend
    // redirect its state, request and capture ignore the hint. Recovery would
    // otherwise head the stage-11 slot-selection cone.
    assign prefetch_valid =
        grabbed_valid || block_taken_q || (window_available != 0 && window_taken_ahead);
    assign prefetch_pc = grabbed_valid ? grabbed_target :
        block_taken_q ? block_target_q : window_taken_target;
    assign hold_sequential  = grabbed_valid;
    assign hold_target      = grabbed_target;
    assign hold_target_kind = grabbed_kind;
    assign hold_call_ret_pc = grabbed_call_ret_pc;
    logic branch_secondary1_valid, branch_secondary2_valid;
    bac_request_t branch_secondary1, branch_secondary2;
    logic cond_take_valid, cond_take_dir;
    logic [2:0] early_take_lane, cond_take_lane;
    logic [4:0] cond_take_end_idx;
    // Fast 2-LUT `fast_early_take` & `fast_cond` decouple `id_input_buffer` rewind/BHR
    // cones from the 15-level `decode_classify` PLA (`id_input_buffer` qualifies with `consume`).
    assign early_take_lane[0] = branch_primary.fast_early_take;
    // Lanes 1 and 2 qualify with `consume_paired`/`consume_tripled` inside `id_input_buffer`
    // (which already guarantee `!branch_primary_valid` and `!branch_secondary1_valid`),
    // keeping full_decoder's late XLAT/context_used cone off `early_take_lane[1..2]`.
    assign early_take_lane[1] =
        (branch_secondary1.kind inside {2'd1, 2'd2}) &&
        branch_secondary1.prediction_taken && !branch_secondary1.serial && !branch_secondary1.near_ret &&
        !branch_secondary1.near_call;
    assign early_take_lane[2] =
        (branch_secondary2.kind inside {2'd1, 2'd2}) &&
        branch_secondary2.prediction_taken && !branch_secondary2.serial && !branch_secondary2.near_ret &&
        !branch_secondary2.near_call;
    assign cond_take_lane[0] = branch_primary.fast_cond;
    assign cond_take_lane[1] = !branch_primary.fast_cond && branch_secondary1_valid && branch_secondary1.conditional;
    assign cond_take_lane[2] = !branch_primary.fast_cond && !branch_secondary1_valid &&
        branch_secondary2_valid && branch_secondary2.conditional;
    assign cond_take_valid =
        branch_primary.fast_cond ||
        (branch_secondary_valid && branch_secondary.conditional);
    assign cond_take_dir = branch_primary.fast_cond ?
        branch_primary.prediction_taken : branch_secondary.prediction_taken;
    assign cond_take_end_idx = branch_primary.fast_cond ?
        (decode_window.lanes[0].offset + decode_window.lanes[0].length - 5'd1) :
        branch_secondary2_valid ?
        (decode_window.lanes[2].offset + decode_window.lanes[2].length - 5'd1) :
        (decode_window.lanes[1].offset + decode_window.lanes[1].length - 5'd1);
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !clear && advance_valid && !redirect_valid) begin
        logic ref_et0, ref_cond0;
        ref_et0   = branch_primary_valid && (branch_primary.kind inside {2'd1, 2'd2}) &&
                    branch_primary.prediction_taken && !branch_primary.serial;
        ref_cond0 = branch_primary_valid && branch_primary.conditional;
        assert (early_take_lane[0] == ref_et0)
            else $fatal(1, "fast_early_take diverged from decode_classify: got=%b ref=%b", early_take_lane[0], ref_et0);
        assert (cond_take_lane[0] == ref_cond0)
            else $fatal(1, "fast_cond diverged from decode_classify: got=%b ref=%b", cond_take_lane[0], ref_cond0);
    end
`endif
    logic [31:0] primary_opc_bytes, secondary1_opc_bytes, secondary2_opc_bytes;
    id_input_buffer #(
        .DECODE_WIDTH(DECODE_WIDTH),
        .GSHARE_EN   (GSHARE_EN),
        .LOOP_PRED_EN(LOOP_PRED_EN)
    ) instruction_window (
        .clk,
        .reset_n,
        .clear                  (clear),
        .redirect_valid         (redirect_valid),
        .redirect_pc            (redirect_pc),
        .enable                 (!stop_decode),
        .cs_base,
        .cs_limit,
        .code32,
        .consume                (advance_valid),
        .consume_pc             (advance_pc),
        .consume_length         (advance_length),
        .consume_primary_length (primary_advance_length),
        .consume_paired         (pair_issue),
        .consume_tripled        (pair2_issue),
        .consume_taken_lane     (early_take_lane),
        .take_in_window         (early_loop_taken),
        .prediction_enabled,
        .predictor_clear        (predictor.clear),
        .predictor_train        (predictor.train),
        .predictor_conditional  (predictor.conditional),
        .predictor_taken        (predictor.taken),
        .predictor_mispredict   (predictor.mispredict),
        .predictor_pc           (predictor.pc),
        .predictor_target       (predictor.target),
        .rsb_restore,
        .ghr_restore_val,
        .spec_ghr,
        .return_pin_valid,
        .return_pin_pc,
        .ret_fast_valid,
        .ret_fast_pc,
        .consume_cond_valid     (cond_take_valid),
        .consume_cond_taken     (cond_take_dir),
        .consume_cond_end_index (cond_take_end_idx),
        .consume_cond_use_lane  (1'b1),
        .consume_cond_lane      (cond_take_lane),
        .fetch_window           (fetch_window),
        .fetch_request_valid    (fetch_request_valid),
        .fetch_cursor_valid     (fetch_cursor_valid),
        .target_grab_sync       (fetch_target_sync),
        .fetch_request_pc       (fetch_request_pc),
        .waiting_for_marks      (waiting_for_marks),
        .input_grab_valid,
        .input_grab_end_offset,
        .input_grab_target,
        .input_grab_kind,
        .grabbed_valid,
        .grabbed_target,
        .grabbed_kind,
        .grabbed_call_ret_pc,
        .taken_ahead            (window_taken_ahead),
        .taken_ahead_target     (window_taken_target),
        .decode_window,
        .primary_opc_bytes,
        .secondary1_opc_bytes,
        .secondary2_opc_bytes
    );
    // BTB predictions travel with the two fetched blocks. At ID-buffer
    // capture, a predicted ending byte is valid only if ILD marked it last.
    // The earliest candidate can prepare its target before that validation.
    // 14: associate incoming BTB predictions with fetched byte marks using
    // 5-bit positional block offset (eliminates two 32-bit CARRY8 subtractors).
    always_comb begin : incoming_branch_marks
        logic [3:0] fetch_head_off;
        logic [4:0] byte_offset, earliest_block, earliest_grab;
        logic offset_in_window;
        input_grab_valid = 0;
        input_grab_end_offset = 0;
        input_grab_target = 0;
        input_grab_kind = 2'd0;
        block_taken = 0;
        block_target = 0;
        earliest_block = 5'd16;
        earliest_grab = 5'd16;
        fetch_head_off = cs_base[3:0] + fetch_window.pc[3:0];
        byte_offset = 5'd0;
        offset_in_window = 1'b0;
        for (int block = 0; block < 2; block++) begin
            byte_offset = {block[0], fetch_window.predictions[block].end_offset} - {1'b0, fetch_head_off};
            offset_in_window = byte_offset < fetch_window.count;
            if (fetch_window.predictions[block].valid && fetch_window.predictions[block].taken && offset_in_window) begin
                if (byte_offset < earliest_block) begin
                    earliest_block = byte_offset;
                    block_taken = 1;
                    block_target = fetch_window.predictions[block].target;
                end
                if (fetch_window.marks[byte_offset[3:0]].last &&
                        byte_offset < earliest_grab) begin
                    earliest_grab = byte_offset;
                    input_grab_valid = 1;
                    // The buffer owns byte positions, not another absolute PC.
                    // Keep PC addition/subtraction off the stage-14 capture path.
                    input_grab_end_offset = byte_offset + 5'd1;
                    input_grab_target = fetch_window.predictions[block].target;
                    input_grab_kind   = fetch_window.predictions[block].kind;
                end
            end
        end
    end
    // Stage-14 branch-mark selection cannot feed the stage-11 target-line
    // register on the same edge. Hold the speculative hint for one cycle;
    // only 1-bit `block_taken_q` clears on redirect, keeping `fire_corr17_q`
    // completely off the 32-bit `block_target_q` payload FFs.
    always_ff @(posedge clk) begin
        if (!reset_n || clear || redirect_valid)
            block_taken_q <= 1'b0;
        else
            block_taken_q <= block_taken;
`ifndef SYNTHESIS
        if (!reset_n || clear || redirect_valid)
            block_target_q <= 32'd0;
        else
            block_target_q <= block_target;
`else
        block_target_q <= block_target;
`endif
    end
    logic sequence_clear;
    assign ms_clear = sequence_clear;
    logic simple_eligible, simple_branch_or_taken, simple_in_ready, simple_out_valid;
    logic simple_out_ready;
    logic simple2_eligible, simple2_branch_or_taken, simple2_in_ready, simple2_out_valid, simple2_out_ready;
    logic [4:0] view1_length, view2_length;
    logic macro_bac_pending, simple_bac_pending, simple2_bac_pending;
    logic [1:0] macro_bac_token, simple_bac_token, simple2_bac_token;
    decode_metadata_t simple_metadata, simple2_metadata;
    auop_t simple_packet, simple2_packet;
    if (DECODE_WIDTH >= 2) begin : gen_simple1
        wire [63:0] succ1_shifted = 64'(decode_window.bytes >> (decode_window.lanes[1].opcode_position * 8));
        simple_decoder simple_decoder (
            .clk,
            .reset_n,
            .clear(sequence_clear),
            .in_valid(pair_issue),
            .in_ready(simple_in_ready),
            .successor_bytes({succ1_shifted[63:32], secondary1_opc_bytes}),
            .annotation(decode_window.lanes[1]),
            .fetch_pc(decode_window.pc + 32'(decode_window.lanes[1].offset)),
            .cs_base,
            .cs_limit,
            .stack32,
            .pe_mode,
            .vm86_mode,
            .lane2(1'b0),
            .prediction_enabled,
            .rsb_used,
            .bac_address_valid(bac_address_valid && bac_address_secondary && !bac_address.lane2),
            .bac_address_present(bac_address_present && bac_address_secondary && !bac_address.lane2),
            .bac_address,
            .bac_result_valid(bac_result_valid && bac_result_secondary && !bac_result.lane2),
            .bac_result,
            .info_bac_pending(simple_bac_pending),
            .info_bac_token(simple_bac_token),
            .eligible(simple_eligible),
            .branch_or_taken(simple_branch_or_taken),
            .instruction_length(view1_length),
            .branch_valid(branch_secondary1_valid),
            .branch_request(branch_secondary1),
            .out_metadata(simple_metadata),
            .out_valid(simple_out_valid),
            .out_ready(simple_out_ready),
            .out_error(),
            .out_supported(),
            .out_packet(simple_packet),
            .out_form()
        );
    end else begin : no_simple1
        assign simple_in_ready         = 1'b0;
        assign simple_bac_pending      = 1'b0;
        assign simple_bac_token        = 2'd0;
        assign simple_eligible         = 1'b0;
        assign simple_branch_or_taken  = 1'b0;
        assign view1_length            = 5'd0;
        assign branch_secondary1_valid = 1'b0;
        assign branch_secondary1       = '0;
        assign simple_metadata         = '0;
        assign simple_out_valid        = 1'b0;
        assign simple_packet           = '0;
    end
    if (DECODE_WIDTH >= 3) begin : gen_simple2
        wire [63:0] succ2_shifted = 64'(decode_window.bytes >> (decode_window.lanes[2].opcode_position * 8));
        simple_decoder simple_decoder2 (
            .clk,
            .reset_n,
            .clear(sequence_clear),
            .in_valid(pair2_issue),
            .in_ready(simple2_in_ready),
            .successor_bytes({succ2_shifted[63:32], secondary2_opc_bytes}),
            .annotation(decode_window.lanes[2]),
            .fetch_pc(decode_window.pc + 32'(decode_window.lanes[2].offset)),
            .cs_base,
            .cs_limit,
            .stack32,
            .pe_mode,
            .vm86_mode,
            .lane2(1'b1),
            .prediction_enabled,
            .rsb_used,
            .bac_address_valid(bac_address_valid && bac_address_secondary && bac_address.lane2),
            .bac_address_present(bac_address_present && bac_address_secondary && bac_address.lane2),
            .bac_address,
            .bac_result_valid(bac_result_valid && bac_result_secondary && bac_result.lane2),
            .bac_result,
            .info_bac_pending(simple2_bac_pending),
            .info_bac_token(simple2_bac_token),
            .eligible(simple2_eligible),
            .branch_or_taken(simple2_branch_or_taken),
            .instruction_length(view2_length),
            .branch_valid(branch_secondary2_valid),
            .branch_request(branch_secondary2),
            .out_metadata(simple2_metadata),
            .out_valid(simple2_out_valid),
            .out_ready(simple2_out_ready),
            .out_error(),
            .out_supported(),
            .out_packet(simple2_packet),
            .out_form()
        );
    end else begin : no_simple2
        assign simple2_in_ready        = 1'b0;
        assign simple2_bac_pending     = 1'b0;
        assign simple2_bac_token       = 2'd0;
        assign simple2_eligible        = 1'b0;
        assign simple2_branch_or_taken = 1'b0;
        assign view2_length            = 5'd0;
        assign branch_secondary2_valid = 1'b0;
        assign branch_secondary2       = '0;
        assign simple2_metadata        = '0;
        assign simple2_out_valid       = 1'b0;
        assign simple2_packet          = '0;
    end
    assign branch_secondary_valid = branch_secondary1_valid || branch_secondary2_valid;
    assign branch_secondary = branch_secondary2_valid ? branch_secondary2 : branch_secondary1;
    uop_t full_ops[4];
    logic [3:0][1:0] full_flow;
    logic [3:0] full_mask;
    logic full_bad, full_fault_close;
    logic [2:0] full_fault_count;
    logic [5:0] macro_bad_mask;
    logic [2:0] full_slots;
    logic full_pair_valid, full_pair2_valid;
    logic full_prefix_active;
    (* keep = "true" *) logic [5:0] pmu_id_events_k;
    assign pmu_id_events_k = {
        advance_valid,
        pair_issue,
        pair2_issue,
        full_prefix_active,
        (stream_used >= ($clog2(IDQ_DEPTH)+1)'(IDQ_DEPTH - 2)),
        (ms_row_valid && !ms_row_ready)
    };
    assign pmu_id_events = pmu_id_events_k;
    full_decoder full_decoder (
        .clk,
        .reset_n,
        .clear,
        .stream_clear,
        .micro_redirect_valid,
        .assist_freeze,
        .stop_decode(stop_decode || redirect_valid || bac_busy),
        .event_inject_valid,
        .event_inject_ready,
        .event_vector,
        .event_saved_ip,
        .event_length,
        .ms_lookup_valid,
        .ms_lookup_ready,
        .ms_lookup,
        .ms_lookup_streaming,
        .ms_entry_valid,
        .ms_row_valid,
        .ms_row_ready,
        .ms_row,
        .ms_spec_microbr,
        .ms_spec_pred_taken,
        .ms_enter_eom_hold,
        .ms_eom_hold_release,
        .ms_accept_supported,
        .ms_accept_loop_command,
        .stop_target(ms_stop_target),
        .stop_fallthrough(ms_stop_fallthrough),
        .decode_window,
        .fast_opc_bytes(primary_opc_bytes),
        .cs_base,
        .cs_limit,
        .code32,
        .stack32,
        .pe_mode,
        .vm86_mode,
        .sasz_sync_valid,
        .sasz_sync_stack32,
        .cs_base_sync_valid,
        .cs_base_sync_value,
        .prediction_enabled,
        .advance_valid,
        .advance_length(primary_advance_length),
        .branch_primary_valid,
        .branch_primary,
        .bac_address_valid(bac_address_valid && !bac_address_secondary),
        .bac_address_present(bac_address_present && !bac_address_secondary),
        .bac_address,
        .bac_result_valid(bac_result_valid && !bac_result_secondary),
        .bac_result,
        .rsb_used,
        .info_bac_pending(macro_bac_pending),
        .info_bac_token(macro_bac_token),
        .ready(macro_ready),
        .pair_eligible(full_pair_eligible),
        .pair_selected,
        .pair2_selected,
        .simple_out_valid,
        .simple_out_ready,
        .simple2_out_valid,
        .simple2_out_ready,
        .valid(macro_valid),
        .ops(full_ops),
        .feedback_token(macro_feedback_token),
        .flow(full_flow),
        .mask(full_mask),
        .bad(full_bad),
        .fault_count(full_fault_count),
        .fault_close(full_fault_close),
        .slots(full_slots),
        .index(macro_index),
        .first(macro_first),
        .last(macro_last),
        .info(macro_info),
        .pair_valid(full_pair_valid),
        .pair2_valid(full_pair2_valid),
        .prefix_active(full_prefix_active),
        .sequence_clear
    );
    // 15: 4-1-1 pair/triple selection. Keep simple Auops on sources 4 and 5 so
    // the queue packs sparse valid sources without a variable append mux on the
    // Auop payload. Allow non-branch D1/D2 pairing behind a quiet predicted not-taken
    // D0 conditional branch, and suppress D2 whenever D1 is a branch/taken so at most
    // one branch enters BAC and no fall-through lane follows a taken branch.
    assign pair_selected = (DECODE_WIDTH >= 2) && full_pair_eligible && simple_eligible && simple_in_ready &&
        !(branch_primary.fast_cond && simple_branch_or_taken);
    assign pair2_selected = (DECODE_WIDTH >= 3) && pair_selected && !simple_branch_or_taken &&
        !(branch_primary.fast_cond && simple2_branch_or_taken) &&
        simple2_eligible && simple2_in_ready;
    assign pair_issue = advance_valid && pair_selected;
    assign pair2_issue = advance_valid && pair2_selected;
    // Sum marked lengths in parallel before the late pair/triple mux.
    assign len01 = primary_advance_length + view1_length;
    assign len012 = primary_advance_length + view1_length + view2_length;
    assign advance_length = pair2_selected ? len012 :
        pair_selected ? len01 : primary_advance_length;
    assign advance_pc = decode_window.pc +
        32'({1'b0, decode_window.lanes[0].offset} + {1'b0, advance_length});
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n) begin
            assert (!(branch_secondary1_valid && branch_secondary2_valid))
                else $fatal(1, "Both simple decoders requested BAC in the same clock");
            assert (!(pair_issue && branch_primary_valid &&
                      (!branch_primary.conditional || branch_primary.kind != 2'd1 ||
                       branch_primary.prediction_taken || branch_secondary1_valid || branch_secondary2_valid)) &&
                    !(pair2_issue && branch_secondary1_valid))
                else $fatal(1, "Paired/tripled decode overlapped an incompatible branch lane");
            if (pair2_issue)
                assert(advance_pc == decode_window.pc + 32'(decode_window.lanes[2].offset) + 32'(view2_length))
                    else $fatal(1, "Tripled successor fall-through disagrees with ID advance");
            else if (pair_issue)
                assert(advance_pc == decode_window.pc + 32'(decode_window.lanes[1].offset) + 32'(view1_length))
                    else $fatal(1, "Paired successor fall-through disagrees with ID advance");
        end
    end
`endif
    // 16: route D0 (lanes 0..3), D1 (lane 4) and D2 (lane 5) into queue inputs.
    always_comb begin
        macro_uops = '{default: '0};
        macro_flow = '0;
        macro_mask = '0;
        macro_bad_mask = '0;
        for (int lane = 0; lane < 4; lane++) begin
            macro_uops[lane] = full_ops[lane];
            macro_flow[lane] = full_flow[lane];
            macro_mask[lane] = full_mask[lane];
            macro_bad_mask[lane] = full_bad && full_mask[lane];
        end
        macro_uops[4] = simple_packet.u;
        macro_flow[4] = 2'b11;
        macro_mask[4] = full_pair_valid;
        macro_uops[5] = simple2_packet.u;
        macro_flow[5] = 2'b11;
        macro_mask[5] = full_pair2_valid;
    end
    assign macro_slots = full_slots;
    assign pair_info = decode_macro_header(simple_metadata);
    assign pair2_info = decode_macro_header(simple2_metadata);
    // Recovery can finish the tail already admitted to the queue. It may
    // not start another macro. Queue clear cancels the complete stream owner;
    // JEClear micro_redirect_valid flushes wrong-path queue entries while keeping stream_active=1.
    assign stream_valid = macro_valid && !micro_redirect_valid && (!recovery_active || stream_active);
    assign macro_ready = stream_ready && !micro_redirect_valid && (!recovery_active || stream_active);
    assign idq_empty = (stream_used == '0);
    // 16: track open multi-row stream ownership at queue admission.
    always_ff @(posedge clk) begin
        if (!reset_n || queue_clear) stream_active <= 0;
        else if (micro_redirect_valid) stream_active <= 1'b1;
        else if (macro_valid && macro_ready) begin
            assert (macro_first == !stream_active)
                else $fatal(1, "Decoder stream changed macro ownership");
            stream_active <= !macro_last;
        end
    end
    id_output_queue #(.LANES(RENAME_LANES), .DECODE_WIDTH(DECODE_WIDTH), .DEPTH(IDQ_DEPTH)) output_queue (
        .clk,
        .reset_n             (reset_n),
        .clear               (queue_clear || micro_redirect_valid),
        .input_valid         (stream_valid),
        .input_ready         (stream_ready),
        .input_uops          (macro_uops),
        .input_mask          (macro_mask),
        .input_bad_mask      (macro_bad_mask),
        .input_fault_count   (full_fault_count),
        .input_fault_close   (full_fault_close),
        .input_feedback_token(macro_feedback_token),
        .input_slots         (macro_slots),
        .input_flow          (macro_flow),
        .input_info          (macro_info),
        .input_info1         (pair_info),
        .input_info2         (pair2_info),
        .input_bac_pending   (macro_bac_pending),
        .input_bac_pending1  (simple_bac_pending),
        .input_bac_pending2  (simple2_bac_pending),
        // Secondary responses match their originating lane + 2-bit token.
        .input_bac_tag       ({2'b00, macro_bac_token}),
        .input_bac_tag1      ({2'b01, simple_bac_token}),
        .input_bac_tag2      ({2'b10, simple2_bac_token}),
        .bac_result_valid,
        .bac_result_present,
        .bac_result_secondary,
        .bac_result,
        .input_pair          (full_pair_valid),
        .input_pair2         (full_pair2_valid),
        .valid               (valid),
        .consume             (consume),
        .uop                 (ops),
        .rat_predec          (rat_predec),
        .feedback_token      (feedback_token),
        .info                (info),
        .first               (first),
        .last                (last),
        .used                (stream_used)
    );
    // 21H: registered occupancy prefix for speculative RAT lookup without BAC/redirect gating.
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : raw_occupancy
        assign raw_valid[lane] = int'(stream_used) > lane;
    end
endmodule
