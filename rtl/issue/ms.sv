// Microcode sequencer: US5721855 Fig. 1 MS 128, organised as Fig. 10
// (US5559974 Fig. 5 MS unit 534; US5404473 Fig. 5 loop control). Stages
// 15–16 (C7 §7.3.3.1, Fig. 7.4): decoder 840 or an event requests a lane-ROM
// row in stage 15; the registered row returns to decoder 840's alias mux in
// stage 16. Execution resolves stopped flows through tagged feedback.
// z86 deviations: one four-lane ROM image holds the XLAT 870 rows and the
// UROM, so both routes are read here. z86 does not predict microbranches.
// The microcode resolution buffer holds one execution result until its
// retirement condition, standing in for the MS/ROB paths of US5987600 Fig. 2.
//
// Signal map: MS unit 534 → unit (ms_unit): micro-PC and stop owner →
// unit.microsequencer, loop counter → unit.ms_count; UROM/XLAT lane ROMs →
// unit.microsequencer.image_lookup; Cuops 550 → row.words; "microcode
// branch resolution" → microcode_result (microcode_resolution).
module ms
    import z86_pkg::*;
    import z86_uop_alias_pkg::*;
    import z86_uop_predecode_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,

    // Decoder 840, stage 15: row request. entry_valid marks a macro entry
    // (not an event), which restarts the loop counter.
    input  logic        clear,             // Decoder 840's sequence_clear.
    input  logic        lookup_valid,
    output logic        lookup_ready,
    input  ms_lookup_t  lookup,
    input  logic        lookup_streaming = 1'b0,
    input  logic        entry_valid,

    // Decoder 840, stage 16: registered row and its acceptance report.
    output logic        row_valid,
    input  logic        row_ready,
    output ms_row_t     row,
    output logic        row_spec_microbr,
    output logic        row_spec_pred_taken,
    output logic        row_enter_eom_hold,
    output logic        eom_hold_release,
    input  logic        accept_supported,
    input  logic [1:0]  accept_loop_command,
    output logic [15:0] stop_target,       // Simulation checks of MS payloads.
    output logic [15:0] stop_fallthrough,

    // Speculative microbranch JEClear redirect and in-flight tracking (US5729728).
    input  logic        micro_redirect_valid = 1'b0,
    input  logic [15:0] micro_redirect_row = 16'd0,
    input  logic        spec_microbr_pending = 1'b0,

    // Execution feedback (integer writeback, stage 83) and retirement
    // release, held until the stopped flow resumes.
    input  logic        resolution_clear,
    input  logic        squash_valid,
    input  uop_tag_t    squash_cutoff,
    input  logic        result_valid,
    input  logic        result_is_loop = 1'b0,
    output logic        result_ready,
    input  uop_tag_t    result_tag,
    input  logic [31:0] result_token,
    input  logic [32:0] result_data,
    input  logic        result_wait_retire,
    input  logic        retire_valid,
    input  uop_tag_t    retire_tag,
    output logic        drained
);
    logic micro_resume_valid, micro_resume_ready, micro_result_ready_i, micro_drained_i;
    logic [31:0] micro_resume_token;
    logic [32:0] micro_resume_data;
    logic loop_resume_valid, loop_resume_ready, loop_result_ready_i, loop_drained_i;
    logic [31:0] loop_resume_token;
    logic [32:0] loop_resume_data;

    assign result_ready = result_is_loop ? loop_result_ready_i : micro_result_ready_i;
    assign drained      = micro_drained_i && loop_drained_i;

    // 83 -> 16: hold one tagged microbranch/checkpoint result until its stop resumes.
    microcode_resolution microcode_result (
        .clk, .reset_n,
        .clear       (resolution_clear),
        .squash_valid, .squash_cutoff,
        .input_valid (result_valid && !result_is_loop),
        .input_ready (micro_result_ready_i),
        .input_tag   (result_tag),
        .input_token (result_token),
        .input_data  (result_data),
        .input_wait_retire(result_wait_retire),
        .retire_valid, .retire_tag,
        .valid       (micro_resume_valid), .ready(micro_resume_ready),
        .token       (micro_resume_token), .data(micro_resume_data),
        .drained     (micro_drained_i)
    );
    // 83 -> 16: dedicated async WRMSLOOPCTRFBR loop-counter bus (US5404473 Fig. 5),
    // decoupled from microbranch resolution so MS streams body uops while count executes.
    microcode_resolution loop_result (
        .clk, .reset_n,
        .clear       (resolution_clear),
        .squash_valid, .squash_cutoff,
        .input_valid (result_valid && result_is_loop),
        .input_ready (loop_result_ready_i),
        .input_tag   (result_tag),
        .input_token (result_token),
        .input_data  (result_data),
        .input_wait_retire(1'b0),
        .retire_valid(1'b0), .retire_tag('0),
        .valid       (loop_resume_valid), .ready(loop_resume_ready),
        .token       (loop_resume_token), .data(loop_resume_data),
        .drained     (loop_drained_i)
    );
    ms_unit #(.SPEC_MICROBRANCH(1'b1)) unit (
        .clk,
        .reset_n,
        .clear,
        .lookup_valid,
        .lookup_ready,
        .lookup,
        .lookup_streaming,
        .entry_valid,
        .row_valid,
        .row_ready,
        .row,
        .row_spec_microbr,
        .row_spec_pred_taken,
        .row_enter_eom_hold,
        .eom_hold_release,
        .accept_supported,
        .accept_loop_command,
        .stop_target,
        .stop_fallthrough,
        .micro_redirect_valid,
        .micro_redirect_row,
        .spec_microbr_pending,
        .async_loop_enable(1'b1),
        .micro_resume_valid,
        .micro_resume_ready,
        .micro_resume_token,
        .micro_resume_data,
        .loop_resume_valid,
        .loop_resume_ready,
        .loop_resume_token,
        .loop_resume_data
    );
endmodule

// MS unit 534 (US5559974 Fig. 5): entry/continuation/resume ownership,
// including the local loop counter. Accepted stage-16 controls and tagged
// backend replies update this state; these feedback registers are not
// micro-alias registers. The unit tests compose it beside full_decoder.
module ms_unit
    import z86_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_alias_pkg::*;
    import z86_uop_predecode_pkg::*;
#(
    parameter bit SPEC_MICROBRANCH = 1'b0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,

    // Decoder 840, stage 15 request and stage 16 row/acceptance.
    input  logic        lookup_valid,
    output logic        lookup_ready,
    input  ms_lookup_t  lookup,
    input  logic        lookup_streaming = 1'b0,
    input  logic        entry_valid,
    output logic        row_valid,
    input  logic        row_ready,
    output ms_row_t     row,
    output logic        row_spec_microbr,
    output logic        row_spec_pred_taken,
    output logic        row_enter_eom_hold,
    output logic        eom_hold_release,
    input  logic        accept_supported,
    input  logic [1:0]  accept_loop_command,
    output logic [15:0] stop_target,
    output logic [15:0] stop_fallthrough,

    // Speculative microbranch JEClear redirect and in-flight tracking (US5729728).
    input  logic        micro_redirect_valid = 1'b0,
    input  logic [15:0] micro_redirect_row = 16'd0,
    input  logic        spec_microbr_pending = 1'b0,

    // Tagged execution feedback to a stopped flow (and async WRMSLOOPCTRFBR count load).
    input  logic        async_loop_enable = 1'b0,
    input  logic        micro_resume_valid,
    output logic        micro_resume_ready,
    input  logic [31:0] micro_resume_token,
    input  logic [32:0] micro_resume_data,
    input  logic        loop_resume_valid = 1'b0,
    output logic        loop_resume_ready,
    input  logic [31:0] loop_resume_token = 32'd0,
    input  logic [32:0] loop_resume_data = 33'd0
);
    // ---- Key state: stopped-flow owner and local loop ------------------------
    // MS stopped-flow identity and destinations. These belong to sequencing;
    // stop_token validates execution feedback against the current owner.
    logic [15:0] stop_context;
    logic [31:0] stop_token;
    logic [2:0] stop_action;
    logic [1:0] loop_command;
    logic local_loop_pending_q;
    logic loop_load_pending_q;
    logic [31:0] loop_load_token_q;
    logic loop_ready, loop_exit, resume_allowed, sequence_resume_ready, sequence_stop_valid;
    logic local_loop_valid, local_loop_fire, loop_load_fire, resolved_micro_msrom;
    logic async_loop_issue, async_loop_load_fire, stop_loop_load_valid, stop_loop_load_fire;
    logic [15:0] resolved_micro_row;
    logic row_transfer;
    cuop_sequence_t terminal_control;
    logic [1:0] row_loop_cmd;
    logic       local_loop_fast, local_loop_fast_fire, loop_load_fast;

    assign row_transfer = row_valid && row_ready && !micro_redirect_valid;
    assign terminal_control = {row.row_sequence.action, row.row_sequence.target};
    assign local_loop_fast_fire = row_transfer && !row.error &&
        terminal_control.action == ACTION_LOOP && local_loop_fast;
    assign async_loop_issue = row_transfer && !row.error &&
        terminal_control.action == ACTION_LOOP && loop_load_fast;

    // ---- Stage 16 — resume arbitration --------------------------------------
    assign async_loop_load_fire = async_loop_enable && loop_load_pending_q &&
        loop_resume_valid && (loop_resume_token == loop_load_token_q);
    assign stop_loop_load_valid = async_loop_enable && !async_loop_load_fire &&
        sequence_stop_valid && stop_action == ACTION_LOOP && loop_command == 2'd1 &&
        loop_resume_valid && (loop_resume_token == stop_token);
    assign resume_allowed = !sequence_stop_valid || micro_resume_token != stop_token ||
        stop_action != ACTION_LOOP || loop_ready;
    assign local_loop_valid = local_loop_pending_q && sequence_stop_valid &&
        stop_action == ACTION_LOOP && loop_ready;
    assign local_loop_fire = local_loop_valid && sequence_resume_ready;
    assign stop_loop_load_fire = stop_loop_load_valid && !local_loop_valid && sequence_resume_ready;
    assign loop_resume_ready = !stop_loop_load_valid || (!local_loop_valid && sequence_resume_ready);
    assign micro_resume_ready = !local_loop_valid && !stop_loop_load_valid && sequence_resume_ready && resume_allowed;
    assign resolved_micro_row = stop_action == ACTION_CHECKPOINT ?
        (micro_resume_data[0] ? stop_target : stop_fallthrough) :
        stop_action == ACTION_LOOP ?
        ((loop_command == 2'd2 && loop_exit) ? stop_target : stop_fallthrough) :
        (micro_resume_data[16] ? stop_fallthrough : micro_resume_data[15:0]);
    assign resolved_micro_msrom = !(stop_action == ACTION_BRANCH && micro_resume_data[16]);
    // US5404473 Fig. 5, PDF pp. 10–12: counter load returns asynchronously from
    // execution while MS streams body uops; MISJMP/MISDECLP act locally in MS.
    // Stage 16 acceptance -> MS: remember one pending local loop command or async load token.
    always_ff @(posedge clk) begin
        if (!reset_n || clear || micro_redirect_valid) begin
            local_loop_pending_q <= 0;
            loop_load_pending_q  <= 0;
            loop_load_token_q    <= 32'd0;
        end else begin
            if (local_loop_fire) local_loop_pending_q <= 0;
            if (row_transfer && accept_supported && terminal_control.action == ACTION_LOOP &&
                accept_loop_command inside {2'd2, 2'd3} && !local_loop_fast)
                local_loop_pending_q <= 1;
            if ((entry_valid && lookup_ready) || async_loop_load_fire)
                loop_load_pending_q <= 0;
            if (async_loop_issue) begin
                loop_load_pending_q <= 1;
                loop_load_token_q   <= row.token;
            end
        end
    end
`ifndef SYNTHESIS
    // Simulation check: registered predecode `row_loop_cmd` agrees with full_decoder `accept_loop_command`.
    always_ff @(posedge clk) begin
        if (reset_n && !clear && row_transfer && accept_supported &&
            terminal_control.action == ACTION_LOOP)
            assert (row_loop_cmd == accept_loop_command)
                else $fatal(1, "MS predecode loop_cmd=%0d disagreed with accept_loop_command=%0d",
                            row_loop_cmd, accept_loop_command);
    end
`endif
    // 15/16: pre-compare 32-bit `micro_resume_token == stop_token` before `rat_clear`/loop
    // arbitration (T6: removes `rat_clear` from the 32b CARRY8 comparator into `cuop_tables`).
    (* keep = "true" *) logic micro_resume_token_eq;
    assign micro_resume_token_eq = (micro_resume_token == stop_token);

    // Stale backend replies drain without changing the loaded count, even
    // across recovery/context reuse. Local controls produce no backend reply.
    assign loop_load_fire = async_loop_enable ?
        (async_loop_load_fire || stop_loop_load_fire) :
        (sequence_stop_valid && micro_resume_valid && micro_resume_ready &&
         micro_resume_token_eq && stop_action == ACTION_LOOP &&
         loop_command == 2'd1);
    ms_loop_counter ms_count (
        .clk,
        .reset_n,
        .clear(clear || (entry_valid && lookup_ready)),
        .invalidate(async_loop_issue),
        .command_valid(loop_load_fire || local_loop_fire || local_loop_fast_fire),
        .load(loop_load_fire),
        .decrement((local_loop_fast_fire && row_loop_cmd == 2'd3) ||
                   (local_loop_fire && loop_command == 2'd3)),
        .load_count(async_loop_enable ? loop_resume_data[31:0] : micro_resume_data[31:0]),
        .load_valid(async_loop_enable ? loop_resume_data[32]   : micro_resume_data[32]),
        .ready(loop_ready),
        .exit_loop(loop_exit)
    );
    // Stage 16 acceptance: retain the stopped row's local MS loop command.
    always_ff @(posedge clk) begin
        if (!reset_n || clear || micro_redirect_valid) loop_command <= 0;
        else if (row_transfer && terminal_control.action == ACTION_LOOP && !local_loop_fast && !loop_load_fast)
            loop_command <= accept_loop_command;
    end

    // ---- Stage 15 -> 16 — lane ROMs and micro-PC ------------------------------
    // XLAT PLAs 510–516 and the UROM inside MS unit 534 share four lane ROMs
    // below this owner. Fig. 5 mux 540 becomes selection of the ROM address;
    // MS rows leave lane 3 invalid. The synchronous ROM outputs are Cuop
    // registers 550. No extra Cuop/Auop holding bank follows these ports.
    microsequencer #(.SPEC_MICROBRANCH(SPEC_MICROBRANCH)) microsequencer (
        .clk,
        .reset_n,
        .clear,
        .in_valid(lookup_valid),
        .in_ready(lookup_ready),
        .in_route(lookup.route),
        .in_row(lookup.row),
        .in_context(lookup.form),
        .in_streaming(lookup_streaming),
        .micro_redirect_valid,
        .micro_redirect_row,
        .spec_microbr_pending,
        .out_valid(row_valid),
        .out_ready(row_ready),
        .out_error(row.error),
        .out_words(row.words),
        .out_predecode(row.predecode),
        .out_sequence(row.row_sequence),
        .out_context(row.form),
        .out_mask(row.mask),
        .out_continue(row.row_continue),
        .out_target(row.target),
        .out_spec_microbr(row_spec_microbr),
        .out_spec_pred_taken(row_spec_pred_taken),
        .out_enter_eom_hold(row_enter_eom_hold),
        .out_eom_hold_release(eom_hold_release),
        .stop_valid(sequence_stop_valid),
        .stop_action,
        .stop_context,
        .stop_token,
        .stop_target,
        .stop_fallthrough,
        .row_token(row.token),
        .row_fallthrough(row.fallthrough),
        .row_uip(row.row_uip),
        .row_route(row.route),
        .resume_valid(local_loop_valid || stop_loop_load_valid || (micro_resume_valid && resume_allowed)),
        .resume_ready(sequence_resume_ready),
        .resume_context(stop_context),
        .resume_token_match(local_loop_valid || stop_loop_load_valid || micro_resume_token_eq),
        .resume_row(resolved_micro_row),
        .resume_msrom(resolved_micro_msrom),
        .loop_ready(loop_ready),
        .loop_exit(loop_exit),
        .loop_load_pending(!async_loop_enable || loop_load_pending_q),
        .row_loop_cmd(row_loop_cmd),
        .local_loop_fast(local_loop_fast),
        .loop_load_fast(loop_load_fast)
    );
endmodule

// MS local loop state: US5404473 Fig. 5, columns 7–10. Count/valid are
// independent of architectural ECX. Stage-16 acceptance triggers local commands;
// tagged execution feedback loads the count; recovery discards its owner.
module ms_loop_counter (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        clear,
    input  logic        invalidate = 1'b0,
    input  logic        command_valid,
    input  logic        load,
    input  logic        decrement,
    input  logic [31:0] load_count,
    input  logic        load_valid,
    output logic        ready,
    output logic        exit_loop
);
    logic loaded, count_valid;
    logic [31:0] count;
    assign ready = loaded;
    assign exit_loop = loaded && (!count_valid || count == 0);
    // Stage 16 command / execution feedback: own local MS count and validity.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            loaded <= 0;
            count_valid <= 0;
            count <= 0;
        end else if (invalidate) begin
            loaded <= 0;
            count_valid <= 0;
        end else if (command_valid) begin
            assert (load || loaded) else $fatal(1, "MS loop command before count feedback");
            if (load) begin
                loaded <= 1;
                count <= load_count;
                count_valid <= load_valid;
            end else if (decrement) begin
                count <= count - 1'b1;
            end
        end
    end
endmodule
