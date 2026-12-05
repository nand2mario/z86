// Full decoder (decoder 0, US5721855 Fig. 8 decoder 840: field locator 865 →
// field_locator, XLAT 870 → the MS lane ROMs (ms.sv), alias mux 875 →
// alias_mux): Shen & Lipasti §7.3.3/Fig. 7.10;
// US5559974 Fig. 5 (block numbers below), staged using US5721855 Fig. 9.
//
// Stage 15: opcode/entry decode, field extraction, XLAT/MSROM and Cuop/MAR capture.
// Stage 16: Cuop -> Auop field/alias expansion, then shared ID queue capture.
//
// FPGA adaptation: synchronous ROM output registers hold the Cuops inside the
// MS 128 (ms.unit.microsequencer.image_lookup.table_read), which returns them
// on ms_row; contexts[].aliases holds the MAR data.
//
// Signal map for Fig. 5:
//   Cuop: cuops[lane], read from the nested stage-15 ROM registers.
//   MAR:  contexts[].aliases; mar selects the current macro's MAR.
//   UAR:  uar_q; uar_view is its qualified expansion view.
//   Auop: auops[lane] -> image_packets[lane] -> ops[lane] at the ID queue.
//
// Stage 16 expands raw Cuop + MAR/UAR directly into a 105-bit Auop.
// Read top to bottom as Fig. 5's two parallel stage-15 branches converging
// at stage 16: opcode/XLAT/MS -> Cuops, field extractor -> MAR, then
// mux 560/UAR 562 and output alias muxes 590. Queue controls and diagnostics
// follow the datapath; their blocks are z86 integration, not extra P6 stages.
module full_decoder
    import z86_pkg::*;
    import z86_fetch_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_pkg::*;
    import z86_uop_alias_pkg::*;
`ifdef Z86_CHECK_NATIVE_DECODE
    import z86_uop_decode_pkg::*;
`endif
    import z86_uop_predecode_pkg::*;
(
    input  logic clk,
    input  logic reset_n,

    // Recovery/admission control: clear redirects the byte stream; stream_clear
    // discards an admitted MS tail too. sequence_clear also clears decoder 1.
    input  logic clear,
    input  logic stream_clear,
    input  logic micro_redirect_valid = 1'b0,
    input  logic assist_freeze = 1'b0,
    input  logic stop_decode,
    output logic sequence_clear,

    // Event sideband: a retirement-selected assist enters as an MS flow.
    input  logic            event_inject_valid,
    output logic            event_inject_ready,
    input  logic [7:0]      event_vector,
    input  logic [31:0]     event_saved_ip,
    input  logic [4:0]      event_length,

    // MS 128 (ms.sv): stage-15 row request, stage-16 registered row with
    // its Cuops 550, and the acceptance report for MS unit 534.
    output logic            ms_lookup_valid,
    input  logic            ms_lookup_ready,
    output ms_lookup_t      ms_lookup,
    output logic            ms_lookup_streaming,
    output logic            ms_entry_valid,
    input  logic            ms_row_valid,
    output logic            ms_row_ready,
    input  ms_row_t         ms_row,
    input  logic            ms_spec_microbr = 1'b0,
    input  logic            ms_spec_pred_taken = 1'b0,
    input  logic            ms_enter_eom_hold = 1'b0,
    input  logic            ms_eom_hold_release = 1'b0,
    output logic            ms_accept_supported,
    output logic [1:0]      ms_accept_loop_command,
    input  logic [15:0]     stop_target,       // Stopped-flow targets (simulation checks).
    input  logic [15:0]     stop_fallthrough,

    // Instruction-buffer-facing interface: primary bytes/marks from decode's
    // current 16-byte window; the accepted primary byte count returns to it.
    input  decode_window_t  decode_window,
    input  logic [31:0]     fast_opc_bytes,
    input  logic [31:0]     cs_base,
    input  logic [31:0]     cs_limit,
    input  logic            code32,
    input  logic            stack32,
    input  logic            pe_mode,
    input  logic            vm86_mode,
    input  logic            sasz_sync_valid,
    input  logic            sasz_sync_stack32,
    input  logic            cs_base_sync_valid,
    input  logic [31:0]     cs_base_sync_value,
    output logic            advance_valid,
    output logic [4:0]      advance_length,

    // BAC stage-15 request, stage-16 addresses and stage-17 prediction. Cuops
    // enqueue in stage 16; the queue completes their header in stage 17.
    input  logic            prediction_enabled,
    output logic            branch_primary_valid,
    output bac_request_t    branch_primary,
    input  logic            bac_address_valid,
    input  logic            bac_address_present, // Registered owner; data bypass only.
    input  bac_result_t     bac_address,
    input  logic            bac_result_valid,
    input  bac_result_t     bac_result,
    input  logic [4:0]      rsb_used,
    output logic            info_bac_pending,
    output logic [1:0]      info_bac_token,

    // Pair/triple coordination: report primary eligibility; id.sv selects the
    // 4-1-1 pair/triple and advances the combined byte count. Held rows drain together.
    output logic            pair_eligible,
    input  logic            pair_selected,
    input  logic            pair2_selected = 1'b0,
    input  logic            simple_out_valid,
    output logic            simple_out_ready,
    output logic            pair_valid,
    input  logic            simple2_out_valid = 1'b1,
    output logic            simple2_out_ready,
    output logic            pair2_valid,

    // ID-queue-facing interface: up to four full-decoder Auops per row, held
    // until ready. slots reserves total capacity including a paired simple
    // Auop; mask/flow/index identify the active macro's ordered operations.
    // decode.sv owns the queue and its two-wide RAT/ALLOC exit.
    output logic            valid,
    input  logic            ready,
    output uop_t            ops[4],
    output logic [31:0]     feedback_token,
    output logic [3:0][1:0] flow,
    output logic [3:0]      mask,
    output logic            bad,
    output logic [2:0]      fault_count,
    output logic            fault_close,
    output logic [2:0]      slots,
    output logic [4:0]      index,
    output logic            first,
    output logic            last,
    output macro_info_t     info,
    output logic            prefix_active
);

    // -------------------------------------------------------------------------
    // Fig. 5 datapath: Cuops, macro aliases (MAR), micro aliases (UAR), Auops
    // -------------------------------------------------------------------------
    // Cuops 550: four raw 72-bit lane words at the stage-16 readout of the
    // nested ROM registers. This wire is not another local register bank.
    logic [3:0][71:0] cuops;
    // MAR 580: extracted input and current context readout. `mar` is a wire,
    // selected from contexts[] and completed by the matching BAC address.
    macro_alias_t mar_input, mar;
    // UAR 562: saved operand specifications, not execution values. Mux 560
    // supplies uar_next; uar_view qualifies the old state for this row.
    micro_alias_t uar_q, uar_next;
    micro_alias_view_t uar_view;
    // Alias muxes 590 (lanes 592–598) -> Auops. These are combinational stage-16
    // results; the ID queue in decode.sv owns the next register boundary.
    auop_t auops[4];

    // -------------------------------------------------------------------------
    // Stage 15 — opcodes 504, entry-point PLA 530 and field extractor 570
    // -------------------------------------------------------------------------
    logic [87:0] bytes_in;
    logic candidate_valid, candidate_normal, image_selected;
    decode_diagnostic_t candidate_diagnostic;
    instruction_format_t instruction_format;
    typedef enum logic [1:0] {PREFIX_IDLE, PREFIX_CONSUME, PREFIX_READY} prefix_state_t;
    prefix_state_t prefix_state_q;
    assign prefix_active = (prefix_state_q != PREFIX_IDLE);
    prefixes_t prefix_accum_q, initial_prefixes, selected_prefixes;
    prefix_byte_vector_t prefix_step_vector;
    logic [3:0] prefix_step_q;
    logic multi_prefix, prefix_start, prefix_step, decode_enabled;
    logic image_abort_q; // Registered stage-16 rejection also clears prefix state.
    logic output_open_q; // An accepted partial flow retains its MS owner across clear.
    logic stream_eom_held_q; // Pin head MAR across speculative EOM until all spec U_JCC resolve.
    logic [31:0] fetch_pc, prediction_target;
    logic prediction_taken, prediction_hit;
    // Entry PLA outputs: macro resource contract, route and entry address.
    frontend_contract_t incoming_contract;
    logic [2:0] image_route, image_sequence;
    logic [15:0] image_row, image_form;
    logic choose_image, frontend_fault, short_xlat_route, short_xlat_2_route;
    logic image_pair_eligible;
    logic [4:0] image_length;
    logic [2:0] image_immediate_bytes;
    logic [10:0] image_fop11;
    logic [1:0]  image_x87_gate;
    // MAR input (combinational): decoded register names, sizes and literals
    // from field extractor 570, captured on context_push below.
    logic [31:0] relative_displacement;
    logic near_call, near_ret;
    logic invalid_encoding;

    // US5630083 Figs. 6/8: decoder 0 receives eleven opcode/operand bytes
    // beginning at its selected first-opcode mark. Prefixes are a parallel
    // annotation of the same retained instruction-buffer transaction.
    // When USE_FAST_OPC_BYTES=1, bytes [31:0] for 0/1-prefix instructions come from
    // Stage-14L `fast_opc_bytes` (2:1 mux, zero barrel shifter), while multi-prefix
    // instructions capture `prefix_opc_bytes_q` during `PREFIX_IDLE -> PREFIX_CONSUME`.
    (* extract_reset = "no" *) logic [31:0] prefix_opc_bytes_q;
    (* extract_reset = "no" *) logic        prefix_escaped_q, prefix_has_modrm_q;
    logic [31:0] fast_opc_eff;
    logic        fast_hints_eff, fast_escaped_eff, fast_has_modrm_eff;
    wire [87:0] bytes_in_shifted = 88'(decode_window.bytes >> (decode_window.lanes[0].opcode_position * 8));
    assign fast_opc_eff       = (prefix_state_q == PREFIX_READY) ? prefix_opc_bytes_q : fast_opc_bytes;
    assign fast_hints_eff     = (prefix_state_q == PREFIX_READY) ? 1'b1               : decode_window.lanes[0].fast_hints_valid;
    assign fast_escaped_eff   = (prefix_state_q == PREFIX_READY) ? prefix_escaped_q   : decode_window.lanes[0].fast_escaped;
    assign fast_has_modrm_eff = (prefix_state_q == PREFIX_READY) ? prefix_has_modrm_q : decode_window.lanes[0].fast_has_modrm;
    assign bytes_in = {bytes_in_shifted[87:32], fast_opc_eff};
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && decode_window.lanes[0].valid && decode_window.lanes[0].diagnostic == DECODE_NORMAL &&
                (!multi_prefix || prefix_state_q == PREFIX_READY)) begin
            for (int k = 0; k < 4; k++) begin
                if (int'(decode_window.lanes[0].opcode_position) + k < int'(decode_window.count)) begin
                    assert (fast_opc_eff[k*8 +: 8] === bytes_in_shifted[k*8 +: 8])
                        else $fatal(1, "full_decoder fast_opc_eff byte %0d mismatch: got=%08x ref=%08x pos=%0d",
                                    k, fast_opc_eff, bytes_in_shifted[31:0], decode_window.lanes[0].opcode_position);
                end
            end
        end
    end
`endif
    assign fetch_pc = decode_window.pc + 32'(decode_window.lanes[0].offset);
    assign image_length = decode_window.lanes[0].length;
    assign candidate_valid = decode_window.lanes[0].valid;
    assign candidate_diagnostic = decode_window.lanes[0].diagnostic;
    assign candidate_normal = candidate_valid && candidate_diagnostic == DECODE_NORMAL;

    // 15: scan instruction bytes in order for the first ITLB/PMH page-faulting byte;
    // CS.limit (#GP(0)) takes priority up to that first inaccessible byte (E146).
    // Pre-subtract `cs_limit - decode_window.pc` from registered `window_q.pc` and
    // subtract the 4-bit lane offset in a 7-bit LUT subtractor so zero 32-bit CARRY8
    // chain sits behind `cursor_q -> fetch_pc` on the `advance_valid` path (#97).
    logic        first_pf_any, fetch_pf_hit, fetch_page_fault, cs_limit_before_pf;
    logic        cs_rem_neg, cs_rem_ge32, extent_ok_pf, extent_ok_img;
    logic [3:0]  first_pf_idx, fetch_pf_err;
    logic [4:0]  fetch_pf_idx, eff_fault_span, cs_rem_lo5;
    logic [5:0]  cs_max_span;
    (* keep = "true" *) logic [32:0] base_cs_rem;
    logic [31:0] fetch_pf_raw_pc, fetch_pf_linear;
    always_comb begin
        logic [4:0] low4_sum;
        logic       pc_wraps32;
        logic [6:0] low_sub, low_sub_wrap;
        first_pf_any = 1'b0;
        first_pf_idx = 4'd0;
        fetch_pf_err = 4'd0;
        for (int b = 0; b < 16; b++) begin
            if (!first_pf_any &&
                (decode_window.lanes[0].offset + 5'(b)) < 5'd16 &&
                decode_window.page_fault[4'(decode_window.lanes[0].offset + 5'(b))]) begin
                first_pf_any = 1'b1;
                first_pf_idx = 4'(b);
                fetch_pf_err = decode_window.pf_error[4'(decode_window.lanes[0].offset + 5'(b))];
            end
        end
        base_cs_rem  = {1'b0, cs_limit} - {1'b0, decode_window.pc};
        low4_sum     = {1'b0, decode_window.pc[3:0]} + {1'b0, decode_window.lanes[0].offset[3:0]};
        pc_wraps32   = !decode_window.lanes[0].offset[4] && (&decode_window.pc[31:4]) && low4_sum[4];
        low_sub      = {1'b0, base_cs_rem[5:0]} - {2'b00, decode_window.lanes[0].offset};
        low_sub_wrap = {1'b0, cs_limit[5:0]} - {3'b000, low4_sum[3:0]};
        if (pc_wraps32) begin
            if (cs_limit[31:6] != 26'd0) begin
                cs_rem_neg  = 1'b0;
                cs_rem_ge32 = 1'b1;
                cs_rem_lo5  = 5'h1f;
            end else begin
                cs_rem_neg  = low_sub_wrap[6];
                cs_rem_ge32 = !low_sub_wrap[6] && low_sub_wrap[5];
                cs_rem_lo5  = low_sub_wrap[4:0];
            end
        end else if (base_cs_rem[32]) begin
            cs_rem_neg  = 1'b1;
            cs_rem_ge32 = 1'b0;
            cs_rem_lo5  = 5'd0;
        end else if (base_cs_rem[31:6] != 26'd0) begin
            cs_rem_neg  = 1'b0;
            cs_rem_ge32 = 1'b1;
            cs_rem_lo5  = 5'h1f;
        end else begin
            cs_rem_neg  = low_sub[6];
            cs_rem_ge32 = !low_sub[6] && low_sub[5];
            cs_rem_lo5  = low_sub[4:0];
        end
        cs_max_span        = {1'b0, cs_rem_lo5} + 6'd1;
        fetch_pf_hit       = first_pf_any && ({1'b0, first_pf_idx} < image_length);
        fetch_pf_idx       = fetch_pf_hit ? {1'b0, first_pf_idx} : 5'd0;
        eff_fault_span     = fetch_pf_hit ? ({1'b0, first_pf_idx} + 5'd1) : image_length;
        extent_ok_pf       = (eff_fault_span != 5'd0) && !cs_rem_neg &&
                             (cs_rem_ge32 || ({1'b0, eff_fault_span} <= cs_max_span));
        extent_ok_img      = (image_length != 5'd0) && !cs_rem_neg &&
                             (cs_rem_ge32 || ({1'b0, image_length} <= cs_max_span));
        cs_limit_before_pf = (!code32 && fetch_pc[31:16] != 16'd0) || !extent_ok_pf;
        fetch_page_fault   = candidate_valid && fetch_pf_hit && !cs_limit_before_pf;
        fetch_pf_raw_pc    = fetch_pc + 32'(fetch_pf_idx);
        fetch_pf_linear    = cs_base + (code32 ? fetch_pf_raw_pc : {16'd0, fetch_pf_raw_pc[15:0]});
    end

    // Code-segment limit and instruction-fetch page-fault check across Real, VM86, 16-bit PM and 32-bit PM.
    assign frontend_fault = fetch_page_fault ||
        (!code32 && fetch_pc[31:16] != 16'd0) ||
        candidate_diagnostic == DECODE_OVERLENGTH ||
        (candidate_normal && !extent_ok_img);
    assign choose_image = candidate_normal && image_selected && !frontend_fault;
    assign multi_prefix = decode_window.lanes[0].prefixes.opcode_offset > 1;
    // Fig. 6's selected vector is a single-prefix fast path. The full
    // decoder owns the multi-prefix fallback; repeated 66h/67h toggle CS.D once.
    always_comb begin
        if (prefix_state_q == PREFIX_READY) begin
            selected_prefixes = prefix_accum_q;
            selected_prefixes.operand32 = code32 ^ prefix_accum_q.operand32;
            selected_prefixes.address32 = code32 ^ prefix_accum_q.address32;
        end else begin
            selected_prefixes = decode_window.lanes[0].prefixes;
        end
    end
`ifndef SYNTHESIS
    instruction_format_t ref_instruction_format;
    assign ref_instruction_format = extract_instruction_format(
        bytes_in_shifted[31:0], selected_prefixes,
        decode_window.lanes[0].prefixes.opcode_offset,
        1'b0, 1'b0, 1'b0, 1'b1, 15
    );
    always_ff @(posedge clk) begin
        if (reset_n && candidate_normal && !frontend_fault && (!multi_prefix || prefix_state_q == PREFIX_READY)) begin
            assert (instruction_format === ref_instruction_format)
                else $fatal(1, "full_decoder CHECK_MAX_BYTES=0 format mismatch: got=%p ref=%p",
                            instruction_format, ref_instruction_format);
        end
    end
`endif
    assign prefix_step_vector = decode_window.prefix_vectors[
        5'(decode_window.lanes[0].offset) + 5'(prefix_step_q)];
    assign prefix_start = prefix_state_q == PREFIX_IDLE && multi_prefix &&
        candidate_normal && !frontend_fault && decode_enabled;
    assign prefix_step = prefix_state_q == PREFIX_CONSUME &&
        !event_inject_valid && reset_n && !clear && !stream_clear && !stop_decode;
    // Stage 15: initialize the multi-prefix accumulator.
    always_comb begin
        initial_prefixes = '0;
        initial_prefixes.present = 1;
        initial_prefixes.opcode_offset = decode_window.lanes[0].prefixes.opcode_offset;
    end
    function automatic prefixes_t fold_prefix(input prefixes_t previous,
                                              input prefix_byte_vector_t candidate);
        prefixes_t result;
        result = previous;
        result.operand32 |= candidate.operand32;
        result.address32 |= candidate.address32;
        result.locked |= candidate.locked;
        if (candidate.rep != 0) result.rep = candidate.rep;
        if (candidate.segment_valid) begin
            result.segment_valid = 1;
            result.segment = candidate.segment;
        end
        return result;
    endfunction
    // Stage 15 prefix control (US5630083 Fig. 6): hold the current window
    // until all prefix bytes have been consumed, then admit its Cuop/MAR row.
    // Stage 15: retain prefix state until admission or recovery.
    always_ff @(posedge clk) begin : prefix_state_owner
`ifndef SYNTHESIS
        if (!reset_n) begin
            prefix_opc_bytes_q <= 32'd0;
            prefix_escaped_q   <= 1'b0;
            prefix_has_modrm_q <= 1'b0;
        end
`endif
        if (!reset_n || clear || stream_clear || image_abort_q) begin
            prefix_state_q <= PREFIX_IDLE;
            prefix_accum_q <= '0;
            prefix_step_q <= 0;
        end else if (prefix_start) begin
            prefix_state_q <= PREFIX_CONSUME;
            prefix_accum_q <= fold_prefix(initial_prefixes, prefix_step_vector);
            prefix_step_q <= 1;
            prefix_opc_bytes_q <= bytes_in_shifted[31:0];
            prefix_escaped_q   <= (bytes_in_shifted[7:0] == 8'h0f);
            prefix_has_modrm_q <= raw_opc_has_modrm(bytes_in_shifted[15:0]);
        end else if (prefix_step) begin
            prefix_accum_q <= fold_prefix(prefix_accum_q, prefix_step_vector);
            prefix_step_q <= prefix_step_q + 1'b1;
            if (prefix_step_q + 1'b1 == decode_window.lanes[0].prefixes.opcode_offset)
                prefix_state_q <= PREFIX_READY;
        end else if (prefix_state_q == PREFIX_READY && advance_valid) begin
            prefix_state_q <= PREFIX_IDLE;
            prefix_accum_q <= '0;
            prefix_step_q <= 0;
        end
    end
    assign prediction_hit = decode_window.lanes[0].prediction.valid;
    assign prediction_taken = prediction_hit && decode_window.lanes[0].prediction.taken;
    assign prediction_target = decode_window.lanes[0].prediction.target;

    // Opcodes 504 -> entry-point PLA 530 / XLAT row selection, alongside
    // field extractor 570 -> macro-alias data 578. z86 combines these
    // combinational functions in field_locator; it selects memory rows rather
    // than reproducing the patent's individual opcode-driven XLAT PLAs.
    field_locator entry_and_field_extractor (
        .bytes_in({32'd0, bytes_in}),
        .selected_prefixes,
        .opcode_offset(decode_window.lanes[0].prefixes.opcode_offset),
        .fast_hints_valid(fast_hints_eff),
        .fast_escaped(fast_escaped_eff),
        .fast_has_modrm(fast_has_modrm_eff),
        .instruction_format,
        .cs_base,
        .stack32,
        .pe_mode,
        .vm86_mode,
        .facts_valid(),
        .choose(image_selected),
        .short_xlat(short_xlat_route),
        .short_xlat_2(short_xlat_2_route),
        .pair_eligible(),
        .primary_pair_eligible(image_pair_eligible),
        .invalid_encoding,
        .form(image_form),
        .route(image_route),
        .row(image_row),
        .sequence_profile(image_sequence),
        .contract(incoming_contract),
        .aliases(mar_input),
        .relative_displacement,
        .immediate_count(image_immediate_bytes),
        .classifier_facts(),
        .fop11(image_fop11),
        .x87_gate(image_x87_gate)
    );

    // -------------------------------------------------------------------------
    // Stage 15 — macro-alias data 578 and accompanying instruction metadata
    // -------------------------------------------------------------------------
    // contexts[] split: static MAR/metadata fields live in a 4-entry distributed LUTRAM
    // (`ctx_static_ram`, ~18 RAM32M16s = ~72 LUTs, written on free slot `!context_slot_live_q[tail]`),
    // while only the 136 BAC/sync-mutated bits stay in `ctx_dyn_q[4]` (captured on free slot
    // `!context_slot_live_q[i] && tail==i`, removing `advance_valid` from all 1,508 `/CE` pins, #64).
    localparam int CTX_FIFO_DEPTH = (DECODE_WIDTH == 1) ? 2 : 4;
    localparam int CTX_IDX_BITS   = $clog2(CTX_FIFO_DEPTH);
    localparam int EXPAND_LANES   = (RENAME_LANES == 1 && DECODE_WIDTH == 1) ? 2 : 4;
    typedef struct packed {
        logic        bac_ready;
        logic        stack32;
        logic [31:0] cs_base;
        logic [31:0] target;
        logic        prediction_taken;
        logic [31:0] prediction_target;
        logic [4:0]  rsb_used;
        logic [31:0] relative_ip;
    } ctx_dyn_t;
    // Strip the 136 `ctx_dyn_t` bits from `ctx_static_ram` (241b instead of 377b).
    typedef struct packed {
        logic [31:0]      pc;
        logic [4:0]       count, length, stores, loads;
        logic             serial, md, flags_state, branch, conditional, dynamic, fault_prefix, interrupt_flow;
        logic             buffered_stores;
        logic [1:0]       rep_compare;
        logic [2:0]       string_bytes;
        logic             string_source, addr32;
        logic [1:0]       branch_type;
        logic [10:0]      train_ghr, restore_ghr;
        logic [10:0]      fop11;
        logic [1:0]       x87_gate;
        logic             operand32, data_size_valid;
        logic [1:0]       data_size;
        logic [2:0]       alias_string_bytes;
        logic [1:0]       alu_alias_family;
        logic [2:0]       alu_group;
        logic [3:0]       condition;
        logic [2:0]       opreg;
        logic             opreg_valid;
        logic [2:0]       modreg;
        logic             modrm_size_valid;
        logic [1:0]       modrm_size;
        logic [2:0]       modrm;
        logic             modrm_valid, modrm_register;
        logic [31:0]      immediate;
        logic             immediate_valid;
        logic [15:0]      immediate_second;
        logic             immediate_second_valid;
        logic             ram_only_loads;
        logic [31:0]      next_ip;
        address_t         address;
        logic             base_present, index_present;
        logic [2:0]       base, index, segment;
        logic [15:0]      form;
        logic             paired, paired2;
    } ctx_static_t;
    // Strip dead branch/GHR/RSB/pair bits from `serial_contexts_ram` (250b instead of 377b).
    typedef struct packed {
        ctx_static_t      s;
        logic             stack32;
        logic [31:0]      cs_base;
    } assist_ctx_t;

    function automatic ctx_static_t pack_ctx_static(input context_t c);
        return '{
            pc: c.metadata.pc,
            count: c.metadata.count, length: c.metadata.length,
            stores: c.metadata.stores, loads: c.metadata.loads,
            serial: c.metadata.serial, md: c.metadata.md, flags_state: c.metadata.flags_state,
            branch: c.metadata.branch, conditional: c.metadata.conditional,
            dynamic: c.metadata.dynamic, fault_prefix: c.metadata.fault_prefix,
            interrupt_flow: c.metadata.interrupt_flow, buffered_stores: c.metadata.buffered_stores,
            rep_compare: c.metadata.rep_compare, string_bytes: c.metadata.string_bytes,
            string_source: c.metadata.string_source, addr32: c.metadata.addr32,
            branch_type: c.metadata.branch_type,
            train_ghr: c.metadata.train_ghr, restore_ghr: c.metadata.restore_ghr,
            fop11: c.metadata.fop11, x87_gate: c.metadata.x87_gate,
            operand32: c.aliases.operand32, data_size_valid: c.aliases.data_size_valid,
            data_size: c.aliases.data_size, alias_string_bytes: c.aliases.string_bytes,
            alu_alias_family: c.aliases.alu_alias_family, alu_group: c.aliases.alu_group,
            condition: c.aliases.condition, opreg: c.aliases.opreg, opreg_valid: c.aliases.opreg_valid,
            modreg: c.aliases.modreg, modrm_size_valid: c.aliases.modrm_size_valid,
            modrm_size: c.aliases.modrm_size, modrm: c.aliases.modrm,
            modrm_valid: c.aliases.modrm_valid, modrm_register: c.aliases.modrm_register,
            immediate: c.aliases.immediate, immediate_valid: c.aliases.immediate_valid,
            immediate_second: c.aliases.immediate_second, immediate_second_valid: c.aliases.immediate_second_valid,
            ram_only_loads: c.aliases.ram_only_loads, next_ip: c.aliases.next_ip,
            address: c.aliases.address, base_present: c.aliases.base_present,
            index_present: c.aliases.index_present, base: c.aliases.base,
            index: c.aliases.index, segment: c.aliases.segment,
            form: c.form, paired: c.paired, paired2: c.paired2
        };
    endfunction

    function automatic context_t unpack_ctx_static(input ctx_static_t s);
        context_t c;
        c = '0;
        c.metadata.pc              = s.pc;
        c.metadata.count           = s.count;
        c.metadata.length          = s.length;
        c.metadata.stores          = s.stores;
        c.metadata.loads           = s.loads;
        c.metadata.serial          = s.serial;
        c.metadata.md              = s.md;
        c.metadata.flags_state     = s.flags_state;
        c.metadata.branch          = s.branch;
        c.metadata.conditional     = s.conditional;
        c.metadata.dynamic         = s.dynamic;
        c.metadata.fault_prefix    = s.fault_prefix;
        c.metadata.interrupt_flow  = s.interrupt_flow;
        c.metadata.buffered_stores = s.buffered_stores;
        c.metadata.rep_compare     = s.rep_compare;
        c.metadata.string_bytes    = s.string_bytes;
        c.metadata.string_source   = s.string_source;
        c.metadata.addr32          = s.addr32;
        c.metadata.branch_type     = s.branch_type;
        c.metadata.train_ghr       = s.train_ghr;
        c.metadata.restore_ghr     = s.restore_ghr;
        c.metadata.fop11           = s.fop11;
        c.metadata.x87_gate        = s.x87_gate;
        c.aliases.operand32        = s.operand32;
        c.aliases.data_size_valid  = s.data_size_valid;
        c.aliases.data_size        = s.data_size;
        c.aliases.string_bytes     = s.alias_string_bytes;
        c.aliases.alu_alias_family = s.alu_alias_family;
        c.aliases.alu_group        = s.alu_group;
        c.aliases.condition        = s.condition;
        c.aliases.opreg            = s.opreg;
        c.aliases.opreg_valid      = s.opreg_valid;
        c.aliases.modreg           = s.modreg;
        c.aliases.modrm_size_valid = s.modrm_size_valid;
        c.aliases.modrm_size       = s.modrm_size;
        c.aliases.modrm            = s.modrm;
        c.aliases.modrm_valid      = s.modrm_valid;
        c.aliases.modrm_register   = s.modrm_register;
        c.aliases.immediate        = s.immediate;
        c.aliases.immediate_valid  = s.immediate_valid;
        c.aliases.immediate_second = s.immediate_second;
        c.aliases.immediate_second_valid = s.immediate_second_valid;
        c.aliases.ram_only_loads   = s.ram_only_loads;
        c.aliases.next_ip          = s.next_ip;
        c.aliases.address          = s.address;
        c.aliases.base_present     = s.base_present;
        c.aliases.index_present    = s.index_present;
        c.aliases.base             = s.base;
        c.aliases.index            = s.index;
        c.aliases.segment          = s.segment;
        c.form                     = s.form;
        c.paired                   = s.paired;
        c.paired2                  = s.paired2;
        return c;
    endfunction

    function automatic assist_ctx_t pack_assist_ctx(input context_t c);
        return '{s: pack_ctx_static(c), stack32: c.aliases.stack32, cs_base: c.aliases.cs_base};
    endfunction

    function automatic context_t unpack_assist_ctx(input assist_ctx_t a);
        context_t c;
        c = unpack_ctx_static(a.s);
        c.aliases.stack32 = a.stack32;
        c.aliases.cs_base = a.cs_base;
        return c;
    endfunction

    (* ram_style = "distributed" *) logic [$bits(ctx_static_t)-1:0] ctx_static_ram[0:CTX_FIFO_DEPTH-1];
    (* extract_reset = "no" *) ctx_dyn_t ctx_dyn_q[CTX_FIFO_DEPTH];
    logic [CTX_FIFO_DEPTH-1:0] context_slot_live_q;
`ifndef SYNTHESIS
    context_t contexts[4];
    initial for (int i = 0; i < CTX_FIFO_DEPTH; i++) ctx_static_ram[i] = '0;
`endif
    context_t decode_context, incoming_context, head_context;
    logic [1:0] context_head, context_tail;
    logic [2:0] context_used;
    logic context_push, context_pop, image_transfer, collection_ready;
    logic output_transfer;
    logic long_active_q, retain_sequence;
    logic lookup_pending_q;
    typedef struct packed {
        logic [31:0] pc;
        logic [4:0]  length;
        logic [1:0]  cause;
        logic        is_pf;
        logic [3:0]  pf_err;
        logic [31:0] pf_linear;
    } diagnostic_t;
    diagnostic_t diagnostic;
    logic fallback_pending_q;
    diagnostic_t fallback_q;

    // E8 and FF /2 are near CALL. C3 and C2 are near RET. Far forms stay on
    // the executed target; this stack is only the near return prediction.
    assign near_call = !instruction_format.escaped && (instruction_format.opcode == 8'hE8 ||
        (instruction_format.opcode == 8'hFF && instruction_format.has_modrm && mar_input.modreg == 3'b010));
    assign near_ret = !instruction_format.escaped && instruction_format.opcode inside {8'hC2, 8'hC3};

    localparam int SERIAL_CTX_DEPTH = (NR <= 16) ? 4 : 8;
    localparam int SERIAL_CTX_BITS  = $clog2(SERIAL_CTX_DEPTH);
    localparam logic [3:0] REP_CTX_SLOT = 4'd8;
    // Depth <= 9 fits in a single 16-entry LUTRAM primitive (or synchronous BRAM when
    // `SERIAL_CTX_BRAM=1`, leveraging the 1-cycle `event_inject_valid -> !event_inject_ready_q` setup):
    // slots 0..(SERIAL_CTX_DEPTH-1) store serial/FIST* contexts, slot 8 stores the latest REP string context.
    (* ram_style = "distributed" *) logic [$bits(assist_ctx_t)-1:0] serial_contexts_ram[16];
    logic [$bits(assist_ctx_t)-1:0] serial_ctx_bram_rd;
    context_t assist_context;
    (* extract_reset = "no" *) logic [31:0] serial_context_pc_q[SERIAL_CTX_DEPTH];
    (* extract_reset = "no" *) logic [31:0] serial_context_cs_base_q[SERIAL_CTX_DEPTH];
    logic [SERIAL_CTX_DEPTH-1:0] serial_context_valid_q;
    logic [SERIAL_CTX_BITS-1:0]  serial_context_wr_q, last_serial_slot_q, desc_assist_slot;
    logic [3:0]                  assist_rd_slot_c, assist_rd_slot_q;
    logic                        assist_rd_valid_c, assist_rd_valid_q;
    logic       last_rep_valid_q;
    // Compact interrupted-REP MAR fields (51 FFs instead of a duplicate 377b context_t FF copy).
    typedef struct packed {
        logic [31:0] pc;
        logic [4:0]  length;
        logic [2:0]  string_bytes;
        logic        operand32;
        logic        data_size_valid;
        logic [1:0]  data_size;
        logic [3:0]  condition;
        logic        addr32;
        logic [2:0]  segment;
    } rep_mar_t;
    rep_mar_t last_rep_mar_q;
    logic desc_assist_found;
    logic [31:0] desc_assist_pc;
    logic event_is_rep_assist, event_is_desc_assist, event_is_fp_assist, event_is_assist;
    assign event_is_rep_assist  = event_vector == FAULT_ASSIST && event_length != 5'd0;
    assign event_is_desc_assist = event_vector == FAULT_DESC_ASSIST && event_length != 5'd0;
    assign event_is_fp_assist   = event_vector == FAULT_FP_ASSIST && event_length != 5'd0;
    assign event_is_assist      = event_is_rep_assist || event_is_desc_assist || event_is_fp_assist;
    assign desc_assist_pc       = (event_saved_ip - 32'(event_length)) & (code32 ? 32'hffff_ffff : 32'h0000_ffff);

    // Stage 15: match the retiring serial/FIST* instruction's exact {cs_base, pc} MAR/metadata slot
    // or select dedicated slot 8 for 2C5D fast-string REP fallback assists.
    // Latch `assist_rd_slot_q` on the setup cycle (`event_inject_valid && !event_inject_ready_q`)
    // so the accepting cycle reads `serial_contexts_ram` from a 4-bit local FF (#102, 1,963 EPs).
    always_comb begin : assist_context_lookup
        logic [SERIAL_CTX_BITS-1:0] slot;
        slot = '0;
        desc_assist_found = 1'b0;
        desc_assist_slot = last_serial_slot_q;
        for (int idx = 0; idx < SERIAL_CTX_DEPTH; idx++) begin
            slot = serial_context_wr_q + SERIAL_CTX_BITS'(idx);
            if (serial_context_valid_q[slot] && serial_context_pc_q[slot] == desc_assist_pc &&
                serial_context_cs_base_q[slot] == cs_base) begin
                desc_assist_found = 1'b1;
                desc_assist_slot = slot;
            end
        end
        assist_rd_slot_c  = event_is_rep_assist ? REP_CTX_SLOT : 4'(desc_assist_slot);
        assist_rd_valid_c = event_is_rep_assist ? last_rep_valid_q : serial_context_valid_q[desc_assist_slot];
        assist_context    = assist_rd_valid_q ?
            unpack_assist_ctx(assist_ctx_t'(SERIAL_CTX_BRAM ? serial_ctx_bram_rd : serial_contexts_ram[assist_rd_slot_q])) : '0;
    end

    // Stage 15: assemble normal decode MAR/context (`decode_context`, independent of
    // `rob/events/vector_reg`) and overlay `event_inject_valid` for `incoming_context`.
    always_comb begin
        decode_context = '0;
        decode_context.form = image_form;
        decode_context.metadata.pc = fetch_pc;
        decode_context.metadata.fop11 = image_fop11;
        decode_context.metadata.x87_gate = image_x87_gate;
        decode_context.metadata.length = image_length;
        decode_context.metadata.serial = incoming_contract.serial;
        decode_context.metadata.flags_state = incoming_contract.flags_state;
        decode_context.metadata.dynamic = incoming_contract.dynamic;
        decode_context.metadata.fault_prefix = image_sequence == SEQUENCE_FRAME_SS_PREFIX;
        decode_context.metadata.interrupt_flow = image_sequence == SEQUENCE_INTERRUPT;
        decode_context.metadata.buffered_stores = incoming_contract.dynamic && incoming_contract.buffered_stores;
        decode_context.metadata.rep_compare = (!instruction_format.escaped &&
            (instruction_format.opcode inside {8'ha6, 8'ha7, 8'hae, 8'haf})) ?
            instruction_format.prefixes.rep : 2'd0;
        decode_context.metadata.string_bytes = mar_input.string_bytes;
        decode_context.metadata.string_source = !instruction_format.escaped &&
            (instruction_format.opcode inside {8'h6e, 8'h6f, 8'ha4, 8'ha5, 8'ha6, 8'ha7, 8'hac, 8'had});
        decode_context.metadata.addr32 = instruction_format.prefixes.address32;
        decode_context.metadata.count = incoming_contract.count;
        decode_context.metadata.loads = incoming_contract.loads;
        decode_context.metadata.stores = incoming_contract.stores;
        decode_context.metadata.md = incoming_contract.md;
        decode_context.metadata.branch = incoming_contract.branch_kind != 0;
        decode_context.metadata.conditional = incoming_contract.conditional;
        decode_context.metadata.prediction_taken = prediction_taken;
        decode_context.metadata.prediction_target = prediction_target;
        decode_context.metadata.train_ghr = decode_window.lanes[0].prediction.train_ghr;
        decode_context.metadata.restore_ghr = decode_window.lanes[0].prediction.restore_ghr;
        decode_context.bac_ready = !decode_context.metadata.branch;
        // 00 conditional, 01 return, 10 call, 11 other unconditional.
        decode_context.metadata.branch_type = near_ret ? 2'b01 : near_call ? 2'b10 :
            incoming_contract.conditional ? 2'b00 : 2'b11;
        decode_context.aliases = mar_input;
        decode_context.aliases.next_ip = fetch_pc + 32'(image_length);
        decode_context.paired = pair_selected;
        decode_context.paired2 = pair2_selected;
        decode_context.metadata.rsb_used = rsb_used;

        incoming_context = decode_context;
        if (event_inject_valid) begin
            if (event_is_rep_assist) begin
                incoming_context = assist_context;
                incoming_context.bac_ready = 1;
                incoming_context.paired = 0;
                incoming_context.paired2 = 0;
            end else if (event_is_desc_assist || event_is_fp_assist) begin
                incoming_context = assist_context;
                incoming_context.bac_ready = 1;
                incoming_context.paired = 0;
                incoming_context.paired2 = 0;
                incoming_context.metadata.count = 1;
                incoming_context.metadata.serial = 1;
                incoming_context.metadata.flags_state = 1'b0;
                incoming_context.metadata.buffered_stores = 1'b1;
                incoming_context.metadata.dynamic = 1;
            end else begin
                incoming_context = '0;
                incoming_context.form = 16'hffff;
                incoming_context.bac_ready = 1;
                incoming_context.metadata.pc = event_saved_ip - 32'(event_length);
                incoming_context.metadata.length = (event_length != 5'd0) ? event_length :
                    ((last_rep_valid_q && last_rep_mar_q.pc == event_saved_ip) ? last_rep_mar_q.length : 5'd0);
                incoming_context.metadata.count = 1;
                incoming_context.metadata.serial = 1;
                incoming_context.metadata.flags_state = 1'b0;
                incoming_context.metadata.buffered_stores = 1'b1;
                incoming_context.metadata.dynamic = 1;
                incoming_context.metadata.interrupt_flow = 1;
                // 15: event delivery owns a serialized control transfer.
                // It bypasses BAC (bac_ready above) but must still request
                // the retirement redirect under the newly published CS.
                incoming_context.metadata.branch = 1;
                incoming_context.metadata.branch_type = 2'b11;
                incoming_context.aliases.immediate = {24'd0, event_vector};
                incoming_context.aliases.immediate_valid = 1;
                incoming_context.aliases.next_ip = event_saved_ip;
                incoming_context.aliases.cs_base = cs_base;
                incoming_context.aliases.stack32 = stack32;
                // 15/16: preserve interrupted REP MAR fields (`LOADMAR` at 1EDC/1EE0/1EEC/1EF4
                // -> 3012/3592/361D) so M_OPSZ, ASZ (ECX/ESI/EDI width), `@MCOND`, and segment
                // override match the interrupted string macro rather than defaulting to 16-bit word.
                if (last_rep_valid_q) begin
                    incoming_context.aliases.string_bytes    = last_rep_mar_q.string_bytes;
                    incoming_context.aliases.operand32       = last_rep_mar_q.operand32;
                    incoming_context.aliases.data_size_valid = last_rep_mar_q.data_size_valid;
                    incoming_context.aliases.data_size       = last_rep_mar_q.data_size;
                    incoming_context.aliases.condition       = last_rep_mar_q.condition;
                    incoming_context.aliases.address.addr32  = last_rep_mar_q.addr32;
                    incoming_context.aliases.segment         = last_rep_mar_q.segment;
                end
            end
        end
        incoming_context.metadata.rsb_used = rsb_used;
    end

    // Stage 15 selects fault priority and extent once, before holding it.
    assign diagnostic = '{
        pc:        fetch_pc,
        length:    frontend_fault ? 5'd1 : image_length,
        cause:     (frontend_fault || candidate_diagnostic == DECODE_OVERLENGTH) ? 2'(BAD_CODE_LIMIT) :
                   (invalid_encoding || candidate_diagnostic == DECODE_UNKNOWN) ? 2'(BAD_ENCODING) : 2'(BAD_UNSUPPORTED),
        is_pf:     fetch_page_fault,
        pf_err:    fetch_pf_err,
        pf_linear: fetch_pf_linear
    };

    // -------------------------------------------------------------------------
    // Stage 15 — XLAT PLAs 510–516 and Cuop registers 550 (MS 128 owner)
    // -------------------------------------------------------------------------
    // XLAT rows and the UROM share the MS's four lane ROMs (ms.sv). This
    // decoder selects the row (Fig. 5 mux 540 becomes the ROM address) and
    // receives the registered Cuops and row predecode in stage 16. The MS
    // stop owner, loop counter and resume arbitration are MS unit 534.
    logic image_ready, image_valid, image_continue;
    // Instance-driven status is a net; fault-injection release must expose
    // the sequencer's current driver, without waiting for another transition.
    wire image_error;
    wire [3:0] image_mask;
    logic [15:0] image_context, image_target;
    cuop_sequence_t [3:0] lane_sequencing;
    logic [3:0] image_fields_supported, image_uar_load;
    logic [3:0][1:0] image_uar_lane, image_loop_command;
    micro_alias_t [3:0] image_uar_donor;
    cuop_row_sequence_t image_row_sequence;
`ifndef SYNTHESIS
    logic image_static_valid;
`endif
    logic [31:0] image_row_token;
    logic [15:0] image_row_fallthrough, image_row_uip;
    // Stage-16 row decisions feed the stage-15 MS owner on acceptance.
    // Declare feedback before its sequential consumers for four-state tools.
    cuop_sequence_t image_terminal_control;
    logic image_supported, image_end, image_abort;
    logic [4:0] image_count;

    // 15: request an XLAT row for an accepted macro, or the event delivery
    // flow for an injected assist.
    assign ms_lookup_valid = (advance_valid && choose_image) || (event_inject_valid && event_inject_ready);
    assign ms_lookup.route = event_inject_valid ?
        (event_is_assist ? ROUTE_MSROM : EVENT_DELIVERY_ROUTE) : image_route;
    assign ms_lookup.row = event_inject_valid ?
        (event_is_fp_assist ? FP_ASSIST_ROW : event_is_desc_assist ? DESC_ASSIST_ROW :
         event_is_rep_assist ? REP_ASSIST_ROW :
         pe_mode ? PM_EVENT_DELIVERY_ROW : EVENT_DELIVERY_ROW) : image_row;
    assign ms_lookup.form = event_inject_valid ?
        (event_is_assist ? assist_context.form : 16'hffff) : image_form;
    assign ms_lookup_streaming = event_inject_valid ? 1'b1 : incoming_context.metadata.dynamic;
    assign ms_entry_valid = advance_valid && choose_image;
    assign image_ready = ms_lookup_ready;
    // 16: unpack the registered row from the MS lane ROMs.
    assign image_valid = ms_row_valid;
    assign ms_row_ready = collection_ready;
    assign image_error = ms_row.error;
    assign image_mask = ms_row.mask;
    assign cuops = ms_row.words;
    assign image_row_sequence = ms_row.row_sequence;
    assign image_context = ms_row.form;
    assign image_continue = ms_row.row_continue;
    assign image_target = ms_row.target;
    assign image_row_token = ms_row.token;
    assign image_row_fallthrough = ms_row.fallthrough;
    assign image_row_uip = ms_row.row_uip;
    // 16 acceptance -> MS unit 534: row validity and the terminal row's local
    // loop command.
    assign ms_accept_supported = image_supported;
    assign ms_accept_loop_command = image_loop_command[2'(image_count - 5'd1)];

    // -------------------------------------------------------------------------
    // Stage 15 — Cuop 550 / MAR 580 capture and z86 admission control
    // -------------------------------------------------------------------------
    // C7 §7.3.3: insn 0 → decoder 0, insn 1 → decoder 1 in order. Decoder 1
    // is any complete 1-µop XLAT row. The classifier supplies this static
    // contract alongside the form, so the buffer's pair/drain decision does
    // not loop through the separate whole-form contract lookup.
    // MS and decoder-0 branches exclude decoder 1. A terminal four-Cuop XLAT
    // row may pair with its one-Cuop successor. A limited miss is not issued;
    // the successor stays at the head (resteer to D0).
    (* keep = "true" *) logic pair_pre_cls_k, advance_diag_k, advance_norm_choose_k, advance_norm_miss_k;
    wire primary_quiet_cond = !incoming_contract.branch_kind[1] &&
        (!incoming_contract.branch_kind[0] ||
         (incoming_contract.conditional && !incoming_contract.serial &&
          (prediction_hit || !prediction_enabled || !relative_displacement[31])));
    assign pair_pre_cls_k = candidate_normal && !frontend_fault &&
        !prediction_taken &&
        !multi_prefix && !long_active_q && !fallback_pending_q && !event_inject_valid;
    assign pair_eligible = pair_pre_cls_k && image_selected && image_pair_eligible && primary_quiet_cond;

    // Registered Cuops and MAR contexts feed expansion below. Only queue
    // acceptance advances the lookup/context owners.
    // Fig. 9 steering admits complete candidates or explicit diagnostics.
    // Partial trailing bytes never reach this acceptance path.
    // Shannon-expand non-classifier terms (`advance_*_k`) so late `(image_selected, short_xlat_route)`
    // traverse only a single LUT6 to form `advance_valid`.
    assign decode_enabled = reset_n && !clear && !stream_clear && !image_abort_q && !stop_decode &&
        !long_active_q && !fallback_pending_q && !event_inject_valid;
    assign advance_diag_k = candidate_valid && decode_enabled &&
        (frontend_fault || candidate_diagnostic != DECODE_NORMAL) && !lookup_pending_q;
    assign advance_norm_choose_k = candidate_normal && decode_enabled && !frontend_fault &&
        (prefix_state_q == PREFIX_IDLE ? !multi_prefix : prefix_state_q == PREFIX_READY) &&
        image_ready && (context_used < 3'(CTX_FIFO_DEPTH));
    assign advance_norm_miss_k = candidate_normal && decode_enabled && !frontend_fault &&
        (prefix_state_q == PREFIX_IDLE ? !multi_prefix : prefix_state_q == PREFIX_READY) &&
        !lookup_pending_q;
    wire single_beat_xlat = (EXPAND_LANES == 2) ? short_xlat_2_route : short_xlat_route;
    assign advance_valid = advance_diag_k ||
        (image_selected ? (advance_norm_choose_k && (single_beat_xlat || !lookup_pending_q)) : advance_norm_miss_k);
    assign advance_length = frontend_fault ? 5'd1 : image_length;
    // Stage 15 extracts branch facts; address arithmetic and prediction are
    // owned by BAC after its input register.
    // Fast 2-LUT branch predicates bypass 15-level `decode_classify` on Stage-15
    // `early_take_lane[0]`, `cond_take_lane[0]`, and `bac.id_spec_{push,pop}`.
    logic fast_rel_or_near_ind, fast_cond_op, fast_spec_route_ok, fast_spec_valid_c;
    assign fast_cond_op = (!instruction_format.escaped &&
        (instruction_format.opcode[7:4] == 4'h7 || instruction_format.opcode[7:2] == 6'b1110_00)) ||
        (instruction_format.escaped && instruction_format.opcode[7:4] == 4'h8);
    assign fast_rel_or_near_ind = fast_cond_op || (!instruction_format.escaped &&
        ((instruction_format.opcode inside {8'hc2, 8'hc3, 8'he8, 8'he9, 8'heb}) ||
         (instruction_format.opcode == 8'hff && instruction_format.has_modrm &&
          (mar_input.modreg inside {3'd2, 3'd4}))));
    assign fast_spec_route_ok =
        ((!instruction_format.escaped && instruction_format.opcode == 8'hff) ?
         (mar_input.modrm_register || !lookup_pending_q) : 1'b1) &&
        ((EXPAND_LANES == 2 && !instruction_format.escaped &&
          (instruction_format.opcode inside {8'hc2, 8'hc3, 8'he8})) ? !lookup_pending_q : 1'b1);
    assign fast_spec_valid_c = candidate_normal && decode_enabled && !frontend_fault &&
        !selected_prefixes.locked &&
        (prefix_state_q == PREFIX_IDLE ? !multi_prefix : prefix_state_q == PREFIX_READY) &&
        image_ready && (context_used < 3'(CTX_FIFO_DEPTH)) && fast_spec_route_ok && prediction_taken;
    assign branch_primary_valid = advance_valid && choose_image &&
        (incoming_context.metadata.branch || incoming_context.metadata.prediction_taken);
    // Stage 15: form the BAC request for the accepted macro.
    always_comb begin
        branch_primary = '0;
        branch_primary.pc = fetch_pc;
        branch_primary.length = image_length;
        branch_primary.payload = incoming_contract.branch_kind == 3 ?
            mar_input.immediate : relative_displacement;
        branch_primary.kind = incoming_contract.branch_kind;
        branch_primary.token = context_tail;
        branch_primary.conditional = incoming_contract.conditional;
        branch_primary.serial = incoming_contract.serial;
        branch_primary.wide = incoming_contract.wide;
        branch_primary.operand32 = instruction_format.prefixes.operand32;
        branch_primary.near_call = near_call;
        branch_primary.near_ret = near_ret;
        branch_primary.prediction_enabled = prediction_enabled;
        branch_primary.prediction_hit = prediction_hit;
        branch_primary.prediction_taken = prediction_taken;
        branch_primary.rsb_spec_applied = decode_window.lanes[0].prediction.rsb_spec_applied;
        branch_primary.prediction_target = prediction_target;
        branch_primary.fast_spec_valid = fast_spec_valid_c;
        branch_primary.fast_early_take = candidate_normal && !frontend_fault &&
            !selected_prefixes.locked && prediction_taken && fast_rel_or_near_ind;
        branch_primary.fast_cond = candidate_normal && !frontend_fault &&
            !selected_prefixes.locked && fast_cond_op;
    end
`ifndef SYNTHESIS
    // Simulation-only stage-15 BAC admission checks.
    always_ff @(posedge clk) begin
        if (advance_valid && choose_image && !frontend_fault)
            assert (candidate_normal &&
                    image_length == instruction_format.immediate_offset + 5'(image_immediate_bytes))
            else $fatal(1, "ILD/semantic decoder length disagreement pc=%h marked=%0d decoded=%0d bytes=%h",
                fetch_pc, image_length, instruction_format.immediate_offset + 5'(image_immediate_bytes), bytes_in);
        if (advance_valid && choose_image && incoming_context.metadata.branch)
            assert ((!pair_selected && !pair2_selected) ||
                    (incoming_contract.branch_kind == 2'd1 && incoming_contract.conditional &&
                     !incoming_contract.serial && !incoming_context.metadata.prediction_taken &&
                     (prediction_hit || !prediction_enabled || !relative_displacement[31])))
            else $fatal(1, "Decoder-0 non-quiet branch unexpectedly paired with simple decoders");
        if (advance_valid && pair2_selected)
            assert (pair_selected)
            else $fatal(1, "Decoder 2 paired without decoder 1");
    end
`endif

    // Stage 15: register event-injection readiness so ROB/allocator clear and
    // MS lookup readiness never form a combinational round-trip back into ROB
    // event seeding (`native_event_seed` -> CR2/RRF/committed_state). While
    // `event_inject_valid` is asserted, `decode_enabled` is 0, so no normal
    // instruction can start an MS lookup or push a context before the next edge.
    logic event_inject_ready_q;
    always_ff @(posedge clk) begin : event_inject_handshake
        if (!reset_n) begin
            assist_rd_slot_q  <= 4'd0;
            assist_rd_valid_q <= 1'b0;
        end else if (event_inject_valid && !event_inject_ready_q) begin
            assist_rd_slot_q  <= assist_rd_slot_c;
            assist_rd_valid_q <= assist_rd_valid_c;
        end
        if (!reset_n || clear || stream_clear || image_abort_q || event_inject_ready_q)
            event_inject_ready_q <= 1'b0;
        else
            event_inject_ready_q <= EVENT_DELIVERY_PRESENT && event_inject_valid && image_ready &&
                !long_active_q && !lookup_pending_q && !fallback_pending_q && context_used < 3'(CTX_FIFO_DEPTH);
    end
    assign event_inject_ready = event_inject_ready_q;
`ifndef SYNTHESIS
    // Simulation-only check: registered event_inject_ready_q still finds the
    // decoder/MS idle on the accepting edge.
    always_ff @(posedge clk) begin
        if (reset_n && !clear && !stream_clear && !image_abort_q &&
            event_inject_valid && event_inject_ready_q)
            assert (image_ready && !long_active_q && !lookup_pending_q &&
                    !fallback_pending_q && context_used < 3'(CTX_FIFO_DEPTH))
            else $fatal(1, "Registered event_inject_ready_q fired while decoder/MS not ready");
    end
`endif
    assign context_push = (advance_valid && choose_image) || (event_inject_valid && event_inject_ready);

    // A redirected admitted CALL/branch still owns its not-yet-delivered MS
    // tail. Long flows exclude younger lookup contexts until their final beat.
    // Clear blocks a new stage-16 enqueue. Only a prefix accepted on an
    // earlier edge can own a surviving tail; both predicates are registers.
    // Do not feed expansion's current END/rejection decision into lookup kill.
    assign retain_sequence = long_active_q && output_open_q;
    assign sequence_clear = stream_clear || image_abort_q || (clear && !retain_sequence);
    // Stage 15 admission / stage 16 completion: retain long-flow ownership
    // (including across speculative-microbranch EOM hold so MAR stays pinned for JEClear).
    wire stream_eom_release = stream_eom_held_q && ms_eom_hold_release && !micro_redirect_valid;
    always_ff @(posedge clk) begin
        if (!reset_n || sequence_clear) begin
            long_active_q     <= 0;
            stream_eom_held_q <= 0;
        end else if (micro_redirect_valid) begin
            stream_eom_held_q <= 0;
        end else begin
            if (stream_eom_release) begin
                stream_eom_held_q <= 0;
                long_active_q     <= 0;
            end else if (image_transfer && image_end && image_supported && ms_enter_eom_hold) begin
                stream_eom_held_q <= 1;
            end else if (output_transfer && last) begin
                long_active_q <= 0;
            end
            if (context_push && (event_inject_valid || !single_beat_xlat))
                long_active_q <= 1;
        end
    end

    // MAR 580: one shared alias record per instruction, held beside its Cuops.
    // The existing four-context FIFO preserves order through stalls; a long
    // MS flow keeps its head aliases until its last accepted row.
    // Stage 15 install / stage 16 release: own the ordered MAR/context bank.
    // Free-slot capture (`!context_slot_live_q[tail]`) writes `ctx_static_ram` and
    // `ctx_dyn_q` without `advance_valid` on WE/CE; live slots only accept BAC/sync updates.
    ctx_dyn_t incoming_ctx_dyn;
    assign incoming_ctx_dyn = '{
        bac_ready:         incoming_context.bac_ready,
        stack32:           incoming_context.aliases.stack32,
        cs_base:           incoming_context.aliases.cs_base,
        target:            incoming_context.metadata.target,
        prediction_taken:  incoming_context.metadata.prediction_taken,
        prediction_target: incoming_context.metadata.prediction_target,
        rsb_used:          incoming_context.metadata.rsb_used,
        relative_ip:       incoming_context.aliases.relative_ip
    };
    always_ff @(posedge clk) begin : write_ctx_static_ram
        if (!context_slot_live_q[CTX_IDX_BITS'(context_tail)])
            ctx_static_ram[CTX_IDX_BITS'(context_tail)] <= pack_ctx_static(incoming_context);
    end
    for (genvar ci = 0; ci < CTX_FIFO_DEPTH; ci++) begin : gen_ctx_dyn
        always_ff @(posedge clk) begin : update_ctx_dyn
`ifndef SYNTHESIS
            if (!reset_n) begin
                ctx_dyn_q[ci] <= '0;
            end else
`endif
            if (!context_slot_live_q[ci]) begin
                if (context_tail == 2'(ci))
                    ctx_dyn_q[ci] <= incoming_ctx_dyn;
            end else if (!sequence_clear) begin
                if (bac_result_valid && bac_result.token == 2'(ci)) begin
                    ctx_dyn_q[ci].target            <= bac_result.target;
                    ctx_dyn_q[ci].prediction_taken  <= bac_result.prediction_taken;
                    ctx_dyn_q[ci].prediction_target <= bac_result.prediction_target;
                    ctx_dyn_q[ci].rsb_used          <= bac_result.rsb_used;
                    ctx_dyn_q[ci].relative_ip       <= bac_result.relative_ip;
                    ctx_dyn_q[ci].bac_ready         <= 1'b1;
                end else if (bac_address_valid && bac_address.token == 2'(ci)) begin
                    ctx_dyn_q[ci].target      <= bac_address.target;
                    ctx_dyn_q[ci].relative_ip <= bac_address.relative_ip;
                end
                if (sasz_sync_valid && context_used != 3'd0 && context_head == 2'(ci))
                    ctx_dyn_q[ci].stack32 <= sasz_sync_stack32;
                if (cs_base_sync_valid && context_used != 3'd0 && context_head == 2'(ci))
                    ctx_dyn_q[ci].cs_base <= cs_base_sync_value;
            end
        end
    end
    always_ff @(posedge clk) begin : context_fifo_ctrl
        if (!reset_n) begin
            context_head <= 0;
            context_tail <= 0;
            context_used <= 0;
            context_slot_live_q <= '0;
`ifndef SYNTHESIS
            contexts <= '{default: '0};
`endif
        end else if (sequence_clear) begin
            context_head <= 0;
            context_tail <= 0;
            context_used <= 0;
            context_slot_live_q <= '0;
        end else begin
`ifndef SYNTHESIS
            if (bac_result_valid) begin
                contexts[bac_result.token].metadata.target <= bac_result.target;
                contexts[bac_result.token].metadata.prediction_taken <= bac_result.prediction_taken;
                contexts[bac_result.token].metadata.prediction_target <= bac_result.prediction_target;
                contexts[bac_result.token].metadata.rsb_used <= bac_result.rsb_used;
                contexts[bac_result.token].aliases.relative_ip <= bac_result.relative_ip;
                contexts[bac_result.token].bac_ready <= 1;
            end
            if (bac_address_valid) begin
                contexts[bac_address.token].metadata.target <= bac_address.target;
                contexts[bac_address.token].aliases.relative_ip <= bac_address.relative_ip;
            end
            if (sasz_sync_valid && context_used != 0)
                contexts[context_head].aliases.stack32 <= sasz_sync_stack32;
            if (cs_base_sync_valid && context_used != 0)
                contexts[context_head].aliases.cs_base <= cs_base_sync_value;
`endif
            if (context_pop) begin
                context_slot_live_q[CTX_IDX_BITS'(context_head)] <= 1'b0;
                context_head <= (CTX_FIFO_DEPTH == 2) ? {1'b0, ~context_head[0]} : (context_head + 2'd1);
            end
            if (context_push) begin
                assert (!context_slot_live_q[CTX_IDX_BITS'(context_tail)])
                    else $fatal(1, "full_decoder context_push into already-live slot %0d", context_tail);
`ifndef SYNTHESIS
                contexts[context_tail] <= incoming_context;
`endif
                context_slot_live_q[CTX_IDX_BITS'(context_tail)] <= 1'b1;
                context_tail <= (CTX_FIFO_DEPTH == 2) ? {1'b0, ~context_tail[0]} : (context_tail + 2'd1);
            end
            context_used <= context_used + 3'(context_push) - 3'(context_pop);
            assert (context_used <= 3'(CTX_FIFO_DEPTH));
        end
    end

    // Stage 15: record only serial instructions (1639/microcode 0D55) and memory FIST/FISTP
    // (DB /2,/3; DF /2,/3,/7), the only non-serial instructions that can raise FAULT_FP_ASSIST.
    // Read `decode_context` / `fetch_pc` / `incoming_contract` directly (writes only occur when
    // `!event_inject_valid`), severing the false `rob/events/vector_reg` cone into `full_decoder`.
    wire record_assist_context = incoming_contract.serial ||
        (!instruction_format.escaped && instruction_format.opcode[7:3] == 5'b11011 &&
         image_fop11[7:6] != 2'b11 &&
         ((image_fop11[10:8] == 3'd3 && (image_fop11[5:3] inside {3'd2, 3'd3})) ||
          (image_fop11[10:8] == 3'd7 && (image_fop11[5:3] inside {3'd2, 3'd3, 3'd7}))));
    logic                       assist_wr_hit;
    logic [SERIAL_CTX_BITS-1:0] assist_wr_slot;
    // Stage 15: deduplicate assist context slot by {cs_base, pc} so repeated speculative FIST/FISTP loop
    // iterations update in place without evicting older unretired assist candidates.
    always_comb begin : assist_context_wr_slot
        assist_wr_hit  = 1'b0;
        assist_wr_slot = serial_context_wr_q;
        for (int idx = 0; idx < SERIAL_CTX_DEPTH; idx++) begin
            if (serial_context_valid_q[idx] && serial_context_pc_q[idx] == fetch_pc &&
                serial_context_cs_base_q[idx] == cs_base) begin
                assist_wr_hit  = 1'b1;
                assist_wr_slot = SERIAL_CTX_BITS'(idx);
            end
        end
    end
    wire incoming_is_rep_str = incoming_contract.dynamic &&
        mar_input.string_bytes != 3'd0;
    // Stage 15 -> 16 (T7): pipeline 250b serial/FIST*/REP assist-context write by one
    // clock so `decode_context` never drives `serial_ctx_bram` combinationally in Stage 15.
    // Stage 16 reconstructs the 250b payload from `ctx_static_ram[assist_wr_ctx_idx_q]`
    // (written on the same Stage-15 `context_push` edge and untouched on cycle t+1) plus
    // registered `{stack32, cs_base}` (~40 FFs total). Assists only read at Stage 93.
    logic                    assist_wr_pend_q;
    logic [3:0]              assist_wr_addr_q;
    logic [CTX_IDX_BITS-1:0] assist_wr_ctx_idx_q;
    logic                    assist_wr_stack32_q;
    logic [31:0]             assist_wr_cs_base_q;
    assist_ctx_t             assist_wr_data_s16;
`ifndef SYNTHESIS
    assist_ctx_t             assist_wr_ref_q;
`endif
    assign assist_wr_data_s16 = '{
        s:       ctx_static_t'(ctx_static_ram[assist_wr_ctx_idx_q]),
        stack32: assist_wr_stack32_q,
        cs_base: assist_wr_cs_base_q
    };
    always_ff @(posedge clk) begin : assist_context_wr_pipe
        if (!reset_n) begin
            assist_wr_pend_q    <= 1'b0;
            assist_wr_addr_q    <= 4'd0;
            assist_wr_ctx_idx_q <= '0;
            assist_wr_stack32_q <= 1'b0;
            assist_wr_cs_base_q <= 32'd0;
`ifndef SYNTHESIS
            assist_wr_ref_q     <= '0;
`endif
        end else begin
            assist_wr_pend_q <= context_push && !event_inject_valid && !assist_freeze &&
                (incoming_is_rep_str || record_assist_context);
            if (context_push && !event_inject_valid && !assist_freeze &&
                (incoming_is_rep_str || record_assist_context)) begin
                assist_wr_addr_q    <= incoming_is_rep_str ? REP_CTX_SLOT : 4'(assist_wr_slot);
                assist_wr_ctx_idx_q <= CTX_IDX_BITS'(context_tail);
                assist_wr_stack32_q <= decode_context.aliases.stack32;
                assist_wr_cs_base_q <= decode_context.aliases.cs_base;
`ifndef SYNTHESIS
                assist_wr_ref_q     <= pack_assist_ctx(decode_context);
`endif
            end
        end
    end
    if (SERIAL_CTX_BRAM) begin : gen_serial_ctx_bram
        (* ram_style = "block" *) logic [$bits(assist_ctx_t)-1:0] serial_ctx_bram[16];
        logic [3:0] serial_ctx_raddr;
        assign serial_ctx_raddr = (event_inject_valid && !event_inject_ready_q) ? assist_rd_slot_c : assist_rd_slot_q;
        always_ff @(posedge clk) begin : assist_context_bram_rw
            if (reset_n && assist_wr_pend_q)
                serial_ctx_bram[assist_wr_addr_q] <= assist_wr_data_s16;
            serial_ctx_bram_rd <= serial_ctx_bram[serial_ctx_raddr];
        end
    end else begin : no_serial_ctx_bram
        assign serial_ctx_bram_rd = '0;
    end
    always_ff @(posedge clk) begin : assist_context_ram_write
        if ((!SERIAL_CTX_BRAM
`ifndef SYNTHESIS
             || 1'b1
`endif
            ) && reset_n && assist_wr_pend_q)
            serial_contexts_ram[assist_wr_addr_q] <= assist_wr_data_s16;
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && assist_wr_pend_q)
            assert (assist_wr_data_s16 === assist_wr_ref_q)
                else $fatal(1, "full_decoder Stage-16 assist_wr_data_s16 diverged from Stage-15 decode_context");
        if (SERIAL_CTX_BRAM && reset_n && !clear && !stream_clear && !image_abort_q &&
                event_inject_valid && event_inject_ready_q && assist_rd_valid_q)
            assert (serial_ctx_bram_rd === serial_contexts_ram[assist_rd_slot_q])
                else $fatal(1, "full_decoder SERIAL_CTX_BRAM mismatch on slot %0d", assist_rd_slot_q);
    end
`endif

    // Stage 15: retain admitted serial/FIST* {cs_base, pc} tags and compact REP MAR fields.
    always_ff @(posedge clk) begin : assist_context_tags
        if (!reset_n) begin
            last_rep_valid_q <= 1'b0;
            serial_context_valid_q <= '0;
            serial_context_wr_q <= '0;
            last_serial_slot_q <= '0;
        end else if (context_push && !event_inject_valid && !assist_freeze) begin
            if (incoming_is_rep_str) begin
                last_rep_valid_q <= 1'b1;
                last_rep_mar_q <= '{
                    pc:              fetch_pc,
                    length:          image_length,
                    string_bytes:    mar_input.string_bytes,
                    operand32:       mar_input.operand32,
                    data_size_valid: mar_input.data_size_valid,
                    data_size:       mar_input.data_size,
                    condition:       mar_input.condition,
                    addr32:          mar_input.address.addr32,
                    segment:         mar_input.segment
                };
            end else if (record_assist_context) begin
                serial_context_pc_q[assist_wr_slot] <= fetch_pc;
                serial_context_cs_base_q[assist_wr_slot] <= cs_base;
                serial_context_valid_q[assist_wr_slot] <= 1'b1;
                if (incoming_contract.serial)
                    last_serial_slot_q <= assist_wr_slot;
                if (!assist_wr_hit)
                    serial_context_wr_q <= serial_context_wr_q + SERIAL_CTX_BITS'(1);
            end
        end
`ifndef SYNTHESIS
        if (reset_n && event_inject_valid && event_inject_ready && event_is_fp_assist)
            assert (desc_assist_found)
                else $fatal(1, "FP assist PC %h missed serial_contexts_ram (vector=%h)", desc_assist_pc, event_vector);
`endif
    end
    // stage-15 boundary as Cuops/MAR; they cannot bypass directly to the queue.
    // Stage 15: capture fallback diagnostic identity.
    always_ff @(posedge clk) begin
        if (!reset_n || stream_clear || clear) begin
            fallback_pending_q <= 0;
            fallback_q <= '0;
        end else begin
            if (fallback_pending_q && ready) fallback_pending_q <= 0;
            if (advance_valid && !choose_image) begin
                fallback_pending_q <= 1;
                fallback_q <= diagnostic;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 16 — registered Cuop/MAR readout
    // -------------------------------------------------------------------------
    // Accepted Cuop count in this macro; supplies row index and first-row
    // qualification. head_context is the combinational MAR-bank readout.
    logic [4:0] image_received_q;
    decode_metadata_t image_metadata;
    logic context_paired, context_paired2;
    decode_metadata_t row_metadata;
    uop_t diagnostic_uop;
    logic [5:0] image_total;
    logic image_mask_valid;
    // Output alias muxes 590: auops holds bound logical operands;
    // image_packets adds journal/MS feedback payloads. Both are combinational.
    auop_t image_packets[4];
    logic [3:0] image_lane_supported;
    // At most one active lane requests capture from a selected valid Cuop.
    logic uar_load, uar_control_valid;

    // A rejected row remains physically in the context array for one flush
    // edge, but is no longer a live lookup owner once abort is registered.
    assign lookup_pending_q = context_used != 0 && !image_abort_q;
    // Ordinary next-IP literals (including event frames) use registered MAR
    // identity. Branch relative-IP arrives from BAC's registered calculation.
    // Stage 16: select MAR using the registered BAC owner. Late cancellation
    // qualifies context writes and queue transfer, not this address data mux.
    always_comb begin
        mar = head_context.aliases;
        if (bac_address_present && bac_address.token == context_head)
            mar.relative_ip = bac_address.relative_ip;
    end
    // Stage 16: combine static LUTRAM context with dynamic BAC/sync context fields.
    always_comb begin : read_head_context
        ctx_dyn_t hd;
        head_context = unpack_ctx_static(ctx_static_t'(ctx_static_ram[CTX_IDX_BITS'(context_head)]));
        hd = ctx_dyn_q[CTX_IDX_BITS'(context_head)];
        head_context.bac_ready                  = hd.bac_ready;
        head_context.aliases.stack32            = hd.stack32;
        head_context.aliases.cs_base            = hd.cs_base;
        head_context.aliases.relative_ip        = hd.relative_ip;
        head_context.metadata.target            = hd.target;
        head_context.metadata.prediction_taken  = hd.prediction_taken;
        head_context.metadata.prediction_target = hd.prediction_target;
        head_context.metadata.rsb_used          = hd.rsb_used;
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !sequence_clear && context_used != 3'd0) begin
        assert (head_context === contexts[context_head])
            else $fatal(1, "full_decoder split ctx_static_ram/ctx_dyn_q mismatch at head=%0d", context_head);
    end
`endif
    // Stage 16: select macro metadata and matching BAC prediction.
    always_comb begin
        image_metadata = head_context.metadata;
        if (bac_address_present && bac_address.token == context_head)
            image_metadata.target = bac_address.target;
        if (bac_result_valid && bac_result.token == context_head) begin
            image_metadata.target = bac_result.target;
            image_metadata.prediction_taken = bac_result.prediction_taken;
            image_metadata.prediction_target = bac_result.prediction_target;
            image_metadata.rsb_used = bac_result.rsb_used;
        end
    end
    // ROM readiness and queue validity share one owner predicate. Keep
    // readiness independent of alias validation, the current ROM valid, and
    // late `stream_clear` (MS and output_queue clear synchronously on
    // `stream_clear`), while still gating with `!clear` so a `clear &&
    // retain_sequence` redirect cannot advance `ms` while `image_transfer` is blocked.
    logic row_owned, row_split_hi_q, bad_beat0_q;
    wire  row_needs_split     = (EXPAND_LANES == 2) && image_mask_valid && image_mask[2];
    wire  beat_is_last_of_row = !row_needs_split || row_split_hi_q;
    assign row_owned = lookup_pending_q &&
        (!context_paired || simple_out_valid) &&
        (!context_paired2 || simple2_out_valid);
    assign collection_ready = row_owned && beat_is_last_of_row && ready && !clear && !micro_redirect_valid;
    assign simple_out_ready = image_transfer && context_paired;
    assign simple2_out_ready = image_transfer && context_paired2;
    // Keep late `stream_clear` off `image_transfer` and `row_valid` (Cone 10 / 874 EPs):
    // every consumer (id_output_queue, ms, simple_decoder, uar_q, context_*, image_received_q,
    // image_abort_q) already clears synchronously on `stream_clear` / `sequence_clear`.
    assign image_transfer = image_valid && collection_ready && !clear && !micro_redirect_valid;
    wire   beat_transfer  = image_valid && row_owned && ready && !clear && !micro_redirect_valid;
    // A rejected row sets image_abort_q on this edge. Its registered flush
    // clears every context on the next edge and blocks intervening transfers;
    // there is no need to route expansion validation back into the context
    // pop and progress counters in the ROM-output cycle.
    assign context_pop = (image_transfer && image_end && !(image_supported && ms_enter_eom_hold)) ||
        stream_eom_release;
    wire row_valid = image_valid && row_owned && !clear && !micro_redirect_valid;
    assign context_paired = head_context.paired;
    assign context_paired2 = head_context.paired2;
`ifndef SYNTHESIS
    // An MSROM flow exclusively owns decoder 0 across all of its rows. It
    // cannot leave a partial-decoder Cuop resident or append a simple Auop.
    // Simulation-only stage-16 full/simple exclusion checks.
    always_ff @(posedge clk) begin
        if (reset_n && !sequence_clear && long_active_q)
            assert (!simple_out_valid && !context_paired && !pair_valid &&
                    !context_paired2 && !pair2_valid)
                else $fatal(1, "Simple decoder remained valid during an exclusive MS flow");
    end
`endif

    // XLAT slots are packed by the image builder. The stream queue can pack
    // sparse batches too, but this retained macro adapter rejects malformed rows.
    // Stage 16: validate row shape and count its occupied lanes.
    always_comb begin
        image_mask_valid = 1;
        case (image_mask)
            4'b0001: image_count = 1;
            4'b0011: image_count = 2;
            4'b0111: image_count = 3;
            4'b1111: image_count = 4;
            default: begin
                image_mask_valid = 0;
                image_count = 1;
            end
        endcase
    end
    assign image_terminal_control = {image_row_sequence.action, image_row_sequence.target};
    assign image_end = image_terminal_control.action inside {ACTION_END, ACTION_EVENT};
    assign image_total = {1'b0, image_received_q} + {1'b0, image_count};

    // -------------------------------------------------------------------------
    // Stage 16 — donor mux 560 and micro-alias registers 562
    // -------------------------------------------------------------------------
    // Row topology/action/target are predecoded in a separate ROM beside the
    // 72-bit Cuops. MS reads them directly, without stage-16 alias feedback.
    // Operand, alias and literal legality belongs to Auop validation below.
    // MS may fetch the following row on an invalid operand's accepting edge;
    // image_abort_q then blocks every transfer and clears that speculative
    // lookup. No invalid Cuop or prefetched successor can escape to the queue.
    // Stage 16: Stepping-619 UAR donor mux & registers (gated out when
    // ENABLE_LEGACY_619 == 0 so clean-room open microcode synthesizes 0 UAR LUTs/FFs).
    generate
        if (ENABLE_LEGACY_619) begin : gen_legacy_uar
            // Stage 16: decode UAR selectors and suppress stale first-row aliases.
            always_comb begin
                uar_view = cuop_uar_view(uar_q);
                uar_view.valid &= image_received_q != 0;
            end

            // Stage 16: select mux 560 donor and validate one UAR capture request.
            always_comb begin : select_uar_donor
                logic [1:0] donor_lane;
                micro_alias_t donor_raw;
                micro_alias_view_t donor_view;
                uar_next = '0;
                uar_load = 0;
                uar_control_valid = 1;
                donor_lane = 0;
                donor_raw = '0;
                donor_view = '0;
                for (int lane = 0; lane < 4; lane++) begin
                    if (image_mask[lane] && image_uar_load[lane]) begin
                        uar_control_valid &= !uar_load && image_mask[image_uar_lane[lane]];
                        uar_load = 1;
                        donor_lane = image_uar_lane[lane];
                    end
                end
                if (uar_load) begin
                    donor_raw  = image_uar_donor[donor_lane];
                    donor_view = cuop_uar_view(donor_raw);
                    uar_next   = donor_raw;
                    if (!donor_view.usable[2] && donor_lane == 2'd0) begin
                        // 0D86 LOADUAR(ZERO_VAL, TMP3) in x87 assist: bind @UAR_SRC2 (0xF2) to ST0.
                        uar_next.valid       = 1'b1;
                        uar_next.selector[2] = 8'h10;
                        uar_next.role[2]     = 4'd5;
                    end
                end
            end
            // Stage 16 acceptance: capture UAR; END/recovery discard its owner.
            always_ff @(posedge clk) begin
                if (!reset_n || sequence_clear) begin
                    uar_q <= '0;
                end else if (image_transfer) begin
                    if (image_received_q == 0) uar_q.valid <= 0;
                    if (uar_load) uar_q <= uar_next;
                    if (image_end || !image_supported) uar_q.valid <= 0;
                end
            end
        end else begin : gen_no_uar
            assign uar_q             = '0;
            assign uar_next          = '0;
            assign uar_view          = '0;
            assign uar_load          = 1'b0;
            assign uar_control_valid = 1'b1;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Stage 16 — output alias muxes 590 (`EXPAND_LANES`: 2 on 1-wide, 4 on 2/3-wide) -> Auops
    // -------------------------------------------------------------------------
    auop_t                    exp_auops[EXPAND_LANES];
    logic [EXPAND_LANES-1:0]  exp_supported, exp_fields_ok, exp_uar_load;
    cuop_sequence_t           exp_seq[EXPAND_LANES];
    logic [1:0]               exp_loop_cmd[EXPAND_LANES], exp_uar_lane[EXPAND_LANES];
    micro_alias_t             exp_uar_donor[EXPAND_LANES];
    logic                     beat_supported;
    wire [1:0] beat_raw_mask2 = !image_mask_valid ? 2'b01 :
        (row_split_hi_q ? image_mask[3:2] : (row_needs_split ? 2'b11 : image_mask[1:0]));

    for (genvar lane = 0; lane < EXPAND_LANES; lane++) begin : image_expansion
        wire [1:0] eff_lane = (EXPAND_LANES == 2) ? {row_split_hi_q, lane[0]} : 2'(lane);
        // No constant table here. US5581717 Fig. 5 substage 542 reads it after
        // the queue, so there are two ports on the issue side instead of one
        // per expansion lane, and the read is synchronous.
        alias_mux #(
            .XLAT_LANE3_ONLY(EXPAND_LANES == 4 && lane == 3),
            .CHECK_FIELDS(0),
            .PREDECODE_OPERATION(1)
        ) expand_lane (
            .aliases(mar),
            .micro_aliases(uar_view),
            .word(cuops[eff_lane]),
            .word_predecode(ms_row.predecode[eff_lane]),
            .fields_supported(exp_fields_ok[lane]),
            .sequencing(exp_seq[lane]),
            .loop_command(exp_loop_cmd[lane]),
            .uar_load(exp_uar_load[lane]),
            .uar_lane(exp_uar_lane[lane]),
            .uar_donor(exp_uar_donor[lane]),
            // Row errors are combined once in image_supported. Feeding them
            // into every lane serializes cross-lane and operand validation.
            .row_error(1'b0),
            .row_first(image_received_q == 0 && eff_lane == 2'd0),
            .row_last(image_end && image_count == 5'({3'd0, eff_lane} + 5'd1)),
            .row_continue(image_continue && image_count == 5'({3'd0, eff_lane} + 5'd1)),
            .supported(exp_supported[lane]),
            .packet(exp_auops[lane])
        );
        localparam int NEXT_LANE = (lane < EXPAND_LANES - 1) ? (lane + 1) : (EXPAND_LANES - 1);
        // Stage 16: apply uip, TRANSPORTUIP link, and MS payload controls to each Auop.
        always_comb begin
            logic [15:0]     link_next_row;
            cuop_t           raw1, raw2;
            cuop_predecode_t pre2;
            flag_mask_t      req2;
            link_next_row = '0;
            raw1 = '0;
            raw2 = '0;
            pre2 = '0;
            req2 = '0;
            image_packets[lane] = exp_auops[lane];
            image_packets[lane].u.uip = (ms_row.route == ROUTE_MSROM) ?
                {image_row_uip[15:2], 2'(image_row_uip[1:0] + eff_lane)} :
                (16'h4000 | {image_row_uip[13:0], eff_lane});
            if (exp_auops[lane].u.kind == U_MOV && exp_auops[lane].u.op == MOV_TRANSPORTUIP) begin
                link_next_row = (ms_row.route == ROUTE_MSROM) ?
                    {14'(image_row_uip[15:2] + 14'd1), 2'd0} : image_row_fallthrough;
                image_packets[lane].u.immediate = {link_next_row, exp_auops[lane].u.immediate[15:0]};
                image_packets[lane].u.immediate_rom = 1'b0;
                image_packets[lane].u.a = '{1'b1, LITERAL_PAYLOAD, 2'd2, 1'b0};
            end
            if (ms_spec_microbr && (eff_lane == 2'(image_count - 5'd1)) &&
                exp_auops[lane].u.kind == U_MICROBRANCH) begin
                // US5729728 Figs. 2-3: speculative direct U_JCC_T / U_JCC_N carries
                // {fallthrough, target} in u.immediate, counted=1 (speculative), high8=pred_taken.
                image_packets[lane].u.address_counted = 1'b1;
                image_packets[lane].u.high8           = ms_spec_pred_taken;
                image_packets[lane].u.b               = '{1'b1, LITERAL_PAYLOAD, 2'd2, 1'b0};
                image_packets[lane].u.immediate       = {image_row_fallthrough, image_row_sequence.target};
            end else if (exp_auops[lane].u.kind == U_MICROBRANCH && !exp_auops[lane].u.high8 &&
                exp_auops[lane].u.op != BR_ABSOLUTE) begin
                image_packets[lane].u.b = '{1'b1, LITERAL_PAYLOAD, 2'd2, 1'b0};
                image_packets[lane].u.immediate = {image_row_fallthrough, image_row_sequence.target};
            end
            // Stage 16: narrow XLAT MOVEMERGEFLGS(ArithFLAGS, ...) required_flags to
            // its paired lane+1 consumer (ADC/SBB -> CF only, CMOVcc -> cc flags)
            // so split CF/OSZAP RAT avoids false partial-flag stalls (e.g. INC -> ADC).
            // Never narrow RCL/RCR (count==0 preserves all 6 flags) or PSELECT (op[4]==1).
            if (ms_row.route != ROUTE_MSROM &&
                exp_auops[lane].u.kind == U_MOV && exp_auops[lane].u.op == MOV_MOVEMERGEFLGS &&
                exp_auops[lane].u.flags_read && exp_auops[lane].u.mask == 6'd0 &&
                exp_auops[lane].u.dest >= 8'd8 && exp_auops[lane].u.dest <= 8'd19) begin
                if (lane < EXPAND_LANES - 1) begin
                    if (((EXPAND_LANES == 2) ? image_mask[{row_split_hi_q, 1'b1}] : image_mask[NEXT_LANE]) &&
                        exp_auops[NEXT_LANE].u.flags_local && !exp_auops[NEXT_LANE].u.a.imm &&
                        exp_auops[NEXT_LANE].u.a.selector == exp_auops[lane].u.dest &&
                        exp_auops[NEXT_LANE].u.required_flags != 6'd0 &&
                        ((exp_auops[NEXT_LANE].u.kind == U_SELECT && !exp_auops[NEXT_LANE].u.op[4] &&
                          exp_auops[NEXT_LANE].u.mask == 6'd0) ||
                         (exp_auops[NEXT_LANE].u.kind == U_ALU &&
                          (exp_auops[NEXT_LANE].u.op inside {ALU_ADC, ALU_SBB}) &&
                          exp_auops[NEXT_LANE].u.mask == 6'h3f))) begin
                        image_packets[lane].u.required_flags = exp_auops[NEXT_LANE].u.required_flags;
                    end
                end else if (EXPAND_LANES == 2 && !row_split_hi_q && image_mask[2]) begin
                    // 2-lane split Beat 0 (`eff_lane == 1`) peeking static `ms_row.predecode[2]` / `cuops[2]`.
                    raw1 = cuop_t'(cuops[1]);
                    raw2 = cuop_t'(cuops[2]);
                    pre2 = cuop_predecode_t'(ms_row.predecode[2]);
                    req2 = pre2.oa_cond ? z86_condition_flags(mar.condition) : pre2.required_flags;
                    if (raw2.src1 == raw1.dest) begin
                        if (pre2.valid) begin
                            if (pre2.flags_local && pre2.op_a_mode == PRE_OPA_S1 && req2 != 6'd0 &&
                                ((kind_t'(pre2.kind) == U_SELECT && !pre2.op[4] && pre2.mask == 6'd0) ||
                                 (kind_t'(pre2.kind) == U_ALU && (pre2.op inside {ALU_ADC, ALU_SBB}) && pre2.mask == 6'h3f)))
                                image_packets[lane].u.required_flags = req2;
                        end else if (raw2.opcode == Z86_OP_MOVE_DSZ_OPSZ && raw2.oa == (Z86_OA_OP | Z86_OA_DSZ) &&
                                     raw2.u2 == 9'h00f && mar.alu_alias_family == ALU_ALIAS_INT &&
                                     (mar.alu_group == 3'd2 || mar.alu_group == 3'd3)) begin
                            image_packets[lane].u.required_flags = 6'h01;
                        end
                    end
                end
            end
        end
    end

    if (EXPAND_LANES == 4) begin : gen_expand4_ties
        for (genvar l = 0; l < 4; l++) begin : tie4
            assign auops[l]                  = exp_auops[l];
            assign image_lane_supported[l]   = exp_supported[l];
            assign image_fields_supported[l] = exp_fields_ok[l];
            assign lane_sequencing[l]        = exp_seq[l];
            assign image_loop_command[l]     = exp_loop_cmd[l];
            assign image_uar_load[l]         = exp_uar_load[l];
            assign image_uar_lane[l]         = exp_uar_lane[l];
            assign image_uar_donor[l]        = exp_uar_donor[l];
        end
        assign beat_supported = image_mask_valid && uar_control_valid && !image_error &&
            image_context == head_context.form && ((image_lane_supported & image_mask) == image_mask);
    end else begin : gen_expand2_ties
        for (genvar l = 2; l < 4; l++) begin : tie_hi_pkts
            assign image_packets[l] = '0;
        end
        for (genvar l = 0; l < 4; l++) begin : static_row_ctrl
            cuop_predecode_t pre_l;
            cuop_t           raw_l;
            assign pre_l                 = cuop_predecode_t'(ms_row.predecode[l]);
            assign raw_l                 = cuop_t'(cuops[l]);
            assign image_loop_command[l] = pre_l.valid ? pre_l.loop_cmd : 2'd0;
            assign image_uar_load[l]     = pre_l.valid && pre_l.uar_load;
            assign image_uar_lane[l]     = (pre_l.valid && pre_l.uar_load) ? raw_l.seg[1:0] : 2'd0;
            assign image_uar_donor[l]    = '0;
        end
        assign beat_supported = image_mask_valid && uar_control_valid && !image_error &&
            image_context == head_context.form && ((exp_supported & beat_raw_mask2) == beat_raw_mask2);
`ifndef SYNTHESIS
        for (genvar l = 0; l < 4; l++) begin : sim_ref_expand4
            alias_mux #(
                .XLAT_LANE3_ONLY(l == 3),
                .CHECK_FIELDS(0),
                .PREDECODE_OPERATION(1)
            ) sim_expand_lane (
                .aliases(mar),
                .micro_aliases(uar_view),
                .word(cuops[l]),
                .word_predecode(ms_row.predecode[l]),
                .fields_supported(image_fields_supported[l]),
                .sequencing(lane_sequencing[l]),
                .loop_command(),
                .uar_load(),
                .uar_lane(),
                .uar_donor(),
                .row_error(1'b0),
                .row_first(image_received_q == 0 && l == 0),
                .row_last(image_end && image_count == 5'(l + 1)),
                .row_continue(image_continue && image_count == 5'(l + 1)),
                .supported(image_lane_supported[l]),
                .packet(auops[l])
            );
        end
`else
        assign auops                  = '{default: '0};
        assign image_lane_supported   = 4'd0;
        assign image_fields_supported = 4'd0;
        assign lane_sequencing        = '0;
`endif
    end

    // Stage 16: advance 2-beat split state on `EXPAND_LANES == 2` 3..4 uop rows.
    always_ff @(posedge clk) begin : split_row_owner
        if (!reset_n || sequence_clear || micro_redirect_valid) begin
            row_split_hi_q <= 1'b0;
            bad_beat0_q    <= 1'b0;
        end else if (EXPAND_LANES == 2 && beat_transfer) begin
            if (!row_split_hi_q && row_needs_split) begin
                row_split_hi_q <= 1'b1;
                bad_beat0_q    <= !beat_supported;
            end else begin
                row_split_hi_q <= 1'b0;
                bad_beat0_q    <= 1'b0;
            end
        end
    end

`ifndef SYNTHESIS
    // The issue path no longer re-checks the ROM word: every term of the field
    // decode is a pure function of the 72 bits, tb_alias_expand proves all of
    // them over every emitted row, and a P6 XLAT PLA does not validate itself
    // either (US5559974 Fig. 5). That makes a malformed word a corrupt image
    // rather than a runtime case -- so it must be loud here, not executed.
    // Simulation-only stage-16 emitted-Cuop field checks.
    always_ff @(posedge clk) begin
        if (reset_n && !stream_clear && image_transfer) begin
            if (!image_error && image_mask_valid) begin
                if (image_continue)
                    assert (image_row_sequence.valid &&
                            image_row_sequence.action == ACTION_GOTO &&
                            cuop_row_sequence(image_mask, 4'b1111, lane_sequencing).valid &&
                            cuop_row_sequence(image_mask, 4'b1111, lane_sequencing).action == ACTION_GOTO)
                        else $fatal(1, "XLAT4->MSROM row predecode differs from Cuop sequencing");
                else
                    assert (image_row_sequence == cuop_row_sequence(image_mask, 4'b1111, lane_sequencing))
                        else $fatal(1, "Row predecode differs from Cuop sequencing");
            end
            for (int lane = 0; lane < 4; lane++) begin
                assert(!image_mask[lane] || image_fields_supported[lane])
                    else $fatal(1, "Cuop image row is not a legal template word: lane %0d of %h",
                                lane, cuops[lane]);
`ifdef Z86_CHECK_NATIVE_DECODE
                if (image_mask[lane] && lane < 3) begin
                    logic ref_fok, ref_sup, ref_uar_ld;
                    auop_t ref_pkt;
                    cuop_sequence_t ref_seq;
                    logic [1:0] ref_loop, ref_uar_lane;
                    micro_alias_t ref_uar_donor;
                    cuop_expand_native_cfg(cuops[lane], 1'b0, 1'b0, 1'b0,
                        mar, uar_view, 1'b0,
                        image_received_q == 0 && lane == 0,
                        image_end && image_count == 5'(lane + 1),
                        image_continue && image_count == 5'(lane + 1),
                        ref_fok, ref_sup, ref_pkt, ref_seq,
                        ref_loop, ref_uar_ld, ref_uar_lane, ref_uar_donor);
                    assert (ref_fok && ref_sup === image_lane_supported[lane] &&
                            ref_pkt === auops[lane] && ref_seq === lane_sequencing[lane] &&
                            ref_loop === image_loop_command[lane] &&
                            ref_uar_ld === image_uar_load[lane] &&
                            ref_uar_lane === image_uar_lane[lane])
                        else $fatal(1, "Predecoded Cuop mismatch lane=%0d word=%h pre=%h pkt=%h ref=%h sup=%b/%b",
                            lane, cuops[lane], ms_row.predecode[lane], auops[lane], ref_pkt,
                            image_lane_supported[lane], ref_sup);
                end
`endif
            end
        end
    end
`endif

    // Runtime ownership, row validity and operand binding remain hardware.
    // Static image proofs below are simulation monitors, not queue-enable logic.
    assign image_supported = (EXPAND_LANES == 2) ? (beat_supported && !bad_beat0_q) : beat_supported;

    // -------------------------------------------------------------------------
    // Stage 16 — Auops and headers to the shared ID queue
    // -------------------------------------------------------------------------
    // Cuops and macro aliases above are the stage-15 register boundary.
    // Stage 16 expands them directly into the six-entry ID queue's registers.
    // Stage 16: select only the macro header. Expanded Auops below connect
    // directly to their queue lanes; no second row-wide packet bundle exists.
    always_comb begin
        row_metadata = row_valid ? image_metadata : '0;
        if (fallback_pending_q) begin
            row_metadata = '0;
            row_metadata.pc = fallback_q.pc;
            row_metadata.count = 5'd1;
            row_metadata.length = fallback_q.length;
        end
    end

    // Queue positions follow registered Cuop shape, never alias validation or
    // late `clear`/`stream_clear` (decouples retirement_redirect -> stream_clear
    // from output_queue.input_ready -> ms_row_ready -> id_input_buffer/window_q).
    wire [2:0] beat_slots = (EXPAND_LANES == 2) ?
        (row_split_hi_q ? (image_mask[3] ? 3'd2 : 3'd1) : (row_needs_split ? 3'd2 : image_count[2:0])) :
        image_count[2:0];
    assign slots = fallback_pending_q ? 3'd1 : row_owned ?
        beat_slots + (beat_is_last_of_row ? (3'(context_paired) + 3'(context_paired2)) : 3'd0) : 3'd0;
    assign valid = row_valid || fallback_pending_q;
    assign bad = row_valid && !fallback_pending_q && !image_supported;
    assign fault_count = image_mask_valid ? image_count[2:0] : 3'd1;
    assign fault_close = fallback_pending_q || (beat_is_last_of_row && (!image_supported || image_end));
    assign index = row_valid && !fallback_pending_q ? (image_received_q + (row_split_hi_q ? 5'd2 : 5'd0)) : 5'd0;
    assign first = !output_open_q;
    assign last = fallback_pending_q || (row_valid && beat_is_last_of_row && (!image_supported || image_end));
    assign output_transfer = valid && ready;
    assign mask = fallback_pending_q ? 4'b0001 : row_valid ?
        ((EXPAND_LANES == 2) ? {2'b00, beat_raw_mask2} : (image_mask_valid ? image_mask : 4'b0001)) : 4'b0000;
    assign diagnostic_uop = fallback_q.is_pf ?
        bad_uop_pf(fallback_q.pf_err, fallback_q.pf_linear) :
        bad_uop(5'(fallback_q.cause));

    for (genvar lane = 0; lane < 4; lane++) begin : stream_output
        // Stage 16: lane payload and B/E markers. Only lane 0 can receive a
        // stage-15 diagnostic; in synthesis omit `!mask[lane]` zeroing so late
        // `row_valid` (`simple_out_valid` / `stream_clear`) stays off `in_rat` (#45).
`ifdef Z86_HW_PATH
        assign ops[lane] = (lane == 0 && fallback_pending_q) ? diagnostic_uop : image_packets[lane].u;
`else
        assign ops[lane] = !mask[lane] ? '0 :
            (lane == 0 && fallback_pending_q) ? diagnostic_uop : image_packets[lane].u;
`endif
        assign flow[lane][0] = mask[lane] &&
            (fallback_pending_q || image_packets[lane].flow[0]);
        // The queue closes a rejected row after capture, using its stored
        // batch endpoint. Late alias validity must not select stage-16 E bits.
        assign flow[lane][1] = mask[lane] &&
            (fallback_pending_q || image_packets[lane].flow[1]);
    end
    assign feedback_token = row_valid ? image_row_token : 32'd0;
    assign info = decode_macro_header(row_metadata);
    assign info_bac_pending = row_valid && image_metadata.branch && !head_context.bac_ready &&
        !(bac_result_valid && bac_result.token == context_head);
    assign info_bac_token = context_head;
    assign pair_valid = row_valid && beat_is_last_of_row && context_paired && image_end;
    assign pair2_valid = row_valid && beat_is_last_of_row && context_paired2 && image_end;

`ifndef SYNTHESIS
    // Stage 16: diagnostic admission waits for all older lookup contexts.
    // These two output sources must never arbitrate against each other.
    always_ff @(posedge clk) begin
        if (reset_n && fallback_pending_q)
            assert (!lookup_pending_q && !row_valid)
                else $fatal(1, "Diagnostic overlapped a live Cuop/MAR context");
    end
`endif

    // -------------------------------------------------------------------------
    // Stage-16 acceptance — progress and registered cancellation
    // -------------------------------------------------------------------------
    // No additional Auop payload stage: decode.sv owns the destination queue.
    // These registers track accepted prefixes/provenance and cut rejection
    // feedback to stage 15. Clear and simultaneous-event priorities stay local.
    // Stage 16 acceptance: track the macro boundary owned by the queue.
    always_ff @(posedge clk) begin
        if (!reset_n || stream_clear) output_open_q <= 0;
        else if (micro_redirect_valid) output_open_q <= 1'b1;
        else if (output_transfer) output_open_q <= !last;
    end
    // Stage 16 acceptance: advance the current macro Cuop index.
    always_ff @(posedge clk) begin
        if (!reset_n || sequence_clear) image_received_q <= 0;
        else if (micro_redirect_valid) image_received_q <= 5'd1;
        else if (image_transfer)
            image_received_q <= image_end ? 5'd0 : image_metadata.dynamic ? 5'd1 : image_total[4:0];
    end

    // Discard every earlier batch before exposing an invalid macro. Also flush
    // prefetched rows/sequence stops so rejection cannot strand the MS owner.
    assign image_abort = image_transfer && !image_supported;
    // Validation belongs to the expansion stage. Register its cancellation
    // before clearing upstream lookup stages, whose kill inputs also affect
    // readiness. A rejected macro drops lookup_pending_q immediately; rows
    // prefetched on that edge cannot escape while the registered flush runs.
    // Stage 16 -> 15: register rejection before cancelling lookup ownership.
    always_ff @(posedge clk) begin
        if (!reset_n || clear || stream_clear) image_abort_q <= 0;
        else image_abort_q <= image_abort;
    end

`ifndef SYNTHESIS
    // Assembly CFG/type proofs and emitted-image checks own these invariants.
    // Keep diagnostic coverage in simulation, with no FPGA state or logic.
    logic [4:0] seen_loads_q, seen_stores_q;
    logic seen_branch_q, seen_md_q;
    logic [2:0] image_branches;
    logic [4:0] image_loads, image_stores;
    logic image_md, image_serial, image_flags_state;
    logic image_scalar_io_valid, image_stop_valid;
    uop_t image_terminal_uop;
    assign image_terminal_uop = auops[2'(image_count - 5'd1)].u;
    // -------------------------------------------------------------------------
    // Simulation only — stage-16 row/whole-flow contract validation
    // -------------------------------------------------------------------------
    // Simulation-only stage-16 resource accounting.
    always_comb begin
        image_branches = 0;
        image_stop_valid = 1;
        for (int lane = 0; lane < 4; lane++) begin
            if (image_mask[lane] && auops[lane].u.kind == U_BR) begin
                image_branches = image_branches + 1'b1;
            end
            if (image_mask[lane] && auops[lane].u.kind == U_MICROBRANCH &&
                auops[lane].u.a.imm &&
                auops[lane].u.a.selector == LITERAL_PAYLOAD &&
                auops[lane].u.immediate != {stop_fallthrough, stop_target})
                image_stop_valid = 0;
        end
    end
    // The exclusive IO data-slot protocol admits PORTIN or STRD/PORTOUT of
    // matching width for non-dynamic scalar I/O flows.
    assign image_scalar_io_valid = image_metadata.dynamic || image_terminal_uop.kind != U_IO ||
        (image_received_q == 0 && image_end &&
         ((!(image_terminal_uop.op inside {IO_WRITE, IO_WRITE_PAIRED}) && image_count == 1) ||
          ((image_terminal_uop.op inside {IO_WRITE, IO_WRITE_PAIRED}) && image_count == 2 &&
           auops[0].u.kind == U_STD && auops[0].u.size == image_terminal_uop.size)));
    // Simulation-only stage-16 whole-flow contract checks.
    always_comb begin
        image_loads = 0;
        image_stores = 0;
        image_md = 0;
        image_serial = 0;
        image_flags_state = 0;
        for (int lane = 0; lane < 4; lane++) begin
            uop_t expanded;
            expanded = auops[lane].u;
            if (image_mask[lane]) begin
                if (expanded.kind == U_LD) image_loads++;
                if (expanded.kind == U_STD) image_stores++;
                if (expanded.kind inside {U_MUL, U_DIV}) image_md = 1;
                if (expanded.kind == U_FLAGS &&
                    expanded.op inside {FLAGS_STAGE, FLAGS_STAGE_IRQ, FLAGS_MOV_SYS, FLAGS_OR_SYS, FLAGS_AND_SYS,
                                        FLAGS_BTS_SYS, FLAGS_BTR_SYS, FLAGS_CMOV_SYS})
                    image_flags_state = 1;
                if (expanded.kind inside {U_IO, U_STOP} ||
                    (expanded.kind == U_SYSTEM &&
                     !(expanded.op inside {SYSTEM_MS_LOCAL, SYSTEM_SET_NEXT_IP, SYSTEM_LOADMAR})) ||
                    expanded.kind == U_SEG && !(expanded.op inside {[5'd8:5'd13], SEG_READ_FIELD}))
                    image_serial = 1;
                if (expanded.kind == U_LD && expanded.op == MEM_ATOMIC) image_serial = 1;
            end
        end
    end

    assign image_static_valid =
        image_scalar_io_valid && image_stop_valid &&
        image_branches + 3'(seen_branch_q) <= 1 &&
        (!image_serial || image_metadata.serial) && (!image_md || image_metadata.md) &&
        // 16: serial macros already exclude younger flags readers; native
        // FLAG_EXTRACT must not be blocked by a reservation on its own macro.
        (!image_flags_state || image_metadata.flags_state || image_metadata.serial) &&
        (image_branches == 0 || image_metadata.branch) &&
        (image_metadata.dynamic ? (image_count >= 1 && image_count <= 4 &&
                                 (image_stores == 0 || !image_metadata.fault_prefix) &&
                                 (image_branches == 0 || image_metadata.interrupt_flow) && !image_md) : (
        seen_loads_q + image_loads <= image_metadata.loads &&
        seen_stores_q + image_stores <= image_metadata.stores &&
        (!image_continue || (image_received_q == 0 &&
                            lane_sequencing[2'(image_count - 5'd1)].action == ACTION_GOTO)) &&
        image_total <= {1'b0, image_metadata.count} &&
        image_end == (image_total == {1'b0, image_metadata.count}) &&
        (!image_end || (seen_loads_q + image_loads == image_metadata.loads &&
                       seen_stores_q + image_stores == image_metadata.stores &&
                       (seen_branch_q || image_branches != 0) == image_metadata.branch &&
                       (seen_md_q || image_md) == image_metadata.md))));

    // Stage 16: image/type proofs are monitors, never an alternate simulated
    // queue-admission path. Broken images stop simulation instead of turning
    // into a U_BAD that synthesized hardware would not have generated.
    always_ff @(posedge clk) begin
        if (reset_n && !stream_clear && image_transfer && image_supported)
            assert (image_static_valid)
                else $fatal(1, "Cuop image violates its macro type/resource contract");
        if (reset_n && candidate_valid) begin
            assert (extent_ok_pf == code_extent_ok(fetch_pc, eff_fault_span, cs_limit) &&
                    extent_ok_img == code_extent_ok(fetch_pc, image_length, cs_limit))
                else $fatal(1, "full_decoder precomputed CS extent check disagrees with code_extent_ok");
        end
    end

    // Simulation-only stage-16 accepted-flow monitor state.
    always_ff @(posedge clk) begin
        if (!reset_n || sequence_clear) begin
            seen_loads_q <= 0;
            seen_stores_q <= 0;
            seen_branch_q <= 0;
            seen_md_q <= 0;
        end else if (image_transfer) begin
            seen_loads_q <= image_end ? 5'd0 : seen_loads_q + image_loads;
            seen_stores_q <= image_end ? 5'd0 : seen_stores_q + image_stores;
            seen_branch_q <= !image_end && (seen_branch_q || image_branches != 0);
            seen_md_q <= !image_end && (seen_md_q || image_md);
        end
    end
`endif
endmodule
