// Simple decoder (decoder 1, US5721855 Fig. 8 decoder 845; z86 has no 850
// or 855): Shen & Lipasti §7.3.3/Fig. 7.10;
// US5559974 Fig. 2 (block numbers below), staged using US5721855 Fig. 9.
// Stage 15: eligibility, one XLAT Cuop and field extraction -> Cuop/MAR regs.
// Stage 16: alias mux -> one Auop for the shared ID queue.
// FPGA adaptation: one synchronous XLAT stores a 72-bit Cuop. Only eligible
// single-Cuop flows enter this image. There is no MSROM,
// continuation, multi-lane lookup or UAR path.
`ifndef Z86_MICROCODE_DIR
`define Z86_MICROCODE_DIR ".build/microcode-rtl"
`endif
module simple_decoder
    import z86_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_alias_pkg::*;
    import z86_uop_decode_pkg::*;
    import z86_uop_predecode_pkg::*;
#(
    parameter string IMAGE_DIR = `Z86_MICROCODE_DIR
) (
    input  logic           clk,
    input  logic           reset_n,

    // Recovery: discard held Cuop/MAR contexts with the full decoder's stream.
    input  logic           clear,

    // Instruction-buffer / steering interface: at most eight bytes beginning
    // at the second instruction's first opcode mark. Prefixes travel in its
    // annotation. in_valid /
    // in_ready accepts the paired instruction selected by decode.sv.
    input  logic           in_valid,
    output logic           in_ready,
    input  logic [63:0]    successor_bytes,
    input  decode_lane_t   annotation,
    input  logic [31:0]    fetch_pc,
    input  logic [31:0]    cs_base,
    input  logic [31:0]    cs_limit,
    input  logic           stack32,
    input  logic           pe_mode,
    input  logic           vm86_mode,
    input  logic           lane2 = 1'b0,
    output logic           eligible,
    output logic           branch_or_taken,
    output logic [4:0]     instruction_length,

    // Stage-16 address aliases feed normal queue admission. Stage-17 prediction
    // completes the queue header, or this context if admission was stalled.
    input  logic           prediction_enabled,
    input  logic [4:0]     rsb_used,
    output bac_request_t   branch_request,
    output logic           branch_valid,
    input  logic           bac_address_valid,
    input  logic           bac_address_present, // Registered owner; data bypass only.
    input  bac_result_t    bac_address,
    input  logic           bac_result_valid,
    input  bac_result_t    bac_result,
    output logic           info_bac_pending,
    output logic [1:0]     info_bac_token,

    // ID-queue-facing interface through decode.sv's pair join: one held Auop
    // with its matching macro header and table identity. out_ready retires
    // this decoder transaction together with decoder 0's paired row.
    output decode_metadata_t out_metadata,
    output logic           out_valid,
    input  logic           out_ready,
    output logic           out_error,
    output logic           out_supported,
    output auop_t out_packet,
    output logic [15:0]    out_form
);
    /* verilator no_inline_module */

    // -------------------------------------------------------------------------
    // Stage 15 — opcode/prefix inputs, fast detection and field extraction
    // -------------------------------------------------------------------------
    instruction_format_t instruction_format1;
    btb_prediction_t prediction1;
    logic view1_pair_eligible, view1_invalid;
    logic [15:0] view1_form, view1_row;
    frontend_contract_t view1_contract;
    macro_alias_t view1_aliases;
    logic [4:0] view1_length;
    logic [21:0] view1_facts;
    logic [10:0] view1_fop11;
    logic [1:0]  view1_x87_gate;
    logic fast_pair_eligible;
    logic [31:0] view1_displacement, held_fallthrough;
    decode_metadata_t incoming_metadata;

    assign view1_length = annotation.length;
    // Stage 15 field extractor 250: steering supplies prefixes, not a
    // second copy of opcode/ModR/M decoding. Extract each lane only here.
    instruction_fields #(.MAX_BYTES(8), .CHECK_MAX_BYTES(1'b0)) opcode_fields (
        .bytes_in({56'd0, successor_bytes}),
        .selected_prefixes(annotation.prefixes),
        .opcode_offset(annotation.prefixes.opcode_offset),
        .fast_hints_valid(annotation.fast_hints_valid),
        .fast_escaped(annotation.fast_escaped),
        .fast_has_modrm(annotation.fast_has_modrm),
        .format(instruction_format1)
    );
    assign prediction1 = annotation.prediction;

    // Fast detection 210 / DECALL, XLAT PLA 220 row selection and field
    // extractor 250 share field_locator. Eight bytes come from the current ID
    // buffer (US5630083 Figs. 8–10); prefixes/mode arrive in its annotation.
    field_locator #(.SIMPLE_IMAGE(1)) successor_view (
        .bytes_in({56'd0, successor_bytes}),
        .instruction_format(instruction_format1),
        .cs_base,
        .stack32,
        .pe_mode,
        .vm86_mode,
        .facts_valid(),
        .choose(),
        .short_xlat(),
        .short_xlat_2(),
        .pair_eligible(view1_pair_eligible),
        .primary_pair_eligible(),
        .invalid_encoding(view1_invalid),
        .form(view1_form),
        .route(),
        .row(view1_row),
        .sequence_profile(),
        .contract(view1_contract),
        .aliases(view1_aliases),
        .relative_displacement(view1_displacement),
        .immediate_count(),
        .classifier_facts(view1_facts),
        .fop11(view1_fop11),
        .x87_gate(view1_x87_gate)
    );

    // Fig. 2 block 210 tests the one-Cuop subset independently of the XLAT
    // row and MAR output selection. All form cubes are disjoint; the assembler
    // derives this predicate from the same source as the full classifier.
    simple_fast_detect fast_detection (
        .facts(view1_facts),
        .eligible(fast_pair_eligible)
    );

    // 15 steering feedback: a limited decoder consumes only a known marked
    // instruction with zero or one prefix (US5630083 Fig. 6). The distance
    // between its START and first-opcode marks gives the prefix count without
    // decoding preceding opcode/operand bytes. A longer prefix run resteers to
    // decoder 0. Keep classifier/immediate length fallback out of this cone;
    // full field validation still captures below.
    logic marked_fault, fast_is_branch, fast_branch_cond;
    logic [1:0] fast_branch_kind;
    logic [31:0] fast_branch_payload;
    assign marked_fault = annotation.diagnostic != DECODE_NORMAL ||
        !code_extent_ok(fetch_pc, view1_length, cs_limit);
    assign fast_is_branch = (!view1_facts[8] &&
        (view1_facts[7:4] == 4'h7 ||
         (view1_facts[7:0] inside {8'h9a, 8'hc2, 8'hc3, 8'hca, 8'hcb, 8'hcc, 8'hcd, 8'hce, 8'hcf,
                                   8'he0, 8'he1, 8'he2, 8'he3, 8'he8, 8'he9, 8'hea, 8'heb}) ||
         (view1_facts[7:0] == 8'hff && (view1_facts[13:11] inside {3'd2, 3'd3, 3'd4, 3'd5})))) ||
        (view1_facts[8] && view1_facts[7:4] == 4'h8);
    // 15: fast branch decode for simple-eligible one-Cuop branches (Jcc rel8/16/32,
    // JMP rel8/16/32, JMP reg), keeping decode_classify out of the BAC request cone.
    always_comb begin : decode_fast_branch
        fast_branch_cond    = (!view1_facts[8] && view1_facts[7:4] == 4'h7) ||
                              (view1_facts[8] && view1_facts[7:4] == 4'h8);
        fast_branch_kind    = 2'd0;
        fast_branch_payload = 32'd0;
        if (!view1_facts[8] && (view1_facts[7:4] == 4'h7 || view1_facts[7:0] == 8'heb)) begin
            fast_branch_kind    = 2'd1;
            fast_branch_payload = {{24{successor_bytes[15]}}, successor_bytes[15:8]};
        end else if (!view1_facts[8] && view1_facts[7:0] == 8'he9) begin
            fast_branch_kind    = 2'd1;
            fast_branch_payload = instruction_format1.prefixes.operand32 ?
                successor_bytes[39:8] : {{16{successor_bytes[23]}}, successor_bytes[23:8]};
        end else if (view1_facts[8] && view1_facts[7:4] == 4'h8) begin
            fast_branch_kind    = 2'd1;
            fast_branch_payload = instruction_format1.prefixes.operand32 ?
                successor_bytes[47:16] : {{16{successor_bytes[31]}}, successor_bytes[31:16]};
        end else if (!view1_facts[8] && view1_facts[7:0] == 8'hff && view1_facts[13:11] == 3'd4) begin
            fast_branch_kind    = 2'd2;
        end
    end
    // `fast_pair_eligible` already excludes all non-LOCK invalid encodings; checking
    // `!annotation.prefixes.locked` keeps full `field_locator` off Stage-15 `eligible -> load_window`.
    assign eligible = annotation.valid && fast_pair_eligible &&
        instruction_format1.prefixes.opcode_offset <= 1 && !marked_fault && !annotation.prefixes.locked;
    assign branch_or_taken = fast_is_branch || (prediction1.valid && prediction1.taken);
    assign instruction_length = view1_length;

`ifndef SYNTHESIS
    // 15 contract monitor: complete marks must agree with general field decode.
    always_ff @(posedge clk) begin
        if (reset_n && !clear && annotation.valid && annotation.diagnostic == DECODE_NORMAL) begin
            assert (fast_pair_eligible == view1_pair_eligible)
                else $fatal(1, "Simple fast detection disagrees with XLAT classification");
            if (fast_pair_eligible && !annotation.prefixes.locked)
                assert (!view1_invalid)
                    else $fatal(1, "Simple fast detection admitted an invalid encoding: facts=%h", view1_facts);
            if (eligible) begin
                assert (fast_is_branch == (view1_contract.branch_kind != 0))
                    else $fatal(1, "Simple fast branch decode disagrees with classifier contract");
                assert (fast_branch_kind == view1_contract.branch_kind &&
                        fast_branch_cond == view1_contract.conditional &&
                        (fast_branch_kind == 2'd0 ||
                         fast_branch_payload == (view1_contract.branch_kind == 3 ? view1_aliases.immediate : view1_displacement)))
                    else $fatal(1, "Simple fast BAC request disagrees with classifier contract");
            end
        end
    end
`endif

    // -------------------------------------------------------------------------
    // Stage 15 — macro-alias data (258) and instruction metadata
    // -------------------------------------------------------------------------
    decode_metadata_t metadata_q;
    macro_alias_t aliases_q;
    logic [15:0] form_q;
    logic valid_q, error_q; // Held Cuop/MAR ownership, also qualifies BAC replies.
    logic accept, bac_ready_q;
    logic [1:0] next_bac_token_q, bac_token_q;
    logic address_matches, address_data_matches, result_matches;
    assign address_matches = bac_address_valid && valid_q && bac_address.token == bac_token_q;
    assign address_data_matches = bac_address_present && valid_q && bac_address.token == bac_token_q;
    assign result_matches = bac_result_valid && valid_q && bac_result.token == bac_token_q;
    assign info_bac_token = bac_token_q;

    // view1_aliases is the field extractor's shared MAR input. The assembler's
    // resource/branch contract and prediction metadata accompany the same macro.
    // 15: capture macro metadata alongside its Cuop/MAR transaction.
    always_comb begin
        incoming_metadata = '0;
        incoming_metadata.pc = fetch_pc;
        incoming_metadata.fop11 = view1_fop11;
        incoming_metadata.x87_gate = view1_x87_gate;
        incoming_metadata.length = view1_length;
        incoming_metadata.count = 1;
        incoming_metadata.loads = view1_contract.loads;
        incoming_metadata.stores = view1_contract.stores;
        incoming_metadata.md = view1_contract.md;
        incoming_metadata.flags_state = view1_contract.flags_state;
        incoming_metadata.serial = view1_contract.serial;
        incoming_metadata.dynamic = view1_contract.dynamic;
        incoming_metadata.branch = fast_branch_kind != 2'd0;
        incoming_metadata.conditional = fast_branch_cond;
        // Decoder 1 only steers a one-uop branch. Near CALL/RET are longer.
        incoming_metadata.branch_type = fast_branch_cond ? 2'b00 : 2'b11;
        incoming_metadata.prediction_taken = prediction1.valid && prediction1.taken;
        incoming_metadata.prediction_target = prediction1.target;
        incoming_metadata.train_ghr = prediction1.train_ghr;
        incoming_metadata.restore_ghr = prediction1.restore_ghr;
        incoming_metadata.rsb_used = rsb_used;
    end

    assign branch_valid = accept && (incoming_metadata.branch || incoming_metadata.prediction_taken);
    // 15: prepare the matching BAC request directly from fast_branch decode.
    always_comb begin
        branch_request = '0;
        branch_request.pc = fetch_pc;
        branch_request.token = next_bac_token_q;
        branch_request.lane2 = lane2;
        branch_request.length = view1_length;
        branch_request.payload = fast_branch_payload;
        branch_request.kind = fast_branch_kind;
        branch_request.conditional = fast_branch_cond;
        branch_request.serial = 1'b0;
        branch_request.wide = (fast_branch_kind != 2'd0) && instruction_format1.prefixes.operand32;
        branch_request.operand32 = instruction_format1.prefixes.operand32;
        branch_request.prediction_enabled = prediction_enabled;
        branch_request.prediction_hit = prediction1.valid;
        branch_request.prediction_taken = prediction1.valid && prediction1.taken;
        branch_request.prediction_target = prediction1.target;
    end

    // -------------------------------------------------------------------------
    // Stage 15 — XLAT PLA (220) and Cuop register (224)
    // -------------------------------------------------------------------------
    localparam int XLAT_ADDR_BITS = SIMPLE_XLAT_ROWS > 1 ? $clog2(SIMPLE_XLAT_ROWS) : 1;
    (* rom_style = "block" *) logic [71:0] xlat [0:SIMPLE_XLAT_ROWS-1];
    (* rom_style = "block" *) logic [71:0] xlat_predecode [0:SIMPLE_XLAT_ROWS-1];
    logic [71:0] cuop_q, predecode_q;
    initial begin
        $readmemh({IMAGE_DIR, "/simple_xlat.mem"}, xlat);
        $readmemh({IMAGE_DIR, "/simple_xlat_predecode.mem"}, xlat_predecode);
    end

    // The Cuop and MAR are one held transaction. A consuming edge can replace
    // it immediately. No other queue or field-decode register stage exists.
    assign in_ready = reset_n && !clear && (!valid_q || out_ready);
    assign accept = in_valid && in_ready;
    // 15: synchronous XLAT result is the held Cuop register. Hold only on
    // stage-16 backpressure so `clear` and `in_valid` stay off BRAM ENARDEN.
    always_ff @(posedge clk) begin
        if (!valid_q || out_ready) begin
            cuop_q <= xlat[view1_row[XLAT_ADDR_BITS-1:0]];
            predecode_q <= xlat_predecode[view1_row[XLAT_ADDR_BITS-1:0]];
        end
    end

    // -------------------------------------------------------------------------
    // Stage 15 — macro-alias registers (260)
    // -------------------------------------------------------------------------
    // 15: MAR ownership follows each accepted synchronous XLAT lookup. Keep the
    // aliases, form and macro metadata together until queue acceptance.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            valid_q <= 0;
            error_q <= 0;
            aliases_q <= '0;
            form_q <= 0;
            metadata_q <= '0;
            bac_ready_q <= 0;
            next_bac_token_q <= 0;
            bac_token_q <= 0;
        end else begin
            // A consumed branch can complete while its replacement is in
            // stage 16. Match the held MAR, not merely the decoder lane.
            if (result_matches) begin
                metadata_q.target <= bac_result.target;
                metadata_q.prediction_taken <= bac_result.prediction_taken;
                metadata_q.prediction_target <= bac_result.prediction_target;
                metadata_q.rsb_used <= bac_result.rsb_used;
                aliases_q.relative_ip <= bac_result.relative_ip;
                bac_ready_q <= 1;
            end
            if (address_matches) begin
                metadata_q.target <= bac_address.target;
                aliases_q.relative_ip <= bac_address.relative_ip;
            end
            if (in_ready) begin
                valid_q <= in_valid;
                if (accept) begin
                    error_q <= !eligible || view1_row == 0 || int'(view1_row) >= SIMPLE_XLAT_ROWS;
                    aliases_q <= view1_aliases;
                    form_q <= view1_form;
                    metadata_q <= incoming_metadata;
                    bac_ready_q <= !incoming_metadata.branch;
                    bac_token_q <= next_bac_token_q;
                    next_bac_token_q <= next_bac_token_q + 2'd1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 16 — registered Cuop/MAR readout and alias mux (280)
    // -------------------------------------------------------------------------
    auop_t expanded;
    macro_alias_t held_aliases;
    // 16: forward matching BAC metadata to this held macro.
    always_comb begin
        out_metadata = metadata_q;
        if (address_data_matches) out_metadata.target = bac_address.target;
        if (result_matches) begin
            out_metadata.target = bac_result.target;
            out_metadata.prediction_taken = bac_result.prediction_taken;
            out_metadata.prediction_target = bac_result.prediction_target;
            out_metadata.rsb_used = bac_result.rsb_used;
        end
    end
    bac_address context_address (
        .instruction_ip(metadata_q.pc),
        .instruction_length(metadata_q.length),
        .displacement(32'd0),
        .fallthrough_ip(held_fallthrough),
        .relative_target(),
        .rel_csa_s(),
        .rel_csa_c()
    );
    // 16: select address data with the registered owner, before cancellation.
    // Qualified address_matches still owns writes to the held MAR above.
    always_comb begin
        held_aliases = aliases_q;
        held_aliases.next_ip = held_fallthrough;
        if (address_data_matches) held_aliases.relative_ip = bac_address.relative_ip;
    end

    // Control/template fields 226/228 select MAR register names, literals and
    // address fields, including runtime opcode and size aliases.
    // Fig. 2 has no UAR path; that mechanism belongs to the full decoder.
    // The word's own legality is a build-time property and is monitored, not
    // gated: see full_decoder and alias_mux.
    logic expand_fields_supported;
    alias_mux #(
        .SIMPLE_ONLY(1),
        .CHECK_FIELDS(0),
        .PREDECODE_OPERATION(1)
    ) expand_lane (
        .aliases(held_aliases),
        .micro_aliases('0),
        .word(cuop_q[71:0]),
        .word_predecode(predecode_q),
        .row_error(error_q),
        .row_first(1'b1),
        .row_last(1'b1),
        .row_continue(1'b0),
        .supported(out_supported),
        .packet(expanded),
        .fields_supported(expand_fields_supported),
        .sequencing(),
        .loop_command(),
        .uar_load(),
        .uar_lane(),
        .uar_donor()
    );

    // -------------------------------------------------------------------------
    // Stage 16 — Auop (290) to the shared ID queue
    // -------------------------------------------------------------------------
`ifndef SYNTHESIS
    // 16: a malformed word is a corrupt image here too, not a runtime case. An
    // errored row carries no word worth judging, so it is excluded.
    always_ff @(posedge clk) begin
        if (reset_n && !clear && valid_q && !error_q) begin
            logic ref_fok, ref_sup, ref_uar_ld;
            auop_t ref_pkt;
            cuop_sequence_t ref_seq;
            logic [1:0] ref_loop, ref_uar_lane;
            micro_alias_t ref_uar_donor;
            assert(expand_fields_supported)
                else $fatal(1, "Simple-decoder image row is not a legal template word: %h",
                            cuop_q[71:0]);
            cuop_expand_native_cfg(cuop_q[71:0], 1'b1, 1'b0, 1'b0,
                held_aliases, '0, error_q, 1'b1, 1'b1, 1'b0,
                ref_fok, ref_sup, ref_pkt, ref_seq,
                ref_loop, ref_uar_ld, ref_uar_lane, ref_uar_donor);
            assert (ref_fok && ref_sup === out_supported && ref_pkt === expanded)
                else $fatal(1, "Simple-decoder predecoded Cuop mismatch word=%h pre=%h pkt=%h ref=%h sup=%b/%b",
                    cuop_q[71:0], predecode_q, expanded, ref_pkt, out_supported, ref_sup);
        end
    end
`endif

    // Preserve explicit rejection of malformed or unsupported table rows.
    // Queue acceptance advances the held Cuop and its matching MAR together.
    // Keep `clear` off `out_valid` (all consumers clear synchronously on `clear`)
    // so Stage-93 `rat_clear` does not chain through IDQ -> MS -> BAC.
    assign out_valid = valid_q && reset_n;
    assign info_bac_pending = metadata_q.branch && !bac_ready_q && !result_matches;
    assign out_error = error_q;
    // 16: form the held Auop or explicit rejection for the ID queue.
    always_comb begin
        out_packet = expanded;
        if (out_error || !out_supported) begin
            out_packet = '0;
            out_packet.u.kind = U_BAD;
            out_packet.u.dest = 8'(NONE);
            out_packet.u.a = '{1'b1, LITERAL_ZERO, 2'd2, 1'b0};
            out_packet.u.b = '{1'b1, LITERAL_ZERO, 2'd2, 1'b0};
        end
        out_packet.flow = 4'b0011;
    end
    assign out_form = form_q;
endmodule
