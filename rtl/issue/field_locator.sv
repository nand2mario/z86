// ID field locator: US5721855 Fig. 8 block 865, with the entry-point/XLAT row
// selection that feeds translate PLA 870. P6 stage 15 opcode classification
// and field extraction: US5559974 Figs. 2/5, US5721855 Fig. 9. Each decoder
// has one parallel instance. This combinational helper prepares XLAT/MS
// selection and MAR data; full_decoder owns pair admission.
module field_locator
    import z86_pkg::*;
    import z86_fetch_pkg::*;
    import z86_uop_pkg::*;
    import z86_microcode_image_pkg::*;
#(
    parameter bit SIMPLE_IMAGE = 0
) (
    // Selected opcode-aligned bytes and ILD/prefix annotations from ID steering.
    input  logic [119:0]        bytes_in,
    input  prefixes_t           selected_prefixes,
    input  logic [3:0]          opcode_offset,
    input  logic                fast_hints_valid = 1'b0,
    input  logic                fast_escaped     = 1'b0,
    input  logic                fast_has_modrm   = 1'b0,
    input  logic [31:0]         cs_base,
    input  logic                stack32,
    input  logic                pe_mode,
    input  logic                vm86_mode,
    // Extracted opcode/ModR/M/SIB/displacement format (US5630083 Fig. 8).
    output instruction_format_t instruction_format,
    // XLAT/MS selection and opcode legality; steering owns candidate validity.
    output logic                facts_valid,
    output logic                choose,
    output logic                short_xlat,
    output logic                short_xlat_2,
    output logic                pair_eligible,
    output logic                primary_pair_eligible,
    output logic                invalid_encoding,
    output logic [15:0]         form,
    output logic [2:0]          route,
    output logic [15:0]         row,
    output logic [2:0]          sequence_profile,
    output frontend_contract_t  contract,

    // Macro-alias data and branch-address inputs, captured by the owning lane.
    output macro_alias_t        aliases,
    output logic [31:0]         relative_displacement,
    output logic [2:0]          immediate_count,
    output logic [21:0]         classifier_facts,
    output logic [10:0]         fop11,
    output logic [1:0]          x87_gate
);

    prefixes_t prefixes;
    logic [21:0] facts;
    logic [4:0] opcode_length, operand_offset;
    logic opcode_escape, has_modrm, has_sib;
    logic [1:0] data_size_bit;
    logic [7:0] modrm_byte, sib_byte;
    logic [2:0] immediate_kind;
    logic [47:0] immediate_window;
    immediate_value_t literal, second_literal;
    address_t decoded_address;
    logic address_base_present, address_index_present;
    logic [2:0] address_base, address_index, address_segment;
    logic [2:0] displacement_bytes;
    logic [31:0] displacement_window;
    logic matched, ram_only, admitted;
    assign classifier_facts = facts;
    assign fop11 = (!opcode_escape && facts[7:3] == 5'b11011) ? {facts[2:0], modrm_byte} : 11'd0;
    // Stage 15: classify x87 D8..DF opcodes for Stage-21 hardware #NM/#MF gating
    // (0=none, 1=non-waiting #NM only, 2=waiting #NM/#MF), eliminating per-op X87_CHECK uops.
    logic is_x87_op, is_x87_nonwait;
    assign is_x87_op = !opcode_escape && (facts[7:3] == 5'b11011);
    assign is_x87_nonwait =
        (facts[7:0] == 8'hdb && modrm_byte[7:6] == 2'b11 && modrm_byte[5:3] == 3'd4 &&
         (modrm_byte[2:0] inside {3'd0, 3'd1, 3'd2, 3'd3, 3'd4})) ||
        (facts[7:0] == 8'hd9 && modrm_byte[7:6] != 2'b11 && (modrm_byte[5:3] inside {3'd6, 3'd7})) ||
        (facts[7:0] == 8'hdd && modrm_byte[7:6] != 2'b11 && (modrm_byte[5:3] inside {3'd6, 3'd7})) ||
        (facts[7:0] == 8'hdf && modrm_byte == 8'he0);
    assign x87_gate = !is_x87_op ? 2'd0 : (is_x87_nonwait ? 2'd1 : 2'd2);

    // 15L: extract opcode/operand facts and MAR address fields directly from
    // `bytes_in[31:0]` (`modrm_byte`/`sib_byte` 2:1 mux, `displacement_window` 3:1 mux,
    // bounded 8-way `immediate_window` select — zero 120-bit barrel shifters).
    assign instruction_format = extract_instruction_format(
        bytes_in[31:0], selected_prefixes, opcode_offset,
        fast_hints_valid, fast_escaped, fast_has_modrm, 1'b0, 15
    );
    always_comb begin
        logic [3:0] rel_imm_off;
        prefixes = instruction_format.prefixes;
        opcode_length = instruction_format.opcode_end;
        facts = '0;
        facts[14] = prefixes.operand32;
        facts[15] = prefixes.address32;
        // P6 / IA-32: F2/F3 prefixes affect only the 14 string/string-I/O
        // opcodes; on all other opcodes (e.g. F3 0F BC rep bsf, F3 C3 rep ret)
        // P6 hardware ignores F2/F3 rather than trapping #UD.
        facts[17:16] = (!instruction_format.escaped &&
                        (instruction_format.opcode inside {
                            8'h6c, 8'h6d, 8'h6e, 8'h6f,
                            8'ha4, 8'ha5, 8'ha6, 8'ha7,
                            8'haa, 8'hab, 8'hac, 8'had, 8'hae, 8'haf
                        })) ? prefixes.rep : 2'd0;
        facts[18] = prefixes.locked;
        facts[7:0] = instruction_format.opcode;
        opcode_escape = instruction_format.escaped;
        facts[8] = opcode_escape;
        has_modrm = instruction_format.has_modrm;
        modrm_byte = opcode_escape ? bytes_in[23:16] : bytes_in[15:8];
        sib_byte   = opcode_escape ? bytes_in[31:24] : bytes_in[23:16];
        has_sib = instruction_format.has_sib;
        operand_offset = opcode_length + 5'(has_modrm) + 5'(has_sib);
        decoded_address = '0;
        decoded_address.addr32 = prefixes.address32;
        address_base_present = 0;
        address_index_present = 0;
        address_base = 0;
        address_index = 0;
        address_segment = 3;
        displacement_bytes = instruction_format.displacement_bytes;
        if (!opcode_escape && facts[7:0] inside {8'ha0, 8'ha1, 8'ha2, 8'ha3})
            decoded_address.enabled = 1;
        displacement_window = (!opcode_escape && !has_sib) ? bytes_in[47:16] :
                              (opcode_escape && has_sib)   ? bytes_in[63:32] : bytes_in[55:24];
        if (has_modrm) begin
            facts[10:9] = modrm_byte[7:6] == 2'b11 ? 2'd1 : 2'd2;
            facts[13:11] = modrm_byte[5:3];
            facts[21:19] = modrm_byte[2:0];
            if (modrm_byte[7:6] != 2'b11) begin
                decoded_address.enabled = 1;
                address_base_present = 1;
                if (prefixes.address32) begin
                    address_base = has_sib ? sib_byte[2:0] : modrm_byte[2:0];
                    address_base_present = !(modrm_byte[7:6] == 0 && address_base == 5);
                    address_index = sib_byte[5:3];
                    address_index_present = has_sib && address_index != 4;
                    decoded_address.scale = address_index_present ? sib_byte[7:6] : 2'd0;
                    address_segment = address_base_present && address_base inside {3'd4, 3'd5} ? 3'd2 : 3'd3;
                end else begin
                    address_index_present = modrm_byte[2:0] < 4;
                    address_index = modrm_byte[0] ? 3'd7 : 3'd6;
                    case (modrm_byte[2:0])
                        0, 1: address_base = 3;
                        2, 3: begin address_base = 5; address_segment = 2; end
                        4: address_base = 6;
                        5: address_base = 7;
                        6: begin
                            address_base = 5;
                            address_base_present = modrm_byte[7:6] != 0;
                            address_segment = modrm_byte[7:6] == 0 ? 3'd3 : 3'd2;
                        end
                        7: address_base = 3;
                    endcase
                end
                if (displacement_bytes == 1)
                    decoded_address.displacement = {{24{displacement_window[7]}}, displacement_window[7:0]};
                else if (displacement_bytes == 2)
                    decoded_address.displacement = {16'd0, displacement_window[15:0]};
                else if (displacement_bytes == 4)
                    decoded_address.displacement = displacement_window;
            end
        end
        facts_valid = prefixes.present;
        operand_offset = instruction_format.immediate_offset;
        if (prefixes.segment_valid) address_segment = prefixes.segment;
        rel_imm_off = 4'(operand_offset - 5'(prefixes.opcode_offset));
        case (rel_imm_off)
            4'd1:    immediate_window = bytes_in[55:8];
            4'd2:    immediate_window = bytes_in[63:16];
            4'd3:    immediate_window = bytes_in[71:24];
            4'd4:    immediate_window = bytes_in[79:32];
            4'd5:    immediate_window = bytes_in[87:40];
            4'd6:    immediate_window = bytes_in[95:48];
            4'd7:    immediate_window = bytes_in[103:56];
            4'd8:    immediate_window = bytes_in[111:64];
            default: immediate_window = 48'd0;
        endcase
    end

    decode_classify #(.SIMPLE_IMAGE(SIMPLE_IMAGE)) classify (
        .facts_valid, .facts,
        .matched, .form_id(form), .route, .row_index(row),
        .contract,
        .simple_eligible(), .pair_eligible, .immediate_kind,
        .primary_pair_eligible, .admitted, .short_xlat, .short_xlat_2,
        .uses_muldiv(), .needs_df(),
        .ram_only_loads(ram_only),
        .state_access(), .sequence_profile
    );

    // The entry-point PLA supplies macro admission/resource facts alongside
    // its route. Avoid re-decoding the diagnostic form ID into another PLA.
    // This macro contract is not per-Cuop execution or alias control.

    // 15L: decode literal fields independently of buffer admission. US5630083
    // Fig. 9 supplies complete candidates; diagnostic transactions never admit
    // these speculative aliases. Length metadata bypasses this extractor.
    (* keep = "true" *) logic invalid_nonlock_k, lock_illegal_k;
    always_comb begin
        logic pm_active, lock_legal;
        pm_active = pe_mode && !vm86_mode;
        lock_legal = has_modrm && modrm_byte[7:6] != 2'b11 && (
            (!opcode_escape && (
                (facts[7:0] <= 8'h31 && (facts[2:0] <= 3'd1)) ||
                ((facts[7:0] inside {[8'h80:8'h83]}) && modrm_byte[5:3] != 3'd7) ||
                (facts[7:0] inside {8'h86, 8'h87}) ||
                ((facts[7:0] inside {8'hf6, 8'hf7}) && (modrm_byte[5:3] inside {3'd2, 3'd3})) ||
                ((facts[7:0] inside {8'hfe, 8'hff}) && (modrm_byte[5:3] inside {3'd0, 3'd1})))) ||
            (opcode_escape && (
                (facts[7:0] inside {8'hab, 8'hb3, 8'hbb, 8'hb0, 8'hb1, 8'hc0, 8'hc1}) ||
                (facts[7:0] == 8'hba && (modrm_byte[5:3] inside {3'd5, 3'd6, 3'd7})) ||
                (facts[7:0] == 8'hc7 && modrm_byte[5:3] == 3'd1))));
        immediate_count = immediate_bytes(immediate_kind, prefixes.operand32, prefixes.address32);
        literal = extract_immediate(immediate_kind, prefixes.operand32, prefixes.address32, 1'b0,
            immediate_window, immediate_count);
        second_literal = extract_immediate(immediate_kind, prefixes.operand32, prefixes.address32, 1'b1,
            immediate_window, immediate_count);
        relative_displacement = immediate_kind == IMMEDIATE_W && !prefixes.operand32 ?
            {{16{literal.value[15]}}, literal.value[15:0]} : literal.value;
        lock_illegal_k = prefixes.locked && (!lock_legal ||
            (opcode_escape && (facts[7:0] inside {[8'hc8:8'hcf]})));
        invalid_nonlock_k =
            (opcode_escape && (facts[7:0] inside {8'h0b, 8'h24, 8'h26, 8'h34, 8'h35, 8'hff})) ||
            (has_modrm && (
                (!opcode_escape && (
                    (facts[7:0] == 8'h63 && !pm_active) ||
                    (facts[7:0] inside {8'h62, 8'h8d, 8'hc4, 8'hc5} && modrm_byte[7:6] == 3) ||
                    (facts[7:0] inside {8'h8f, 8'hc6, 8'hc7} && modrm_byte[5:3] != 0) ||
                    (facts[7:0] inside {8'h8c, 8'h8e} && modrm_byte[5:3] >= 6) ||
                    (facts[7:0] == 8'h8e && modrm_byte[5:3] == 1) ||
                    (facts[7:0] == 8'hff && ((modrm_byte[5:3] inside {3'd3, 3'd5} && modrm_byte[7:6] == 3) ||
                                              modrm_byte[5:3] == 3'd7)))) ||
                (opcode_escape && (
                    (facts[7:0] == 8'h00 && (!pm_active || modrm_byte[5:3] >= 3'd6)) ||
                    ((facts[7:0] inside {8'h02, 8'h03}) && !pm_active) ||
                    (facts[7:0] inside {8'hb2, 8'hb4, 8'hb5} && modrm_byte[7:6] == 3) ||
                    (facts[7:0] == 8'hc7 && (modrm_byte[7:6] == 3 || modrm_byte[5:3] != 3'd1)) ||
                    (facts[7:0] == 8'h01 && ((modrm_byte[5:3] inside {3'd0, 3'd1, 3'd2, 3'd3, 3'd7} && modrm_byte[7:6] == 3) ||
                                             modrm_byte[5:3] == 3'd5)) ||
                    ((facts[7:0] inside {8'h20, 8'h21, 8'h22, 8'h23}) && modrm_byte[7:6] != 2'b11) ||
                    (facts[7:0] inside {8'h20, 8'h22} && !(modrm_byte[5:3] inside {3'd0, 3'd2, 3'd3, 3'd4}))))));
        invalid_encoding = lock_illegal_k || invalid_nonlock_k;
        choose = matched && admitted && !invalid_encoding;
    end

    // 15L: prepare the macro aliases captured beside the Cuops.
    always_comb begin
        aliases = '0;
        aliases.operand32 = prefixes.operand32;
        aliases.stack32 = stack32;
        // US5559974 Fig. 4 data-size field, with P6 OPSZ meaning (619 E13:
        // EAX_OPSZ reads AL in byte CMPXCHG): a clear opcode width bit selects
        // byte, otherwise operand size. Width bits come from schema DATA_SIZE_BITS.
        data_size_bit = opcode_data_size_bit({opcode_escape, facts[7:0]});
        aliases.data_size_valid = 1;
        aliases.data_size = data_size_bit != 0 && !(data_size_bit == 2 ? facts[3] : facts[0]) ? 2'd0 :
            prefixes.operand32 ? 2'd2 : 2'd1;
        if (!opcode_escape && (facts[7:0] inside {[8'h6c:8'h6f], [8'ha4:8'ha7], [8'haa:8'haf]}))
            aliases.string_bytes = facts[0] ? (prefixes.operand32 ? 3'd4 : 3'd2) : 3'd1;
        if (!opcode_escape && facts[7:0] <= 8'h35 && facts[2:0] <= 3'd5) begin
            aliases.alu_alias_family = ALU_ALIAS_INT;
            aliases.alu_group = facts[5:3];
        end else if (!opcode_escape && facts[7:0] inside {[8'h80:8'h83]}) begin
            aliases.alu_alias_family = modrm_byte[5:3] < 3'd7 ? ALU_ALIAS_INT : ALU_ALIAS_NONE;
            aliases.alu_group = modrm_byte[5:3];
        end else if (!opcode_escape && facts[7:0] inside {[8'h40:8'h4f]}) begin
            aliases.alu_alias_family = ALU_ALIAS_INT;
            aliases.alu_group = facts[3] ? 3'd5 : 3'd0;
        end else if (!opcode_escape && facts[7:0] inside {8'hfe, 8'hff} && modrm_byte[5:3] <= 3'd1) begin
            aliases.alu_alias_family = ALU_ALIAS_INT;
            aliases.alu_group = modrm_byte[3] ? 3'd5 : 3'd0;
        end else if (opcode_escape && facts[7:0] == 8'hba &&
                     has_modrm && modrm_byte[7:6] != 2'b11 && modrm_byte[5:3] >= 3'd5) begin
            aliases.alu_alias_family = ALU_ALIAS_BIT;
            aliases.alu_group = modrm_byte[5:3];
        end else if (opcode_escape && facts[7:0] inside {8'hab, 8'hb3, 8'hbb} &&
                     has_modrm && modrm_byte[7:6] != 2'b11) begin
            aliases.alu_alias_family = ALU_ALIAS_BIT;
            aliases.alu_group = facts[5:3];
        end else begin
            aliases.alu_alias_family = ALU_ALIAS_NONE;
            aliases.alu_group = facts[5:3];
        end
        aliases.condition = (!opcode_escape && (facts[7:0] inside {8'ha6, 8'ha7, 8'hae, 8'haf}) &&
            prefixes.rep != 2'd0) ? (prefixes.rep == 2'd2 ? 4'h4 : 4'h5) : facts[3:0];
        aliases.opreg = facts[2:0];
        aliases.opreg_valid = (!opcode_escape && (facts[7:0] inside {[8'h40:8'h5f], [8'h90:8'h97], [8'hb0:8'hbf]})) ||
            (opcode_escape && (facts[7:0] inside {[8'hc8:8'hcf]}));
        aliases.modreg = modrm_byte[5:3];
        // 15: operand views belong to extracted register specifiers. These
        // architectural byte/word source classes do not change destination OPSZ.
        if (opcode_escape && facts[7:0] inside {8'hb6,8'hb7,8'hbe,8'hbf}) begin
            aliases.modrm_size_valid = 1;
            aliases.modrm_size = facts[0] ? 2'd1 : 2'd0;
        end else if (opcode_escape && facts[7:4] == 4'h9) begin
            aliases.modrm_size_valid = 1;
            aliases.modrm_size = 2'd0;
        end
        aliases.modrm = modrm_byte[2:0];
        aliases.modrm_valid = has_modrm;
        aliases.modrm_register = has_modrm && modrm_byte[7:6] == 2'b11;
        aliases.immediate = literal.value;
        aliases.immediate_valid = literal.valid;
        aliases.immediate_second = second_literal.value[15:0];
        aliases.immediate_second_valid = second_literal.valid;
        // 15: native ENTER binds M_IMM to nesting8 and IA17.008 to alloc16.
        // The byte extractor keeps architectural encoding order; the MAR
        // projection supplies the two distinct native alias roles.
        if (NATIVE_CUOP_IMAGE && immediate_kind == IMMEDIATE_16_8) begin
            aliases.immediate = second_literal.value;
            aliases.immediate_valid = second_literal.valid;
            aliases.immediate_second = literal.value[15:0];
            aliases.immediate_second_valid = literal.valid;
        end
        aliases.ram_only_loads = ram_only;
        // BAC supplies address aliases after stage-15 capture.
        aliases.relative_ip = 0;
        aliases.next_ip = 0;
        aliases.cs_base = cs_base;
        aliases.address = decoded_address;
        aliases.base_present = address_base_present;
        aliases.index_present = address_index_present;
        aliases.base = address_base;
        aliases.index = address_index;
        aliases.segment = address_segment;
    end

endmodule
