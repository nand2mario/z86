// Cuop types, MAR/UAR alias binding, flag profiles and FP pipe dispatch helpers.
package z86_uop_alias_pkg;
    import z86_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_pkg::*;

// Cuop types, MAR/UAR alias binding, flag profiles and FP pipe dispatch helpers.
// Included inside z86_issue_pkg (rtl/issue/issue_pkg.sv).

    typedef decode_metadata_t metadata_t;
    // US5559974 Fig. 5: macro aliases travel beside registered Cuops.
    // Four ordered contexts cover the synchronous lookup stages plus stalls.
    typedef struct packed {
        metadata_t metadata;
        // MAR 580 payload shared by every Cuop of this macro instruction.
        macro_alias_t aliases;
        logic [15:0] form;
        logic paired, paired2, bac_ready;
    } context_t;

    typedef struct packed {
        logic [2:0] action;
        logic [15:0] target;
    } cuop_sequence_t;

    // The MS unit needs only terminal sequencing and row legality from ID2.
    typedef struct packed {
        logic valid;
        logic [2:0] action;
        logic [15:0] target;
    } cuop_row_sequence_t;

    function automatic cuop_row_sequence_t cuop_row_sequence(
        input logic [3:0] mask, supported,
        input cuop_sequence_t [3:0] controls);
        cuop_row_sequence_t result;
        result = '0;
        // A packed prefix needs NEXT only before its terminal lane. Check
        // lanes in parallel; terminal selection does not feed validity.
        result.valid = (mask inside {4'b0001, 4'b0011, 4'b0111, 4'b1111}) &&
            ((supported & mask) == mask) &&
            (!mask[1] || controls[0].action == ACTION_NEXT) &&
            (!mask[2] || controls[1].action == ACTION_NEXT) &&
            (!mask[3] || controls[2].action == ACTION_NEXT);
        for (int lane = 0; lane < 4; lane++) begin
            if (mask[lane]) begin
                result.action = controls[lane].action;
                result.target = controls[lane].target;
            end
        end
        return result;
    endfunction

    // MS 128 <-> decoder 840 transactions (US5721855 Figs. 1, 10; US5559974
    // Fig. 5). Stage 15: decoder 840 or an event requests a lane-ROM row
    // (XLAT 870 or UROM). Stage 16: the registered row returns with its
    // sequencing predecode and MS identity; acceptance reports the terminal
    // row's validity and local loop command back to the MS unit.
    typedef struct packed {
        logic [2:0] route;
        logic [15:0] row;
        logic [15:0] form;
    } ms_lookup_t;
    typedef struct packed {
        logic error;
        logic [2:0] route;               // Registered XLAT/MSROM storage owner.
        logic [3:0] mask;
        logic [3:0][71:0] words;          // Cuops 550.
        logic [3:0][71:0] predecode;      // Pure-word-content static predecode.
        cuop_row_sequence_t row_sequence;
        logic [15:0] form;
        logic row_continue;
        logic [15:0] target;
        logic [31:0] token;               // Stop identity for execution feedback.
        logic [15:0] fallthrough;
        logic [15:0] row_uip;
    } ms_row_t;

    // Pure-word-content static predecode of a single 72-bit 619 Cuop word.
    // Strictly a deterministic function of word[71:0] (never uIP/form/entry).
    // Bit layout matches microcode/tools/predecode.py.
    typedef struct packed {
        logic [3:0]  reserved;       // [71:68] reserved for v21 x87 controls
        logic        valid;          // [67]    1=predecoded, 0=zero or dynamic 400h/OA_OP|OA_DSZ
        logic        fields_ok;      // [66]    static word legality
        logic [4:0]  kind;           // [65:61] kind_t
        logic [4:0]  op;             // [60:56] subcode
        logic [5:0]  mask;           // [55:50] flag write mask
        logic [5:0]  required_flags; // [49:44] flag read mask
        logic        flags_local;    // [43]
        logic        flags_read;     // [42]
        logic        addr_enabled;   // [41]
        logic        addr_counted;   // [40]
        logic        alloc_line;     // [39]
        logic        cache_maint;    // [38]
        logic        high8_force;    // [37]
        logic        high8_clear;    // [36]
        logic        seg_enable;     // [35]
        logic        seg_cmov_sys;   // [34]
        logic        oa_cond;        // [33]
        logic        is_movsx;       // [32]
        logic        is_ld_read;     // [31]
        logic        is_ld_sx;       // [30]
        logic        is_rdseg_u1;    // [29]
        logic        is_mem_op;      // [28]
        logic        is_io_op_a;     // [27]
        logic        is_m_br_rel;    // [26]
        logic [2:0]  size_mode;      // [25:23] 0..3=fixed, 4=opsz, 5=asz, 6=sasz
        logic [2:0]  exp_size_ov;    // [22:20] 0=op_size, 1..4=0..3, 5=asz
        logic [2:0]  op_a_mode;      // [19:17]
        logic [2:0]  op_b_mode;      // [16:14]
        logic [4:0]  imm_mode;       // [13:9]
        logic        s1_pkt64;       // [8]
        logic        s2_pkt64;       // [7]
        logic        s2_target_uip;  // [6]
        logic [2:0]  seq_action;     // [5:3]
        logic [1:0]  loop_cmd;       // [2:1]
        logic        uar_load;       // [0]
    } cuop_predecode_t;

    typedef struct packed {
        logic valid;
        logic [15:0] operand;
        logic [1:0] size_alias;
    } cuop_operand_t;

    typedef struct packed {
        logic valid;
        logic [1:0] width;
        logic [1:0] size_alias;
    } cuop_size_t;

    function automatic cuop_size_t cuop_size(input logic [2:0] code);
        cuop_size_t result;
        result = '0;
        result.valid = 1;
        case (code)
            0: begin result.width = 1; result.size_alias = 1; end
            1: result.width = 0;
            2: result.width = 1;
            3: begin result.width = 1; result.size_alias = 2; end
            4: result.width = 2;
            5: begin result.width = 1; result.size_alias = 3; end
            default: result.valid = 0;
        endcase
        return result;
    endfunction

    // 619 U2[4:0] 32-entry arithmetic flag publication profile (fields.txt §11).
    function automatic flag_mask_t u2_flags_profile(input logic [4:0] u2);
        case (u2)
            5'h09: return 6'h01; // CF
            5'h0a, 5'h0e: return 6'h1f; // CF,PF,AF,ZF,SF
            5'h0b: return 6'h36; // PF,AF,SF,OF
            5'h0c, 5'h0d, 5'h1c: return 6'h0d; // CF,AF,ZF
            5'h0f, 5'h1e, 5'h1f: return 6'h3f; // ALL (CF,PF,AF,ZF,SF,OF)
            5'h12, 5'h13, 5'h16, 5'h17: return 6'h28; // ZF,OF
            5'h18: return 6'h08; // ZF
            5'h19: return 6'h21; // CF,OF
            5'h1a: return 6'h3b; // CF,PF,ZF,SF,OF
            5'h1b: return 6'h3e; // PF,AF,ZF,SF,OF
            5'h1d: return 6'h2d; // CF,AF,ZF,OF
            default: return 6'h00; // NONE / internal non-EFLAGS control
        endcase
    endfunction

    function automatic logic cuop_is_temp(input logic [7:0] selector);
        return selector inside {[8'h02:8'h07], [8'h18:8'h1d], 8'h21, 8'h23, [8'h34:8'h36]};
    endfunction

    function automatic logic [3:0] cuop_macro_kind(input logic [7:0] selector);
        case (selector)
            8'hc4: return 4'd2; // Opcode register.
            8'hcc: return 4'd3; // ModR/M reg.
            8'hc8: return 4'd4; // ModR/M r/m register.
            default: return 4'd0;
        endcase
    endfunction

    // Return an unresolved logical operand specification. MAR binding occurs
    // in alias_mux; packet_role is fixed by the decoded operation family.
    // D0 is deliberately handled by the memory profile, which owns its slot.
    function automatic cuop_operand_t cuop_operand(
        input logic [7:0] selector,
        input logic [2:0] view,
        input logic used,
        input logic destination,
        input logic [3:0] packet_role
    );
        cuop_operand_t result;
        logic [3:0] macro_kind;
        logic [1:0] width;
        result = '0;
        result.valid = 1;
        macro_kind = cuop_macro_kind(selector);
        if (!used) begin
            result.valid = selector == 1 && view == 0;
        end else if (view == 6 && macro_kind != 0 && packet_role == 0) begin
            result.operand = {macro_kind, 12'ha00}; // Authored PARENT8 qualifier.
        end else if (view == 6) begin
            result.valid = 0;
        end else if (selector == 0) begin
            result.valid = view == 0 && !destination;
            result.operand = 16'h7000;
        end else if (selector inside {[8'hf0:8'hf2]}) begin
            result.valid = view inside {3'd0, 3'd4, 3'd5, 3'd7};
            result.operand = {14'h3800, selector[1:0]};
            result.size_alias = view == 4 ? 2'd1 : view == 5 ? 2'd2 : view == 7 ? 2'd3 : 2'd0;
        end else if (packet_role != 0) begin
            result.valid = view == 0 && cuop_is_temp(selector);
            result.operand = {packet_role, 4'd0, selector};
        end else if (selector inside {[8'h88:8'h8f]}) begin
            result.valid = view == 0;
            result.operand = 16'h1428 | {13'd0, selector[2:0]};
            result.size_alias = 1;
        end else if (selector inside {8'h99, 8'h9e, 8'h9f}) begin
            result.valid = view == 0;
            result.operand = 16'h1428 | {13'd0, selector[2:0]};
            result.size_alias = ALIAS_SIZE_A;
        end else if (selector inside {8'h68, 8'h78}) begin
            // Native AC01 r/m identities with fixed16/fixed32 views.
            result.valid = view == 0;
            result.operand = selector == 8'h68 ? 16'h4400 : 16'h4800;
        end else if (view == 0 && macro_kind != 0) begin
            // Native AC11: instruction identity and operand-size view.
            result.operand = {macro_kind, 12'h400};
            result.size_alias = ALIAS_SIZE_W;
        end else if (view == 0 && selector[7:3] inside {5'h01, 5'h05, 5'h07}) begin
            // Native AC00 fixed GPR views need no duplicate authored view.
            width = selector[7:3] == 5'h01 ? 2'd0 : selector[7:3] == 5'h05 ? 2'd1 : 2'd2;
            result.operand = {4'd1, width, 2'd0, selector};
        end else if (view == 0) begin
            result.valid = 0;
        end else begin
            result.size_alias = view == 4 ? 2'd1 : view == 5 ? 2'd2 : view == 7 ? 2'd3 : 2'd0;
            width = view >= 4 ? 2'd1 : 2'(view - 3'd1);
            if (selector == 1) begin
                result.valid = destination && view == 3;
                result.operand = 16'h1801;
            end else if (cuop_is_temp(selector)) begin
                result.operand = {4'd1, width, 2'd0, selector};
            end else if (macro_kind != 0) begin
                result.operand = {macro_kind, width, 10'd0};
            end else if (selector inside {[8'he1:8'he3]}) begin
                result.valid = !destination;
                result.operand = {4'd13, width, 7'd0,
                    selector == 8'he1 ? 3'd1 : selector == 8'he2 ? 3'd2 : 3'd4};
            end else if (selector[7:3] inside {5'h01, 5'h05, 5'h07}) begin
                result.valid = selector[7:3] ==
                    (width == 0 ? 5'h01 : width == 1 ? 5'h05 : 5'h07);
                result.operand = {4'd1, width, 2'd0, selector};
            end else begin
                result.valid = 0;
            end
        end
        return result;
    endfunction

    // ---- from cuop_uar_pkg.sv ----
// US5559974 Fig. 5 mux 560 / UAR 562, PDF pp.23–24: preserve raw selector
// identity and MAR indirection. Additional view/packet tags are authored z86.
// These helpers consume direct field controls; they store no decoded operands.

    // Role 0 marks an unavailable slot. Roles 1..14 retain the decoded operand
    // kind; role 15 distinguishes a MAR-condition flags mask from a fixed mask.
    localparam logic [3:0] UAR_CONDITION_FLAGS = 15;

    function automatic cuop_operand_t cuop_uar_operand(
        input logic [7:0] selector,
        input logic [3:0] role,
        input logic [5:0] qualifier);
        cuop_operand_t result;
        cuop_size_t size;
        logic [2:0] view;
        logic [3:0] packet_role;
        result = '0;
        size = '0;
        view = qualifier[2:0];
        packet_role = role inside {OPERAND_KIND_LOCAL_FLAGS, OPERAND_KIND_DATA_FLAGS,
            OPERAND_KIND_DATA_COUNT} ? role : 4'd0;
        if (role inside {OPERAND_KIND_ARCH_FLAGS, UAR_CONDITION_FLAGS}) begin
            result.valid = selector == 8'h25 && qualifier != 0;
            result.operand = {10'h300, qualifier};
            result.size_alias = role == UAR_CONDITION_FLAGS ? ALIAS_SIZE_D : ALIAS_SIZE_FIXED;
        end else if (role == 4'd5 && selector == 8'h10) begin
            // x87 micro-assist LOADUAR binding for @UAR_SRC2 (0xF2) -> ST0.
            result.valid = 1'b1;
            result.operand = 16'h5000;
        end else if (role inside {OPERAND_KIND_EABASE, OPERAND_KIND_EAINDEX}) begin
            size = cuop_size(view == 4 ? 3'd0 : view == 5 ? 3'd3 : view == 7 ? 3'd5 :
                view == 3 ? 3'd4 : view);
            result.valid = selector == 8'hd0 && qualifier[5:3] == 0 &&
                view inside {3'd1, 3'd2, 3'd3, 3'd4, 3'd5, 3'd7} && size.valid;
            result.operand = {role, size.width, 10'd0};
            result.size_alias = size.size_alias;
        end else if (role == OPERAND_KIND_EVENT_VECTOR) begin
            result.valid = selector == 8'he4 && qualifier == 3;
            result.operand = 16'hb800;
        end else if (role inside {OPERAND_KIND_FIXED, OPERAND_KIND_OPREG,
            OPERAND_KIND_MODREG, OPERAND_KIND_MODRM, OPERAND_KIND_LOCAL_FLAGS,
            OPERAND_KIND_DATA_FLAGS, OPERAND_KIND_DATA_COUNT, OPERAND_KIND_DF_STRIDE}) begin
            // Selector-intrinsic views are restored from the saved effective
            // qualifier. Do not treat that qualifier as a new raw view field.
            result = cuop_operand(selector,
                selector inside {[8'h88:8'h8f], 8'h99, 8'h9e, 8'h9f, 8'h68, 8'h78} ? 3'd0 : view,
                1'b1, selector == 1, packet_role);
            result.valid &= qualifier[5:3] == 0 && result.operand[15:12] == role;
            if (selector inside {[8'h88:8'h8f]}) result.valid &= view == 4;
            if (selector inside {8'h99, 8'h9e, 8'h9f}) result.valid &= view == 5;
            if (selector == 8'h68) result.valid &= view == 2;
            if (selector == 8'h78) result.valid &= view == 3;
        end
        // Unavailable, literal and recursive-UAR roles stay invalid. Capture
        // may retain their bytes, but a consumer cannot borrow missing context.
        return result;
    endfunction

    function automatic micro_alias_view_t cuop_uar_view(input micro_alias_t state);
        micro_alias_view_t result;
        cuop_operand_t field;
        result = '0;
        result.valid = state.valid;
        for (int slot = 0; slot < 3; slot++) begin
            field = cuop_uar_operand(state.selector[slot], state.role[slot], state.qualifier[slot]);
            result.usable[slot] = field.valid;
            result.operand[slot] = field.operand;
            result.size_alias[slot] = field.size_alias;
        end
        return result;
    endfunction

    // ---- Native 619 Cuop -> Auop/Duop field decode and alias expansion ----
    // Cuop field encodings (synced with microcode/tools/isa.py).
    // Never selects semantics by uIP, entry row or caller label.
    localparam logic [3:0] Z86_OA_NONE  = 4'h0,
                           Z86_OA_SCALE = 4'h1,
                           Z86_OA_OP    = 4'h2,
                           Z86_OA_DSZ   = 4'h4,
                           Z86_OA_ASZ   = 4'h8;

    localparam logic [4:0] Z86_IA_ZERO           = 5'h00,
                           Z86_IA_FIELD          = 5'h04,
                           Z86_IA_ADDRESS        = 5'h05,
                           Z86_IA_ZERO_OFFSET    = 5'h06,
                           Z86_IA_INST_S1        = 5'h09,
                           Z86_IA_CROM_S2        = 5'h0c,
                           Z86_IA_LITERAL_S1     = 5'h0e,
                           Z86_IA_OP_BYTES_S1    = 5'h0f,
                           Z86_IA_MS_LOOP        = 5'h10,
                           Z86_IA_INST_S2        = 5'h11,
                           Z86_IA_CROM_S1        = 5'h14,
                           Z86_IA_LITERAL_S2     = 5'h16,
                           Z86_IA_INST2_S2       = 5'h17,
                           Z86_IA_STRING_SLOT    = 5'h1c,
                           Z86_IA_STRING_CONTEXT = 5'h1d;

    localparam logic [7:0] Z86_LR_CONST        = 8'h00,
                           Z86_LR_SINK         = 8'h01,
                           Z86_LR_FSW          = 8'h1e,
                           Z86_LR_SYSTEM_FLAGS = 8'h1f,
                           Z86_LR_21           = 8'h21,
                           Z86_LR_23           = 8'h23,
                           Z86_LR_FCC          = 8'h24,
                           Z86_LR_ARITH_FLAGS  = 8'h25,
                           Z86_LR_FP_IP_STATE  = 8'h26,
                           Z86_LR_MACRO_LEN    = 8'h31,
                           Z86_LR_EVENT_UIP    = 8'h32,
                           Z86_LR_MACRO_IP     = 8'h33,
                           Z86_LR_27           = 8'h27,
                           Z86_LR_37           = 8'h37,
                           Z86_LR_STI          = 8'h54,
                           Z86_LR_REG_SSS16    = 8'h68,
                           Z86_LR_REG_SSS32    = 8'h78,
                           Z86_LR_UAR_SRC2     = 8'h79,
                           Z86_LR_REG_OP       = 8'hc4,
                           Z86_LR_REG_SSS      = 8'hc8,
                           Z86_LR_REG_DDD      = 8'hcc,
                           Z86_LR_REG_MEM      = 8'hd0;

    function automatic flag_mask_t z86_condition_flags(input logic [3:0] cc);
        case (cc[3:1])
            3'd0: return 6'h20;
            3'd1: return 6'h01;
            3'd2: return 6'h08;
            3'd3: return 6'h09;
            3'd4: return 6'h10;
            3'd5: return 6'h02;
            3'd6: return 6'h30;
            default: return 6'h38;
        endcase
    endfunction

    // Compact 10-bit operand descriptor inside cuop_expand_native_cfg so the
    // 168-opcode family decode muxes 10-bit descriptors instead of 36-bit source_t.
    typedef struct packed {
        logic       imm;
        logic       payload; // 1 = non-zero immediate payload or CROM, 0 = LITERAL_ZERO
        logic [5:0] reg_id;
        logic [1:0] size;
        logic       high8;
    } z86_op_t;

    function automatic z86_op_t z86_imm0();
        return '{imm: 1'b1, payload: 1'b0, reg_id: 6'd0, size: 2'd2, high8: 1'b0};
    endfunction

    function automatic z86_op_t z86_imm_nz(input logic nz);
        return '{imm: 1'b1, payload: nz, reg_id: 6'd0, size: 2'd2, high8: 1'b0};
    endfunction

    function automatic z86_op_t z86_gpr_src(input logic [2:0] gpr, input logic [1:0] sz);
        logic high8;
        high8 = (sz == 2'd0) && gpr[2];
        return '{imm: 1'b0, payload: 1'b0, reg_id: {3'd0, high8 ? {1'b0, gpr[1:0]} : gpr}, size: sz, high8: high8};
    endfunction

    function automatic z86_op_t z86_cell_src(input logic [5:0] cell_id, input logic [1:0] sz);
        return '{imm: 1'b0, payload: 1'b0, reg_id: cell_id, size: sz, high8: 1'b0};
    endfunction

    function automatic void z86_bind_selector(
        input  logic [7:0]        raw_sel,
        input  logic [1:0]        slot_role, // 0 = src1, 1 = src2, 2 = dest
        input  bit                simple_only,
        input  bit                xlat_lane3_only,
        input  logic [1:0]        op_size,
        input  logic [1:0]        macro_opsz,
        input  logic [1:0]        macro_asz,
        input  logic [1:0]        macro_sasz,
        input  macro_alias_t      aliases,
        input  micro_alias_view_t micro_aliases,
        output logic              field_ok,
        output logic              ctx_ok,
        output logic              is_const,
        output logic              is_sink,
        output logic              is_arch_flags,
        output logic              is_sys_flags,
        output logic              is_reg_mem,
        output z86_op_t          bound
    );
        logic [7:0] sel;
        sel = raw_sel;
        field_ok = 1'b1;
        ctx_ok = 1'b1;
        is_const = 1'b0;
        is_sink = 1'b0;
        is_arch_flags = 1'b0;
        is_sys_flags = 1'b0;
        is_reg_mem = 1'b0;
        bound = z86_imm0();

        // Optional UAR indirection (F0..F2): only lanes 0..2 of full_decoder execute MSROM UAR.
        if (!simple_only && !xlat_lane3_only && (sel inside {8'hf0, 8'hf1, 8'hf2})) begin
            logic [1:0] uar_idx;
            uar_idx = sel[1:0];
            if (!micro_aliases.valid || !micro_aliases.usable[uar_idx]) begin
                ctx_ok = 1'b0;
                return;
            end else begin
                logic [15:0] uar_op;
                logic [1:0] uar_sz_sel, uar_w;
                uar_op = micro_aliases.operand[uar_idx];
                uar_sz_sel = micro_aliases.size_alias[uar_idx];
                uar_w = uar_sz_sel == 2'd0 ? uar_op[11:10] :
                        uar_sz_sel == 2'd1 ? (aliases.operand32 ? 2'd2 : 2'd1) :
                        uar_sz_sel == 2'd2 ? macro_asz : macro_opsz;
                if (uar_op[15:12] == 4'd1) begin
                    bound = z86_gpr_src(uar_op[2:0], uar_w);
                    return;
                end else if (uar_op[15:12] == 4'd2) begin
                    ctx_ok = aliases.opreg_valid && uar_w < 2'd3;
                    bound = z86_gpr_src(aliases.opreg, uar_w);
                    return;
                end else if (uar_op[15:12] == 4'd3) begin
                    ctx_ok = aliases.modrm_valid && uar_w < 2'd3;
                    bound = z86_gpr_src(aliases.modreg, uar_w);
                    return;
                end else if (uar_op[15:12] == 4'd4) begin
                    ctx_ok = aliases.modrm_valid && aliases.modrm_register && uar_w < 2'd3;
                    bound = z86_gpr_src(aliases.modrm, uar_w);
                    return;
                end else if (uar_op[15:12] == 4'd5) begin
                    // x87 micro-assist LOADUAR (0D86 -> 0D88 @UAR_SRC2 = ST0).
                    bound = z86_cell_src(6'(REG_ST0), 2'd3);
                    return;
                end else begin
                    ctx_ok = 1'b0;
                    return;
                end
            end
        end

        case (sel)
            Z86_LR_CONST: begin
                if (slot_role == 2'd2) field_ok = 1'b0;
                is_const = 1'b1;
                bound = z86_imm0();
            end
            Z86_LR_SINK: begin
                if (slot_role != 2'd2) field_ok = 1'b0;
                is_sink = 1'b1;
                bound = z86_cell_src(6'(NONE), 2'd2);
            end
            8'h02, 8'h03, 8'h04, 8'h05, 8'h06, 8'h07:
                bound = z86_cell_src(6'(T0) + 6'(sel - 8'h02), op_size);
            8'h18, 8'h19, 8'h1a, 8'h1b, 8'h1c, 8'h1d: begin
                if (simple_only) field_ok = 1'b0;
                else bound = z86_cell_src(6'(T0 + 6) + 6'(sel - 8'h18), op_size);
            end
            8'h34, 8'h35, 8'h36: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(6'(T0 + 12) + 6'(sel - 8'h34), op_size == 2'd3 ? 2'd2 : op_size);
            end
            Z86_LR_21: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_21, op_size);
            end
            Z86_LR_23: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_23, op_size);
            end
            Z86_LR_27: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_27, op_size == 2'd3 ? 2'd2 : op_size);
            end
            Z86_LR_37: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_37, op_size == 2'd3 ? 2'd2 : op_size);
            end
            Z86_LR_MACRO_LEN: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_MACRO_LEN, op_size);
            end
            Z86_LR_EVENT_UIP: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_EVENT_UIP, 2'd2);
            end
            Z86_LR_MACRO_IP: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(REG_MACRO_IP, 2'd2);
            end
            8'h08, 8'h09, 8'h0a, 8'h0b, 8'h0c, 8'h0d, 8'h0e, 8'h0f:
                bound = z86_gpr_src(sel[2:0], 2'd0);
            8'h10, 8'h11, 8'h12, 8'h13, 8'h14, 8'h15, 8'h16, 8'h17: begin
                bound = z86_cell_src(6'(REG_ST0) + {3'd0, sel[2:0]}, 2'd3);
            end
            Z86_LR_STI: begin
                ctx_ok = aliases.modrm_valid;
                bound = z86_cell_src(6'(REG_ST0) + {3'd0, aliases.modrm}, 2'd3);
            end
            Z86_LR_FSW: begin
                bound = z86_cell_src(REG_FSW, 2'd1);
            end
            Z86_LR_FCC: begin
                bound = z86_cell_src(REG_FCC, 2'd0);
            end
            Z86_LR_FP_IP_STATE: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(6'(REG_FP_IP_STATE), 2'd3);
            end
            8'h28, 8'h29, 8'h2a, 8'h2b, 8'h2c, 8'h2d, 8'h2e, 8'h2f: begin
                if (xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_gpr_src(sel[2:0], 2'd1);
            end
            8'h38, 8'h39, 8'h3a, 8'h3b, 8'h3c, 8'h3d, 8'h3e, 8'h3f: begin
                if (xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_gpr_src(sel[2:0], 2'd2);
            end
            Z86_LR_ARITH_FLAGS: begin
                if (xlat_lane3_only || slot_role == 2'd2) field_ok = 1'b0;
                is_arch_flags = !xlat_lane3_only;
                bound = z86_imm0();
            end
            Z86_LR_SYSTEM_FLAGS: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                is_sys_flags = !(simple_only || xlat_lane3_only);
                bound = z86_imm0();
            end
            Z86_LR_REG_SSS16: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else begin
                    ctx_ok = aliases.modrm_valid && aliases.modrm_register;
                    bound = z86_gpr_src(aliases.modrm, 2'd1);
                end
            end
            Z86_LR_REG_SSS32: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else begin
                    ctx_ok = aliases.modrm_valid && aliases.modrm_register;
                    bound = z86_gpr_src(aliases.modrm, 2'd2);
                end
            end
            Z86_LR_UAR_SRC2: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_cell_src(6'(REG_ST0), 2'd3);
            end
            8'h88, 8'h89, 8'h8a, 8'h8b, 8'h8c, 8'h8d, 8'h8e, 8'h8f: begin
                ctx_ok = macro_opsz < 2'd3;
                bound = z86_gpr_src(sel[2:0], macro_opsz);
            end
            8'h98, 8'h99, 8'h9a, 8'h9b, 8'h9c, 8'h9d, 8'h9e, 8'h9f: begin
                if (simple_only || xlat_lane3_only) field_ok = 1'b0;
                else bound = z86_gpr_src(sel[2:0], macro_asz);
            end
            8'ha8, 8'ha9, 8'haa, 8'hab, 8'hac, 8'had, 8'hae, 8'haf: begin
                if (simple_only) field_ok = 1'b0;
                else bound = z86_gpr_src(sel[2:0], macro_sasz);
            end
            Z86_LR_REG_OP: begin
                if (xlat_lane3_only) field_ok = 1'b0;
                else begin
                    ctx_ok = aliases.opreg_valid && macro_opsz < 2'd3;
                    bound = z86_gpr_src(aliases.opreg, macro_opsz);
                end
            end
            Z86_LR_REG_SSS: begin
                ctx_ok = aliases.modrm_valid && aliases.modrm_register &&
                    (aliases.modrm_size_valid ? aliases.modrm_size < 2'd3 : macro_opsz < 2'd3);
                bound = z86_gpr_src(aliases.modrm,
                    aliases.modrm_size_valid ? aliases.modrm_size : macro_opsz);
            end
            Z86_LR_REG_DDD: begin
                if (xlat_lane3_only) field_ok = 1'b0;
                else begin
                    ctx_ok = aliases.modrm_valid && macro_opsz < 2'd3;
                    bound = z86_gpr_src(aliases.modreg, macro_opsz);
                end
            end
            Z86_LR_REG_MEM: begin
                if (slot_role == 2'd2) field_ok = 1'b0;
                is_reg_mem = 1'b1;
                ctx_ok = aliases.address.enabled && (aliases.address.addr32 || aliases.address.scale == 2'd0);
                if (slot_role == 2'd0)
                    bound = aliases.index_present ? z86_gpr_src(aliases.index, macro_asz) : z86_imm0();
                else
                    bound = aliases.base_present ? z86_gpr_src(aliases.base, macro_asz) : z86_imm0();
            end
            default: field_ok = 1'b0;
        endcase
    endfunction

    function automatic logic [31:0] z86_fp_pipe_disp(
        input logic [11:0] opcode,
        input logic [7:0]  src2,
        input logic [4:0]  ia,
        input logic [8:0]  u2,
        input logic [8:0]  imm
    );
        logic [2:0] rmode;
        logic       pub_c1, pub_pe, pub_fcc, pub_ef, env_reg, rom_reg_idx;
        if (opcode == Z86_OP_FPOPCLASS) begin
            return {7'd0, 1'b1, 20'd0, imm[3:0]};
        end else if (opcode == Z86_OP_FPLOOKUP) begin
            return {28'd0, imm[3:0]};
        end else if (opcode inside {Z86_OP_FPEXTRACT_SEM2, Z86_OP_FPEXTRACT_FRAC5, Z86_OP_FPEXTRACT_SEM4, Z86_OP_INTEXTRACT_UP32}) begin
            logic [1:0] esub;
            esub = (opcode == Z86_OP_FPEXTRACT_SEM2) ? 2'd0 : (opcode == Z86_OP_FPEXTRACT_FRAC5) ? 2'd1 :
                   (opcode == Z86_OP_FPEXTRACT_SEM4) ? 2'd2 : 2'd3;
            return {12'd0, esub, 18'd0};
        end else if (opcode inside {Z86_OP_FCENTER_FRAC4, Z86_OP_FCENTER_FRAC2, Z86_OP_FCENTER_FRAC5}) begin
            logic [1:0] csub;
            csub = (opcode == Z86_OP_FCENTER_FRAC4) ? 2'd0 : (opcode == Z86_OP_FCENTER_FRAC2) ? 2'd1 : 2'd2;
            return {12'd0, csub, 18'd0};
        end else if (opcode inside {Z86_OP_WUMERGE_SIGNEXP17, Z86_OP_WUMERGE_SIGN}) begin
            logic er;
            er = (u2[7:0] inside {8'h49, 8'hc9});
            return {13'd0, (opcode == Z86_OP_WUMERGE_SIGN), 1'b0, er, u2[7:0], imm[7:0]};
        end else if (opcode == Z86_OP_WUINSERT_FLAGS) begin
            logic [3:0] fcc_m;
            case (u2[3:0])
                4'h9: fcc_m = 4'b0010;
                4'ha: fcc_m = 4'b0100;
                4'hb: fcc_m = 4'b0110;
                4'hc: fcc_m = 4'b1101;
                default: fcc_m = 4'b1111;
            endcase
            return {10'd0, fcc_m, 18'd0};
        end else if (opcode inside {Z86_OP_WUINSERT_EXP17, Z86_OP_WUINSERT_SIGN}) begin
            logic [1:0] isub;
            isub = (opcode == Z86_OP_WUINSERT_SIGN) ? ((ia == Z86_IA_LITERAL_S2) ? 2'd3 : 2'd2) :
                                         ((ia == Z86_IA_LITERAL_S2) ? 2'd1 : 2'd0);
            if (ia == Z86_IA_LITERAL_S2)
                return {12'd0, isub, 9'd0, imm};
            else
                return {12'd0, isub, 2'd0, u2[7:0], imm[7:0]};
        end else if (opcode inside {Z86_OP_FADD_MANT, Z86_OP_FSUB_MANT}) begin
            return {13'd0, (opcode == Z86_OP_FSUB_MANT), 18'd0};
        end else if (opcode inside {Z86_OP_XLAT_FXAM, Z86_OP_FEXAMINE}) begin
            logic is_fxam, pub_ex;
            is_fxam = (opcode == Z86_OP_XLAT_FXAM);
            pub_ex  = (u2[7:0] == 8'h4d);
            return {12'd0, pub_ex, is_fxam, 1'b0, (is_fxam || pub_ex), u2[7:0], imm[7:0]};
        end else if (opcode inside {Z86_OP_FPREP_SINT16, Z86_OP_FPREP_SINT32, Z86_OP_FPREP_SINT64}) begin
            logic [1:0] psub;
            psub = (opcode == Z86_OP_FPREP_SINT16) ? 2'd0 : (opcode == Z86_OP_FPREP_SINT32) ? 2'd1 : 2'd2;
            return {12'd0, psub, 18'd0};
        end else if (opcode inside {Z86_OP_OR_DSZ16, Z86_OP_OR_DSZ32}) begin
            return 32'd1; // FSW := OR.DSZ16/32
        end
        pub_c1      = (u2[7:0] inside {8'h49, 8'h59, 8'hc9, 8'hd9});
        pub_pe      = (u2[7:0] inside {8'h50, 8'h59, 8'hd9});
        pub_fcc     = (opcode == Z86_OP_FCOMPARE_X87) && (u2[7:0] inside {8'h4d, 8'hcd});
        pub_ef      = (opcode == Z86_OP_FCOMPARE) && (u2[7:0] inside {8'h0f, 8'h8f});
        env_reg     = pub_c1 || pub_fcc || pub_ef;
        rom_reg_idx = ((opcode == Z86_OP_FREADROM) && (ia == 5'd0) && (src2 != 8'h00)) ||
                      ((opcode inside {Z86_OP_FSHR_EXP17_JAM, Z86_OP_FSHR_EXP17, Z86_OP_FSHL_EXP17}) && (src2 != 8'h00));
        rmode       = 3'd3; // FP_RMODE_RCPC
        if (opcode == Z86_OP_FREADROM) begin
            rmode = {2'b00, imm[8]};
        end else if (opcode inside {Z86_OP_FCOMPARE_X87, Z86_OP_FCOMPARE}) begin
            rmode = {1'b0, (src2 == 8'h00), imm[8]};
        end else if (opcode == Z86_OP_FSQRT) begin
            rmode = 3'd3; // FP_RMODE_RCPC
        end else if (opcode == Z86_OP_FREM_TRUNC) begin
            rmode = 3'd0; // FP_RMODE_TRUNC67
        end else if (opcode inside {Z86_OP_FSHR_EXP17_JAM, Z86_OP_FSHR_EXP17, Z86_OP_FSHL_EXP17}) begin
            rmode = (opcode == Z86_OP_FSHR_EXP17_JAM) ? 3'd0 : (opcode == Z86_OP_FSHR_EXP17) ? 3'd1 : 3'd2;
        end else if (opcode inside {Z86_OP_FCVT_FIX_TRUNC, Z86_OP_FCVT_FIX_RC16, Z86_OP_FCVT_FIX_RC32, Z86_OP_FCVT_FIX_RC}) begin
            rmode = (opcode == Z86_OP_FCVT_FIX_TRUNC) ? 3'd0 : (opcode == Z86_OP_FCVT_FIX_RC16) ? 3'd1 :
                    (opcode == Z86_OP_FCVT_FIX_RC32) ? 3'd2 : 3'd3;
        end else if (opcode inside {Z86_OP_FADD_FIX_RC24, Z86_OP_FADD_FIX_RCPC, Z86_OP_FADD_FIX_RC53, Z86_OP_FADD_FIX_RC64}) begin
            rmode = (opcode == Z86_OP_FADD_FIX_RCPC) ? 3'd0 : (opcode == Z86_OP_FADD_FIX_RC53) ? 3'd1 :
                    (opcode == Z86_OP_FADD_FIX_RC64) ? 3'd2 : 3'd3;
        end else if (opcode inside {Z86_OP_FNORM_SIGEXP, Z86_OP_FMUL_MANT36_PART, Z86_OP_FNORM_SINT, Z86_OP_FNORM_SINT16, Z86_OP_FNORM_SINT32, Z86_OP_FNORM_SINT64}) begin
            rmode = 3'd0;
        end else if (opcode == Z86_OP_FPNORM_RC24) begin
            rmode = 3'd4; // FP_RMODE_RC24
        end else if (opcode == Z86_OP_FPNORM_RC53) begin
            rmode = 3'd5; // FP_RMODE_RC53
        end else if (opcode inside {Z86_OP_FPNORM_RC64, Z86_OP_FPNORM}) begin
            rmode = 3'd2; // FP_RMODE_RC64
        end else if ((opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_FMUL) begin
            case (opcode)
                Z86_OP_FMUL_RCPC: rmode = 3'd3; // FP_RMODE_RCPC
                Z86_OP_FMUL_RNE64: rmode = 3'd1; // FP_RMODE_RNE64
                Z86_OP_FMUL_RC64: rmode = 3'd2; // FP_RMODE_RC64
                default: rmode = 3'd0; // FP_RMODE_TRUNC67
            endcase
        end else begin
            case (opcode[8:7])
                2'd0: rmode = 3'd3; // FP_RMODE_RCPC
                2'd1: rmode = 3'd0; // FP_RMODE_TRUNC67
                2'd2: rmode = 3'd1; // FP_RMODE_RNE64
                2'd3: rmode = 3'd2; // FP_RMODE_RC64
            endcase
        end
        return {6'd0, rom_reg_idx, pub_ef, pub_fcc, pub_pe, pub_c1, rmode, 1'b0, env_reg, u2[7:0], imm[7:0]};
    endfunction


endpackage
