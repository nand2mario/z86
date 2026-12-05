// Fast predecoded 72-bit Cuop -> Auop expansion (cuop_expand_predecoded).
package z86_uop_predecode_pkg;
    import z86_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_pkg::*;
    import z86_uop_alias_pkg::*;

// Fast predecoded 72-bit Cuop -> Auop expansion (cuop_expand_predecoded).
// Included inside z86_issue_pkg (rtl/issue/issue_pkg.sv).

    function automatic void cuop_expand_predecoded(
        input  logic [71:0]       word,
        input  logic [71:0]       word_predecode,
        input  bit                simple_only,
        input  bit                xlat_lane3_only,
        input  macro_alias_t      aliases,
        input  micro_alias_view_t micro_aliases,
        input  logic              row_error,
        input  logic              row_first,
        input  logic              row_last,
        input  logic              row_continue,
        output logic              fields_ok,
        output logic              supported_out,
        output auop_t             packet_out,
        output cuop_sequence_t    seq_out,
        output logic [1:0]        loop_cmd_out,
        output logic              uar_load_out,
        output logic [1:0]        uar_lane_out,
        output micro_alias_t      uar_donor_out
    );
        cuop_t raw;
        cuop_predecode_t pre;
        logic [1:0]  macro_opsz, macro_asz, macro_sasz, op_size, mem_scale;
        logic [1:0]  s1_size, s2_size;
        logic        mem_addr32;
        logic        s1_fok, s2_fok, d_fok, s1_cok, s2_cok, d_cok, ctx_ok;
        logic        s1_const, s2_const, d_const, s1_sink, s2_sink, d_sink;
        logic        s1_aflags, s2_aflags, d_aflags, s1_sflags, s2_sflags, d_sflags;
        logic        s1_mem, s2_mem, d_mem;
        z86_op_t    s1_src, s2_src, d_src, op_a, op_b;
        logic        lit_rom, lit_used_s1, lit_used_s2;
        logic [8:0]  lit_idx;
        logic [31:0] s1_imm_val, s2_imm_val, disp_val, op_imm_val, rel_target32;
        uop_t        exp;
        logic [3:0]  eff_lseg;

        raw = cuop_t'(word);
        pre = cuop_predecode_t'(word_predecode);
        fields_ok = pre.valid ? pre.fields_ok : (word != 72'd0);
        ctx_ok = 1'b1;
        seq_out = '0;
        loop_cmd_out = 2'd0;
        uar_load_out = 1'b0;
        uar_lane_out = 2'd0;
        uar_donor_out = '0;

        macro_opsz = aliases.string_bytes != 3'd0 ?
            (aliases.string_bytes == 3'd4 ? 2'd2 : aliases.string_bytes == 3'd2 ? 2'd1 : 2'd0) :
            (aliases.data_size_valid ? aliases.data_size : (aliases.operand32 ? 2'd2 : 2'd1));
        macro_asz  = aliases.address.addr32 ? 2'd2 : 2'd1;
        macro_sasz = aliases.stack32 ? 2'd2 : 2'd1;

        if (pre.valid) begin
            case (pre.size_mode)
                PRE_SZ_FIXED0:     op_size = 2'd0;
                PRE_SZ_FIXED1:     op_size = 2'd1;
                PRE_SZ_FIXED2:     op_size = 2'd2;
                PRE_SZ_FIXED3:     op_size = 2'd3;
                PRE_SZ_MACRO_OPSZ: begin op_size = macro_opsz; ctx_ok &= macro_opsz < 2'd3; end
                PRE_SZ_MACRO_ASZ:  op_size = macro_asz;
                default:           op_size = macro_sasz;
            endcase
        end else if (!simple_only && !xlat_lane3_only && raw.opcode == Z86_OP_FPALU_MGRP0 && raw.oa == Z86_OA_OP) begin
            // Dynamic 660h/OA_OP (236A/236D FPALU.MGRP0) operates on full 86-bit FP packets.
            op_size = 2'd3;
        end else begin
            // Dynamic 400h/OA_OP|OA_DSZ always uses macro_opsz.
            op_size = macro_opsz;
            ctx_ok &= macro_opsz < 2'd3;
        end

        mem_addr32 = (raw.oa & Z86_OA_ASZ) != 4'd0 ?
            (raw.opcode[6] ? aliases.address.addr32 : aliases.stack32) : raw.opcode[6];
        if ((raw.oa & Z86_OA_SCALE) != 4'd0) begin
            mem_scale = raw.opcode[4] ? macro_opsz : aliases.address.scale;
            ctx_ok &= !raw.opcode[4] || macro_opsz < 2'd3;
        end else begin
            mem_scale = raw.opcode[5:4];
        end

        s1_size = (pre.valid && pre.s1_pkt64) ? 2'd3 : op_size;
        s2_size = (pre.valid && pre.s2_pkt64) ? 2'd3 : op_size;

        z86_bind_selector(raw.src1, 2'd0, simple_only, xlat_lane3_only, s1_size, macro_opsz, macro_asz, macro_sasz,
            aliases, micro_aliases, s1_fok, s1_cok, s1_const, s1_sink,
            s1_aflags, s1_sflags, s1_mem, s1_src);
        z86_bind_selector(raw.src2, 2'd1, simple_only, xlat_lane3_only, s2_size, macro_opsz, macro_asz, macro_sasz,
            aliases, micro_aliases, s2_fok, s2_cok, s2_const, s2_sink,
            s2_aflags, s2_sflags, s2_mem, s2_src);
        z86_bind_selector(raw.dest, 2'd2, simple_only, xlat_lane3_only, op_size, macro_opsz, macro_asz, macro_sasz,
            aliases, micro_aliases, d_fok, d_cok, d_const, d_sink,
            d_aflags, d_sflags, d_mem, d_src);
        if (xlat_lane3_only)
            fields_ok &= s1_fok && ((pre.valid && pre.s2_target_uip) ? 1'b1 : s2_fok) && d_fok &&
                (!pre.valid || !(pre.kind == U_MICROBRANCH && pre.op == BR_ALWAYS));
        ctx_ok &= s1_cok && ((pre.valid && pre.s2_target_uip) ? 1'b1 : s2_cok) && d_cok;

        eff_lseg = raw.u1 ? {1'b1, aliases.segment} : raw.seg;

        lit_rom = 1'b0;
        lit_idx = raw.immediate;
        lit_used_s1 = 1'b0;
        lit_used_s2 = 1'b0;
        s1_imm_val = 32'd0;
        s2_imm_val = 32'd0;
        disp_val   = 32'd0;
        op_imm_val = 32'd0;

        if (pre.valid) begin
            case (pre.imm_mode)
                PRE_IMM_S1_RAW_SEXT:      begin lit_used_s1 = 1'b1; s1_imm_val = {{23{raw.immediate[8]}}, raw.immediate}; end
                PRE_IMM_S2_RAW_SEXT:      begin lit_used_s2 = 1'b1; s2_imm_val = {{23{raw.immediate[8]}}, raw.immediate}; end
                PRE_IMM_DISP_RAW_SEXT:    begin disp_val = {{23{raw.immediate[8]}}, raw.immediate}; end
                PRE_IMM_DISP_ALIAS:       begin ctx_ok &= aliases.address.enabled; disp_val = aliases.address.displacement; end
                PRE_IMM_S1_CROM:          begin lit_rom = 1'b1; lit_used_s1 = 1'b1; end
                PRE_IMM_S2_CROM:          begin lit_rom = 1'b1; lit_used_s2 = 1'b1; end
                PRE_IMM_S1_ALIAS_IMM:     begin ctx_ok &= aliases.immediate_valid; lit_used_s1 = 1'b1; s1_imm_val = aliases.immediate; end
                PRE_IMM_S2_ALIAS_IMM:     begin ctx_ok &= aliases.immediate_valid; lit_used_s2 = 1'b1; s2_imm_val = aliases.immediate; end
                PRE_IMM_S1_ALIAS_IMM2:    begin ctx_ok &= aliases.immediate_second_valid; lit_used_s1 = 1'b1; s1_imm_val = {16'd0, aliases.immediate_second}; end
                PRE_IMM_S2_ALIAS_IMM2:    begin ctx_ok &= aliases.immediate_second_valid; lit_used_s2 = 1'b1; s2_imm_val = {16'd0, aliases.immediate_second}; end
                PRE_IMM_S1_OP_BYTES: begin
                    ctx_ok &= macro_opsz < 2'd3;
                    lit_used_s1 = 1'b1;
                    s1_imm_val = aliases.string_bytes != 3'd0 ? {29'd0, aliases.string_bytes} : (32'd1 << macro_opsz);
                end
                PRE_IMM_S2_OP_BYTES: begin
                    ctx_ok &= macro_opsz < 2'd3;
                    lit_used_s2 = 1'b1;
                    s2_imm_val = aliases.string_bytes != 3'd0 ? {29'd0, aliases.string_bytes} : (32'd1 << macro_opsz);
                end
                PRE_IMM_S2_NEXT_IP:       begin lit_used_s2 = 1'b1; s2_imm_val = aliases.next_ip; end
                PRE_IMM_S2_REL_IP:        begin lit_used_s2 = 1'b1; s2_imm_val = aliases.relative_ip; end
                PRE_IMM_DISP_STRING_SLOT: begin
                    logic [2:0] slot_bytes;
                    slot_bytes = raw.opcode[9:7] == 3'd1 ? 3'd1 :
                        (aliases.string_bytes != 3'd0 ? aliases.string_bytes : (3'd1 << op_size));
                    ctx_ok &= raw.opcode[9:7] == 3'd1 || (aliases.string_bytes inside {3'd1, 3'd2, 3'd4}) || op_size <= 2'd2;
                    disp_val = 32'(raw.immediate[2:0]) * 32'(slot_bytes);
                end
                PRE_IMM_DISP_STRING_CTX: begin
                    ctx_ok &= aliases.string_bytes inside {3'd1, 3'd2, 3'd4};
                    disp_val = 32'(aliases.string_bytes);
                end
                PRE_IMM_OP_RAW_ZEXT:      begin op_imm_val = {23'd0, raw.immediate}; end
                PRE_IMM_OP_IA_IMM:        begin op_imm_val = {18'd0, raw.ia, raw.immediate}; end
                PRE_IMM_OP_UIP_TARGET:    begin op_imm_val = {18'd0, raw.src2[4:0], raw.immediate}; end
                PRE_IMM_OP_CS_BASE:       begin op_imm_val = aliases.cs_base; end
                PRE_IMM_OP_CONST1:        begin op_imm_val = 32'd1; end
                PRE_IMM_DISP_SEG: begin
                    logic [3:0] seg_disp_lseg;
                    seg_disp_lseg = raw.opcode == Z86_OP_SYNC_CS_BASE ? LSEG_CS :
                                    raw.opcode == Z86_OP_SYNC_SASZ ? LSEG_SS : eff_lseg;
                    disp_val = {18'd0, 1'b1, seg_disp_lseg, raw.immediate};
                end
                PRE_IMM_S1_CS_BASE:       begin lit_used_s1 = 1'b1; s1_imm_val = aliases.cs_base; end
                PRE_IMM_DISP_FP_CTRL:     begin disp_val = {16'd0, raw.u2[7:0], raw.immediate[7:0]}; end
                PRE_IMM_DISP_FP_CTRL_ENV: begin disp_val = {15'd0, 1'b1, raw.u2[7:0], raw.immediate[7:0]}; end
                PRE_IMM_DISP_FP_CHECK:    begin disp_val = {30'd0, raw.immediate[1:0]}; end
                PRE_IMM_DISP_FP_PIPE:     begin end
                default: ;
            endcase
        end else if (!xlat_lane3_only) begin
            // Dynamic 400h/OA_OP|OA_DSZ immediate decode (only zero, INST_S2, LITERAL_S2, INST_S1, LITERAL_S1).
            case (raw.ia)
                Z86_IA_INST_S2: begin
                    lit_used_s2 = 1'b1;
                    if (raw.immediate == 9'h000) begin ctx_ok &= aliases.immediate_valid; s2_imm_val = aliases.immediate; end
                    else if (raw.immediate == 9'h010) begin
                        ctx_ok &= macro_opsz < 2'd3;
                        s2_imm_val = aliases.string_bytes != 3'd0 ? {29'd0, aliases.string_bytes} : (32'd1 << macro_opsz);
                    end
                end
                Z86_IA_LITERAL_S2: begin lit_used_s2 = 1'b1; s2_imm_val = {{23{raw.immediate[8]}}, raw.immediate}; end
                Z86_IA_INST_S1: begin
                    lit_used_s1 = 1'b1;
                    if (raw.immediate == 9'h000) begin ctx_ok &= aliases.immediate_valid; s1_imm_val = aliases.immediate; end
                end
                Z86_IA_LITERAL_S1: begin lit_used_s1 = 1'b1; s2_imm_val = 32'd0; s1_imm_val = {{23{raw.immediate[8]}}, raw.immediate}; end
                default: ;
            endcase
        end

        begin
            logic [11:0] fp_disp_op;
            logic        use_fp_pipe_disp;
            case (aliases.modreg)
                3'd0:       fp_disp_op = Z86_OP_FADD_RCPC;
                3'd1:       fp_disp_op = Z86_OP_FMUL_RCPC;
                3'd4, 3'd5: fp_disp_op = Z86_OP_FSUB_RCPC;
                default:    fp_disp_op = Z86_OP_FDIV_RCPC;
            endcase
            use_fp_pipe_disp = (pre.valid && pre.imm_mode == PRE_IMM_DISP_FP_PIPE) ||
                               (!simple_only && !pre.valid && !xlat_lane3_only &&
                                raw.opcode == Z86_OP_FPALU_MGRP0 && raw.oa == Z86_OA_OP);
            if (use_fp_pipe_disp)
                disp_val = z86_fp_pipe_disp((simple_only || pre.valid) ? raw.opcode : fp_disp_op,
                                            raw.src2, raw.ia, raw.u2, raw.immediate);
        end

        begin
            logic op_imm_nz;
            if (lit_used_s1)      op_imm_val = s1_imm_val;
            else if (lit_used_s2) op_imm_val = s2_imm_val;
            rel_target32 = op_size == 2'd1 ? {16'd0, s2_imm_val[15:0]} : s2_imm_val;
            if (pre.valid && pre.is_m_br_rel) op_imm_val = rel_target32;
            op_imm_nz = (op_imm_val != 32'd0) || lit_rom;
            if (lit_used_s1)      s1_src = z86_imm_nz(op_imm_nz);
            else if (lit_used_s2) s2_src = z86_imm_nz(op_imm_nz);

            exp = '0;
            exp.dest = (d_sink || d_sflags || d_aflags || raw.dest == Z86_LR_FSW || raw.dest == Z86_LR_FP_IP_STATE) ?
                8'(NONE) : {2'd0, d_src.reg_id};
            exp.dest_size_override = !(d_sink || d_sflags || d_aflags || raw.dest == Z86_LR_FSW || raw.dest == Z86_LR_FP_IP_STATE) &&
                (d_src.reg_id < 6'd8);
            exp.dest_size = d_src.size;
            exp.flow_fl3 = raw.flow == 4'b1000;
            exp.high8 = !(d_sink || d_sflags || d_aflags || raw.dest == Z86_LR_FSW || raw.dest == Z86_LR_FP_IP_STATE) && d_src.high8;
            exp.size = op_size;
            op_a = s1_src;
            op_b = s2_src;
            seq_out.action = (raw.flow[1] || row_last) ? ACTION_END : row_continue ? ACTION_GOTO : ACTION_NEXT;
            seq_out.target = 16'd0;

            if (pre.valid) begin
                exp.kind = pre.is_movsx ? (op_size < 2'd2 ? U_SEXT : U_MOV) : kind_t'(pre.kind);
                exp.op   = pre.op;
                if (pre.oa_cond)
                    exp.op[3:0] = aliases.condition;
                if (pre.is_movsx)
                    exp.op = op_size == 2'd0 ? SEXT_BYTE : op_size == 2'd1 ? SEXT_WORD : MOV_PASS;
                if (pre.is_ld_read && aliases.ram_only_loads)
                    exp.op = LD_RAM_ONLY;
                if (pre.is_ld_sx)
                    exp.op = op_size == 2'd0 ? LD_SX8 : LD_SX16;
                if (pre.is_rdseg_u1 && (eff_lseg inside {[4'd8:4'd13]})) begin
                    exp.op = 5'd8 + (5'(eff_lseg) - 5'd8);
                    disp_val = 32'd0;
                end
                if (uop_mask_is_eflags(exp.kind)) begin
                    exp.mask    = pre.mask;
                    exp.aux.raw = 6'd0;
                end else begin
                    exp.mask    = 6'd0;
                    exp.aux.raw = pre.mask;
                end
                exp.required_flags  = pre.oa_cond ? z86_condition_flags(aliases.condition) : pre.required_flags;
                exp.flags_local     = pre.flags_local;
                exp.flags_read      = pre.flags_read;
                exp.address_enabled = pre.addr_enabled;
                exp.address_counted = pre.addr_counted;
                exp.alloc_line      = pre.alloc_line;
                exp.cache_maint     = pre.cache_maint;
                if (pre.high8_force)      exp.high8 = 1'b1;
                else if (pre.high8_clear) exp.high8 = 1'b0;
                if (pre.seg_enable)
                    exp.seg = encode_uop_seg(raw.opcode == Z86_OP_SYNC_CS_BASE ? LSEG_CS :
                                             raw.opcode == Z86_OP_SYNC_SASZ ? LSEG_SS : eff_lseg);
                else if (pre.seg_cmov_sys)
                    exp.seg = pre.oa_cond ? aliases.condition : raw.opcode[3:0];
                case (pre.exp_size_ov)
                    PRE_ESZ_FIXED0:  exp.size = 2'd0;
                    PRE_ESZ_FIXED1:  exp.size = 2'd1;
                    PRE_ESZ_FIXED2:  exp.size = 2'd2;
                    PRE_ESZ_FIXED3:  exp.size = 2'd3;
                    PRE_ESZ_CC1_ASZ: exp.size = macro_asz;
                    default: ;
                endcase
                if (pre.is_mem_op) begin
                    exp.addr32 = mem_addr32;
                    exp.scale  = mem_scale;
                end

                case (pre.op_a_mode)
                    PRE_OPA_S1:      op_a = s1_src;
                    PRE_OPA_S2:      op_a = s2_src;
                    PRE_OPA_IMM0:    op_a = z86_imm0();
                    PRE_OPA_IMM_NZ:  op_a = z86_imm_nz(op_imm_nz);
                    PRE_OPA_IMM1:    op_a = z86_imm_nz(1'b1);
                    PRE_OPA_CS_BASE: op_a = z86_imm_nz(aliases.cs_base != 32'd0);
                    PRE_OPA_REL:     op_a = z86_imm_nz(rel_target32 != 32'd0);
                    default:         op_a = z86_imm0();
                endcase
                case (pre.op_b_mode)
                    PRE_OPB_S2:      op_b = s2_src;
                    PRE_OPB_S1:      op_b = s1_src;
                    PRE_OPB_IMM0:    op_b = z86_imm0();
                    PRE_OPB_IMM_NZ:  op_b = z86_imm_nz(op_imm_nz);
                    PRE_OPB_IMM1:    op_b = z86_imm_nz(1'b1);
                    PRE_OPB_REG37:   op_b = z86_cell_src(REG_37, 2'd2);
                    PRE_OPB_REL:     op_b = z86_imm_nz(rel_target32 != 32'd0);
                    default:         op_b = z86_imm0();
                endcase
                if (pre.is_mem_op) begin
                    if (!op_a.imm && op_a.reg_id >= 6'd8) op_a.size = 2'd2;
                    if (!op_b.imm && op_b.reg_id >= 6'd8) op_b.size = 2'd2;
                end
                if (pre.is_io_op_a && !op_a.imm)
                    op_a.size = op_a.reg_id >= 6'd8 ? 2'd2 : 2'd1;

                if (pre.seq_action != 3'd0) begin
                    seq_out.action = pre.seq_action;
                    if (pre.imm_mode == PRE_IMM_OP_UIP_TARGET || pre.loop_cmd == 2'd2)
                        seq_out.target = {2'd0, raw.src2[4:0], raw.immediate};
                end
                loop_cmd_out = pre.loop_cmd;
                uar_load_out = pre.uar_load;
                uar_lane_out = pre.uar_load ? raw.seg[1:0] : 2'd0;
            end else if (!xlat_lane3_only && raw.opcode == Z86_OP_MOVE_DSZ_OPSZ && raw.oa == (Z86_OA_OP | Z86_OA_DSZ)) begin
                // Dynamic 400h/OA_OP|OA_DSZ integer/bit group specialization.
                logic alu_fam, ord_prof, inc_prof, bit_prof;
                alu_fam = aliases.alu_alias_family == ALU_ALIAS_INT;
                ord_prof = alu_fam && raw.u2 == 9'h00f && aliases.alu_group < 3'd7;
                inc_prof = alu_fam && raw.u2 == 9'h01b &&
                           (aliases.alu_group == 3'd0 || aliases.alu_group == 3'd5) &&
                           raw.src1 != 8'h00 && raw.src2 == 8'h00 &&
                           raw.ia == Z86_IA_LITERAL_S2 && raw.immediate == 9'd1;
                bit_prof = aliases.alu_alias_family == ALU_ALIAS_BIT && raw.u2 == 9'h009 &&
                           aliases.alu_group >= 3'd5 && macro_opsz != 2'd0;
                if (!(ord_prof || inc_prof || bit_prof) || macro_opsz >= 2'd3) begin
                    ctx_ok = 1'b0;
                    exp.kind = U_ALU;
                    exp.op = ALU_ADD;
                end else if (bit_prof) begin
                    exp.kind = U_BIT;
                    exp.op = {2'd0, aliases.alu_group};
                end else begin
                    exp.kind = U_ALU;
                    exp.op = {2'd0, aliases.alu_group};
                    if (aliases.alu_group == 3'd2 || aliases.alu_group == 3'd3) begin
                        exp.flags_local = !s1_aflags;
                        exp.flags_read  = s1_aflags;
                        exp.required_flags = 6'h01;
                    end
                end
                if (!d_sflags && raw.u2[8:6] == 3'd0)
                    exp.mask = u2_flags_profile(raw.u2[4:0]);
            end else if (!simple_only && !xlat_lane3_only && raw.opcode == Z86_OP_FPALU_MGRP0 && raw.oa == Z86_OA_OP) begin
                // Dynamic 660h/OA_OP (236A/236D FPALU.MGRP0): x87 ModR/M reg selects FADD/FMUL/FSUB/FDIV.RCPC.
                ctx_ok &= aliases.modrm_valid && !(aliases.modreg inside {3'd2, 3'd3});
                exp.kind = U_FP_PIPE;
                exp.size = 2'd3;
                case (aliases.modreg)
                    3'd0:       exp.op = FP_PIPE_ADD;
                    3'd1:       exp.op = FP_PIPE_MUL;
                    3'd4, 3'd5: exp.op = FP_PIPE_SUB;
                    default:    exp.op = FP_PIPE_DIV;
                endcase
            end else begin
                fields_ok = 1'b0;
                exp.kind = U_BAD;
                ctx_ok = 1'b0;
            end
        end

        exp.a = '{op_a.imm,
            op_a.imm ? (op_a.payload ? LITERAL_PAYLOAD : LITERAL_ZERO) : {2'd0, op_a.reg_id},
            op_a.size, op_a.high8};
        exp.b = '{op_b.imm,
            op_b.imm ? (op_b.payload ? LITERAL_PAYLOAD : LITERAL_ZERO) : {2'd0, op_b.reg_id},
            op_b.size, op_b.high8};
        exp.displacement_payload = disp_val != 32'd0;
        begin
            // Gate `op_imm_val` without waiting for the 32-bit `op_imm_nz` zero-check:
            // whenever `op_imm_val == 32'd0`, ORing `op_imm_val` into `disp_val` is already a no-op.
            logic use_op_imm;
            if (pre.valid) begin
                use_op_imm =
                    (pre.op_a_mode inside {PRE_OPA_IMM_NZ, PRE_OPA_IMM1, PRE_OPA_CS_BASE}) ||
                    (pre.op_b_mode inside {PRE_OPB_IMM_NZ, PRE_OPB_IMM1}) ||
                    (pre.op_a_mode == PRE_OPA_REL && (pre.is_m_br_rel || rel_target32 != 32'd0)) ||
                    (pre.op_b_mode == PRE_OPB_REL && (pre.is_m_br_rel || rel_target32 != 32'd0)) ||
                    (pre.op_a_mode == PRE_OPA_S1 && lit_used_s1) ||
                    (pre.op_a_mode == PRE_OPA_S2 && lit_used_s2) ||
                    (pre.op_b_mode == PRE_OPB_S2 && lit_used_s2) ||
                    (pre.op_b_mode == PRE_OPB_S1 && lit_used_s1);
            end else begin
                use_op_imm = lit_used_s1 || lit_used_s2;
            end
            exp.immediate = lit_rom ? {23'd0, lit_idx} :
                ((use_op_imm ? op_imm_val : 32'd0) | disp_val);
        end
        exp.immediate_rom = lit_rom;

        supported_out = ctx_ok && !row_error;
        packet_out.u = exp;
        packet_out.flow = {2'd0, raw.flow[1] || row_last, raw.flow[0] || row_first};
    endfunction


endpackage
