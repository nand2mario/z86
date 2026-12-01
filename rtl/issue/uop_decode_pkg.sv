// Full 72-bit Cuop -> Auop decode and legality expansion (cuop_expand_native_cfg).
package z86_uop_decode_pkg;
    import z86_pkg::*;
    import z86_microcode_image_pkg::*;
    import z86_uop_pkg::*;
    import z86_uop_alias_pkg::*;

// Full 72-bit Cuop -> Auop decode and legality expansion (cuop_expand_native_cfg).
// Included inside z86_issue_pkg (rtl/issue/issue_pkg.sv).

    function automatic void cuop_expand_native_cfg(
        input  logic [71:0]       word,
        input  bit                simple_only,
        input  bit                xlat_lane3_only,
        input  bit                check_fields,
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
        logic [11:0] eff_opcode;
        logic [3:0]  eff_oa;
        logic [2:0]  dsz_code;
        logic [1:0]  macro_opsz, macro_asz, macro_sasz, op_size, mem_scale;
        logic [1:0]  s1_size, s2_size;
        logic        mem_addr32;
        logic        s1_fok, s2_fok, d_fok, s1_cok, s2_cok, d_cok, ctx_ok;
        logic        s1_const, s2_const, d_const, s1_sink, s2_sink, d_sink;
        logic        s1_aflags, s2_aflags, d_aflags, s1_sflags, s2_sflags, d_sflags;
        logic        s1_mem, s2_mem, d_mem;
        z86_op_t    s1_src, s2_src, d_src, op_a, op_b;
        logic        lit_rom, lit_used_s1, lit_used_s2, lit_used_disp, lit_special, s2_target_uip;
        logic [8:0]  lit_idx;
        logic [31:0] s1_imm_val, s2_imm_val, disp_val, op_imm_val;
        uop_t        exp;
        logic        seq_ok;
        logic [3:0]  eff_lseg;

        raw = cuop_t'(word);
        fields_ok = word != 72'd0;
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

        eff_opcode = raw.opcode;
        eff_oa     = raw.oa;

        // 16: OA_OP integer/bit/condition specialization.
        if (xlat_lane3_only) begin
            if ((raw.oa & Z86_OA_OP) != 4'd0) fields_ok = 1'b0;
        end else if (raw.opcode == Z86_OP_MOVE_DSZ_OPSZ && raw.oa == (Z86_OA_OP | Z86_OA_DSZ)) begin
            logic alu_fam, ord_prof, inc_prof, bit_prof;
            alu_fam = aliases.alu_alias_family == ALU_ALIAS_INT;
            ord_prof = alu_fam && raw.u2 == 9'h00f && aliases.alu_group < 3'd7;
            inc_prof = alu_fam && raw.u2 == 9'h01b &&
                       (aliases.alu_group == 3'd0 || aliases.alu_group == 3'd5) &&
                       raw.src1 != 8'h00 && raw.src2 == 8'h00 &&
                       raw.ia == Z86_IA_LITERAL_S2 && raw.immediate == 9'd1;
            bit_prof = aliases.alu_alias_family == ALU_ALIAS_BIT && raw.u2 == 9'h009 &&
                       aliases.alu_group >= 3'd5 && macro_opsz != 2'd0;
            if (raw.u1 || raw.seg != 4'd0 || !(raw.u2 inside {9'h00f, 9'h01b, 9'h009}) ||
                (raw.u2 == 9'h01b && !(raw.src1 != 8'h00 && raw.src2 == 8'h00 &&
                                       raw.ia == Z86_IA_LITERAL_S2 && raw.immediate == 9'd1)))
                fields_ok = 1'b0;
            if (!(ord_prof || inc_prof || bit_prof) || macro_opsz >= 2'd3) begin
                ctx_ok = 1'b0;
                eff_opcode = Z86_OP_BASE_ADD;
            end else if (bit_prof) begin
                eff_opcode = Z86_OP_MOVE_DSZ_OPSZ | {9'd0, 3'd5 + (aliases.alu_group - 3'd5)};
            end else begin
                case (aliases.alu_group)
                    3'd0: eff_opcode = Z86_OP_BASE_ADD;
                    3'd1: eff_opcode = Z86_OP_BASE_OR;
                    3'd2: eff_opcode = Z86_OP_BASE_ADC;
                    3'd3: eff_opcode = Z86_OP_BASE_SBB;
                    3'd4: eff_opcode = Z86_OP_BASE_AND;
                    3'd5: eff_opcode = Z86_OP_BASE_SUB;
                    default: eff_opcode = Z86_OP_BASE_XOR;
                endcase
            end
            eff_oa = Z86_OA_DSZ;
        end else if (raw.opcode == Z86_OP_FPALU_MGRP0 && raw.oa == Z86_OA_OP) begin
            // 236A/236D FPALU.MGRP0(OA_OP): x87 ModR/M reg selects FADD/FMUL/FSUB/FDIV.RCPC.
            ctx_ok &= aliases.modrm_valid && !(aliases.modreg inside {3'd2, 3'd3});
            case (aliases.modreg)
                3'd0:       eff_opcode = Z86_OP_FADD_RCPC; // FADD.RCPC
                3'd1:       eff_opcode = Z86_OP_FMUL_RCPC; // FMUL.RCPC
                3'd4, 3'd5: eff_opcode = Z86_OP_FSUB_RCPC; // FSUB.RCPC
                default:    eff_opcode = Z86_OP_FDIV_RCPC; // FDIV.RCPC
            endcase
            eff_oa = 4'd0;
        end else if ((raw.oa & Z86_OA_OP) != 4'd0) begin
            if ((raw.opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_SETCC, Z86_OP_BASE_CMOV, Z86_OP_BASE_M_JMP_REL, Z86_OP_BASE_U_JCC_T, Z86_OP_BASE_U_JCC_N, Z86_OP_BASE_M_JCC_REL, Z86_OP_BASE_U_JCC_INDIR_T}) begin
                eff_opcode[3:0] = aliases.condition;
                eff_oa = raw.oa & ~Z86_OA_OP;
            end else begin
                fields_ok = 1'b0;
            end
        end

        // 16: OA_DSZ data-width resolution (Opcode[9:7] encodes DSZ only for >= 400h).
        dsz_code = eff_opcode[9:7];
        op_size = 2'd2;
        if (eff_opcode inside {Z86_OP_FSTA_REAL64_FDP, Z86_OP_FSTA_REAL64, Z86_OP_FLD_REAL64_FDP, Z86_OP_FLD_REAL64, Z86_OP_FSTA_DSZ64, Z86_OP_FSTA_RAW64, Z86_OP_FLD_RAW64, Z86_OP_FSTA_MANT64, Z86_OP_FLD_MANT64,
                               Z86_OP_FSTD_REAL64_RAW, Z86_OP_FSTD_REAL64, Z86_OP_FSTD_DSZ64, Z86_OP_FSTD_MANT64,
                               Z86_OP_FPNORM_RC24, Z86_OP_FPNORM_RC53, Z86_OP_FPNORM_RC64, Z86_OP_FPNORM,
                               Z86_OP_FNORM_SINT, Z86_OP_FNORM_SINT16, Z86_OP_FNORM_SINT32, Z86_OP_FNORM_SINT64,
                               Z86_OP_FPREP_SINT16, Z86_OP_FPREP_SINT32, Z86_OP_FPREP_SINT64,
                               Z86_OP_FCVT_FIX_TRUNC, Z86_OP_FCVT_FIX_RC16, Z86_OP_FCVT_FIX_RC32, Z86_OP_FCVT_FIX_RC,
                               Z86_OP_FADD_FIX_RC24, Z86_OP_FADD_FIX_RCPC, Z86_OP_FADD_FIX_RC53, Z86_OP_FADD_FIX_RC64} ||
            (eff_opcode >= Z86_OP_NS_ARITH && eff_opcode < Z86_OP_NS_MEM &&
             ((eff_opcode & Z86_OP_MASK_DSZ) inside {Z86_OP_BASE_FADD, Z86_OP_BASE_FMUL, Z86_OP_BASE_FSUB, Z86_OP_BASE_FDIV}))) begin
            op_size = 2'd3;
        end else if (eff_opcode inside {Z86_OP_FSTA_REAL32_FDP, Z86_OP_FSTA_REAL32, Z86_OP_FLD_REAL32_FDP, Z86_OP_FLD_REAL32, Z86_OP_FSTA_DSZ32, Z86_OP_FSTA_RAW32, Z86_OP_FLD_RAW32,
                                        Z86_OP_FSTD_REAL32_RAW, Z86_OP_FSTD_REAL32, Z86_OP_FSTD_DSZ32, Z86_OP_SET_FP_DP}) begin
            op_size = 2'd2;
        end else if (eff_opcode inside {Z86_OP_FSTA_DSZ16, Z86_OP_FSTA_RAW16, Z86_OP_FSTA_SEXPT16_FDP, Z86_OP_FSTA_SEXPT16, Z86_OP_FLD_SEXPT16, Z86_OP_FSTD_DSZ16, Z86_OP_FSTD_SEXPT16}) begin
            op_size = 2'd1;
        end else if (eff_opcode < Z86_OP_NS_ARITH) begin
            if ((eff_oa & Z86_OA_DSZ) != 4'd0) begin
                op_size = macro_opsz;
                ctx_ok &= macro_opsz < 2'd3;
            end else if (eff_opcode inside {Z86_OP_FANDNOT, Z86_OP_FREADROM, Z86_OP_FCENTER_FRAC4, Z86_OP_FCENTER_FRAC2, Z86_OP_FCENTER_FRAC5, Z86_OP_WUMERGE_SIGNEXP17, Z86_OP_WUMERGE_SIGN,
                                            Z86_OP_WUINSERT_EXP17, Z86_OP_WUINSERT_SIGN,
                                            Z86_OP_FMOV_CHK_SPEC, Z86_OP_FADD_MANT, Z86_OP_FCOMPARE_X87, Z86_OP_FSQRT, Z86_OP_FEXAMINE, Z86_OP_FNORM_SIGEXP,
                                            Z86_OP_FREM_TRUNC, Z86_OP_FSHR_EXP17_JAM, Z86_OP_FSHR_EXP17, Z86_OP_FSHL_EXP17, Z86_OP_FMUL_MANT36_PART, Z86_OP_FSUB_MANT, Z86_OP_FCOMPARE,
                                            Z86_OP_CMOV2_C, Z86_OP_CMOV2_NC, Z86_OP_CMOV2_Z, Z86_OP_CMOV2_NZ,
                                            Z86_OP_CMOV2_BE, Z86_OP_CMOV2_NBE, Z86_OP_CMOV2_P, Z86_OP_CMOV2_NP}) begin
                op_size = 2'd3;
            end
        end else if ((eff_oa & Z86_OA_DSZ) != 4'd0) begin
            case (dsz_code)
                3'd0, 3'd4: begin op_size = macro_opsz; ctx_ok &= macro_opsz < 2'd3; end
                3'd1:       op_size = macro_asz;
                3'd2, 3'd6: op_size = macro_sasz;
                default:    fields_ok = 1'b0;
            endcase
        end else begin
            case (dsz_code)
                3'd0: op_size = 2'd2;
                3'd1: op_size = 2'd0;
                3'd2: op_size = 2'd1;
                3'd4: op_size = 2'd2;
                3'd6: op_size = 2'd3;
                default: fields_ok = 1'b0;
            endcase
        end

        // 16: OA_ASZ and OA_SCALE address resolution.
        mem_addr32 = (eff_oa & Z86_OA_ASZ) != 4'd0 ?
            (eff_opcode[6] ? aliases.address.addr32 : aliases.stack32) : eff_opcode[6];
        if ((eff_oa & Z86_OA_SCALE) != 4'd0) begin
            mem_scale = eff_opcode[4] ? macro_opsz : aliases.address.scale;
            ctx_ok &= !eff_opcode[4] || macro_opsz < 2'd3;
        end else begin
            mem_scale = eff_opcode[5:4];
        end

        // 16: packet consumers read the full temporary independently of the
        // arithmetic width. Fixed GPR views remain fixed in selector binding.
        s1_size = op_size;
        s2_size = op_size;
        if ((eff_opcode & Z86_OP_MASK_DSZ) inside {Z86_OP_BASE_DIV, Z86_OP_BASE_IDIV})
            s1_size = 2'd3; // DIV/IDIV consume the full dividend packet (E140).
        if ((eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_STRD) begin
            s1_size = 2'd3;
            s2_size = 2'd3; // STRD forwards the full temporary packet to STD/MOB (1E99/2AE6).
        end
        if (eff_opcode inside {Z86_OP_FSTD_REAL64_RAW, Z86_OP_FSTD_REAL64, Z86_OP_FSTD_DSZ16, Z86_OP_FSTD_SEXPT16, Z86_OP_FSTD_DSZ32, Z86_OP_FSTD_REAL32_RAW, Z86_OP_FSTD_REAL32, Z86_OP_FSTD_DSZ64, Z86_OP_FSTD_MANT64,
                               Z86_OP_FCALCTW, Z86_OP_FCENTER_FRAC4, Z86_OP_FCENTER_FRAC2, Z86_OP_FCENTER_FRAC5, Z86_OP_MERGE, Z86_OP_MOVEMERGEFLGS, Z86_OP_XLAT_FXAM, Z86_OP_FMOV_CHK_SPEC, Z86_OP_FNORM_SIGEXP,
                               Z86_OP_FPREP_SINT16, Z86_OP_FPREP_SINT32, Z86_OP_FPREP_SINT64, Z86_OP_FADD_FIX_RC24, Z86_OP_FADD_FIX_RCPC, Z86_OP_FADD_FIX_RC53, Z86_OP_FADD_FIX_RC64}) begin
            s2_size = 2'd3; // FP unary / MERGE / store-data consumers read full 86-bit FP source packet.
        end
        if (eff_opcode inside {Z86_OP_FMOV, Z86_OP_FXORS, Z86_OP_FANDNOT, Z86_OP_FPORDATATYPE, Z86_OP_FPEXTRACT_FLAGS, Z86_OP_WUMERGE_SIGNEXP17, Z86_OP_WUMERGE_SIGN,
                               Z86_OP_INTEXTRACT_HI32, Z86_OP_INTEXTRACT_HI16, Z86_OP_FADD_MANT, Z86_OP_FEXAMINE, Z86_OP_FSHR_EXP17_JAM, Z86_OP_FSHR_EXP17, Z86_OP_FSHL_EXP17, Z86_OP_FMUL_MANT36_PART, Z86_OP_FSUB_MANT,
                               Z86_OP_CMOV2_C, Z86_OP_CMOV2_NC, Z86_OP_CMOV2_Z, Z86_OP_CMOV2_NZ, Z86_OP_CMOV2_BE, Z86_OP_CMOV2_NBE, Z86_OP_CMOV2_P, Z86_OP_CMOV2_NP,
                               Z86_OP_FNORM_SINT, Z86_OP_FNORM_SINT16, Z86_OP_FNORM_SINT32, Z86_OP_FNORM_SINT64, Z86_OP_FCVT_FIX_TRUNC, Z86_OP_FCVT_FIX_RC16, Z86_OP_FCVT_FIX_RC32, Z86_OP_FCVT_FIX_RC}) begin
            s1_size = 2'd3;
            s2_size = 2'd3; // Packet / FP / CMOV2 consumers read the full 64/86-bit temporary packet.
        end
        if (eff_opcode inside {Z86_OP_FPEXTRACT_EXP17, Z86_OP_FPEXTRACT_DTYPE, Z86_OP_FPEXTRACT_SEM2, Z86_OP_FPEXTRACT_SIGN, Z86_OP_FPEXTRACT_FRAC5, Z86_OP_FPEXTRACT_SEM4,
                               Z86_OP_WUINSERT_FLAGS, Z86_OP_WUINSERT_EXP17, Z86_OP_WUINSERT_DTYPE, Z86_OP_WUINSERT_SIGN, Z86_OP_INTEXTRACT_UP32}) begin
            s1_size = 2'd3;
        end

        // 16: Bind raw selectors (src1, src2, dest).
        z86_bind_selector(raw.src1, 2'd0, simple_only, xlat_lane3_only, s1_size, macro_opsz, macro_asz, macro_sasz,
            aliases, micro_aliases, s1_fok, s1_cok, s1_const, s1_sink,
            s1_aflags, s1_sflags, s1_mem, s1_src);
        z86_bind_selector(raw.src2, 2'd1, simple_only, xlat_lane3_only, s2_size, macro_opsz, macro_asz, macro_sasz,
            aliases, micro_aliases, s2_fok, s2_cok, s2_const, s2_sink,
            s2_aflags, s2_sflags, s2_mem, s2_src);
        z86_bind_selector(raw.dest, 2'd2, simple_only, xlat_lane3_only, op_size, macro_opsz, macro_asz, macro_sasz,
            aliases, micro_aliases, d_fok, d_cok, d_const, d_sink,
            d_aflags, d_sflags, d_mem, d_src);
        s2_target_uip = raw.opcode inside {Z86_OP_MISJMP, Z86_OP_TRANSPORTUIP, Z86_OP_U_JMP_NT_093, Z86_OP_U_JMP, Z86_OP_U_JMP_NT} ||
            ((eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_U_JCC_T, Z86_OP_BASE_U_JCC_N});
        fields_ok &= s1_fok && (s2_target_uip ? (raw.src2[7:5] == 3'd0) : s2_fok) &&
            (d_fok || (d_aflags && eff_opcode inside {Z86_OP_XLAT_SAHF,Z86_OP_XLAT_CMC}));
        ctx_ok    &= s1_cok && (s2_target_uip ? 1'b1 : s2_cok) && d_cok;
        if (raw.src1 == Z86_LR_37 || raw.src2 == Z86_LR_37 || raw.dest == Z86_LR_37)
            fields_ok &= (eff_opcode < Z86_OP_NS_MEM || (eff_opcode == Z86_OP_CC1 && raw.seg == 4'd1)) &&
                op_size <= 2'd2;

        // 16: IA + Immediate decode.
        lit_rom = 1'b0;
        lit_idx = raw.immediate;
        lit_used_s1 = 1'b0;
        lit_used_s2 = 1'b0;
        lit_used_disp = 1'b0;
        lit_special = raw.opcode inside {
            Z86_OP_MS_ENTRY, Z86_OP_MISJMP, Z86_OP_FMOV, Z86_OP_FXORS, Z86_OP_SIGEVENT, Z86_OP_FREADROM, Z86_OP_MOVETOCREG, Z86_OP_MOVEFROMCREG, Z86_OP_WRSEGFLD, Z86_OP_SYNC_CS_BASE,
            Z86_OP_FPOPCLASS, Z86_OP_FPLOOKUP, Z86_OP_MOVSEG, Z86_OP_RDSEGFLD, Z86_OP_SEGBUILD, Z86_OP_MISDECLP, Z86_OP_FXCH, Z86_OP_TRANSPORTUIP, Z86_OP_U_JMP_NT_093, Z86_OP_CHECK_INST_BP,
            Z86_OP_WUMERGE_SIGNEXP17, Z86_OP_WUINSERT_EXP17, Z86_OP_WUINSERT_SIGN, Z86_OP_BUS_SPECIAL, Z86_OP_CACHE_MAINT, Z86_OP_MOB_FENCE, Z86_OP_XLAT_X87_CHECK, Z86_OP_XLAT_FXAM, Z86_OP_U_JMP, Z86_OP_FMOV_CHK_SPEC,
            Z86_OP_FCOMPARE_X87, Z86_OP_FSQRT, Z86_OP_FEXAMINE, Z86_OP_FNORM_SIGEXP, Z86_OP_FREM_TRUNC, Z86_OP_FCOMPARE, Z86_OP_U_JMP_NT,
            Z86_OP_FSTD_REAL64_RAW, Z86_OP_FSTD_REAL64, Z86_OP_FSTD_DSZ16, Z86_OP_FSTD_SEXPT16, Z86_OP_FSTD_DSZ32, Z86_OP_FSTD_REAL32_RAW, Z86_OP_FSTD_REAL32, Z86_OP_FSTD_DSZ64, Z86_OP_FSTD_MANT64,
            Z86_OP_FNORM_SINT, Z86_OP_FNORM_SINT16, Z86_OP_FNORM_SINT32, Z86_OP_FNORM_SINT64, Z86_OP_FCVT_FIX_TRUNC, Z86_OP_FCVT_FIX_RC16, Z86_OP_FCVT_FIX_RC32, Z86_OP_FCVT_FIX_RC,
            Z86_OP_FPNORM_RC24, Z86_OP_FPNORM_RC53, Z86_OP_FPNORM_RC64, Z86_OP_FPNORM, Z86_OP_FADD_FIX_RC24, Z86_OP_FADD_FIX_RCPC, Z86_OP_FADD_FIX_RC53, Z86_OP_FADD_FIX_RC64
        } || ((eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_U_JCC_T, Z86_OP_BASE_U_JCC_N}) ||
          (eff_opcode == Z86_OP_MOVE_DSZ32 && raw.dest == Z86_LR_SINK && raw.ia == 5'd0 && raw.immediate == 9'h031 && raw.u2 == 9'h080) ||
          (eff_opcode >= Z86_OP_NS_ARITH && eff_opcode < Z86_OP_NS_MEM &&
           ((eff_opcode & Z86_OP_MASK_DSZ) inside {Z86_OP_BASE_FADD, Z86_OP_BASE_FMUL, Z86_OP_BASE_FSUB, Z86_OP_BASE_FDIV}));
        s1_imm_val = 32'd0;
        s2_imm_val = 32'd0;
        disp_val   = 32'd0;

        if (!lit_special) begin
            case (raw.ia)
                Z86_IA_ZERO: begin
                    fields_ok &= raw.immediate == 9'd0;
                end
                Z86_IA_FIELD: begin
                    if (xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        lit_used_disp = 1'b1;
                        disp_val = {{23{raw.immediate[8]}}, raw.immediate};
                    end
                end
                Z86_IA_ADDRESS: begin
                    fields_ok &= raw.immediate == 9'h008;
                    ctx_ok    &= aliases.address.enabled;
                    lit_used_disp = 1'b1;
                    disp_val = aliases.address.displacement;
                end
                Z86_IA_ZERO_OFFSET: begin
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= raw.immediate == 9'h000;
                        lit_used_disp = 1'b1;
                        disp_val = 32'd0;
                    end
                end
                Z86_IA_INST_S1: begin
                    if (xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= s1_const;
                        lit_used_s1 = 1'b1;
                        case (raw.immediate)
                            9'h000: begin ctx_ok &= aliases.immediate_valid; s1_imm_val = aliases.immediate; end
                            9'h010: begin
                                ctx_ok &= macro_opsz < 2'd3;
                                s1_imm_val = aliases.string_bytes != 3'd0 ?
                                    {29'd0, aliases.string_bytes} : (32'd1 << macro_opsz);
                            end
                            // Captured M_RET/M_CALL_INDIR use IA09/011. The
                            // macro branch combines this CS context with src2.
                            9'h011: begin
                                fields_ok &= eff_opcode inside {Z86_OP_M_RET, Z86_OP_M_CALL_INDIR, Z86_OP_M_JMP_INDIR};
                                s1_imm_val = aliases.cs_base;
                            end
                            default: fields_ok = 1'b0;
                        endcase
                    end
                end
                Z86_IA_CROM_S2: begin
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= s2_const && CUOP_CROM_USED;
                        lit_rom = 1'b1;
                        lit_used_s2 = 1'b1;
                    end
                end
                Z86_IA_LITERAL_S1: begin
                    if (simple_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= s1_const;
                        lit_used_s1 = 1'b1;
                        s1_imm_val = {{23{raw.immediate[8]}}, raw.immediate};
                    end
                end
                Z86_IA_OP_BYTES_S1: begin
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= s1_const;
                        lit_used_s1 = 1'b1;
                        case (raw.immediate)
                            9'h008: begin ctx_ok &= aliases.immediate_second_valid; s1_imm_val = {16'd0, aliases.immediate_second}; end
                            9'h010: begin
                                ctx_ok &= macro_opsz < 2'd3;
                                s1_imm_val = aliases.string_bytes != 3'd0 ?
                                    {29'd0, aliases.string_bytes} : (32'd1 << macro_opsz);
                            end
                            default: fields_ok = 1'b0;
                        endcase
                    end
                end
                Z86_IA_INST_S2: begin
                    fields_ok &= s2_const;
                    lit_used_s2 = 1'b1;
                    case (raw.immediate)
                        9'h000: begin ctx_ok &= aliases.immediate_valid; s2_imm_val = aliases.immediate; end
                        9'h010: begin
                            ctx_ok &= macro_opsz < 2'd3;
                            s2_imm_val = aliases.string_bytes != 3'd0 ?
                                {29'd0, aliases.string_bytes} : (32'd1 << macro_opsz);
                        end
                        9'h011: begin
                            s2_imm_val = 32'd0;
                        end
                        9'h012: begin
                            fields_ok &= (raw.opcode inside {Z86_OP_MOVE_DSZ32, Z86_OP_STRD}) && s1_const;
                            s2_imm_val = aliases.next_ip;
                        end
                        default: fields_ok = 1'b0;
                    endcase
                end
                Z86_IA_CROM_S1: begin
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= s1_const && CUOP_CROM_USED;
                        lit_rom = 1'b1;
                        lit_used_s1 = 1'b1;
                    end
                end
                Z86_IA_LITERAL_S2: begin
                    fields_ok &= s2_const;
                    lit_used_s2 = 1'b1;
                    s2_imm_val = {{23{raw.immediate[8]}}, raw.immediate};
                end
                Z86_IA_INST2_S2: begin
                    fields_ok &= raw.immediate == 9'h008 && s2_const;
                    lit_used_s2 = 1'b1;
                    if ((eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_M_JMP_REL, Z86_OP_BASE_M_JCC_REL}) begin
                        s2_imm_val = aliases.relative_ip;
                    end else begin
                        ctx_ok &= aliases.immediate_second_valid;
                        s2_imm_val = {16'd0, aliases.immediate_second};
                    end
                end
                Z86_IA_STRING_SLOT: begin
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        logic [2:0] slot_bytes;
                        slot_bytes = dsz_code == 3'd1 ? 3'd1 :
                            (aliases.string_bytes != 3'd0 ? aliases.string_bytes : (3'd1 << op_size));
                        fields_ok &= raw.immediate < 9'd8;
                        ctx_ok    &= dsz_code == 3'd1 || (aliases.string_bytes inside {3'd1, 3'd2, 3'd4}) || op_size <= 2'd2;
                        lit_used_disp = 1'b1;
                        disp_val = 32'(raw.immediate[2:0]) * 32'(slot_bytes);
                    end
                end
                Z86_IA_STRING_CONTEXT: begin
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= raw.immediate == 9'h010;
                        ctx_ok    &= aliases.string_bytes inside {3'd1, 3'd2, 3'd4};
                        lit_used_disp = 1'b1;
                        disp_val = 32'(aliases.string_bytes);
                    end
                end
                default: fields_ok = 1'b0;
            endcase
        end

        if (lit_used_s1) s1_src = z86_imm_nz((s1_imm_val != 32'd0) || lit_rom);
        if (lit_used_s2) s2_src = z86_imm_nz((s2_imm_val != 32'd0) || lit_rom);
        op_imm_val = lit_used_s1 ? s1_imm_val : (lit_used_s2 ? s2_imm_val : 32'd0);

        // Default Auop control frame.
        exp = '0;
        exp.kind = U_BAD;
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
        exp.mask = 6'h00;

        eff_lseg = raw.u1 ? {1'b1, aliases.segment} : raw.seg;

        // 16: Operation family decode.
        if (eff_opcode >= Z86_OP_NS_MEM) begin
            // Memory / AGU / Probe namespace (800h..FFFh).
            // Raw src2 is BASE (-> op_a), raw src1 is INDEX (-> op_b).
            op_a = s2_src;
            op_b = s1_src;
            if (!op_a.imm && op_a.reg_id >= 6'd8) op_a.size = 2'd2;
            if (!op_b.imm && op_b.reg_id >= 6'd8) op_b.size = 2'd2;
            exp.address_enabled = 1'b1;
            exp.addr32 = mem_addr32;
            exp.scale = mem_scale;
            if (s1_mem || s2_mem) begin
                fields_ok &= (raw.ia == Z86_IA_ADDRESS) ||
                    (raw.ia == Z86_IA_FIELD && (eff_opcode & Z86_OP_MASK_MEM) == Z86_OP_BASE_LEA);
            end else begin
                fields_ok &= !lit_used_s2 || (raw.ia == Z86_IA_INST_S2 && raw.immediate == 9'h000);
            end

            if (!xlat_lane3_only && ((eff_opcode & Z86_OP_MASK_MEM) inside {Z86_OP_BASE_LOAD, Z86_OP_BASE_LOAD_LOCK, Z86_OP_BASE_XLOAD, Z86_OP_BASE_XLOAD_LOCK})) begin
                // LOAD / LOAD_LOCK / XLOAD / XLOAD.LOCK (8x4, 8x5, 8xC, 8xD, Bx4, BxC, BxD).
                fields_ok &= !d_sflags && (raw.u2 inside {9'd0, 9'h008, 9'h009, 9'h011, 9'h020, 9'h028});
                exp.kind = U_LD;
                exp.op = eff_opcode[0] ? MEM_ATOMIC : eff_opcode[3] ? LD_RMW : LD_READ;
                exp.seg = encode_uop_seg(eff_lseg);
                if (exp.op == LD_READ && aliases.ram_only_loads)
                    exp.op = LD_RAM_ONLY;
                // US5517651 Fig. 6: IA04.002 descriptor-table reads bind live REG.37 into op_b
                // so RS orders query lookup (#8..#255) ahead of GDT/LDT conditional cancellation.
                if (!simple_only && raw.ia == Z86_IA_FIELD && raw.immediate == 9'h002 &&
                    (eff_lseg inside {LSEG_GDTR, LSEG_LDTR, LSEG_IDTR}) && s1_const)
                    op_b = z86_cell_src(REG_37, 2'd2);
            end else if (!simple_only && !xlat_lane3_only && (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_LOAD_NZ) begin
                // LOAD.NZ (C48h / CC8h): counted string slot load; op_b = count (src1), op_a = base (src2).
                fields_ok &= !d_sflags && raw.u2 == 9'd0 && raw.ia == Z86_IA_STRING_SLOT &&
                    raw.u1 && raw.seg == 4'd0 && !s1_const && !s2_const;
                exp.kind = U_LD;
                exp.op = LD_READ;
                exp.address_counted = 1'b1;
                exp.seg = encode_uop_seg(eff_lseg);
            end else if (!xlat_lane3_only && ((eff_opcode & Z86_OP_MASK_MEM) == Z86_OP_BASE_LOAD_SX ||
                         (eff_opcode == Z86_OP_FLD_SINT16 && !d_sink && !d_src.imm && d_src.reg_id < 6'd8))) begin
                // Sign-extending load (8x6 / 9x6 / Ax6, plus E181 integer-dest 949h): DSZ8/DSZ16 -> 32-bit GPR.
                fields_ok &= !d_sflags && (raw.u2 inside {9'd0, 9'h008, 9'h020}) && op_size <= 2'd1;
                if (eff_opcode == Z86_OP_FLD_SINT16)
                    fields_ok &= op_size == 2'd1 && !raw.oa[2];
                exp.kind = U_LD;
                // Memory extent is the encoded source width. The independent
                // GPR destination view controls publication/zero extension.
                exp.size = op_size;
                exp.op = op_size == 2'd0 ? LD_SX8 : LD_SX16;
                exp.seg = encode_uop_seg(eff_lseg);
            end else if (!simple_only && ((eff_opcode & Z86_OP_MASK_MEM) == Z86_OP_BASE_STA ||
                         (!xlat_lane3_only && ((eff_opcode & Z86_OP_MASK_MEM) == Z86_OP_BASE_STA_LOCK || eff_opcode == Z86_OP_STA_ALLOC_DSZ64)))) begin
                // STA / STA.LOCK / STA.ALLOC.DSZ64 (8x0, 8x1, 9x0, Ax0, Bx0, Bx1, F46).
                fields_ok &= d_sink && (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028});
                exp.kind = U_STA;
                exp.op = (!xlat_lane3_only && (eff_opcode & Z86_OP_MASK_MEM) == Z86_OP_BASE_STA_LOCK) ? MEM_ATOMIC : 5'd0;
                exp.alloc_line = !xlat_lane3_only && (eff_opcode == Z86_OP_STA_ALLOC_DSZ64);
                exp.seg = encode_uop_seg(eff_lseg);
            end else if (!simple_only && !xlat_lane3_only && (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_STA_NZ) begin
                // STA.NZ (C44h / CC4h): counted string slot store address; op_b = count (src1), op_a = base (src2).
                fields_ok &= d_sink && raw.u2 == 9'd0 && raw.ia == Z86_IA_STRING_SLOT &&
                    !raw.u1 && raw.seg == LSEG_ES && !s1_const && !s2_const;
                exp.kind = U_STA;
                exp.op = 5'd0;
                exp.address_counted = 1'b1;
                exp.seg = encode_uop_seg(eff_lseg);
            end else if ((eff_opcode & Z86_OP_MASK_MEM) == Z86_OP_BASE_LEA && raw.seg == 4'd0) begin
                // LEA effective offset (C00h / C40h / E10h / E40h / E50h / E60h).
                fields_ok &= !d_sink && !d_sflags && (raw.u2 inside {9'd0, 9'h008, 9'h020});
                exp.kind = U_EA;
                exp.op = EA_OFFSET;
            end else if (!simple_only && !xlat_lane3_only && eff_opcode == Z86_OP_CC1 && raw.seg == 4'd1 && !raw.u1 && (raw.u2 inside {9'd0, 9'h008, 9'h020})) begin
                // ADDR_ADD string index / stride arithmetic (CC1h, LSeg=1).
                fields_ok &= !d_sink && !d_sflags;
                exp.kind = U_EA;
                exp.op = raw.ia == Z86_IA_STRING_CONTEXT ? EA_STRIDE :
                    (raw.dest == Z86_LR_37 && raw.ia == Z86_IA_FIELD && raw.immediate == 9'h0ff &&
                     s1_const && s2_const) ? EA_REG37_FINAL : EA_OFFSET;
                exp.size = (raw.oa == 4'd0) ? 2'd2 : macro_asz;
            end else if (!simple_only && !xlat_lane3_only && eff_opcode == Z86_OP_CC1 && eff_lseg != 4'd1) begin
                // ADDR_ADD / CHECK_CS_OFFSET / CHECK_TSS_OFFSET (CC1h, LSeg != 1): 1-byte limit check + linear address.
                fields_ok &= !d_sflags && (raw.u2 inside {9'd0, 9'h008, 9'h020});
                exp.kind = U_CHECK_ADDR;
                exp.op = 5'd1;
                exp.size = 2'd2;
                exp.seg = encode_uop_seg(eff_lseg);
            end else if (!simple_only && !xlat_lane3_only && eff_opcode == Z86_OP_LEA_LINEAR) begin
                // LEA_LINEAR (E41h): 32-bit linear address with 4-byte limit check when LSeg != 1.
                fields_ok &= !d_sink && !d_sflags && (raw.u2 inside {9'd0, 9'h008, 9'h020});
                exp.kind = U_CHECK_ADDR;
                exp.op = CHECK_LEA_LINEAR;
                exp.seg = encode_uop_seg(eff_lseg);
            end else if (!simple_only && !xlat_lane3_only && eff_opcode == Z86_OP_CHECK_MEM_WB_DSZ8) begin
                // CHECK_MEM_WB.DSZ8 (CCDh): 1-byte limit and write-back cacheability probe.
                fields_ok &= d_sink && !d_sflags && raw.u2 == 9'd0;
                exp.kind = U_CHECK_ADDR;
                exp.op = CHECK_WB_PROBE;
                exp.seg = encode_uop_seg(eff_lseg);
            end else if (!simple_only && !xlat_lane3_only &&
                         (eff_opcode == Z86_OP_PORTIN_DSZ_OPSZ || eff_opcode == Z86_OP_PORTIN_DSZ8 ||
                          eff_opcode == Z86_OP_PORTIN_DSZ16 || eff_opcode == Z86_OP_PORTIN_DSZ32 ||
                          eff_opcode == Z86_OP_PORTOUT_DSZ_OPSZ || eff_opcode == Z86_OP_PORTOUT_DSZ8 ||
                          eff_opcode == Z86_OP_PORTOUT_DSZ16 || eff_opcode == Z86_OP_PORTOUT_DSZ32)) begin
                // PORTIN (xx5) / PORTOUT (xx3): SEG.1 marks native 619 STRD-paired PORTIN.
                fields_ok &= !raw.u1 && (raw.seg inside {4'd0, 4'd1}) && (raw.u2 inside {9'd0, 9'h008, 9'h020}) && op_size <= 2'd2;
                exp.kind = U_IO;
                exp.op = eff_opcode[2] ? (raw.seg == 4'd1 ? IO_READ_PAIRED : IO_READ) : IO_WRITE_PAIRED;
                exp.address_enabled = 1'b0;
                op_a = s1_const ? s2_src : s1_src;
                if (!op_a.imm) op_a.size = op_a.reg_id >= 6'd8 ? 2'd2 : 2'd1;
                op_b = z86_imm0();
            end else if (!xlat_lane3_only &&
                         (eff_opcode inside {Z86_OP_FLD_REAL64_FDP, Z86_OP_FLD_REAL64, Z86_OP_FLD_REAL32_FDP, Z86_OP_FLD_REAL32,
                                             Z86_OP_FLD_SINT16, Z86_OP_FLD_SEXPT16, Z86_OP_FLD_RAW32, Z86_OP_FLD_RAW64, Z86_OP_FLD_MANT64})) begin
                // FLD.* memory loads (REAL64/32, SINT16, SEXPT16, RAW32/64, MANT64).
                // Allow FLD.REAL32/64 on D1/D2 simple decoders (1-uop .xlat1).
                if (simple_only && !(eff_opcode inside {Z86_OP_FLD_REAL64_FDP, Z86_OP_FLD_REAL64, Z86_OP_FLD_REAL32_FDP, Z86_OP_FLD_REAL32}))
                    fields_ok = 1'b0;
                else begin
                    fields_ok &= !d_sflags && !d_aflags && (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h049, 9'h0c9});
                    exp.kind = U_LD;
                    case (eff_opcode)
                        Z86_OP_FLD_REAL64_FDP, Z86_OP_FLD_REAL64: begin exp.op = LD_FP_REAL64;  exp.high8 = !eff_opcode[0]; end
                        Z86_OP_FLD_REAL32_FDP, Z86_OP_FLD_REAL32: begin exp.op = LD_FP_REAL32;  exp.high8 = !eff_opcode[0]; end
                        Z86_OP_FLD_SINT16:          begin exp.op = LD_FP_SINT16;  exp.size = 2'd1; exp.high8 = (raw.ia == Z86_IA_ADDRESS); end
                        Z86_OP_FLD_SEXPT16:          begin exp.op = LD_FP_SEXPT16; exp.size = 2'd1; exp.high8 = 1'b0; exp.mask[0] = (raw.u2[7:0] == 8'h49); end
                        Z86_OP_FLD_RAW32:          begin exp.op = LD_FP_RAW32;   exp.size = 2'd2; exp.high8 = (raw.ia == Z86_IA_ADDRESS); end
                        Z86_OP_FLD_RAW64:          begin exp.op = LD_FP_RAW64;   exp.size = 2'd3; exp.high8 = (raw.ia == Z86_IA_ADDRESS); end
                        default:          begin exp.op = LD_FP_MANT64;  exp.size = 2'd3; exp.high8 = (raw.ia == Z86_IA_ADDRESS); end
                    endcase
                    exp.seg = encode_uop_seg(eff_lseg);
                end
            end else if (!simple_only &&
                         (eff_opcode inside {Z86_OP_FSTA_REAL64_FDP, Z86_OP_FSTA_REAL64, Z86_OP_FSTA_REAL32_FDP, Z86_OP_FSTA_REAL32,
                                             Z86_OP_FSTA_DSZ16, Z86_OP_FSTA_RAW16, Z86_OP_FSTA_DSZ32, Z86_OP_FSTA_RAW32, Z86_OP_FSTA_DSZ64, Z86_OP_FSTA_RAW64,
                                             Z86_OP_FSTA_SEXPT16_FDP, Z86_OP_FSTA_SEXPT16, Z86_OP_FSTA_MANT64})) begin
                // FSTA.* store addresses: bit 0 clear captures FDP/FDS; 9C2h subtracts 8 (mask[3]); U2.B1 pops TOP (mask[4]).
                fields_ok &= d_sink && (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h0b1});
                exp.kind    = U_STA;
                exp.op      = 5'd0;
                exp.high8   = !eff_opcode[0];
                exp.mask[3] = (eff_opcode == Z86_OP_FSTA_SEXPT16_FDP);
                exp.mask[4] = (raw.u2[7:0] == 8'hb1);
                exp.seg     = encode_uop_seg(eff_lseg);
            end else if (!simple_only && !xlat_lane3_only && eff_opcode == Z86_OP_SET_FP_DP) begin
                // SET_FP_DP (CCCh, E211): latch linear/offset FDP + FDS without memory access or limit check.
                fields_ok &= !d_sflags && !d_aflags && (raw.u2 inside {9'd0, 9'h008, 9'h020});
                exp.kind = U_CHECK_ADDR;
                exp.op   = CHECK_SET_FP_DP;
                exp.size = 2'd2;
                exp.seg  = encode_uop_seg(eff_lseg);
            end else if (!simple_only && !xlat_lane3_only && (eff_opcode inside {Z86_OP_CHECK_STACK, Z86_OP_CHECK_STACK_SC2, Z86_OP_CHECK_READ_DSZ8, Z86_OP_CHECK_WRITE_OPSZ, Z86_OP_CHECK_WRITE_DSZ8, Z86_OP_CHECK_WRITE_DSZ16, Z86_OP_CHECK_WRITE_DSZ64})) begin
                // Memory permission/limit probes: CHECK_READ (CC9h) vs CHECK_STACK/CHECK_WRITE (xxBh).
                fields_ok &= (raw.u2 inside {9'd0, 9'h008, 9'h020});
                exp.kind = U_CHECK_ADDR;
                exp.op = eff_opcode[1] ? CHECK_WRITE_PROBE : CHECK_READ_PROBE;
                exp.seg = encode_uop_seg(eff_lseg);
            end else begin
                fields_ok = 1'b0;
            end
        end else if (eff_opcode >= Z86_OP_NS_ARITH) begin
            // Sized integer / shift / bit / mul / div / STRD namespace (400h..7FFh).
            fields_ok &= !s1_mem && (!s2_mem || (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_ADD) && !lit_used_disp;
            if (!d_sflags && !((eff_opcode & Z86_OP_MASK_DSZ) inside {Z86_OP_BASE_MOVE, Z86_OP_BASE_MOVSX, Z86_OP_BASE_STRD, Z86_OP_BASE_FSTD_RAW, Z86_OP_BASE_FSTD,
                                                              Z86_OP_BASE_FADD_FIX, Z86_OP_BASE_FNORM_SINT, Z86_OP_BASE_FCVT_FIX, Z86_OP_BASE_FADD, Z86_OP_BASE_FMUL, Z86_OP_BASE_FPNORM_A,
                                                              Z86_OP_BASE_FPNORM_B, Z86_OP_BASE_FSUB, Z86_OP_BASE_FPREP_SINT, Z86_OP_BASE_FDIV, Z86_OP_BASE_WUCONCAT})) begin
                if (raw.u2[8:6] == 3'd0)
                    exp.mask = u2_flags_profile(raw.u2[4:0]);
            end
            case (eff_opcode & Z86_OP_MASK_DSZ)
                Z86_OP_BASE_MOVE: begin
                    // MOVE (400/480/500/600/700): unary source in src2 (or S1 literal), optional ordering dep in src1.
                    fields_ok &= !raw.u1 && raw.seg == 4'd0 &&
                        ((eff_oa & Z86_OA_DSZ) != 4'd0 || dsz_code != 3'd0) &&
                        (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028}) &&
                        !(lit_used_s1 && lit_used_s2);
                    if (!simple_only && !xlat_lane3_only && d_sflags) begin
                        fields_ok &= eff_opcode == Z86_OP_MOVE_DSZ32;
                        exp.kind = U_FLAGS;
                        exp.op = FLAGS_MOV_SYS;
                        op_a = (!s2_const || lit_used_s2) ? s2_src : s1_src;
                        op_b = z86_imm0();
                    end else if (!simple_only && raw.dest == Z86_LR_FSW) begin
                        fields_ok &= eff_opcode inside {Z86_OP_MOVE_DSZ16, Z86_OP_MOVE_DSZ32};
                        exp.kind = U_FP;
                        exp.op = FP_OP_FSW_WRITE;
                        exp.size = 2'd1;
                        op_a = z86_imm0();
                        op_b = lit_used_s1 ? s1_src : s2_src;
                    end else if (!simple_only && d_sink && eff_opcode == Z86_OP_MOVE_DSZ32 &&
                                 raw.ia == 5'd0 && raw.immediate == 9'h031 && raw.u2 == 9'h080) begin
                        // 1EFC: MOVE.DSZ32(IA00.031, U2.80) -> x87 TOP++ (FINCSTP).
                        exp.kind = U_FP;
                        exp.op   = FP_OP_MOV;
                        exp.size = 2'd3;
                        op_a     = z86_imm0();
                        op_b     = z86_imm0();
                        disp_val = {16'd0, raw.u2[7:0], raw.immediate[7:0]};
                    end else begin
                        exp.kind = U_MOV;
                        if (!simple_only && !xlat_lane3_only && raw.dest == Z86_LR_37) begin
                            fields_ok &= eff_opcode inside {Z86_OP_MOVE_DSZ16, Z86_OP_MOVE_DSZ32};
                            exp.op = MOV_CONTROL_REG37;
                        end else if (!simple_only && !xlat_lane3_only && raw.dest == Z86_LR_27) begin
                            fields_ok &= eff_opcode == Z86_OP_MOVE_DSZ32 && s1_const && !s2_const &&
                                (raw.u2 inside {9'd0, 9'h008, 9'h020});
                            exp.op = MOV_EVENT_RETURN_IP;
                        end else begin
                            exp.op = MOV_PASS;
                        end
                        op_a = lit_used_s1 ? s1_src : s2_src;
                        op_b = (!lit_used_s1 && !s1_const) ? s1_src : z86_imm0();
                    end
                end
                Z86_OP_BASE_MOVSX: begin
                    // MOVSX (402/482/502/602): sign-extend byte/word to 32 bits.
                    if (xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sflags && op_size <= 2'd2 &&
                            (raw.u2 inside {9'd0, 9'h008, 9'h020}) && !(lit_used_s1 && lit_used_s2);
                        exp.kind = op_size < 2'd2 ? U_SEXT : U_MOV;
                        exp.op = op_size == 2'd0 ? SEXT_BYTE : op_size == 2'd1 ? SEXT_WORD : MOV_PASS;
                        exp.size = 2'd2;
                        op_a = (!s2_const || lit_used_s2) ? s2_src : s1_src;
                        op_b = (!s2_const && !s1_const) ? s1_src : z86_imm0();
                    end
                end
                Z86_OP_BASE_ADD, Z86_OP_BASE_OR, Z86_OP_BASE_AND, Z86_OP_BASE_SUB, Z86_OP_BASE_XOR: begin
                    // ADD, OR, AND, SUB, XOR.
                    fields_ok &= !raw.u1 && raw.seg == 4'd0 && raw.u2[8:6] == 3'd0 &&
                        ((raw.u2[4:0] inside {5'h00, 5'h08}) || exp.mask != 6'h00 ||
                         (raw.dest == Z86_LR_FSW && (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028})));
                    if (!simple_only && !xlat_lane3_only && d_sflags) begin
                        fields_ok &= eff_opcode inside {Z86_OP_OR_DSZ32, Z86_OP_AND_DSZ32} && !s1_sflags && !s2_sflags;
                        exp.kind = U_FLAGS;
                        exp.op = eff_opcode == Z86_OP_OR_DSZ32 ? FLAGS_OR_SYS : FLAGS_AND_SYS;
                    end else if (!simple_only && raw.dest == Z86_LR_FSW) begin
                        fields_ok &= (eff_opcode inside {Z86_OP_AND_DSZ16, Z86_OP_OR_DSZ16, Z86_OP_OR_DSZ32}) &&
                            (raw.src1 == Z86_LR_FSW || raw.src2 == Z86_LR_FSW);
                        exp.kind = U_FP;
                        exp.op   = FP_OP_FSW_AND;
                        exp.size = 2'd1;
                        exp.mask = (eff_opcode != Z86_OP_AND_DSZ16) ? 6'd1 : 6'd0;
                    end else begin
                        fields_ok &= !(s1_sflags && s2_sflags);
                        exp.kind = U_ALU;
                        exp.op = {2'd0, eff_opcode[2:0]};
                        if (!simple_only && !xlat_lane3_only && (s1_sflags || s2_sflags)) begin
                            exp.flags_local = 1'b1;
                            exp.flags_read  = 1'b1;
                            exp.address_counted = s2_sflags;
                            exp.required_flags = 6'h00;
                        end
                    end
                end
                Z86_OP_BASE_ADC, Z86_OP_BASE_SBB: begin
                    // ADC, SBB (carry comes from src1 attached CF or ArithFLAGS).
                    if (xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sflags && raw.u2[8:6] == 3'd0 &&
                            ((raw.u2[4:0] inside {5'h00, 5'h08}) || exp.mask != 6'h00) && !s1_const;
                        exp.kind = U_ALU;
                        exp.op = {2'd0, 2'b01, eff_opcode[0]};
                        exp.flags_local = !s1_aflags;
                        exp.flags_read  = s1_aflags;
                        exp.required_flags = 6'h01;
                    end
                end
                Z86_OP_BASE_BT, Z86_OP_BASE_BTS, Z86_OP_BASE_BTR, Z86_OP_BASE_BTC, Z86_OP_BASE_BSF, Z86_OP_BASE_BSR: begin
                    // BT, BTS, BTR, BTC, BSF, BSR.
                    if (xlat_lane3_only || (simple_only && (eff_opcode[4:0] inside {BIT_SCAN_FORWARD, BIT_SCAN_REVERSE})))
                        fields_ok = 1'b0;
                    else if (!simple_only && d_sflags) begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 &&
                            (eff_opcode inside {Z86_OP_BTS_DSZ32, Z86_OP_BTR_DSZ32}) && !s2_sflags;
                        exp.kind = U_FLAGS;
                        exp.op = eff_opcode == Z86_OP_BTS_DSZ32 ? FLAGS_BTS_SYS : FLAGS_BTR_SYS;
                        exp.high8 = s1_sflags;
                    end else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 &&
                            (eff_opcode[4:0] == BIT_TEST ? (op_size <= 2'd2) : (op_size inside {2'd1, 2'd2}));
                        exp.kind = U_BIT;
                        exp.op = eff_opcode[4:0];
                        if (!simple_only && raw.dest == Z86_LR_37 && eff_opcode == Z86_OP_BTS_DSZ32 && raw.src1 == Z86_LR_37 &&
                            s2_const && raw.ia == Z86_IA_LITERAL_S2 && raw.immediate == 9'd30 && raw.u2 == 9'd0) begin
                            exp.address_counted = 1'b1;
                        end
                        if (!simple_only && (eff_opcode[4:0] inside {BIT_SCAN_FORWARD, BIT_SCAN_REVERSE})) begin
                            op_a = !s2_const ? s2_src : s1_src;
                            op_b = z86_imm0();
                        end else if (eff_opcode[4:0] == BIT_TEST && (s1_aflags || s1_sflags)) begin
                            exp.flags_read = 1'b1;
                            exp.high8 = s1_sflags;
                            exp.required_flags = s1_aflags ? 6'h3f : 6'h00;
                        end
                    end
                end
                Z86_OP_BASE_ROL, Z86_OP_BASE_ROR, Z86_OP_BASE_RCL, Z86_OP_BASE_RCR, Z86_OP_BASE_SHL, Z86_OP_BASE_SHR, Z86_OP_BASE_SAR, Z86_OP_BASE_SHLC, Z86_OP_BASE_SHRC: begin
                    // ROL, ROR, RCL, RCR, SHL, SHR, SAR, SHLC (42Ch), SHRC (42Dh).
                    if (xlat_lane3_only || (simple_only && ((eff_opcode & Z86_OP_MASK_DSZ) inside {Z86_OP_BASE_RCL, Z86_OP_BASE_RCR, Z86_OP_BASE_SHLC, Z86_OP_BASE_SHRC})))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sflags && op_size <= 2'd2;
                        exp.kind = U_SHIFT;
                        exp.op = (!simple_only && (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_SHLC) ? 5'd2 :
                                 (!simple_only && (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_SHRC) ? 5'd3 : {2'd0, eff_opcode[2:0]};
                        if (!simple_only && (exp.op inside {5'd2, 5'd3})) begin
                            fields_ok &= !s1_const;
                            exp.flags_local = !s1_aflags;
                            exp.flags_read  = s1_aflags;
                            exp.required_flags = 6'h01;
                        end
                    end
                end
                Z86_OP_BASE_SHLD, Z86_OP_BASE_SHRD: begin
                    // SHLD (42Eh) / SHRD (42Fh): count bound via WUINSERT.FLAGS on src1.
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sflags && !s1_const && (op_size inside {2'd1, 2'd2});
                        exp.kind = U_DOUBLE_SHIFT;
                        exp.op = {4'd0, eff_opcode[0]};
                        exp.flags_local = 1'b1;
                        exp.required_flags = 6'h00;
                    end
                end
                Z86_OP_BASE_STRD: begin
                    // STRD (430/4B0/530/630/730): store data in src2 (or S1 literal) -> op_a.
                    if (simple_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= d_sink && !raw.u1 && raw.seg == 4'd0 &&
                            (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028}) &&
                            (s1_const || s2_const);
                        exp.kind = U_STD;
                        exp.op = 5'd0;
                        exp.mask = 6'h00;
                        op_a = (!s2_const || lit_used_s2) ? s2_src : s1_src;
                        op_b = z86_imm0();
                    end
                end
                Z86_OP_BASE_FSTD_RAW, Z86_OP_BASE_FSTD: begin
                    // Port-4 FP store-data packers: REAL64/32[.RAW], DSZ16/32/64, SEXPT16, MANT64.
                    if (simple_only || xlat_lane3_only ||
                        !(eff_opcode inside {Z86_OP_FSTD_REAL64_RAW, Z86_OP_FSTD_REAL64, Z86_OP_FSTD_DSZ16, Z86_OP_FSTD_SEXPT16, Z86_OP_FSTD_DSZ32, Z86_OP_FSTD_REAL32_RAW, Z86_OP_FSTD_REAL32, Z86_OP_FSTD_DSZ64, Z86_OP_FSTD_MANT64}))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= d_sink && !raw.u1 && raw.seg == 4'd0 && raw.oa == 4'd0 &&
                            raw.ia == 5'd0 && !s2_const;
                        exp.kind  = U_STD;
                        exp.op    = 5'b10000;
                        exp.high8 = (eff_opcode inside {Z86_OP_FSTD_REAL64, Z86_OP_FSTD_REAL32}) &&
                                    (raw.u2[7:0] inside {8'h49, 8'h59, 8'hc9, 8'hd9});
                        exp.mask  = 6'h00;
                        case (eff_opcode)
                            Z86_OP_FSTD_REAL32:                exp.mask[2:0] = FP_STD_REAL32;
                            Z86_OP_FSTD_REAL64:                exp.mask[2:0] = FP_STD_REAL64;
                            Z86_OP_FSTD_REAL32_RAW:                exp.mask[2:0] = FP_STD_REAL32_RAW;
                            Z86_OP_FSTD_REAL64_RAW:                exp.mask[2:0] = FP_STD_REAL64_RAW;
                            Z86_OP_FSTD_DSZ16, Z86_OP_FSTD_DSZ32, Z86_OP_FSTD_DSZ64: exp.mask[2:0] = FP_STD_DSZ;
                            Z86_OP_FSTD_SEXPT16:                exp.mask[2:0] = FP_STD_SEXPT16;
                            default:                exp.mask[2:0] = FP_STD_MANT64;
                        endcase
                        op_a     = s2_src;
                        op_b     = z86_imm0();
                        disp_val = {16'd0, raw.u2[7:0], raw.immediate[7:0]};
                    end
                end
                Z86_OP_BASE_FADD_FIX: begin
                    // Port-0 x87 FADD.FIX.RC24 (660h) / RCPC (6E0h) / RC53 (760h) / RC64 (7E0h).
                    if (simple_only || xlat_lane3_only || !(eff_opcode inside {Z86_OP_FADD_FIX_RC24, Z86_OP_FADD_FIX_RCPC, Z86_OP_FADD_FIX_RC53, Z86_OP_FADD_FIX_RC64}))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                            raw.seg == 4'd0 && raw.ia == 5'd0;
                        exp.kind = U_FP_PIPE;
                        exp.op   = FP_PIPE_ADD_FIX;
                        exp.size = 2'd3;
                        exp.mask = 6'h00;
                        disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                    end
                end
                Z86_OP_FNORM_SINT: begin
                    // Port-0 x87 FNORM.SINT (465h/OA_DSZ, 565h, 665h, 765h).
                    if (simple_only || !(eff_opcode inside {Z86_OP_FNORM_SINT, Z86_OP_FNORM_SINT16, Z86_OP_FNORM_SINT32, Z86_OP_FNORM_SINT64}))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= !d_sflags && !d_aflags && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0 &&
                            (eff_opcode == Z86_OP_FNORM_SINT ? raw.oa == Z86_OA_DSZ : raw.oa == 4'd0);
                        exp.kind = U_FP_PIPE;
                        exp.op   = FP_PIPE_NORM_SINT;
                        exp.size = (eff_opcode == Z86_OP_FNORM_SINT64) ? 2'd3 : 2'd2;
                        exp.mask = 6'h00;
                        disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                    end
                end
                Z86_OP_BASE_FCVT_FIX: begin
                    // Port-0 x87 FCVT.FIX.TRUNC (4E7h) / RC16 (567h) / RC32 (667h) / RC (767h).
                    if (simple_only || xlat_lane3_only || !(eff_opcode inside {Z86_OP_FCVT_FIX_TRUNC, Z86_OP_FCVT_FIX_RC16, Z86_OP_FCVT_FIX_RC32, Z86_OP_FCVT_FIX_RC}))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                            raw.seg == 4'd0 && raw.ia == 5'd0;
                        exp.kind = U_FP_PIPE;
                        exp.op   = FP_PIPE_CVT_FIX;
                        exp.size = 2'd3;
                        exp.mask = 6'h00;
                        disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                    end
                end
                Z86_OP_BASE_FPREP_SINT: begin
                    // Port-0 x87 FPREP.SINT16 (56Dh) / 32 (66Dh) / 64 (76Dh).
                    if (simple_only || !(eff_opcode inside {Z86_OP_FPREP_SINT16, Z86_OP_FPREP_SINT32, Z86_OP_FPREP_SINT64}))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                            raw.seg == 4'd0 && raw.ia == 5'd0;
                        exp.kind = U_FP;
                        exp.op   = FP_OP_PREP_SINT;
                        exp.size = 2'd3;
                        exp.mask = 6'h00;
                        disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                    end
                end
                Z86_OP_FADD_RCPC, Z86_OP_BASE_FMUL, Z86_OP_FSUB_RCPC, Z86_OP_BASE_FDIV: begin
                    // Port-0 pipelined x87 FADD (x68/xE8), FMUL (x69/xE9), FSUB (x6C/xEC), FDIV (x6E/xEE).
                    if (xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= !d_sflags && !d_aflags && eff_oa == 4'd0 && !raw.u1 &&
                            raw.seg == 4'd0 && raw.ia == 5'd0;
                        exp.kind = U_FP_PIPE;
                        exp.op   = (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_FADD ? FP_PIPE_ADD :
                                   (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_FMUL ? FP_PIPE_MUL :
                                   (eff_opcode & Z86_OP_MASK_DSZ) == Z86_OP_BASE_FSUB ? FP_PIPE_SUB : FP_PIPE_DIV;
                        exp.size = 2'd3;
                        exp.mask = 6'h00;
                        disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                    end
                end
                Z86_OP_BASE_FPNORM_A, Z86_OP_BASE_FPNORM_B: begin
                    // Port-0 x87 FPNORM.RC24 (66Ah) / RC53 (76Ah) / RC64 (7EAh) / FPNORM (7EBh).
                    if (simple_only || xlat_lane3_only || !(eff_opcode inside {Z86_OP_FPNORM_RC24, Z86_OP_FPNORM_RC53, Z86_OP_FPNORM_RC64, Z86_OP_FPNORM}))
                        fields_ok = 1'b0;
                    else begin
                        fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                            raw.seg == 4'd0 && raw.ia == 5'd0;
                        exp.kind = U_FP_PIPE;
                        exp.op   = FP_PIPE_NORM;
                        exp.size = 2'd3;
                        exp.mask = 6'h00;
                        disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                    end
                end
                Z86_OP_BASE_MUL, Z86_OP_BASE_IMUL: begin
                    // 619 single-uop 64-bit packet MUL / IMUL (661h/663h, plus byte/word/dword).
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sink && !d_sflags &&
                            eff_oa == 0 && eff_opcode inside {Z86_OP_MUL_DSZ8,Z86_OP_MUL_DSZ16,Z86_OP_MUL_DSZ32,Z86_OP_IMUL_DSZ8,Z86_OP_IMUL_DSZ16,Z86_OP_IMUL_DSZ32} &&
                            raw.u2 inside {9'h000,9'h019}; // E61 canonical-input profiles; OA aliases remain open.
                        exp.kind = U_MUL;
                        exp.op = MUL_PACKET | {3'd0, eff_opcode[1], 1'b0};
                    end
                end
                Z86_OP_BASE_DIV, Z86_OP_BASE_IDIV: begin
                    // 619 single-uop 64-bit packet DIV / IDIV (664h/666h).
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sink && !d_sflags &&
                            eff_oa == 0 && eff_opcode inside {Z86_OP_DIV_DSZ8,Z86_OP_DIV_DSZ16,Z86_OP_DIV_DSZ32,Z86_OP_IDIV_DSZ8,Z86_OP_IDIV_DSZ16,Z86_OP_IDIV_DSZ32} &&
                            raw.u2 == 0; // E62/E140; other U2 controls remain unqualified.
                        exp.kind = U_DIV;
                        exp.op = DIV_PACKET | {3'd0, eff_opcode[1], 1'b0};
                    end
                end
                Z86_OP_BASE_WUCONCAT: begin
                    // WUCONCAT (46Fh / 56Fh / 66Fh) and FP_IP_STATE write (24B5).
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else if (raw.dest == Z86_LR_FP_IP_STATE) begin
                        fields_ok &= eff_opcode == Z86_OP_WUCONCAT_DSZ32 && !raw.u1 && raw.seg == 4'd0 &&
                            (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028});
                        exp.kind = U_FP;
                        exp.op = FP_OP_FIP_WRITE;
                        exp.size = 2'd3;
                    end else begin
                        fields_ok &= !raw.u1 && raw.seg == 4'd0 && !d_sink && !d_sflags &&
                            (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028}) && op_size <= 2'd2;
                        exp.kind = U_MOV;
                        exp.op = MOV_CONCAT;
                    end
                end
                Z86_OP_BASE_AAA, Z86_OP_BASE_AAS, Z86_OP_BASE_DAA, Z86_OP_BASE_DAS: begin
                    // AAA, AAS, DAA, DAS.
                    if (xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= eff_opcode inside {Z86_OP_AAA, Z86_OP_AAS, Z86_OP_DAA, Z86_OP_DAS} &&
                            eff_oa == 0 && !raw.u1 && raw.seg == 4'd0 && !d_sflags && s1_aflags &&
                            raw.u2 inside {9'h000, 9'h00f};
                        exp.kind = U_ALU;
                        exp.op = eff_opcode[1:0] == 2'd0 ? ALU_AAA :
                                 eff_opcode[1:0] == 2'd1 ? ALU_AAS :
                                 eff_opcode[1:0] == 2'd2 ? ALU_DAA : ALU_DAS;
                        exp.flags_read = 1'b1;
                        exp.required_flags = 6'h25; // E65: CF/AF select corrections; source1 OF is copied.
                        op_a = s2_src;
                        op_b = z86_imm0();
                    end
                end
                Z86_OP_BASE_SUB_NZ: begin
                    // SUB.NZ.DSZ32 (641h): zero-preserving count decrement.
                    if (simple_only || xlat_lane3_only) fields_ok = 1'b0;
                    else begin
                        fields_ok &= eff_opcode == Z86_OP_SUB_NZ_DSZ32 && !raw.u1 && raw.seg == 4'd0 &&
                            !d_sflags && raw.oa == 4'd0 && (raw.u2 inside {9'd0, 9'h008, 9'h00f, 9'h020, 9'h028});
                        exp.kind = U_ALU;
                        exp.op = ALU_SUB_NZ;
                        exp.flags_local = 1'b1;
                        exp.required_flags = 6'h00;
                    end
                end
                default: fields_ok = 1'b0;
            endcase
        end else if (simple_only && !(eff_opcode inside {Z86_OP_FMOV, Z86_OP_FMERGE, Z86_OP_FXORS, Z86_OP_RDSEGFLD, Z86_OP_FXCH,
                                                         Z86_OP_FLAG_EXTRACT, Z86_OP_XLAT_SAHF, Z86_OP_XLAT_CMC, Z86_OP_XLAT_FXAM, Z86_OP_FCOMPARE_X87, Z86_OP_FSQRT, Z86_OP_FCOMPARE,
                                                         Z86_OP_CMOV2_NC, Z86_OP_M_JMP_INDIR}) &&
                     !((eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_SETCC, Z86_OP_BASE_M_JMP_REL, Z86_OP_BASE_M_JCC_REL})) begin
            fields_ok = 1'b0;
        end else if (xlat_lane3_only && !(eff_opcode inside {Z86_OP_FXORS, Z86_OP_SIGEVENT, Z86_OP_BUS_SPECIAL, Z86_OP_INTEXTRACT_HI32, Z86_OP_INTEXTRACT_HI16, Z86_OP_PSELECT_VM_NO_VME, Z86_OP_U_JMP_INDIR_N, Z86_OP_U_JCC_T_Z, Z86_OP_U_JCC_T_NZ, Z86_OP_M_JCC_REL_NZ})) begin
            fields_ok = 1'b0;
        end else begin
            // Control, packet, flag, predicate, segment and branch namespace (000h..3FFh).
            fields_ok &= !s1_mem && !s2_mem && !lit_used_disp;
            case (eff_opcode)
                Z86_OP_MS_ENTRY: begin
                    // MS_ENTRY / zero-effect serialization marker (word == 72'd0 already rejected).
                    fields_ok &= d_sink && s1_const && s2_const && raw.oa == 4'd0 &&
                        !raw.u1 && raw.seg == 4'd0 && (raw.u2 inside {9'd0, 9'h008, 9'h020}) &&
                        ((raw.ia == Z86_IA_INST_S2 && raw.immediate == 9'h014) ||
                         (raw.ia == 5'd0 && raw.immediate == 9'd0));
                    exp.kind = U_MOV;
                    exp.op = MOV_PASS;
                    op_a = z86_imm0();
                    op_b = z86_imm0();
                end
                Z86_OP_MISJMP: begin
                    // MISJMP.
                    fields_ok &= d_sink && s1_const && raw.ia == Z86_IA_INST_S2 &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && (raw.u2 inside {9'd0, 9'h008, 9'h020});
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_MS_LOCAL;
                    op_a = z86_imm0();
                    op_b = z86_imm0();
                    seq_out.action = ACTION_LOOP;
                    seq_out.target = {2'd0, raw.src2[4:0], raw.immediate};
                    loop_cmd_out = 2'd2;
                end
                Z86_OP_FMOV: begin
                    // FMOV (020h): 86-bit transport and E174/E176/E221 stack/TOP/occupancy controls.
                    logic env_reg;
                    fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    env_reg = (raw.u2 == 9'h0c9 || raw.u2 == 9'h049 ||
                        (raw.src1 == 8'h00 && raw.src2 == 8'h00 && raw.dest == 8'h01 &&
                         raw.immediate == 9'h000 && raw.u2 == 9'h000));
                    exp.kind = U_FP;
                    exp.op = FP_OP_MOV;
                    exp.size = 2'd3;
                    disp_val = {15'd0, env_reg, raw.u2[7:0], raw.immediate[7:0]};
                end
                Z86_OP_BSWAP: begin
                    // BSWAP (021h): unary source in src2 (or src1).
                    fields_ok &= !d_sink && !d_sflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && (raw.u2 inside {9'd0, 9'h008, 9'h020}) && (s1_const || s2_const);
                    exp.kind = U_MOV;
                    exp.op = MOV_BSWAP;
                    exp.size = 2'd2;
                    op_a = !s2_const ? s2_src : s1_src;
                    op_b = z86_imm0();
                end
                Z86_OP_FMERGE: begin
                    // FMERGE (022h, E170): combine FCC, speculative TOP, and FSW into 16-bit status word.
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_FP;
                    exp.op = FP_OP_MERGE;
                    exp.size = 2'd1;
                end
                Z86_OP_FXORS: begin
                    // FXORS (024h, E176): 86-bit sign-XOR transport (FABS/FCHS).
                    logic env_reg;
                    fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    env_reg = (raw.u2 == 9'h0c9 || raw.u2 == 9'h049);
                    exp.kind = U_FP;
                    exp.op = FP_OP_XORS;
                    exp.size = 2'd3;
                    disp_val = {15'd0, env_reg, raw.u2[7:0], raw.immediate[7:0]};
                end
                Z86_OP_FCALCTW: begin
                    // FCALCTW (025h): compute 2-bit x87 tag << 8 from valid bit (src1[0]) + FP reg (src2).
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_CALCTW;
                    exp.size = 2'd2;
                end
                Z86_OP_FANDNOT: begin
                    // FANDNOT (028h): 67-bit mantissa AND-NOT preserving src1.exp17 & sign.
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_ANDNOT;
                    exp.size = 2'd3;
                end
                Z86_OP_FPORDATATYPE: begin
                    // FPORDATATYPE (029h): 10-bit OR of src1/src2 FP class masks + bit9.
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_ORDATATYPE;
                    exp.size = 2'd2;
                end
                Z86_OP_SIGEVENT: begin
                    // SIGEVENT (02Ah): microcode architectural fault/exception raise or #231 completion.
                    fields_ok &= !d_sflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 &&
                        (raw.ia inside {5'd0, Z86_IA_LITERAL_S1, Z86_IA_LITERAL_S2});
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_SIGEVENT;
                    exp.high8 = !d_sink;
                    if (raw.ia == 5'd0 && !s2_const) begin
                        exp.address_counted = 1'b1;
                        exp.flags_local = !s1_const;
                        exp.required_flags = 6'h00;
                        op_a = s1_src;
                        op_b = s2_src;
                    end else if (raw.ia == Z86_IA_LITERAL_S1 && !s2_const) begin
                        exp.address_counted = 1'b1;
                        op_imm_val = {23'd0, raw.immediate};
                        op_a = z86_imm_nz(raw.immediate != 9'd0);
                        op_b = s2_src;
                    end else begin
                        op_imm_val = (!s1_const || !s2_const) ? {18'd0, raw.ia, raw.immediate} : {23'd0, raw.immediate};
                        op_a = !s1_const ? s1_src : !s2_const ? s2_src : z86_imm_nz(raw.immediate != 9'd0);
                        op_b = (!s1_const || !s2_const) ? z86_imm_nz({raw.ia, raw.immediate} != 14'd0) : z86_imm0();
                    end
                end
                Z86_OP_FREADROM: begin
                    // FREADROM (030h): 512x86 FPROM619 constant read (static IA16 or dynamic src2 index).
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && s1_const &&
                        ((raw.ia == Z86_IA_LITERAL_S2 && s2_const) ||
                         (raw.ia == 5'd0 && !s2_const && raw.immediate == 9'd0));
                    exp.kind = U_FP_PIPE;
                    exp.op   = FP_PIPE_READROM;
                    exp.size = 2'd3;
                    op_a     = !s2_const ? s2_src : z86_imm0();
                    op_b     = z86_imm0();
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_MOVETOCREG, Z86_OP_MOVEFROMCREG: begin
                    // MOVETOCREG (031h) / MOVEFROMCREG (032h): fixed IA0E or dynamic IA06 CRBUS.
                    logic fixed_creg, dyn_creg, cmd_1ce, zero_1ca;
                    fixed_creg = raw.ia == Z86_IA_LITERAL_S1 && s1_const;
                    dyn_creg   = raw.ia == Z86_IA_ZERO_OFFSET && raw.immediate == 9'd0 && !s1_const;
                    cmd_1ce    = eff_opcode == Z86_OP_MOVETOCREG && fixed_creg && raw.immediate == CREG_1CE &&
                        d_sink && s2_const && raw.u2 == 9'h000;
                    zero_1ca   = eff_opcode == Z86_OP_MOVETOCREG && fixed_creg &&
                        (raw.immediate inside {CREG_FP_OPCODE_1CA, CREG_FP_DP_CMD_1CB}) &&
                        d_sink && s2_const;
                    fields_ok &= (fixed_creg || dyn_creg) && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && !d_sflags &&
                        raw.u2 inside {9'h000,9'h008,9'h020,9'h028} &&
                        (eff_opcode == Z86_OP_MOVETOCREG ? (!s2_const || cmd_1ce || zero_1ca) :
                            (!d_sink && !s2_aflags && !s2_sflags));
                    exp.kind = U_SYSTEM;
                    exp.op = eff_opcode == Z86_OP_MOVETOCREG ?
                        (cmd_1ce ? SYSTEM_COMMAND_CREG : SYSTEM_WRITE_CREG) : SYSTEM_READ_CREG;
                    if (fixed_creg) op_imm_val = {23'd0, raw.immediate};
                    if (eff_opcode == Z86_OP_MOVETOCREG) begin
                        op_a = (cmd_1ce || zero_1ca) ? z86_imm0() : s2_src;
                        op_b = fixed_creg ? z86_imm_nz(raw.immediate != 9'd0) : s1_src;
                    end else begin
                        op_a = fixed_creg ? z86_imm_nz(raw.immediate != 9'd0) : s1_src;
                        // E159: source2 orders low/high and repeated reads.
                        op_b = s2_const ? z86_imm0() : s2_src;
                    end
                end
                Z86_OP_WRSEGFLD, Z86_OP_MOVSEG, Z86_OP_SEGBUILD: begin
                    // WRSEGFLD (033h), MOVSEG (038h), SEGBUILD (03Ch).
                    fields_ok &= !d_sflags && raw.oa == 4'd0 && !raw.u1 &&
                        (raw.ia == Z86_IA_FIELD || raw.ia == 5'd0);
                    exp.kind = U_SEG;
                    exp.op = eff_opcode == Z86_OP_WRSEGFLD ? SEG_WRITE_SELECTOR :
                             eff_opcode == Z86_OP_SEGBUILD ? SEG_BUILD : SEG_MOVE;
                    exp.seg = encode_uop_seg(eff_lseg);
                    if (eff_opcode == Z86_OP_SEGBUILD) begin
                        op_a = s1_src;
                        op_b = s2_src;
                    end else begin
                        op_a = !s2_const ? s2_src : s1_src;
                        op_b = (!s2_const && !s1_const) ? s1_src : z86_imm0();
                    end
                    disp_val = {18'd0, 1'b1, eff_lseg, raw.immediate};
                end
                Z86_OP_SYNC_CS_BASE: begin
                    // SYNC_CS_BASE (034h, IA0E.102).
                    fields_ok &= !d_sflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 &&
                        raw.ia == Z86_IA_LITERAL_S1 && raw.immediate == 9'h102 && s1_const;
                    exp.kind = U_SEG;
                    exp.op = SEG_SYNC_CS_BASE;
                    exp.seg = encode_uop_seg(LSEG_CS);
                    op_a = !s2_const ? s2_src : z86_imm0();
                    op_b = z86_imm0();
                    disp_val = {18'd0, 1'b1, LSEG_CS, raw.immediate};
                end
                Z86_OP_FPOPCLASS, Z86_OP_FPLOOKUP: begin
                    // Legacy stepping-619 FPOPCLASS (035h) / FPLOOKUP (036h): gated behind ENABLE_LEGACY_619.
                    fields_ok &= ENABLE_LEGACY_619 && !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == Z86_IA_LITERAL_S2 && !s1_const && s2_const;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_LOOKUP;
                    exp.size = 2'd2;
                    op_a     = s1_src;
                    op_b     = z86_imm0();
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_RDSEGFLD: begin
                    // RDSEGFLD (03Ah).
                    fields_ok &= !d_sink && !d_sflags && raw.oa == 4'd0 &&
                        raw.ia == Z86_IA_FIELD && s2_const;
                    exp.kind = U_SEG;
                    exp.seg = encode_uop_seg(eff_lseg);
                    if (raw.immediate == 9'd0 && (eff_lseg inside {[4'd8:4'd13]}) && s1_const && !raw.u1) begin
                        exp.op = 5'd8 + (5'(eff_lseg) - 5'd8);
                        op_a = z86_imm0();
                        op_b = z86_imm0();
                    end else begin
                        exp.op = SEG_READ_FIELD;
                        op_a = s1_src;
                        op_b = z86_imm0();
                        disp_val = {18'd0, 1'b1, eff_lseg, raw.immediate};
                    end
                end
                Z86_OP_MISDECLP: begin
                    // MISDECLP.
                    fields_ok &= d_sink && s1_const && s2_const && raw.ia == Z86_IA_MS_LOOP &&
                        raw.immediate == 9'h001 && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 &&
                        (raw.u2 inside {9'd0, 9'h008, 9'h020});
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_MS_LOCAL;
                    op_a = z86_imm0();
                    op_b = z86_imm0();
                    seq_out.action = ACTION_LOOP;
                    loop_cmd_out = 2'd3;
                end
                Z86_OP_FPEXTRACT_FLAGS: begin
                    // FPEXTRACT.FLAGS (060h): extract 6-bit local flags from src1 packet.
                    fields_ok &= !d_sink && !d_sflags && !s1_const && !s1_aflags &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_MOV;
                    exp.op = MOV_FPEXTRACT_FLAGS;
                    exp.flags_local = 1'b1;
                    exp.required_flags = 6'h00;
                    op_a = s1_src;
                    op_b = z86_imm0();
                end
                Z86_OP_FPEXTRACT_EXP17: begin
                    // FPEXTRACT.EXP17 (061h, E06): extract 17-bit biased exponent from src1.
                    fields_ok &= !d_sink && !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_EXTRACT_EXP17;
                    exp.size = 2'd2;
                    op_a     = s1_src;
                    op_b     = z86_imm0();
                end
                Z86_OP_FPEXTRACT_DTYPE: begin
                    // FPEXTRACT.DTYPE (062h, E36): extract 4-bit M68[67:64] DTYPE from src1.
                    fields_ok &= !d_sink && !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op = FP_OP_EXTRACT_DTYPE;
                    exp.size = 2'd2;
                    op_a = s1_src;
                    op_b = z86_imm0();
                end
                Z86_OP_FPEXTRACT_SEM2, Z86_OP_FPEXTRACT_FRAC5, Z86_OP_FPEXTRACT_SEM4: begin
                    // FPEXTRACT.SEM2 (063h), FRAC5 (065h), SEM4 (066h).
                    fields_ok &= !d_sink && !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_EXTRACT_SUB;
                    exp.size = 2'd2;
                    op_a     = s1_src;
                    op_b     = z86_imm0();
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FPEXTRACT_SIGN: begin
                    // FPEXTRACT.SIGN (064h, E06): extract 1-bit sign from src1.
                    fields_ok &= !d_sink && !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_EXTRACT_SIGN;
                    exp.size = 2'd2;
                    op_a     = s1_src;
                    op_b     = z86_imm0();
                end
                Z86_OP_FXCH: begin
                    // FXCH (070h, US5852726 / E267): zero-data fRAT/RfRAT swap or IA00.0F4 sync.
                    logic env_reg;
                    fields_ok &= d_sink && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    env_reg = (raw.u2 == 9'h049 || raw.u2 == 9'h0c9);
                    exp.kind = U_FP;
                    exp.op = FP_OP_FXCH;
                    exp.size = 2'd3;
                    disp_val = {15'd0, env_reg, raw.u2[7:0], raw.immediate[7:0]};
                end
                Z86_OP_TRANSPORTUIP: begin
                    // TRANSPORTUIP (090h): link row supplied by decoder row coordinate, target in imm.
                    fields_ok &= !d_sink && !d_sflags && s1_const && raw.ia == Z86_IA_INST_S2 &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && (raw.u2 inside {9'd0, 9'h008, 9'h020});
                    exp.kind = U_MOV;
                    exp.op = MOV_TRANSPORTUIP;
                    op_imm_val = {18'd0, raw.src2[4:0], raw.immediate};
                    op_a = z86_imm_nz({raw.src2[4:0], raw.immediate} != 14'd0);
                    op_b = z86_imm0();
                end
                Z86_OP_FCENTER_FRAC4, Z86_OP_FCENTER_FRAC2, Z86_OP_FCENTER_FRAC5: begin
                    // FCENTER.FRAC4 (0A0h), FRAC2 (0A1h), FRAC5 (0A5h): negate sign & center fraction.
                    fields_ok &= !d_sink && !d_sflags && !s2_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_CENTER;
                    exp.size = 2'd3;
                    op_a     = z86_imm0();
                    op_b     = s2_src;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_CHECK_INST_BP: begin
                    // CHECK_INST_BP (0B0h, E271): probe CS:src1+src2 against enabled DR0..DR3 R/W=00b into CR_ALTDR6.
                    fields_ok &= d_sink && !raw.u1 && (raw.seg inside {4'd0, LSEG_CS}) &&
                        raw.ia == Z86_IA_ZERO_OFFSET && raw.immediate == 9'd0;
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_CHECK_INST_BP;
                    op_a = s2_src;
                    op_b = s1_src;
                end
                Z86_OP_WRMSLOOPCTRFBR: begin
                    // WRMSLOOPCTRFBR: src1 supplies CF|ZF local predicates, src2 supplies 32-bit count.
                    fields_ok &= d_sink && !s1_const && !s2_const && raw.ia == 5'd0 &&
                        raw.immediate == 9'd0 && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 &&
                        (raw.u2 inside {9'd0, 9'h008, 9'h020});
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_MS_COUNT;
                    exp.flags_local = 1'b1;
                    exp.required_flags = 6'h09;
                    seq_out.action = ACTION_LOOP;
                    loop_cmd_out = 2'd1;
                end
                Z86_OP_LOADUAR: begin
                    // LOADUAR (0D2h).
                    fields_ok &= d_sink && raw.oa == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0 &&
                        !raw.u1 && (raw.u2 inside {9'd0, 9'h008, 9'h020}) && s1_const;
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_LOADUAR;
                    op_a = s2_src;
                    op_b = z86_imm0();
                    uar_load_out = 1'b1;
                    uar_lane_out = raw.seg[1:0];
                end
                Z86_OP_FE_SYNC: begin
                    // FE_SYNC (0D4h): front-end redirect and decode-state resync at retirement.
                    fields_ok &= d_sink && s1_const && s2_const && raw.oa == 4'd0 &&
                        !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_FE_SYNC;
                    op_a = z86_imm0();
                    op_b = z86_imm0();
                end
                Z86_OP_SET_NEXT_IP: begin
                    // SET_NEXT_IP (0D8h): stage macro continuation EIP from src2 (optional ordering dep in src1).
                    fields_ok &= d_sink && !s2_const &&
                        !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_SET_NEXT_IP;
                    op_a = s2_src;
                    op_b = s1_const ? z86_imm0() : s1_src;
                end
                Z86_OP_MERGE: begin
                    // MERGE (0E0h): flag merge from src1 attached predicates or ArithFLAGS, data from src2.
                    fields_ok &= !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FLAG_MERGE;
                    exp.size = 2'd3;
                    if (d_aflags && raw.u2[8:5] == 4'd0)
                        exp.mask = u2_flags_profile(raw.u2[4:0]);
                    exp.flags_local = !s1_aflags;
                    exp.flags_read  = s1_aflags;
                    // Packet transport preserves partial validity. Only
                    // architectural publication requires those bits known.
                    exp.required_flags = s1_aflags ? 6'h3f : exp.mask;
                end
                Z86_OP_WUMERGE_SIGNEXP17, Z86_OP_WUMERGE_SIGN: begin
                    // WUMERGE.SIGNEXP17 (0E3h) and WUMERGE.SIGN (0E4h).
                    fields_ok &= !d_sink && !d_sflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind           = U_FP;
                    exp.op             = FP_OP_MERGE_SE;
                    exp.size           = 2'd3;
                    exp.flags_local    = !s1_const && !s1_aflags;
                    exp.required_flags = 6'h00;
                    op_a               = s1_src;
                    op_b               = s2_src;
                    disp_val           = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_BUS_SPECIAL, Z86_OP_CACHE_MAINT, Z86_OP_MOB_FENCE: begin
                    // BUS_SPECIAL (130h), CACHE_MAINT (131h), MOB_FENCE (134h).
                    fields_ok &= d_sink && !raw.u1 && (raw.seg inside {4'd0, 4'd1});
                    if (eff_opcode == Z86_OP_BUS_SPECIAL && raw.ia == Z86_IA_LITERAL_S2 && raw.immediate == 9'h002) begin
                        exp.kind = U_STOP;
                        op_a = z86_imm0();
                        op_b = z86_imm0();
                    end else if (eff_opcode == Z86_OP_CACHE_MAINT) begin
                        exp.kind = U_STA;
                        exp.op = 5'h18; // STA_CACHE_MAINT: ordered fence + DTLB maintenance command in op_a.
                        exp.cache_maint = 1'b1;
                        exp.address_enabled = 1'b0;
                        if (raw.ia == Z86_IA_FIELD) begin
                            op_imm_val = {23'd0, raw.immediate};
                            op_a = z86_imm_nz(raw.immediate != 9'd0);
                        end else begin
                            op_a = (!s2_const && !lit_used_s2) ? s2_src : z86_imm0();
                        end
                        op_b = z86_imm0();
                    end else begin
                        exp.kind = U_STA;
                        exp.op = 5'h10;
                        exp.address_enabled = 1'b0;
                        op_a = (!s2_const && !lit_used_s2) ? s2_src : z86_imm0();
                        op_b = z86_imm0();
                    end
                end
                Z86_OP_WUINSERT_FLAGS: begin
                    // WUINSERT.FLAGS (120h): x87 FCC/PE publication (U2 49..4D/50/59/C9..CD/D9) vs integer/packet local flags.
                    fields_ok &= !raw.u1 && raw.seg == 4'd0 && raw.oa == 4'd0;
                    if (raw.u2[7:0] inside {8'h49, 8'h4a, 8'h4b, 8'h4c, 8'h4d, 8'h50, 8'h59,
                                            8'hc9, 8'hca, 8'hcb, 8'hcc, 8'hcd, 8'hd9}) begin
                        logic [3:0] fcc_m;
                        logic       pub_pe, env_reg;
                        if (raw.u2[7:0] == 8'h50)
                            fcc_m = 4'b0000;
                        else case (raw.u2[3:0])
                            4'h9:    fcc_m = 4'b0010;
                            4'ha:    fcc_m = 4'b0100;
                            4'hb:    fcc_m = 4'b0110;
                            4'hc:    fcc_m = 4'b1101;
                            default: fcc_m = 4'b1111;
                        endcase
                        pub_pe   = (raw.u2[7:0] inside {8'h50, 8'h59, 8'hd9});
                        env_reg  = (raw.u2[7:0] inside {8'h49, 8'h4d, 8'h59, 8'hc9, 8'hcd, 8'hd9});
                        exp.kind = U_FP;
                        exp.op   = FP_OP_FCC_CLEAR;
                        exp.size = 2'd3;
                        exp.mask = {pub_pe, env_reg, fcc_m};
                    end else begin
                        exp.kind = U_MOV;
                        exp.op   = MOV_WUINSERT_FLAGS;
                        exp.size = 2'd3;
                        if (raw.u2[8:5] == 4'd0 && raw.u2[4:0] != 5'd0)
                            exp.mask = u2_flags_profile(raw.u2[4:0]);
                    end
                end
                Z86_OP_WUINSERT_EXP17, Z86_OP_WUINSERT_SIGN: begin
                    // WUINSERT.EXP17 (121h) and WUINSERT.SIGN (124h).
                    fields_ok &= !d_sink && !d_sflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_INSERT_SUB;
                    exp.size = 2'd3;
                    if (eff_opcode == Z86_OP_WUINSERT_EXP17 && raw.ia == 5'd0) begin
                        exp.flags_local    = !s1_const && !s1_aflags;
                        exp.required_flags = 6'h00;
                    end
                    op_a     = (eff_opcode == Z86_OP_WUINSERT_EXP17 && raw.ia == Z86_IA_LITERAL_S2) ? z86_imm0() : s1_src;
                    op_b     = (raw.ia == Z86_IA_LITERAL_S2) ? z86_imm0() : s2_src;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_WUINSERT_DTYPE: begin
                    // WUINSERT.DTYPE (122h, E36): replace 4-bit DTYPE on src1 packet, preserve local flags.
                    fields_ok &= !d_sink && !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op = FP_OP_INSERT_DTYPE;
                    exp.size = 2'd3;
                    exp.flags_local = 1'b1;
                    exp.required_flags = 6'h00;
                end
                Z86_OP_INTEXTRACT_HI32, Z86_OP_INTEXTRACT_HI16: begin
                    // INTEXTRACT.HI32 (160h) / INTEXTRACT.HI16 (161h): E11 extracts src1 while retaining optional src2 ordering.
                    fields_ok &= !d_sink && !d_sflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 &&
                        (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028}) && !(s1_const && s2_const);
                    exp.kind = U_MOV;
                    exp.op = eff_opcode[0] ? MOV_EXTRACT_HI16 : MOV_EXTRACT_HI32;
                    op_a = !s1_const ? s1_src : s2_src;
                    op_b = (!s1_const && !s2_const) ? s2_src : z86_imm0();
                end
                Z86_OP_INTEXTRACT_UP32: begin
                    // INTEXTRACT.UP32 (162h): extract upper 32 bits of 67-bit FP significand ({dtype[2:0], data[63:35]}).
                    fields_ok &= !d_sink && !d_sflags && !s1_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_EXTRACT_SUB;
                    exp.size = 2'd2;
                    op_a     = s1_src;
                    op_b     = z86_imm0();
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FLAG_EXTRACT: begin
                    // FLAG_EXTRACT (1C0h).
                    fields_ok &= !d_sink && !d_sflags && !raw.u1 && raw.seg == 4'd0 &&
                        (s1_aflags || s1_sflags);
                    if (s2_sflags)
                        fields_ok &= s1_aflags && (raw.u2 inside {9'h000,9'h011}) && raw.oa == 0 &&
                            raw.ia == 0 && raw.immediate == 0; // E78/E84 combined-image tuple.
                    exp.kind = U_MOV;
                    // E87 qualifies U2.00 only before a private SystemFlags
                    // write. The RRF owner supplies that explicit state guard.
                    exp.op = s2_sflags && raw.u2 == 0 ? MOV_FLAG_EXTRACT_PREWRITE : MOV_FLAG_EXTRACT;
                    exp.flags_read = 1'b1;
                    exp.required_flags = 6'h3f;
                    op_a = z86_imm0();
                    // E78: the native (ArithFLAGS,SystemFlags)/U2.11 tuple
                    // combines packet arithmetic flags with the system image.
                    op_imm_val = {31'd0, s1_sflags || s2_sflags};
                    op_b = z86_imm_nz(s1_sflags || s2_sflags);
                end
                Z86_OP_MOVEMERGEFLGS: begin
                    // E17: 00/21 transport all six predicates; 0F also
                    // publishes them. Literal/CROM src2 forms (e.g. 27ED #255,
                    // 221A/221C CROM_S2) merge src1 local flags onto src2 data.
                    fields_ok &= !d_sink && !d_sflags && !raw.u1 && raw.seg == 4'd0 && !s1_const &&
                        raw.oa == 4'd0 && !lit_used_s1 && !lit_used_disp &&
                        raw.u2 inside {9'h000, 9'h021, 9'h00f};
                    exp.kind = U_MOV;
                    exp.op = MOV_MOVEMERGEFLGS;
                    exp.size = 2'd3;
                    exp.flags_local = !s1_aflags;
                    exp.flags_read  = s1_aflags;
                    exp.mask = raw.u2 == 9'h00f ? 6'h3f : 6'h00;
                    exp.required_flags = s1_aflags ? 6'h3f : exp.mask;
                end
                Z86_OP_XLAT_SAHF, Z86_OP_XLAT_CMC: begin
                    // Authored XLAT-only 1-Cuop SAHF (1C2h, AP-526 D071) and CMC (1C3h, AP-526 D236).
                    fields_ok &= d_aflags && !raw.u1 && raw.seg == 4'd0 && raw.oa == 4'd0;
                    exp.kind = U_FLAG_BYTE;
                    exp.size = 2'd0;
                    if (eff_opcode == Z86_OP_XLAT_SAHF) begin
                        fields_ok &= s1_const && !s2_const && raw.u2 == 9'h00e;
                        exp.op = FLAG_BYTE_SET;
                        exp.mask = 6'h1f;
                        op_a = s2_src;
                        op_b = z86_imm0();
                    end else begin
                        fields_ok &= s1_aflags && s2_const && raw.u2 == 9'h009;
                        exp.op = FLAG_BYTE_XOR_CF;
                        exp.mask = 6'h01;
                        exp.flags_read = 1'b1;
                        exp.required_flags = 6'h01;
                        op_imm_val = 32'd1;
                        op_a = z86_imm_nz(1'b1);
                        op_b = z86_imm0();
                    end
                end
                Z86_OP_XLAT_X87_CHECK: begin
                    // Authored XLAT-only X87_CHECK(#0=NONWAIT, #1=WAITING, #2=FWAIT).
                    fields_ok &= d_sink && s1_const && s2_const && raw.ia == Z86_IA_LITERAL_S1 &&
                        raw.immediate <= 9'd2 && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.u2 == 9'd0;
                    exp.kind = U_FP;
                    exp.op = FP_OP_CHECK;
                    op_a = z86_imm0();
                    op_b = z86_imm0();
                    disp_val = {30'd0, raw.immediate[1:0]};
                end
                Z86_OP_XLAT_FXAM: begin
                    // Authored XLAT-only FXAM(ST0): examine ST0 occupancy/class/sign and publish C3,C2,C1,C0.
                    fields_ok &= d_sink && s1_const && !s2_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_EXAMINE;
                    exp.size = 2'd3;
                    op_a     = z86_imm0();
                    op_b     = s2_src;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_LOADMAR_FP, Z86_OP_LOADMAR: begin
                    // LOADMAR_FP (1C8h) / LOADMAR (1C9h): alias regeneration from CS:MACRO_IP.
                    fields_ok &= d_sink && s1_const && raw.oa == 4'd0 &&
                        !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_SYSTEM;
                    exp.op = SYSTEM_LOADMAR;
                    exp.mask = 6'h00;
                    op_a = s2_src;
                    op_b = z86_imm0();
                end
                Z86_OP_SYNC_SASZ: begin
                    // SYNC_SASZ (1CAh): refresh decoder SASZ from working SS.B.
                    fields_ok &= d_sink && s1_const && s2_const && raw.oa == 4'd0 &&
                        !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0 && raw.immediate == 9'd0;
                    exp.kind = U_SEG;
                    exp.op = SEG_SYNC_SASZ;
                    exp.seg = encode_uop_seg(LSEG_SS);
                    op_a = z86_imm0();
                    op_b = z86_imm0();
                    disp_val = {18'd0, 1'b1, LSEG_SS, 9'd0};
                end
                Z86_OP_PSELECT_VM_NO_VME, Z86_OP_PSELECT_VM86, Z86_OP_PSELECT_IOPL, Z86_OP_PSELECT_CPL0, Z86_OP_PSELECT_VME, Z86_OP_PSELECT_VIRTUAL_IF,
                Z86_OP_PSELECT_IO_BITMAP, Z86_OP_PSELECT_PM, Z86_OP_PSELECT_RM, Z86_OP_PSELECT_VIRQ_MODE: begin
                    // PSELECT_* (200h..20Ah).
                    fields_ok &= !d_sink && !d_sflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028});
                    exp.kind = U_SELECT;
                    exp.op = {1'b1, eff_opcode[3:0]};
                end
                Z86_OP_U_JMP, Z86_OP_U_JMP_NT, Z86_OP_U_JMP_NT_093: begin
                    // U_JMP (210h) / U_JMP_NT (250h / 093h): unconditional direct
                    // micro-jump resolved locally in Stage-15 MS via ACTION_GOTO.
                    fields_ok &= d_sink && s1_const && raw.ia == Z86_IA_INST_S2 &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_MICROBRANCH;
                    exp.op = BR_ALWAYS;
                    seq_out.action = ACTION_GOTO;
                    seq_out.target = {2'd0, raw.src2[4:0], raw.immediate};
                    op_imm_val = {16'd0, seq_out.target};
                    op_a = z86_imm0();
                    op_b = z86_imm_nz(seq_out.target != 16'd0);
                end
                Z86_OP_FMOV_CHK_SPEC: begin
                    // FMOV.CHK_SPEC (220h): check ST0 occupied & normal/zero, else FP assist.
                    fields_ok &= !d_sflags && !d_aflags && s1_const && !s2_const &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_CHK_SPEC;
                    exp.size = 2'd3;
                    op_a     = z86_imm0();
                    op_b     = s2_src;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FADD_MANT, Z86_OP_FSUB_MANT: begin
                    // FADD.MANT (221h) / FSUB.MANT (22Dh): 68-bit mantissa add/sub.
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_MANT_ADDSUB;
                    exp.size = 2'd3;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FCOMPARE_X87, Z86_OP_FCOMPARE: begin
                    // FCOMPARE.X87 (223h, FCOM/FUCOM/FTST) / FCOMPARE (22Fh, FCOMI/FUCOMI).
                    fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP_PIPE;
                    exp.op   = (eff_opcode == Z86_OP_FCOMPARE) ? FP_PIPE_CMP_EF : FP_PIPE_CMP_X87;
                    exp.size = 2'd3;
                    if (eff_opcode == Z86_OP_FCOMPARE && (raw.u2[7:0] inside {8'h0f, 8'h8f}))
                        exp.mask = 6'h3f;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FSQRT: begin
                    // FSQRT (225h): iterative 86-bit square root.
                    fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP_PIPE;
                    exp.op   = FP_PIPE_SQRT;
                    exp.size = 2'd3;
                    op_a     = !s1_const ? s1_src : s2_src;
                    op_b     = z86_imm0();
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FEXAMINE: begin
                    // FEXAMINE (226h): classify src2 packet into 4-bit C3..C0 local flags, data = a + b.
                    fields_ok &= !d_sflags && !d_aflags && !s2_const && raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_FP;
                    exp.op   = FP_OP_EXAMINE;
                    exp.size = 2'd3;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FNORM_SIGEXP: begin
                    // FNORM.SIGEXP (227h): 1-cycle normalize 68-bit significand and adjust EXP17.
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && !s2_const &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP_PIPE;
                    exp.op   = FP_PIPE_NORM_SIGEXP;
                    exp.size = 2'd3;
                    op_a     = z86_imm0();
                    op_b     = s2_src;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FREM_TRUNC: begin
                    // FREM.TRUNC (228h): partial remainder step (for msrom619 FPREM/FPREM1).
                    fields_ok &= !d_sflags && !d_aflags && raw.oa == 4'd0 && !raw.u1 &&
                        raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP_PIPE;
                    exp.op   = FP_PIPE_REM;
                    exp.size = 2'd3;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FSHR_EXP17_JAM, Z86_OP_FSHR_EXP17, Z86_OP_FSHL_EXP17: begin
                    // FSHR.EXP17.JAM (229h), FSHR.EXP17 (22Ah), FSHL.EXP17 (22Bh).
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && !s1_const &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP_PIPE;
                    exp.op   = FP_PIPE_SHIFT_EXP;
                    exp.size = 2'd3;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_FMUL_MANT36_PART: begin
                    // FMUL.MANT36.PART (22Ch): partial 36-bit signed Booth mantissa multiply (E248).
                    fields_ok &= !d_sink && !d_sflags && !d_aflags && !s1_const && !s2_const &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 && raw.ia == 5'd0;
                    exp.kind = U_FP_PIPE;
                    exp.op   = FP_PIPE_MUL_PART;
                    exp.size = 2'd3;
                    disp_val = z86_fp_pipe_disp(eff_opcode, raw.src2, raw.ia, raw.u2, raw.immediate);
                end
                Z86_OP_CMOV2_C, Z86_OP_CMOV2_NC, Z86_OP_CMOV2_Z, Z86_OP_CMOV2_NZ, Z86_OP_CMOV2_BE, Z86_OP_CMOV2_NBE, Z86_OP_CMOV2_P, Z86_OP_CMOV2_NP: begin
                    // CMOV2.* (262h..26Bh): 64-bit packet conditional select on src1 local predicate.
                    fields_ok &= !d_sink && !d_sflags && !s1_const && !s1_aflags &&
                        raw.oa == 4'd0 && !raw.u1 && raw.seg == 4'd0 &&
                        (raw.u2 inside {9'd0, 9'h008, 9'h020, 9'h028});
                    exp.kind = U_SELECT;
                    exp.size = 2'd3;
                    exp.op = {1'b0, eff_opcode[3:0]};
                    exp.flags_local = 1'b1;
                    exp.required_flags = z86_condition_flags(eff_opcode[3:0]);
                end
                Z86_OP_U_JMP_INDIR, Z86_OP_U_JMP_INDIR_N: begin
                    // U_JMP_INDIR (290h) / U_JMP_INDIR_N (2D0h): optional src1 ordering dependency (e.g. 2961 TMPA).
                    fields_ok &= d_sink && !s2_const && raw.oa == 4'd0 &&
                        raw.ia == 5'd0 && raw.immediate == 9'd0 && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_MICROBRANCH;
                    exp.op = BR_ABSOLUTE;
                    op_a = s2_src;
                    op_b = !s1_const ? s1_src : z86_imm0();
                    seq_out.action = ACTION_BRANCH;
                end
                Z86_OP_M_RET, Z86_OP_M_CALL_INDIR, Z86_OP_M_JMP_INDIR: begin
                    // M_RET (291h), M_CALL_INDIR (292h), M_JMP_INDIR (298h).
                    fields_ok &= d_sink && !s2_const && !raw.u1 && raw.seg == 4'd0;
                    exp.kind = U_BR;
                    exp.op = BR_ABSOLUTE;
                    // E52/E270: the source view owns width. A temporary
                    // target retains32 bits even under a66 macro prefix.
                    exp.size = 2'd2;
                    op_imm_val = aliases.cs_base;
                    op_a = z86_imm_nz(aliases.cs_base != 32'd0);
                    op_b = s2_src;
                end
                default: begin
                    if ((eff_opcode & Z86_OP_MASK_COND) == Z86_OP_BASE_SETCC) begin
                        // SETCC (180h..18Fh).
                        fields_ok &= !d_sink && !d_sflags && !s1_const && !raw.u1 && raw.seg == 4'd0;
                        exp.kind = U_SET;
                        exp.size = 2'd0;
                        exp.op = {1'b0, eff_opcode[3:0]};
                        exp.flags_local = !s1_aflags;
                        exp.flags_read  = s1_aflags;
                        exp.required_flags = z86_condition_flags(eff_opcode[3:0]);
                    end else if ((eff_opcode & Z86_OP_MASK_COND) == Z86_OP_BASE_CMOV) begin
                        // CMOV (240h..24Fh).
                        fields_ok &= (!d_sink || d_sflags) && !s1_const && !raw.u1 && raw.seg == 4'd0;
                        if (d_sflags) begin
                            exp.kind = U_FLAGS;
                            exp.op = FLAGS_CMOV_SYS;
                            exp.seg = eff_opcode[3:0];
                        end else begin
                            exp.kind = U_SELECT;
                            exp.op = {1'b0, eff_opcode[3:0]};
                        end
                        exp.flags_local = !s1_aflags;
                        exp.flags_read  = s1_aflags;
                        exp.required_flags = z86_condition_flags(eff_opcode[3:0]);
                    end else if ((eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_U_JCC_T, Z86_OP_BASE_U_JCC_N}) begin
                        // Direct conditional microbranches: U_JCC_T_* (310h..31Fh) / U_JCC_N_* (350h..35Fh).
                        // E158: unbound CONST src1 supplies clear C/P/Z/S/O local predicates (never architectural EFLAGS).
                        fields_ok &= !d_sflags && raw.ia == Z86_IA_INST_S2 &&
                            !raw.u1 && raw.seg == 4'd0;
                        exp.kind = U_MICROBRANCH;
                        exp.op = {1'b0, eff_opcode[3:0]};
                        exp.high8 = 1'b1;
                        exp.flags_local = !s1_aflags;
                        exp.flags_read  = s1_aflags;
                        exp.required_flags = z86_condition_flags(eff_opcode[3:0]);
                        seq_out.action = ACTION_BRANCH;
                        seq_out.target = {2'd0, raw.src2[4:0], raw.immediate};
                        op_imm_val = {16'd0, seq_out.target};
                        op_b = z86_imm_nz(seq_out.target != 16'd0);
                    end else if ((eff_opcode & Z86_OP_MASK_COND) == Z86_OP_BASE_U_JCC_INDIR_T) begin
                        // Indirect conditional microbranches: U_JCC_INDIR_T_* (390h..39Fh).
                        fields_ok &= d_sink && !s1_const && !s2_const && raw.ia == 5'd0 &&
                            raw.immediate == 9'd0 && !raw.u1 && raw.seg == 4'd0;
                        exp.kind = U_MICROBRANCH;
                        exp.op = {1'b0, eff_opcode[3:0]};
                        exp.high8 = 1'b1;
                        exp.flags_local = !s1_aflags;
                        exp.flags_read  = s1_aflags;
                        exp.required_flags = z86_condition_flags(eff_opcode[3:0]);
                        op_a = s1_src;
                        op_b = s2_src;
                        seq_out.action = ACTION_BRANCH;
                    end else if ((eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_M_JMP_REL, Z86_OP_BASE_M_JCC_REL}) begin
                        // Macro relative Jcc / JMP rel.
                        logic [31:0] rel_target32;
                        fields_ok &= d_sink && !raw.u1 && raw.seg == 4'd0;
                        exp.kind = U_BR;
                        exp.op = (eff_opcode & Z86_OP_MASK_COND) == Z86_OP_BASE_M_JMP_REL ? BR_ALWAYS : {1'b0, eff_opcode[3:0]};
                        if (exp.op != BR_ALWAYS) begin
                            fields_ok &= !s1_const;
                            exp.flags_local = !s1_aflags;
                            exp.flags_read  = s1_aflags;
                            exp.required_flags = z86_condition_flags(eff_opcode[3:0]);
                        end
                        rel_target32 = op_size == 2'd1 ? {16'd0, s2_imm_val[15:0]} : s2_imm_val;
                        op_imm_val = rel_target32;
                        if (exp.flags_local) begin
                            op_a = s1_src;
                            op_b = z86_imm_nz(rel_target32 != 32'd0);
                        end else begin
                            op_a = z86_imm_nz(rel_target32 != 32'd0);
                            op_b = z86_imm0();
                        end
                    end else begin
                        fields_ok = 1'b0;
                    end
                end
            endcase
        end

        // Unused CONST source must not leave an unconsumed non-zero immediate.
        if (lit_used_s1 && !s1_const) fields_ok = 1'b0;
        if (lit_used_s2 && !s2_const && !(eff_opcode inside {Z86_OP_MISJMP, Z86_OP_TRANSPORTUIP, Z86_OP_U_JMP_NT_093, Z86_OP_U_JMP, Z86_OP_U_JMP_NT} ||
            (eff_opcode & Z86_OP_MASK_COND) inside {Z86_OP_BASE_U_JCC_T, Z86_OP_BASE_U_JCC_N}))
            fields_ok = 1'b0;
        if (lit_used_disp && eff_opcode < Z86_OP_NS_MEM && exp.kind != U_SEG) fields_ok = 1'b0;

        // Pack SIMM / Duop immediate channel from narrow 10-bit operands and single 32-bit op_imm_val.
`ifndef SYNTHESIS
        ctx_ok &= (op_imm_val == 32'd0 || disp_val == 32'd0 || op_imm_val == disp_val ||
                   !((op_a.imm && op_a.payload) || (op_b.imm && op_b.payload)));
`endif

        exp.a = '{op_a.imm,
            op_a.imm ? (op_a.payload ? LITERAL_PAYLOAD : LITERAL_ZERO) : {2'd0, op_a.reg_id},
            op_a.size, op_a.high8};
        exp.b = '{op_b.imm,
            op_b.imm ? (op_b.payload ? LITERAL_PAYLOAD : LITERAL_ZERO) : {2'd0, op_b.reg_id},
            op_b.size, op_b.high8};
        exp.displacement_payload = disp_val != 32'd0;
        exp.immediate = lit_rom ? {23'd0, lit_idx} :
            ((((op_a.imm && op_a.payload) || (op_b.imm && op_b.payload)) ? op_imm_val : 32'd0) | disp_val);
        exp.immediate_rom = lit_rom;

        seq_ok = !simple_only || (seq_out.action == ACTION_END && !uar_load_out &&
            !(raw.src1 inside {8'hf0, 8'hf1, 8'hf2}) &&
            !(raw.src2 inside {8'hf0, 8'hf1, 8'hf2}) &&
            !(raw.dest inside {8'hf0, 8'hf1, 8'hf2}));

        supported_out = check_fields ?
            (fields_ok && ctx_ok && exp.kind != U_BAD && seq_ok && !row_error) :
            (ctx_ok && !row_error);
        packet_out.u = exp;
        packet_out.flow = {2'd0, raw.flow[1] || row_last, raw.flow[0] || row_first};
    endfunction

    // Stage 16: fast runtime alias expansion consuming pure-word-content
    // cuop_predecode_t from BRAM. Replaces the 168-opcode combinational family
    // decoder on lanes 0..2 and simple_decoder; dynamic 400h/OA_OP|OA_DSZ is
    // handled directly in the !pre.valid branch.

    function automatic void cuop_expand_native(
        input  logic [71:0]       word,
        input  bit                simple_only,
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
        cuop_expand_native_cfg(word, simple_only, 1'b0, 1'b1, aliases, micro_aliases,
            row_error, row_first, row_last, row_continue,
            fields_ok, supported_out, packet_out, seq_out,
            loop_cmd_out, uar_load_out, uar_lane_out, uar_donor_out);
    endfunction


endpackage
