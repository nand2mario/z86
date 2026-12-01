// Port-0 x87 Floating-Point Execution Unit (Single-Cycle Control, Packet, Classify & Lookup):
// Shen & Lipasti §7.4.1 / Fig. 7.14 (Port-0 FP execution); US5574942 Figs. 3-5
// (hybrid execution routing & result payloads); E06, E36, E170, E173-E176, E211, E235, E267.
//
// Executes `kind == U_FP` operations on Port 0 with full 86-bit internal FP
// packets (`{fp_hi, data}`): M1 control/transport, plus M3 packet field extract/insert/merge,
// FPORDATATYPE, FCALCTW, FPOPCLASS, FPLOOKUP, FCENTER, FANDNOT, FADD/FSUB.MANT, FPREP.SINT,
// FEXAMINE/FXAM, and FMOV.CHK_SPEC.
module execute_fp
    import z86_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter bit ENABLE_LEGACY_619 = 1'b0
) (
    input  execution_payload_t payload,
    input  logic [31:0]        cr0,
    input  logic [15:0]        fsw,
    input  logic [15:0]        fcw,
    output writeback_t         candidate,
    output logic               supported
);
    // Named 619 FP datatype class bits (fp_datatype8) and FPLOOKUP table IDs.
    localparam logic [7:0] FP_DT_NORMAL       = 8'h00,
                           FP_DT_QNAN         = 8'h01,
                           FP_DT_SNAN         = 8'h03,
                           FP_DT_ZERO         = 8'h04,
                           FP_DT_INF          = 8'h10,
                           FP_DT_DENORM       = 8'h20,
                           FP_DT_PDENORM      = 8'h60,
                           FP_DT_SIGN_MASK    = 8'h7f,
                           FP_DT_SPECIAL_MASK = 8'h7b;
    localparam logic [3:0] FP_TBL_ASSIST      = 4'd0,
                           FP_TBL_FOP_ENTRY   = 4'd1,
                           FP_TBL_FPATAN      = 4'd6,
                           FP_TBL_FSCALE      = 4'd10;

    // 33: combinational Port-0 x87 single-cycle execution.
    always_comb begin : fp_m1_execute
        execute_t u;
        logic [63:0] a, b, v;
        fp_hi22_t a_fp, b_fp, v_fp;
        logic [7:0] eventcode, dt_a, dt_b, dt_b_abs;
        logic [2:0] spec_top;
        logic [15:0] merged_sw, and_sw;
        logic fsw_es;
        logic [31:0] disp;

        u = payload.u;
        a = payload.a;
        b = payload.b;
        a_fp = payload.a_fp;
        b_fp = payload.b_fp;
        disp = u.address.displacement;
        v = 64'd0;
        v_fp = '0;
        eventcode = FAULT_NONE;
        supported = 1'b1;
        fsw_es = fsw[7];
        spec_top = disp[2:0];
        merged_sw = 16'd0;
        and_sw = 16'd0;
        // Share 2 top-level datatype classifiers across CALCTW / ORDATATYPE / EXAMINE / CHK_SPEC.
        dt_a = fp_datatype8(a, a_fp);
        dt_b = fp_datatype8(b, b_fp);
        dt_b_abs = dt_b & FP_DT_SIGN_MASK;

        candidate = '0;
        candidate.tag = payload.tag;
        candidate.local_flags = '{value: 6'd0, valid: 6'h3f};

        case (u.op)
            FP_OP_MOV: begin
                // E176: 86-bit FMOV transport copies source B (data + fp_hi) with zero local flags.
                v    = b;
                v_fp = b_fp;
            end
            FP_OP_MERGE: begin
                // E170: FMERGE(FCC, FSW) combines FSW[15], FCC={C3,C2,C1,C0}, speculative TOP, FSW[7:0].
                // When disp[3]==1, Source A carries FCOMPARE.X87's {suppress, exc[6:0], fcc[3:0]}
                // bypassed from ROB while all older ops have retired into live architectural `fsw`.
                if (disp[3]) begin
                    logic [6:0] merged_exc;
                    logic       merged_es;
                    logic [3:0] merged_fcc;
                    merged_exc = fsw[6:0] | a[10:4];
                    merged_es  = fsw[7] | (|(merged_exc[5:0] & ~fcw[5:0]));
                    merged_fcc = a[11] ? {fsw[14], fsw[10:8]} : a[3:0];
                    merged_sw  = {fsw[15] | merged_es, merged_fcc[3], spec_top, merged_fcc[2:0], merged_es, merged_exc};
                end else begin
                    merged_sw = {b[15], a[3], spec_top, a[2], a[1], a[0], b[7:0]};
                end
                v = {48'd0, merged_sw};
            end
            FP_OP_FXCH: begin
                // US5852726 / E267: pointer swap occurred in fRAT at Stage 21; retires in order.
                v = 64'd0;
            end
            FP_OP_XORS: begin
                // E176: FXORS copies source A payload/exp/dtype and XORs sign bits (FABS/FCHS).
                v = a;
                v_fp = '{sign: a_fp.sign ^ b_fp.sign, exp17: a_fp.exp17, dtype: a_fp.dtype};
            end
            FP_OP_CHECK: begin
                // Authored x87 device/error gate: 0=NONWAIT, 1=WAITING, 2=FWAIT.
                case (disp[1:0])
                    2'd0: begin // X87_NONWAIT: EM || TS -> #NM
                        if (cr0[2] || cr0[3]) eventcode = FAULT_NM;
                    end
                    2'd1: begin // X87_WAITING: EM || TS -> #NM; else ES && NE -> #MF
                        if (cr0[2] || cr0[3]) eventcode = FAULT_NM;
                        else if (fsw_es && cr0[5]) eventcode = FAULT_MF;
                    end
                    2'd2: begin // X87_FWAIT: MP && TS -> #NM; else ES && NE -> #MF
                        if (cr0[1] && cr0[3]) eventcode = FAULT_NM;
                        else if (fsw_es && cr0[5]) eventcode = FAULT_MF;
                    end
                    default: supported = 1'b0;
                endcase
            end
            FP_OP_FSW_AND: begin
                // E173 FNCLEX (u.mask[0]=0: AND) and 363D/0EB6/114E (u.mask[0]=1: OR) on low FSW byte.
                if (u.mask[0]) begin
                    logic [15:0] or_sw;
                    logic es_n;
                    or_sw = {fsw[15:8], a[7:0] | b[7:0]};
                    es_n  = |(or_sw[5:0] & ~fcw[5:0]);
                    or_sw[7]  = es_n;
                    or_sw[15] = es_n;
                    v = {48'd0, or_sw};
                end else begin
                    and_sw = {fsw[15:8], a[7:0] & b[7:0]};
                    and_sw[15] = and_sw[7];
                    v = {48'd0, and_sw};
                end
            end
            FP_OP_FSW_WRITE: begin
                // E175 24BC: FSW := MOVE.DSZ16(src); normalizes ES/B against FCW masks.
                logic es_n;
                es_n = |(b[5:0] & ~fcw[5:0]);
                v = {48'd0, es_n, b[14:8], es_n, b[6:0]};
            end
            FP_OP_FCC_CLEAR: begin
                // 120h WUINSERT.FLAGS(a, b, FLAGS_X87_*): copy 86-bit packet a, attach local flags b[5:0],
                // publish selected FCC bits (u.mask[3:0]) and optional PE (u.mask[5] && b[4]).
                logic [3:0] fcc_m;
                fcc_m = (u.mask[3:0] == 4'd0 && !u.mask[5]) ? 4'b1111 : u.mask[3:0];
                v     = a;
                v_fp  = a_fp;
                candidate.local_flags  = '{value: b[5:0], valid: 6'h3f};
                candidate.flags[14:11] = fcc_m;
                candidate.flags[10:7]  = b[3:0];
                if (u.mask[5] && b[4]) begin
                    candidate.flags[15] = 1'b1;
                    candidate.flags[5]  = 1'b1;
                end
            end
            FP_OP_FIP_WRITE: begin
                // E175 24B5: FP_IP_STATE := WUCONCAT.DSZ32(hi, lo).
                v = {a[31:0], b[31:0]};
            end
            FP_OP_SET_DP: begin
                // E211/E219: SET_FP_DP captures 32-bit linear data address.
                v = {32'd0, a[31:0]};
            end
            FP_OP_EXTRACT_DTYPE: begin
                // E36 062h: result.low32 = src1.DTYPE[3:0].
                v = {60'd0, a_fp.dtype};
            end
            FP_OP_INSERT_DTYPE: begin
                // E36 122h: replace DTYPE[3:0] with src2[3:0], preserve src1 local flags.
                v = a;
                v_fp = '{sign: a_fp.sign, exp17: a_fp.exp17, dtype: b[3:0]};
                candidate.local_flags = '{value: payload.flags[5:0], valid: payload.flags_valid};
            end
            FP_OP_EXTRACT_EXP17: begin
                // E06 061h: extract 17-bit biased exponent.
                v = {47'd0, a_fp.exp17};
            end
            FP_OP_EXTRACT_SIGN: begin
                // E06 064h: extract 1-bit sign.
                v = {63'd0, a_fp.sign};
            end
            FP_OP_TOP_RESET: begin
                // E175 24BD: TOP reset completion.
                v = 64'd0;
            end
            FP_OP_CALCTW: begin
                // 025h FCALCTW(valid_bit, src2): 2-bit x87 tag shifted << 8 (fp_classification.c:65-94).
                logic [1:0] tag2;
                if (!a[0]) begin
                    tag2 = 2'd3; // Empty
                end else begin
                    if (dt_b_abs == FP_DT_NORMAL)    tag2 = 2'd0; // Normal
                    else if (dt_b_abs == FP_DT_ZERO) tag2 = 2'd1; // Zero
                    else                             tag2 = 2'd2; // Special (NaN/Inf/Denorm/Unsupported)
                end
                v = {54'd0, tag2, 8'd0};
            end
            FP_OP_ANDNOT: begin
                // 028h FANDNOT(a, b): bitwise M67 = a.M67 & ~b.M67, preserve a.exp17 & a.sign.
                logic [66:0] res67;
                res67 = {a_fp.dtype[2:0], a} & ~{b_fp.dtype[2:0], b};
                v     = res67[63:0];
                v_fp  = '{sign: a_fp.sign, exp17: a_fp.exp17, dtype: {1'b0, res67[66:64]}};
            end
            FP_OP_ORDATATYPE: begin
                // 029h FPORDATATYPE(a, b): 10-bit OR of class masks + bit9 special/m0 indicator.
                logic bit9;
                bit9 = !a[0] || ((dt_b & FP_DT_SPECIAL_MASK) != 8'd0);
                v    = {54'd0, bit9, 1'b0, (dt_a | dt_b)};
            end
            FP_OP_LOOKUP: begin
                if (ENABLE_LEGACY_619) begin
                // 035h FPOPCLASS (disp[24]=1) and 036h FPLOOKUP (disp[24]=0, table in disp[3:0]).
                logic [31:0] key32;
                logic [10:0] k11;
                logic hit;
                logic [15:0] res16;
                key32 = a[31:0];
                k11   = a[10:0] & 11'h77f;
                hit   = 1'b1;
                res16 = 16'd0;
                if (disp[24]) begin
                    // 035h FPOPCLASS(fop11, #1) operand-class check.
                    if (disp[3:0] != 4'd1) begin
                        hit = 1'b0;
                    end else if (!k11[6] && ((k11 & 11'h778) inside {11'h310, 11'h710})) begin
                        res16 = 16'h0020;
                    end else if (!k11[6] && ((k11 & 11'h778) inside {11'h318, 11'h718, 11'h730, 11'h738})) begin
                        res16 = 16'h0028;
                    end else begin
                        case (k11)
                            11'h000: res16 = 16'h4600;
                            11'h100: res16 = 16'h0480;
                            11'h110: res16 = 16'h0406;
                            11'h118: res16 = 16'h040e;
                            11'h300, 11'h328, 11'h35f, 11'h550, 11'h700, 11'h720, 11'h728, 11'h77f: res16 = 16'h0000;
                            11'h338: res16 = 16'h0002;
                            11'h518: res16 = 16'h000a;
                            11'h558, 11'h757: res16 = 16'h0008;
                            11'h600: res16 = 16'h0200;
                            default: hit = 1'b0;
                        endcase
                    end
                end else begin
                    // 036h FPLOOKUP(key, #table).
                    case (disp[3:0])
                        FP_TBL_ASSIST: begin
                            case (key32)
                                32'h0000_0c40, 32'h8000_0c40, 32'h0000_0c41, 32'h0000_0c43,
                                32'h0000_0c44, 32'h0000_0c48, 32'h0000_0c50, 32'h0000_0c60: res16 = 16'h0e0d;
                                32'h0000_0c00, 32'h0000_0c04, 32'h8000_0c04:               res16 = 16'h0eff;
                                32'h0000_0c80, 32'h0000_0c84:                              res16 = 16'h0cfa;
                                32'h0000_0d00, 32'h0000_0d04:                              res16 = 16'h0ecd;
                                32'h0000_0400, 32'h0000_0404:                              res16 = 16'h1fff;
                                32'h0000_0440, 32'h0000_0444:                              res16 = 16'h1f8f;
                                32'h0000_0480, 32'h0000_0484:                              res16 = 16'h1dfa;
                                32'h0000_0500:                                             res16 = 16'h1fcf;
                                32'h0000_0600:                                             res16 = 16'h1daf;
                                32'h0000_0800, 32'h0000_0804, 32'h0000_0840, 32'h0000_0844: res16 = 16'h1971;
                                32'h0000_0000, 32'h0000_0004, 32'h0000_0010, 32'h0000_0020,
                                32'h0000_0040, 32'h0000_0044, 32'h0000_0080, 32'h0000_0100,
                                32'h0000_0200:                                             res16 = 16'h1582;
                                default: begin
                                    if (key32[31:6] == 26'h000_0038)                       res16 = 16'h0c2d; // 0e00..0e3f (#IS empty stack)
                                    else                                                   hit = 1'b0;
                                end
                            endcase
                        end
                        FP_TBL_FOP_ENTRY: begin
                            if (!k11[6] && ((k11 & 11'h778) inside {11'h710, 11'h718}))      res16 = 16'h0c81;
                            else if (!k11[6] && ((k11 & 11'h778) inside {11'h310, 11'h318})) res16 = 16'h0c8e;
                            else if (!k11[6] && ((k11 & 11'h778) == 11'h730))                res16 = 16'h12a1;
                            else if (!k11[6] && ((k11 & 11'h778) == 11'h738))                res16 = 16'h12ad;
                            else begin
                                case (k11)
                                    11'h000, 11'h35f, 11'h600, 11'h77f:              res16 = 16'h0000;
                                    11'h100, 11'h300, 11'h328, 11'h700, 11'h720, 11'h728: res16 = 16'h11a5;
                                    11'h110, 11'h118:                                res16 = 16'h0f0c;
                                    11'h338:                                         res16 = 16'h124d;
                                    11'h518:                                         res16 = 16'h1100;
                                    11'h550, 11'h558, 11'h757:                       res16 = 16'h115d;
                                    default: hit = 1'b0;
                                endcase
                            end
                        end
                        FP_TBL_FPATAN: begin
                            // 14B8 FPATAN zero/inf dispatch: key = {y.inf, x.inf, y.zero, x.zero}.
                            case (key32[3:0])
                                4'h1, 4'h8, 4'h9:       res16 = 16'h16b1; // +-pi/2
                                4'h2, 4'h3, 4'h4, 4'h6: res16 = 16'h128a; // +-0 (x>=0) / +-pi (x<0)
                                4'hc:                   res16 = 16'h1256; // +-pi/4 (x>=0) / +-3pi/4 (x<0)
                                default:                hit = 1'b0;
                            endcase
                        end
                        FP_TBL_FSCALE: begin
                            case (key32)
                                32'h0000_0002, 32'h0000_0012: res16 = 16'h169e;
                                default: hit = 1'b0;
                            endcase
                        end
                        default: hit = 1'b0;
                    endcase
                end
                v = {48'd0, res16};
                if (!hit) eventcode = FAULT_UNSUPPORTED;
                end else begin
                    supported = 1'b0;
                    eventcode = FAULT_UNSUPPORTED;
                end
            end
            FP_OP_EXTRACT_SUB: begin
                // 063h SEM2 (0), 065h FRAC5 (1), 066h SEM4 (2), 162h INTEXTRACT.UP32 (3).
                case (disp[19:18])
                    2'd0: v = {60'd0, a_fp.sign, a_fp.exp17[0], a_fp.dtype[1:0]};
                    2'd1: v = {59'd0, a_fp.dtype[1:0], a[63:61]};
                    2'd2: v = {58'd0, a_fp.sign, a_fp.exp17[0], a_fp.dtype[1:0], a[63:62]};
                    2'd3: v = {32'd0, a_fp.dtype[2:0], a[63:35]};
                endcase
            end
            FP_OP_CENTER: begin
                // 0A0h FRAC4 (0), 0A1h FRAC2 (1), 0A5h FRAC5 (2): negate sign, mask frac & set midpoint bit.
                v_fp = '{sign: ~b_fp.sign, exp17: b_fp.exp17, dtype: {1'b0, b_fp.dtype[2:0]}};
                case (disp[19:18])
                    2'd0:    v = {b[63:62], 1'b1, 61'd0};
                    2'd1:    v = {1'b1, 63'd0};
                    default: v = {b[63:61], 1'b1, 60'd0};
                endcase
            end
            FP_OP_MERGE_SE: begin
                // 0E3h WUMERGE.SIGNEXP17 (disp[18]=0) and 0E4h WUMERGE.SIGN (disp[18]=1).
                if (!disp[18]) begin
                    logic [14:0] e15;
                    logic [16:0] e17;
                    e15  = a[14:0];
                    e17  = (e15 == 15'd0) ? 17'd0 : (e15 == 15'h7fff) ? 17'h1ffff : ({2'b00, e15} + 17'h0c000);
                    v    = {b[60:0], 3'b000};
                    v_fp = '{sign: a[15], exp17: e17, dtype: {1'b0, b[63:61]}};
                    candidate.local_flags = '{value: payload.flags[5:0] & 6'h3d, valid: payload.flags_valid};
                end else begin
                    v    = b;
                    v_fp = '{sign: a_fp.sign, exp17: b_fp.exp17, dtype: b_fp.dtype};
                    candidate.local_flags = '{value: payload.flags[5:0], valid: payload.flags_valid};
                end
            end
            FP_OP_INSERT_SUB: begin
                // 121h WUINSERT.EXP17 (Form A reg: 0, Form B imm: 1) and 124h WUINSERT.SIGN (reg: 2, imm: 3).
                case (disp[19:18])
                    2'd0: begin
                        v    = a;
                        v_fp = '{sign: a_fp.sign, exp17: b[16:0], dtype: a_fp.dtype};
                        candidate.local_flags = '{value: payload.flags[5:0], valid: payload.flags_valid};
                    end
                    2'd1: begin
                        v    = 64'd0;
                        v_fp = '{sign: 1'b0, exp17: {{8{disp[8]}}, disp[8:0]}, dtype: 4'd0};
                    end
                    2'd2: begin
                        v    = a;
                        v_fp = '{sign: b[0], exp17: a_fp.exp17, dtype: a_fp.dtype};
                    end
                    default: begin
                        v    = a;
                        v_fp = '{sign: disp[0], exp17: a_fp.exp17, dtype: a_fp.dtype};
                    end
                endcase
            end
            FP_OP_MANT_ADDSUB: begin
                // 221h FADD.MANT (disp[18]=0) and 22Dh FSUB.MANT (disp[18]=1): 68-bit mantissa +/-.
                logic [67:0] ma68, mb68, res68;
                ma68  = {a_fp.dtype, a};
                mb68  = {b_fp.dtype, b};
                res68 = disp[18] ? (ma68 - mb68) : (ma68 + mb68);
                v     = res68[63:0];
                v_fp  = '{sign: a_fp.sign, exp17: (res68 != 68'd0) ? a_fp.exp17 : 17'd0, dtype: res68[67:64]};
                if (disp[18])
                    candidate.local_flags = '{value: (ma68 < mb68) ? 6'h01 : 6'h00, valid: 6'h3f};
            end
            FP_OP_PREP_SINT: begin
                // 56Dh/66Dh/76Dh FPREP.SINT16/32/64 (width in disp[19:18]): sign-extend to 68-bit M68.
                logic s;
                case (disp[19:18])
                    2'd0:    begin s = b[15]; v = {{48{s}}, b[15:0]}; end
                    2'd1:    begin s = b[31]; v = {{32{s}}, b[31:0]}; end
                    default: begin s = b[63]; v = b; end
                endcase
                v_fp = '{sign: s, exp17: 17'd0, dtype: {4{s}}};
            end
            FP_OP_EXAMINE: begin
                // 226h FEXAMINE (disp[18]=0) and FXAM (disp[18]=1, st0_empty in disp[3]).
                logic [3:0] code4;
                if (disp[18] && disp[3]) begin
                    code4 = 4'b1001 | {2'b00, b_fp.sign, 1'b0}; // Empty (C3=1, C0=1, C1=sign)
                end else begin
                    case (dt_b_abs)
                        FP_DT_ZERO:                 code4 = 4'b1000; // Zero
                        FP_DT_NORMAL:               code4 = 4'b0100; // Normal
                        FP_DT_INF:                  code4 = 4'b0101; // Infinity
                        FP_DT_QNAN, FP_DT_SNAN:     code4 = 4'b0001; // NaN
                        FP_DT_DENORM, FP_DT_PDENORM:code4 = 4'b1100; // Denormal / Pseudo-denormal
                        default:                    code4 = 4'b0000; // Unsupported
                    endcase
                    code4 = code4 | {2'b00, b_fp.sign, 1'b0};
                end
                v = disp[18] ? {60'd0, code4} : (a + b);
                candidate.local_flags = '{value: {2'b00, code4}, valid: 6'h3f};
                if (disp[18] || disp[19]) begin
                    candidate.flags[14:11] = 4'b1111;
                    candidate.flags[10:7]  = code4;
                end
            end
            FP_OP_CHK_SPEC: begin
                // 220h FMOV.CHK_SPEC(ST0): copy normal/zero occupied ST0, else FP assist.
                if (disp[3]) begin
                    // Stack underflow (#IS) assist.
                    eventcode = FAULT_FP_ASSIST;
                    candidate.flags[16:0] = 17'h00e00;
                end else if (dt_b_abs == FP_DT_NORMAL || dt_b_abs == FP_DT_ZERO) begin
                    v    = b;
                    v_fp = b_fp;
                end else begin
                    // Special operand assist (NaN/Inf/denorm/unnorm).
                    eventcode = FAULT_FP_ASSIST;
                    candidate.flags[16:0] = 17'h00c00;
                    v    = b;
                    v_fp = b_fp;
                end
            end
            default: supported = 1'b0;
        endcase

        candidate.data  = v;
        candidate.fp_hi = v_fp;
        candidate.fault = eventcode;
    end
endmodule
