// Shared 86-bit Internal x87 Floating-Point Package:
// Shen & Lipasti §7.4.1; US5574942 Figs. 3-5; US6282554; IA-32 Vol. 1 §§4.8-4.9, 8.1-8.5.
//
// Provides pure combinational 86-bit packet classification, 68-bit leading-zero count,
// IEEE-754/x87 rounding & packing (24/53/64/67-bit, RN/RD/RU/RZ, masked & unmasked #O/#U),
// IEEE binary32/binary64 load unpackers (FLD.REAL32/64) and store packers (FSTD.REAL32/64).
package z86_fp_pkg;
    import z86_pkg::*;

    // FSW sticky exception bit indices (FSW[6:0] = {SF, PE, UE, OE, ZE, DE, IE}).
    localparam int FP_EXC_IE = 0;
    localparam int FP_EXC_DE = 1;
    localparam int FP_EXC_ZE = 2;
    localparam int FP_EXC_OE = 3;
    localparam int FP_EXC_UE = 4;
    localparam int FP_EXC_PE = 5;
    localparam int FP_EXC_SF = 6;

    // FCW rounding-control encodings (FCW[11:10]).
    localparam logic [1:0] FP_RC_RN = 2'd0,
                           FP_RC_RD = 2'd1,
                           FP_RC_RU = 2'd2,
                           FP_RC_RZ = 2'd3;

    // Rounding/precision execution modes decoded from 619 Cuop opcodes.
    localparam logic [2:0] FP_RMODE_TRUNC67 = 3'd0, // 67-bit chop, extended 17-bit exp, no flags
                           FP_RMODE_RNE64   = 3'd1, // 64-bit RN, extended 17-bit exp
                           FP_RMODE_RC64    = 3'd2, // 64-bit FCW.RC, external 15-bit bounds
                           FP_RMODE_RCPC    = 3'd3, // FCW.PC + FCW.RC, external 15-bit bounds
                           FP_RMODE_RC24    = 3'd4, // 24-bit FCW.RC, external 15-bit bounds
                           FP_RMODE_RC53    = 3'd5; // 53-bit FCW.RC, external 15-bit bounds

    // Exponent constants in 19-bit signed space (bias 0FFFFh = 65535).
    localparam logic signed [18:0] FP_EXP_BIAS     = 19'sd65535;
    localparam logic signed [18:0] FP_EXP_EXT_MIN  = 19'sd49153; // 17'h0C001 (ext exp 1)
    localparam logic signed [18:0] FP_EXP_EXT_MAX  = 19'sd81918; // 17'h13FFE (ext exp 7FFE)
    localparam logic signed [18:0] FP_EXP_WRAP_ADJ = 19'sd24576; // 0x6000 unmasked #O/#U bias adjust

    // Canonical x87 QNaN Indefinite (FFFF:C0000000_00000000, sign=1, exp17=1FFFF, J=1, Q=1).
    localparam logic [63:0] FP_IND_DATA = 64'd0;
    localparam fp_hi22_t    FP_IND_HI   = '{sign: 1'b1, exp17: 17'h1ffff, dtype: 4'b0110};

    typedef struct packed {
        logic        sign;
        logic [16:0] exp17;
        logic [66:0] m67;       // {dtype[2:0], data[63:0]}
        logic        is_zero;
        logic        is_inf;
        logic        is_qnan;
        logic        is_snan;
        logic        is_nan;
        logic        is_denorm; // exp17 == 0 && m67 != 0 (subnormal or pseudo-denormal)
        logic        is_unnorm; // unsupported 80-bit encoding (exp != 0 && J == 0)
    } fp_class_t;

    typedef struct packed {
        logic [63:0] data;
        fp_hi22_t    fp_hi;
        logic [6:0]  exc;       // {SF, PE, UE, OE, ZE, DE, IE}
        logic        c1;        // round-up indicator
        logic        inexact;
        logic        suppress;  // suppress destination write (unmasked pre-op exception)
    } fp_result_t;

    // Classify an 86-bit internal FP packet.
    function automatic fp_class_t fp_classify(input logic [63:0] data, input fp_hi22_t hi);
        fp_class_t c;
        logic [66:0] m67;
        logic [65:0] frac66;
        logic        ovf, j_bit, q_bit;
        ovf    = hi.dtype[3];
        m67    = {hi.dtype[2:0], data};
        j_bit  = m67[66];
        q_bit  = m67[65];
        frac66 = m67[65:0];
        c = '0;
        c.sign  = hi.sign;
        c.exp17 = hi.exp17;
        c.m67   = m67;
        if (ovf) begin
            c.is_unnorm = 1'b1; // M68[67] overflow bit -> unsupported (#IA)
        end else if (hi.exp17 == 17'd0) begin
            if (m67 == 67'd0) c.is_zero   = 1'b1;
            else              c.is_denorm = 1'b1;
        end else if (hi.exp17 == 17'h1ffff) begin
            if (!j_bit) begin
                c.is_unnorm = 1'b1; // pseudo-Inf / pseudo-NaN -> unsupported (#IA)
            end else if (frac66 == 66'd0) begin
                c.is_inf = 1'b1;
            end else begin
                c.is_nan  = 1'b1;
                c.is_qnan = q_bit;
                c.is_snan = !q_bit;
            end
        end else if (!j_bit) begin
            c.is_unnorm = 1'b1; // unnormal operand -> unsupported (#IA)
        end
        return c;
    endfunction

    // 8-bit FPORDATATYPE class mask.
    function automatic logic [7:0] fp_datatype8(input logic [63:0] data, input fp_hi22_t hi);
        logic        ovf, j_bit, q_bit, frac_zero;
        logic [7:0]  mask;
        ovf       = hi.dtype[3];
        j_bit     = hi.dtype[2];
        q_bit     = hi.dtype[1];
        frac_zero = ({hi.dtype[1:0], data} == 66'd0);
        if (ovf) begin
            mask = 8'h08;
        end else if (hi.exp17 == 17'd0) begin
            mask = j_bit ? 8'h60 : (!frac_zero ? 8'h20 : 8'h04);
        end else if (hi.exp17 == 17'h1ffff) begin
            mask = !j_bit ? 8'h08 : (frac_zero ? 8'h10 : (q_bit ? 8'h01 : 8'h03));
        end else begin
            mask = j_bit ? 8'h00 : 8'h08;
        end
        return mask | (frac_zero ? 8'h80 : 8'h00);
    endfunction

    // Balanced 3-level binary CLZ tree for a 64-bit vector (returns 0..64).
    function automatic logic [6:0] fp_clz64(input logic [63:0] x);
        logic [15:0]      nib_nz;
        logic [15:0][1:0] nib_lz;
        logic [3:0]       grp_nz;
        logic [3:0][3:0]  grp_lz;
        for (int k = 0; k < 16; k++) begin
            logic [3:0] nb;
            nb        = x[k*4 +: 4];
            nib_nz[k] = |nb;
            nib_lz[k] = nb[3] ? 2'd0 : nb[2] ? 2'd1 : nb[1] ? 2'd2 : 2'd3;
        end
        for (int g = 0; g < 4; g++) begin
            grp_nz[g] = |nib_nz[g*4 +: 4];
            if (nib_nz[g*4 + 3])      grp_lz[g] = {2'd0, nib_lz[g*4 + 3]};
            else if (nib_nz[g*4 + 2]) grp_lz[g] = {2'd1, nib_lz[g*4 + 2]};
            else if (nib_nz[g*4 + 1]) grp_lz[g] = {2'd2, nib_lz[g*4 + 1]};
            else                      grp_lz[g] = {2'd3, nib_lz[g*4 + 0]};
        end
        if (!(|grp_nz))   return 7'd64;
        else if (grp_nz[3]) return {3'b000, grp_lz[3]};
        else if (grp_nz[2]) return {3'b001, grp_lz[2]};
        else if (grp_nz[1]) return {3'b010, grp_lz[1]};
        else                return {3'b011, grp_lz[0]};
    endfunction

    // Count leading zeros in a 68-bit vector (returns 0..68) in 4 LUT levels.
    function automatic logic [6:0] fp_clz68(input logic [67:0] x);
        logic [6:0] c64;
        c64 = fp_clz64(x[63:0]);
        if (x[67])      return 7'd0;
        else if (x[66]) return 7'd1;
        else if (x[65]) return 7'd2;
        else if (x[64]) return 7'd3;
        else            return {c64[6:2] + 5'd1, c64[1:0]};
    endfunction

    // Count leading zeros in a 71-bit vector (returns 0..71) in 4 LUT levels.
    function automatic logic [6:0] fp_clz71(input logic [70:0] x);
        logic [6:0] c64;
        c64 = fp_clz64(x[63:0]);
        if (x[70])      return 7'd0;
        else if (x[69]) return 7'd1;
        else if (x[68]) return 7'd2;
        else if (x[67]) return 7'd3;
        else if (x[66]) return 7'd4;
        else if (x[65]) return 7'd5;
        else if (x[64]) return 7'd6;
        else            return c64 + 7'd7;
    endfunction

    // Compact staged 68-bit right shift with exact sticky OR of shifted-out bits.
    function automatic void fp_shr68_sticky(
        input  logic [67:0] x,
        input  logic [6:0]  sh,
        output logic [67:0] out,
        output logic        stk
    );
        logic [67:0] v;
        logic        s;
        v = x;
        s = 1'b0;
        if (sh >= 7'd68) begin
            out = 68'd0;
            stk = |x;
        end else begin
            if (sh[6]) begin s |= |v[63:0]; v = {64'd0, v[67:64]}; end
            if (sh[5]) begin s |= |v[31:0]; v = {32'd0, v[67:32]}; end
            if (sh[4]) begin s |= |v[15:0]; v = {16'd0, v[67:16]}; end
            if (sh[3]) begin s |= |v[7:0];  v = {8'd0,  v[67:8]};  end
            if (sh[2]) begin s |= |v[3:0];  v = {4'd0,  v[67:4]};  end
            if (sh[1]) begin s |= |v[1:0];  v = {2'd0,  v[67:2]};  end
            if (sh[0]) begin s |= v[0];     v = {1'b0,  v[67:1]};  end
            out = v;
            stk = s;
        end
    endfunction

    // Compact staged 70-bit right shift with exact sticky OR of shifted-out bits.
    function automatic void fp_shr70_sticky(
        input  logic [69:0] x,
        input  logic [6:0]  sh,
        output logic [69:0] out,
        output logic        stk
    );
        logic [69:0] v;
        logic        s;
        v = x;
        s = 1'b0;
        if (sh >= 7'd70) begin
            out = 70'd0;
            stk = |x;
        end else begin
            if (sh[6]) begin s |= |v[63:0]; v = {64'd0, v[69:64]}; end
            if (sh[5]) begin s |= |v[31:0]; v = {32'd0, v[69:32]}; end
            if (sh[4]) begin s |= |v[15:0]; v = {16'd0, v[69:16]}; end
            if (sh[3]) begin s |= |v[7:0];  v = {8'd0,  v[69:8]};  end
            if (sh[2]) begin s |= |v[3:0];  v = {4'd0,  v[69:4]};  end
            if (sh[1]) begin s |= |v[1:0];  v = {2'd0,  v[69:2]};  end
            if (sh[0]) begin s |= v[0];     v = {1'b0,  v[69:1]};  end
            out = v;
            stk = s;
        end
    endfunction

    typedef struct packed {
        logic [63:0] data;
        fp_hi22_t    fp_hi;
    } fp_pkt_t;

    // Pack a canonical infinity packet (value-returning for Vivado synthesis safety).
    function automatic fp_pkt_t fp_pkt_inf(input logic sign);
        return '{data: 64'd0, fp_hi: '{sign: sign, exp17: 17'h1ffff, dtype: 4'b0100}};
    endfunction

    // Pack a canonical zero packet.
    function automatic fp_pkt_t fp_pkt_zero(input logic sign);
        return '{data: 64'd0, fp_hi: '{sign: sign, exp17: 17'd0, dtype: 4'b0000}};
    endfunction

    // Quiet a NaN packet (set bit 62 of m64 = dtype[1]).
    function automatic fp_pkt_t fp_pkt_quiet_nan(
        input logic [63:0] in_data,
        input fp_hi22_t    in_hi
    );
        return '{data: {in_data[63:3], 3'b000},
                 fp_hi: '{sign: in_hi.sign, exp17: 17'h1ffff, dtype: {1'b0, 1'b1, 1'b1, in_hi.dtype[0]}}};
    endfunction

    // IA-32 Vol. 1 Table 4-7 two-operand NaN propagation (larger significand payload wins).
    function automatic fp_result_t fp_nan_binary(
        input fp_class_t   ca,
        input fp_class_t   cb,
        input logic [63:0] a_data,
        input fp_hi22_t    a_hi,
        input logic [63:0] b_data,
        input fp_hi22_t    b_hi,
        input logic [15:0] fcw
    );
        fp_result_t r;
        fp_pkt_t    pkt;
        logic [63:0] ma, mb;
        r   = '0;
        pkt = '0;
        ma  = ca.m67[66:3];
        mb  = cb.m67[66:3];
        if (ca.is_snan || cb.is_snan) r.exc[FP_EXC_IE] = 1'b1;
        if (ca.is_nan && cb.is_nan) begin
            if (ma[62:0] >= mb[62:0])
                pkt = fp_pkt_quiet_nan(a_data, a_hi);
            else
                pkt = fp_pkt_quiet_nan(b_data, b_hi);
        end else if (ca.is_nan) begin
            pkt = fp_pkt_quiet_nan(a_data, a_hi);
        end else begin
            pkt = fp_pkt_quiet_nan(b_data, b_hi);
        end
        r.data  = pkt.data;
        r.fp_hi = pkt.fp_hi;
        if (r.exc[FP_EXC_IE] && !fcw[FP_EXC_IE]) r.suppress = 1'b1;
        return r;
    endfunction

    // Effective target precision (24, 53, 64, or 67) and rounding mode (RN/RD/RU/RZ).
    function automatic void fp_decode_mode(
        input  logic [2:0]  rmode,
        input  logic [15:0] fcw,
        output logic [6:0]  prec,
        output logic [1:0]  rc,
        output logic        ext_exp
    );
        case (rmode)
            FP_RMODE_TRUNC67: begin prec = 7'd67; rc = FP_RC_RZ;   ext_exp = 1'b1; end
            FP_RMODE_RNE64:   begin prec = 7'd64; rc = FP_RC_RN;   ext_exp = 1'b1; end
            FP_RMODE_RC64:    begin prec = 7'd64; rc = fcw[11:10]; ext_exp = 1'b0; end
            FP_RMODE_RC24:    begin prec = 7'd24; rc = fcw[11:10]; ext_exp = 1'b0; end
            FP_RMODE_RC53:    begin prec = 7'd53; rc = fcw[11:10]; ext_exp = 1'b0; end
            default: begin // FP_RMODE_RCPC
                rc      = fcw[11:10];
                ext_exp = 1'b0;
                case (fcw[9:8])
                    2'b00:   prec = 7'd24;
                    2'b10:   prec = 7'd53;
                    default: prec = 7'd64; // 11 (and reserved 01 treated as 64 per P6)
                endcase
            end
        endcase
    endfunction

    // Round a 68-bit significand `sig68` (with bit 67 = J bit for normal, or < 1 for denormal)
    // plus `sticky_in` at `prec` (24/53/64) under `rc`.
    function automatic void fp_round_sig(
        input  logic        sign,
        input  logic [67:0] sig68,
        input  logic        sticky_in,
        input  logic [6:0]  prec,
        input  logic [1:0]  rc,
        output logic [63:0] q64_out,
        output logic        carry_out,
        output logic        inc_out,
        output logic        inexact_out
    );
        logic        guard, rstk, lsb, inc;
        logic [64:0] q_ext;
        guard = 1'b0;
        rstk  = 1'b0;
        lsb   = 1'b0;
        inc   = 1'b0;
        q_ext = 65'd0;
        case (prec)
            7'd24: begin
                lsb   = sig68[44];
                guard = sig68[43];
                rstk  = (|sig68[42:0]) | sticky_in;
            end
            7'd53: begin
                lsb   = sig68[15];
                guard = sig68[14];
                rstk  = (|sig68[13:0]) | sticky_in;
            end
            default: begin // 64
                lsb   = sig68[4];
                guard = sig68[3];
                rstk  = (|sig68[2:0]) | sticky_in;
            end
        endcase
        inexact_out = guard | rstk;
        case (rc)
            FP_RC_RN: inc = guard && (rstk || lsb);
            FP_RC_RD: inc = inexact_out && sign;
            FP_RC_RU: inc = inexact_out && !sign;
            default:  inc = 1'b0; // FP_RC_RZ
        endcase
        inc_out = inc;
        case (prec)
            7'd24: begin
                logic [24:0] t24;
                t24       = {1'b0, sig68[67:44]} + {24'd0, inc};
                carry_out = t24[24];
                q64_out   = carry_out ? 64'h8000_0000_0000_0000 : {t24[23:0], 40'd0};
            end
            7'd53: begin
                logic [53:0] t53;
                t53       = {1'b0, sig68[67:15]} + {53'd0, inc};
                carry_out = t53[53];
                q64_out   = carry_out ? 64'h8000_0000_0000_0000 : {t53[52:0], 11'd0};
            end
            default: begin
                q_ext     = {1'b0, sig68[67:4]} + {64'd0, inc};
                carry_out = q_ext[64];
                q64_out   = carry_out ? 64'h8000_0000_0000_0000 : q_ext[63:0];
            end
        endcase
    endfunction

    // Pre-shifted, pre-bounded rounding packet: Stage 3 runs `fp_round_prep`
    // (subnormal right-shift + all 19-bit exponent bounds/wrap adders), leaving
    // Stage 4 with only `fp_round_sig` + 1-bit `carry` mux into WB.
    typedef struct packed {
        logic        is_zero_in;
        logic        is_trunc67;
        logic        ext_exp;
        logic        is_masked_uf;
        logic        sign;
        logic        fcw_oe;
        logic [6:0]  prec;
        logic [1:0]  rc;
        logic [6:0]  pre_exc;
        logic [63:0] r_base64;
        logic [2:0]  r_trunc_lo3;
        logic        r_inc;
        logic        r_inexact;
        logic        inc_at40;
        logic        inc_at11;
        logic        inc_at0;
        logic [16:0] e_adj0;
        logic [16:0] e_adj1;
        logic        e_le0_0;
        logic        e_le0_1;
        logic        e_ge_inf_0;
        logic        e_ge_inf_1;
        logic        ovf_0;
        logic        ovf_1;
        logic        uf_0;
        logic        uf_1;
        logic [16:0] e_wrap_ovf0;
        logic [16:0] e_wrap_ovf1;
        logic        wovf_inf_0;
        logic        wovf_inf_1;
        logic [16:0] e_wrap_uf0;
        logic [16:0] e_wrap_uf1;
        logic        wuf_zero_0;
        logic        wuf_zero_1;
    } fp_round_prep_t;

    // Stage 3 rounding preparation inputs (for shared execute_fp_pipe fp_round_prep).
    typedef struct packed {
        logic               sign;
        logic signed [18:0] exp_s;
        logic [67:0]        sig68;
        logic               sticky_in;
        logic [2:0]         rmode;
        logic [15:0]        fcw;
        logic [6:0]         pre_exc;
    } fp_round_prep_in_t;

    // Stage 3 rounding preparation using caller-shared `fp_shr68_sticky` outputs `(den_sig, den_stk)`.
    function automatic fp_round_prep_t fp_round_prep_ext_shr(
        input logic               sign,
        input logic signed [18:0] exp_s,
        input logic [67:0]        sig68,
        input logic               sticky_in,
        input logic [2:0]         rmode,
        input logic [15:0]        fcw,
        input logic [6:0]         pre_exc,
        input logic [67:0]        den_sig,
        input logic               den_stk
    );
        fp_round_prep_t     p;
        logic [6:0]         prec;
        logic [1:0]         rc;
        logic               ext_exp, is_masked_uf;
        logic [67:0]        eff_sig;
        logic               eff_stk;
        logic [6:0]         r_prec;
        logic [1:0]         r_rc;
        logic               guard, rstk, lsb, inc, inexact;
        logic signed [18:0] exp_p1, e_wovf0, e_wovf1, e_wuf0, e_wuf1;

        p = '0;
        fp_decode_mode(rmode, fcw, prec, rc, ext_exp);
        is_masked_uf = !ext_exp && (exp_s < FP_EXP_EXT_MIN) && fcw[FP_EXC_UE];

        eff_sig = is_masked_uf ? den_sig : sig68;
        eff_stk = is_masked_uf ? (den_stk | sticky_in) : sticky_in;
        r_prec  = ext_exp ? 7'd64 : prec;
        r_rc    = ext_exp ? FP_RC_RN : rc;
        case (r_prec)
            7'd24: begin
                lsb        = eff_sig[44];
                guard      = eff_sig[43];
                rstk       = (|eff_sig[42:0]) | eff_stk;
                p.r_base64 = {eff_sig[67:44], 40'd0};
            end
            7'd53: begin
                lsb        = eff_sig[15];
                guard      = eff_sig[14];
                rstk       = (|eff_sig[13:0]) | eff_stk;
                p.r_base64 = {eff_sig[67:15], 11'd0};
            end
            default: begin
                lsb        = eff_sig[4];
                guard      = eff_sig[3];
                rstk       = (|eff_sig[2:0]) | eff_stk;
                p.r_base64 = eff_sig[67:4];
            end
        endcase
        inexact = guard | rstk;
        case (r_rc)
            FP_RC_RN: inc = guard && (rstk || lsb);
            FP_RC_RD: inc = inexact && sign;
            FP_RC_RU: inc = inexact && !sign;
            default:  inc = 1'b0;
        endcase

        exp_p1  = exp_s + 19'sd1;
        e_wovf0 = exp_s  - FP_EXP_WRAP_ADJ;
        e_wovf1 = exp_p1 - FP_EXP_WRAP_ADJ;
        e_wuf0  = exp_s  + FP_EXP_WRAP_ADJ;
        e_wuf1  = exp_p1 + FP_EXP_WRAP_ADJ;

        p.is_zero_in   = (sig68 == 68'd0 && !sticky_in);
        p.is_trunc67   = (prec == 7'd67);
        p.ext_exp      = ext_exp;
        p.is_masked_uf = is_masked_uf;
        p.sign         = sign;
        p.fcw_oe       = fcw[FP_EXC_OE];
        p.prec         = prec;
        p.rc           = rc;
        p.pre_exc      = pre_exc;
        p.r_trunc_lo3  = eff_sig[3:1];
        p.r_inc        = inc;
        p.r_inexact    = inexact;
        p.inc_at40     = inc && (r_prec == 7'd24);
        p.inc_at11     = inc && (r_prec == 7'd53);
        p.inc_at0      = inc && (r_prec != 7'd24) && (r_prec != 7'd53);
        p.e_adj0       = exp_s[16:0];
        p.e_adj1       = exp_p1[16:0];
        p.e_le0_0      = (exp_s  <= 19'sd0);
        p.e_le0_1      = (exp_p1 <= 19'sd0);
        p.e_ge_inf_0   = (exp_s  >= 19'sd131071);
        p.e_ge_inf_1   = (exp_p1 >= 19'sd131071);
        p.ovf_0        = (exp_s  > FP_EXP_EXT_MAX);
        p.ovf_1        = (exp_p1 > FP_EXP_EXT_MAX);
        p.uf_0         = (exp_s  < FP_EXP_EXT_MIN);
        p.uf_1         = (exp_p1 < FP_EXP_EXT_MIN);
        p.e_wrap_ovf0  = e_wovf0[16:0];
        p.e_wrap_ovf1  = e_wovf1[16:0];
        p.wovf_inf_0   = (e_wovf0 > FP_EXP_EXT_MAX);
        p.wovf_inf_1   = (e_wovf1 > FP_EXP_EXT_MAX);
        p.e_wrap_uf0   = e_wuf0[16:0];
        p.e_wrap_uf1   = e_wuf1[16:0];
        p.wuf_zero_0   = (e_wuf0 < FP_EXP_EXT_MIN);
        p.wuf_zero_1   = (e_wuf1 < FP_EXP_EXT_MIN);
        return p;
    endfunction

    // Standalone Stage 3 rounding preparation wrapper (calls `fp_shr68_sticky` + `fp_round_prep_ext_shr`).
    function automatic fp_round_prep_t fp_round_prep(
        input logic               sign,
        input logic signed [18:0] exp_s,
        input logic [67:0]        sig68,
        input logic               sticky_in,
        input logic [2:0]         rmode,
        input logic [15:0]        fcw,
        input logic [6:0]         pre_exc
    );
        logic signed [18:0] diff_s;
        logic [6:0]         ushift;
        logic [67:0]        den_sig;
        logic               den_stk;
        diff_s = FP_EXP_EXT_MIN - exp_s;
        ushift = (diff_s >= 19'sd68) ? 7'd68 : diff_s[6:0];
        fp_shr68_sticky(sig68, ushift, den_sig, den_stk);
        return fp_round_prep_ext_shr(sign, exp_s, sig68, sticky_in, rmode, fcw, pre_exc, den_sig, den_stk);
    endfunction

    // Stage 4 rounding finish: pure 64-bit significand incrementer from pre-masked
    // `r_base64` + precomputed `inc_at*` bits, followed by 1-bit `carry` mux.
    function automatic fp_result_t fp_round_finish(input fp_round_prep_t p);
        fp_result_t  r;
        fp_pkt_t     pkt;
        logic [64:0] q_ext;
        logic [63:0] q64, max_sig;
        logic        carry, inc, inexact, to_inf;
        logic [16:0] e_adj, e_wovf, e_wuf;
        logic        e_le0, e_ge_inf, is_ovf, is_uf, wovf_inf, wuf_zero;

        r       = '0;
        pkt     = '0;
        r.exc   = p.pre_exc;
        max_sig = 64'd0;
        to_inf  = 1'b0;

        q_ext   = {1'b0, p.r_base64} + {24'd0, p.inc_at40, 28'd0, p.inc_at11, 10'd0, p.inc_at0};
        carry   = q_ext[64];
        q64     = carry ? 64'h8000_0000_0000_0000 : q_ext[63:0];
        inc     = p.r_inc;
        inexact = p.r_inexact;

        e_adj    = carry ? p.e_adj1      : p.e_adj0;
        e_le0    = carry ? p.e_le0_1     : p.e_le0_0;
        e_ge_inf = carry ? p.e_ge_inf_1  : p.e_ge_inf_0;
        is_ovf   = carry ? p.ovf_1       : p.ovf_0;
        is_uf    = carry ? p.uf_1        : p.uf_0;
        e_wovf   = carry ? p.e_wrap_ovf1 : p.e_wrap_ovf0;
        wovf_inf = carry ? p.wovf_inf_1  : p.wovf_inf_0;
        e_wuf    = carry ? p.e_wrap_uf1  : p.e_wrap_uf0;
        wuf_zero = carry ? p.wuf_zero_1  : p.wuf_zero_0;

        if (p.is_zero_in) begin
            pkt     = fp_pkt_zero(p.sign);
            r.data  = pkt.data;
            r.fp_hi = pkt.fp_hi;
        end else if (p.is_trunc67) begin
            if (p.e_le0_0) begin
                pkt     = fp_pkt_zero(p.sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
            end else if (p.e_ge_inf_0) begin
                pkt     = fp_pkt_inf(p.sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
            end else begin
                r.data  = {p.r_base64[60:0], p.r_trunc_lo3};
                r.fp_hi = '{sign: p.sign, exp17: p.e_adj0, dtype: {1'b0, p.r_base64[63:61]}};
            end
        end else if (p.ext_exp) begin
            if (e_le0) begin
                pkt     = fp_pkt_zero(p.sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
            end else if (e_ge_inf) begin
                pkt     = fp_pkt_inf(p.sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
            end else begin
                r.data    = {q64[60:0], 3'b000};
                r.fp_hi   = '{sign: p.sign, exp17: e_adj, dtype: {1'b0, q64[63:61]}};
                r.c1      = inc;
                r.inexact = inexact;
                if (inexact) r.exc[FP_EXC_PE] = 1'b1;
            end
        end else if (p.is_masked_uf) begin
            r.c1      = inc;
            r.inexact = inexact;
            if (inexact) begin
                r.exc[FP_EXC_PE] = 1'b1;
                r.exc[FP_EXC_UE] = 1'b1;
            end
            r.data  = {q64[60:0], 3'b000};
            r.fp_hi = '{sign: p.sign,
                        exp17: (carry || q64[63]) ? FP_EXP_EXT_MIN[16:0] : 17'd0,
                        dtype: {1'b0, q64[63:61]}};
        end else if (is_ovf) begin
            r.exc[FP_EXC_OE] = 1'b1;
            r.exc[FP_EXC_PE] = 1'b1;
            r.inexact        = 1'b1;
            if (p.fcw_oe) begin
                to_inf = (p.rc == FP_RC_RN) || (p.rc == FP_RC_RU && !p.sign) || (p.rc == FP_RC_RD && p.sign);
                if (to_inf) begin
                    pkt     = fp_pkt_inf(p.sign);
                    r.data  = pkt.data;
                    r.fp_hi = pkt.fp_hi;
                    r.c1    = 1'b1;
                end else begin
                    case (p.prec)
                        7'd24:   max_sig = 64'hffff_ff00_0000_0000;
                        7'd53:   max_sig = 64'hffff_ffff_ffff_f800;
                        default: max_sig = 64'hffff_ffff_ffff_ffff;
                    endcase
                    r.data  = {max_sig[60:0], 3'b000};
                    r.fp_hi = '{sign: p.sign, exp17: FP_EXP_EXT_MAX[16:0], dtype: {1'b0, max_sig[63:61]}};
                    r.c1    = 1'b0;
                end
            end else begin
                r.c1 = inc;
                if (wovf_inf) begin
                    pkt     = fp_pkt_inf(p.sign);
                    r.data  = pkt.data;
                    r.fp_hi = pkt.fp_hi;
                    r.c1    = 1'b1;
                end else begin
                    r.data  = {q64[60:0], 3'b000};
                    r.fp_hi = '{sign: p.sign, exp17: e_wovf, dtype: {1'b0, q64[63:61]}};
                end
            end
        end else if (is_uf) begin
            r.exc[FP_EXC_UE] = 1'b1;
            if (inexact) r.exc[FP_EXC_PE] = 1'b1;
            r.inexact = inexact;
            r.c1      = inc;
            if (wuf_zero) begin
                pkt     = fp_pkt_zero(p.sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
                r.c1    = 1'b0;
            end else begin
                r.data  = {q64[60:0], 3'b000};
                r.fp_hi = '{sign: p.sign, exp17: e_wuf, dtype: {1'b0, q64[63:61]}};
            end
        end else begin
            r.data    = {q64[60:0], 3'b000};
            r.fp_hi   = '{sign: p.sign, exp17: e_adj, dtype: {1'b0, q64[63:61]}};
            r.c1      = inc;
            r.inexact = inexact;
            if (inexact) r.exc[FP_EXC_PE] = 1'b1;
        end
        return r;
    endfunction

    // Shared 86-bit normalizer-output rounder & packer (flattened for Vivado synthesis safety).
    // Input precondition: `sig68[67] == 1'b1` (normalized), `exp_s` is 19-bit signed biased FFFFh,
    // `sticky_in` is OR of all bits below `sig68[0]`. Zero results should bypass or call fp_pkt_zero.
    function automatic fp_result_t fp_round_pack(
        input logic               sign,
        input logic signed [18:0] exp_s,
        input logic [67:0]        sig68,
        input logic               sticky_in,
        input logic [2:0]         rmode,
        input logic [15:0]        fcw,
        input logic [6:0]         pre_exc
    );
        return fp_round_finish(fp_round_prep(sign, exp_s, sig68, sticky_in, rmode, fcw, pre_exc));
    endfunction

    // Unified IEEE binary32 (`is_f64==0`) / binary64 (`is_f64==1`) unpacker into an
    // 86-bit internal packet + exception mask (shares one CLZ68 + left shifter in MOB).
    function automatic fp_result_t fp_unpack_real(
        input logic [63:0] bits,
        input logic        is_f64,
        input logic [15:0] fcw
    );
        fp_result_t  r;
        fp_pkt_t     pkt;
        logic        sign, exp_zero, exp_max, frac_zero, snan_bit;
        logic [10:0] exp11;
        logic [51:0] frac52;
        r         = '0;
        pkt       = '0;
        sign      = is_f64 ? bits[63] : bits[31];
        exp11     = is_f64 ? bits[62:52] : {3'd0, bits[30:23]};
        frac52    = is_f64 ? bits[51:0]  : {bits[22:0], 29'd0};
        exp_zero  = (exp11 == 11'd0);
        exp_max   = is_f64 ? (exp11 == 11'h7ff) : (bits[30:23] == 8'hff);
        frac_zero = (frac52 == 52'd0);
        snan_bit  = !frac52[51];

        if (exp_zero) begin
            if (frac_zero) begin
                pkt     = fp_pkt_zero(sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
            end else begin
                // Single/double subnormal -> normalized 80-bit normal + DE.
                logic [67:0] norm_in, norm_out;
                logic [6:0]  lz;
                logic [16:0] e17_base, e17;
                r.exc[FP_EXC_DE] = 1'b1;
                norm_in  = {1'b0, frac52, 15'd0};
                lz       = fp_clz68(norm_in);
                norm_out = norm_in << lz;
                e17_base = is_f64 ? (17'h0ffff - 17'd1022) : (17'h0ffff - 17'd126);
                e17      = e17_base - {10'd0, lz};
                r.data   = {norm_out[64:4], 3'b000};
                r.fp_hi  = '{sign: sign, exp17: e17, dtype: {1'b0, norm_out[67:65]}};
                if (!fcw[FP_EXC_DE]) r.suppress = 1'b1;
            end
        end else if (exp_max) begin
            if (frac_zero) begin
                pkt     = fp_pkt_inf(sign);
                r.data  = pkt.data;
                r.fp_hi = pkt.fp_hi;
            end else begin
                if (snan_bit) r.exc[FP_EXC_IE] = 1'b1; // SNaN
                r.data  = {frac52[49:0], 14'd0};
                r.fp_hi = '{sign: sign, exp17: 17'h1ffff, dtype: {1'b0, 1'b1, 1'b1, frac52[50]}};
                if (r.exc[FP_EXC_IE] && !fcw[FP_EXC_IE]) r.suppress = 1'b1;
            end
        end else begin
            logic [16:0] e17_bias, e17;
            e17_bias = is_f64 ? (17'h0ffff - 17'd1023) : (17'h0ffff - 17'd127);
            e17      = e17_bias + {6'd0, exp11};
            r.data   = {frac52[49:0], 14'd0};
            r.fp_hi  = '{sign: sign, exp17: e17, dtype: {1'b0, 1'b1, frac52[51:50]}};
        end
        return r;
    endfunction

    // Unpack IEEE binary32 (FLD.REAL32) into an 86-bit internal packet + exception mask.
    function automatic fp_result_t fp_unpack_real32(
        input logic [31:0] bits,
        input logic [15:0] fcw
    );
        return fp_unpack_real({32'd0, bits}, 1'b0, fcw);
    endfunction

    // Unpack IEEE binary64 (FLD.REAL64) into an 86-bit internal packet + exception mask.
    function automatic fp_result_t fp_unpack_real64(
        input logic [63:0] bits,
        input logic [15:0] fcw
    );
        return fp_unpack_real(bits, 1'b1, fcw);
    endfunction

    // Pack an 86-bit internal packet into IEEE binary32 (`is_f64==0`) or binary64 (`is_f64==1`)
    // for Port-4 FSTD.REAL32 / FSTD.REAL64 (flattened for Vivado synthesis safety).
    function automatic fp_result_t fp_pack_real_store(
        input logic [63:0] in_data,
        input fp_hi22_t    in_hi,
        input logic        is_f64,
        input logic [15:0] fcw
    );
        fp_result_t         r;
        fp_class_t          c;
        logic [1:0]         rc;
        logic [63:0]        m64, q64;
        logic signed [18:0] exp_unbiased, exp_target, max_exp, diff_s, e_out;
        logic [6:0]         prec, ushift;
        logic [67:0]        sig_in, den_sig, r_sig;
        logic               is_uf, den_stk, r_stk, carry, inc, inexact, to_inf;

        r       = '0;
        c       = fp_classify(in_data, in_hi);
        rc      = fcw[11:10];
        m64     = c.m67[66:3];
        prec    = is_f64 ? 7'd53 : 7'd24;
        max_exp = is_f64 ? 19'sd2046 : 19'sd254;
        to_inf  = 1'b0;

        exp_unbiased = c.is_denorm ? -19'sd16382 : (signed'({2'b00, c.exp17}) - FP_EXP_BIAS);
        exp_target   = exp_unbiased + (is_f64 ? 19'sd1023 : 19'sd127);

        // Single shared fp_round_sig across underflow (subnormal/zero) and normal/overflow paths.
        is_uf  = (exp_target <= 19'sd0);
        diff_s = 19'sd1 - exp_target;
        ushift = (diff_s >= 19'sd68) ? 7'd68 : diff_s[6:0];
        sig_in = {c.m67, 1'b0};
        fp_shr68_sticky(sig_in, ushift, den_sig, den_stk);

        r_sig = is_uf ? den_sig : sig_in;
        r_stk = is_uf ? den_stk : 1'b0;
        fp_round_sig(c.sign, r_sig, r_stk, prec, rc, q64, carry, inc, inexact);
        e_out = exp_target + (carry ? 19'sd1 : 19'sd0);

        if (c.is_unnorm) begin
            r.exc[FP_EXC_IE] = 1'b1;
            r.data = is_f64 ? 64'hfff8_0000_0000_0000 : 64'h0000_0000_ffc0_0000;
            if (!fcw[FP_EXC_IE]) r.suppress = 1'b1;
        end else if (c.is_zero) begin
            r.data = is_f64 ? {c.sign, 63'd0} : {32'd0, c.sign, 31'd0};
        end else if (c.is_inf) begin
            r.data = is_f64 ? {c.sign, 11'h7ff, 52'd0} : {32'd0, c.sign, 8'hff, 23'd0};
        end else if (c.is_nan) begin
            if (c.is_snan) r.exc[FP_EXC_IE] = 1'b1;
            r.data = is_f64 ? {c.sign, 11'h7ff, 1'b1, m64[61:11]} :
                              {32'd0, c.sign, 8'hff, 1'b1, m64[61:40]};
            if (c.is_snan && !fcw[FP_EXC_IE]) r.suppress = 1'b1;
        end else begin
            if (c.is_denorm) begin
                r.exc[FP_EXC_DE] = 1'b1;
                if (!fcw[FP_EXC_DE]) r.suppress = 1'b1;
            end
            if (is_uf) begin
                r.c1      = inc;
                r.inexact = inexact;
                if (inexact) r.exc[FP_EXC_PE] = 1'b1;
                if (inexact || !fcw[FP_EXC_UE]) r.exc[FP_EXC_UE] = 1'b1;
                if (!fcw[FP_EXC_UE]) r.suppress = 1'b1;
                if (carry || q64[63]) begin
                    r.data = is_f64 ? {c.sign, 11'd1, q64[62:11]} :
                                      {32'd0, c.sign, 8'd1, q64[62:40]};
                end else begin
                    r.data = is_f64 ? {c.sign, 11'd0, q64[62:11]} :
                                      {32'd0, c.sign, 8'd0, q64[62:40]};
                end
            end else if (e_out > max_exp) begin
                r.exc[FP_EXC_OE] = 1'b1;
                r.exc[FP_EXC_PE] = 1'b1;
                r.inexact        = 1'b1;
                if (!fcw[FP_EXC_OE]) r.suppress = 1'b1;
                to_inf = (rc == FP_RC_RN) || (rc == FP_RC_RU && !c.sign) || (rc == FP_RC_RD && c.sign);
                if (to_inf) begin
                    r.data = is_f64 ? {c.sign, 11'h7ff, 52'd0} : {32'd0, c.sign, 8'hff, 23'd0};
                    r.c1   = 1'b1;
                end else begin
                    r.data = is_f64 ? {c.sign, 11'h7fe, 52'hffff_ffff_ffff_f} :
                                      {32'd0, c.sign, 8'hfe, 23'h7fffff};
                    r.c1   = 1'b0;
                end
            end else begin
                r.c1      = inc;
                r.inexact = inexact;
                if (inexact) r.exc[FP_EXC_PE] = 1'b1;
                r.data = is_f64 ? {c.sign, e_out[10:0], q64[62:11]} :
                                  {32'd0, c.sign, e_out[7:0], q64[62:40]};
            end
        end
        return r;
    endfunction

    // Raw IEEE binary32/binary64 store packer (6B2 FSTD.REAL32.RAW / 432 FSTD.REAL64.RAW,
    // Rounds 67b mantissa under FCW.RC and maps exp17 directly.
    function automatic logic [63:0] fp_pack_real_raw(
        input logic [63:0] data,
        input fp_hi22_t    hi,
        input logic        is_f64,
        input logic [15:0] fcw
    );
        logic [63:0] q64;
        logic        carry, inc, inexact;
        logic [6:0]  prec;
        logic [10:0] e11;
        logic [7:0]  e8;
        prec = is_f64 ? 7'd53 : 7'd24;
        fp_round_sig(hi.sign, {hi.dtype[2:0], data, 1'b0}, 1'b0, prec, fcw[11:10], q64, carry, inc, inexact);
        e11 = {hi.exp17[16], hi.exp17[9:0]} + (carry ? 11'd1 : 11'd0);
        e8  = {hi.exp17[16], hi.exp17[6:0]} + (carry ? 8'd1 : 8'd0);
        if (is_f64)
            return {hi.sign, e11, q64[62:11]};
        else
            return {32'd0, hi.sign, e8, q64[62:40]};
    endfunction

    // Pack external 16-bit sign + 15-bit biased exponent (5B3 FSTD.SEXPT16).
    function automatic logic [15:0] fp_pack_sexpt16(input fp_hi22_t hi);
        logic [14:0] e15;
        if (hi.exp17 == 17'd0)
            e15 = 15'd0;
        else if (hi.exp17 == 17'h1ffff)
            e15 = 15'h7fff;
        else
            e15 = 15'(hi.exp17 - 17'h0c000);
        return {hi.sign, e15};
    endfunction
endpackage
