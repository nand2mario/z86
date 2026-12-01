// 1-Cycle Registered Port-0 x87 Shift, Normalization, Integer & Fixed-Point Conversion Unit:
// Shen & Lipasti §7.4.1 / Fig. 7.14; US6282554 (shared FP arithmetic & conversion datapath).
//
// Shares a single 68-bit shifter and CLZ68 across M3 Port-0 multi-cycle conversion ops:
// - FP_PIPE_NORM_SIGEXP (227h): normalize 68-bit significand and adjust EXP17.
// - FP_PIPE_SHIFT_EXP   (229h/22Ah/22Bh): EXP17-controlled right-jam / right / left shifts.
// - FP_PIPE_NORM_SINT   (465h/565h/665h/765h): signed integer magnitude normalization.
// - FP_PIPE_CVT_FIX     (4E7h/567h/667h/767h): FP to fixed-point integer + 0D55 range assist.
// - FP_PIPE_ADD_FIX     (6E0h/760h/7E0h): fixed-point rounding under FCW.RC/PC.
module fp_convert
    import z86_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter int META_W = 5,
    parameter bit USE_EXT_NORM = 1'b0,
    parameter bit USE_EXT_SHR  = 1'b0,
    parameter bit USE_EXT_CB_CLS = 1'b0
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              pipe_en,

    input  logic              in_valid,
    input  uop_tag_t          in_tag,
    input  logic [META_W-1:0] in_meta,
    input  logic [4:0]        in_op,
    input  logic [1:0]        in_submode,
    input  logic [1:0]        in_size,
    input  logic              in_has_src2,
    input  logic              in_st0_empty,
    input  logic [15:0]       in_fcw,
    input  logic [63:0]       in_a_data,
    input  fp_hi22_t          in_a_fp,
    input  logic [63:0]       in_b_data,
    input  fp_hi22_t          in_b_fp,
    input  logic [6:0]        in_ext_clz = 7'd0,
    input  logic [67:0]       in_ext_shl = 68'd0,
    output logic [67:0]       out_clz_in,
    output logic [67:0]       out_shl_in,
    output logic [6:0]        out_shl_exp_amt,
    input  fp_class_t         in_ext_cb_cls = '0,
    output logic [67:0]       out_shr_in,
    output logic [6:0]        out_shr_amt,
    input  logic [67:0]       in_ext_shr = 68'd0,
    input  logic              in_ext_shr_stk = 1'b0,

    output logic              out_valid,
    output uop_tag_t          out_tag,
    output logic [META_W-1:0] out_meta,
    output fp_result_t        out_res,
    output logic              out_assist,
    output logic [16:0]       out_assist_exp17,
    output logic              early_valid,
    output uop_tag_t          early_tag,
    output logic              busy
);
    // Stage 1 -> Stage 2: pre-shifted CLZ / barrel-shift / Sticky packet (#22 29->12 lvls).
    logic                                    s1_valid_q;
    (* extract_reset = "no" *) uop_tag_t     s1_tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0] s1_meta_q;
    (* extract_reset = "no" *) logic [4:0]   s1_op_q;
    (* extract_reset = "no" *) logic [1:0]   s1_submode_q;
    (* extract_reset = "no" *) logic         s1_st0_empty_q;
    (* extract_reset = "no" *) logic [1:0]   s1_fcw_rc_q, s1_fcw_pc_q;
    (* extract_reset = "no" *) logic         s1_a_sign_q, s1_b_sign_q;
    (* extract_reset = "no" *) logic [16:0]  s1_a_exp17_q, s1_b_exp17_q, s1_shift_n17_q;
    (* extract_reset = "no" *) logic [63:0]  s1_b_data_q;
    (* extract_reset = "no" *) fp_hi22_t     s1_b_fp_q;
    (* extract_reset = "no" *) logic [6:0]   s1_clz_q;
    (* extract_reset = "no" *) logic [67:0]  s1_shl_q, s1_shr_q;
    (* extract_reset = "no" *) logic         s1_shr_stk_q, s1_shr_bit_m1_q, s1_a_nz_q;
    (* extract_reset = "no" *) logic         s1_cb_zero_q, s1_cb_bad_q, s1_cvt_pre_ovf_q;

    logic                                    valid_q;
    (* extract_reset = "no" *) uop_tag_t     tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0] meta_q;
    (* extract_reset = "no" *) fp_result_t   res_q;
    fp_result_t                              res_d;
    (* extract_reset = "no" *) logic         assist_q;
    logic                                    assist_d;
    (* extract_reset = "no" *) logic [16:0]  assist_exp17_q;
    logic [16:0]                             assist_exp17_d;

    logic [16:0] s1_shift_n17_d;
    logic [6:0]  s1_clz_d;
    logic [67:0] s1_shl_d, s1_shr_d;
    logic        s1_shr_stk_d, s1_shr_bit_m1_d, s1_a_nz_d;
    logic        s1_cb_zero_d, s1_cb_bad_d, s1_cvt_pre_ovf_d;

    // 33 (S1): feed-forward operand prep for optional shared CLZ68 / left barrel shifter
    // (kept in a separate block from `in_ext_clz`/`in_ext_shl` consumers to prevent UNOPTFLAT).
    logic [67:0] s1_a_m68, s1_b_m68, s1_clz_in;
    logic signed [18:0] s1_cvt_diff_s;
    (* keep = "true" *) logic [6:0] s1_shr_amt_exp, s1_cvt_sh_fast;
    always_comb begin : fp_cvt_ext_prep
        logic [63:0] neg64, sint_mag64;
        logic [17:0] diff_ab, diff_ba;
        logic signed [18:0] s_ab, diff_seed;
        logic [6:0]  clamp_ab, clamp_ba, clamp_a, cvt_sh_ab, cvt_sh_seed;
        logic        a_exp_zero;
        s1_a_m68 = {in_a_fp.dtype, in_a_data};
        s1_b_m68 = {in_b_fp.dtype, in_b_data};
        neg64    = ~in_b_data + 64'd1;
        sint_mag64 = {
            (in_size == 2'd3) ? (in_b_fp.sign ? neg64[63:32] : in_b_data[63:32]) : 32'd0,
            in_b_fp.sign ? neg64[31:0] : in_b_data[31:0]
        };
        s1_clz_in = (in_op == FP_PIPE_NORM_SINT) ? {1'b0, sint_mag64, 3'b000} : s1_b_m68;
        // Compute |a.exp17 - b.exp17|, seed diff (17'h1003e - b.exp17), and carry-free 7-bit clamps
        // in parallel so `cvt_shr_amt` traverses one 18-bit CARRY8 chain instead of two.
        diff_ab     = {1'b0, in_a_fp.exp17} - {1'b0, in_b_fp.exp17};
        diff_ba     = {1'b0, in_b_fp.exp17} - {1'b0, in_a_fp.exp17};
        s_ab        = signed'({diff_ab[17], diff_ab});
        diff_seed   = 19'sd65598 - signed'({2'b00, in_b_fp.exp17});
        a_exp_zero  = (in_a_fp.exp17 == 17'd0);
        clamp_ab    = ((|diff_ab[16:7]) || (diff_ab[6] && (|diff_ab[5:2]))) ? 7'd68 : diff_ab[6:0];
        clamp_ba    = ((|diff_ba[16:7]) || (diff_ba[6] && (|diff_ba[5:2]))) ? 7'd68 : diff_ba[6:0];
        clamp_a     = ((|in_a_fp.exp17[16:7]) || (in_a_fp.exp17[6] && (|in_a_fp.exp17[5:2]))) ? 7'd68 : in_a_fp.exp17[6:0];
        cvt_sh_ab   = s_ab[18]      ? 7'd0 : (((|s_ab[17:7])      || (s_ab[6]      && (|s_ab[5:0])))      ? 7'd65 : s_ab[6:0]);
        cvt_sh_seed = diff_seed[18] ? 7'd0 : (((|diff_seed[17:7]) || (diff_seed[6] && (|diff_seed[5:0]))) ? 7'd65 : diff_seed[6:0]);
        s1_cvt_diff_s  = a_exp_zero ? diff_seed   : s_ab;
        s1_cvt_sh_fast = a_exp_zero ? cvt_sh_seed : cvt_sh_ab;
        if (in_has_src2) begin
            s1_shift_n17_d = diff_ab[17] ? diff_ba[16:0] : diff_ab[16:0];
            s1_shr_amt_exp = diff_ab[17] ? clamp_ba      : clamp_ab;
        end else begin
            s1_shift_n17_d = in_a_fp.exp17;
            s1_shr_amt_exp = clamp_a;
        end
        out_clz_in      = s1_clz_in;
        out_shl_in      = (in_op == FP_PIPE_SHIFT_EXP) ? s1_a_m68 : s1_clz_in;
        out_shl_exp_amt = s1_shift_n17_d[6:0];
    end

    // 33 (S1): shared CLZ68, 68-bit left barrel shifter, and 68-bit right-shift-with-sticky.
    always_comb begin : fp_cvt_stage1
        logic [63:0] m64;
        logic signed [18:0] cvt_shift_s;
        logic [6:0]  cvt_sh, shl_amt, shr_amt;
        logic [67:0] shl_in, shr_in;
        fp_class_t   cb_cls;

        cb_cls = USE_EXT_CB_CLS ? in_ext_cb_cls : fp_classify(in_b_data, in_b_fp);
        m64    = cb_cls.m67[66:3];

        cvt_shift_s  = cb_cls.is_denorm ? 19'sd65 : s1_cvt_diff_s;
        cvt_sh       = cb_cls.is_denorm ? 7'd65   : s1_cvt_sh_fast;

        s1_clz_d = USE_EXT_NORM ? in_ext_clz : fp_clz68(s1_clz_in);

        if (in_op == FP_PIPE_SHIFT_EXP) begin
            shl_in  = s1_a_m68;
            shl_amt = s1_shift_n17_d[6:0];
        end else begin
            shl_in  = s1_clz_in;
            shl_amt = s1_clz_d - 7'd1;
        end
        s1_shl_d = USE_EXT_NORM ? in_ext_shl : (shl_in << shl_amt);

        if (in_op == FP_PIPE_CVT_FIX) begin
            shr_in  = {cb_cls.m67, 1'b0};
            shr_amt = cvt_sh;
        end else begin
            shr_in  = s1_a_m68;
            shr_amt = s1_shr_amt_exp;
        end
        out_shr_in  = shr_in;
        out_shr_amt = shr_amt;
        if (USE_EXT_SHR) begin
            s1_shr_d     = in_ext_shr;
            s1_shr_stk_d = in_ext_shr_stk;
        end else begin
            fp_shr68_sticky(shr_in, shr_amt, s1_shr_d, s1_shr_stk_d);
        end

        s1_a_nz_d       = (s1_a_m68 != 68'd0);
        s1_shr_bit_m1_d = (s1_shift_n17_d != 17'd0 && s1_shift_n17_d <= 17'd68) ?
                          s1_a_m68[s1_shift_n17_d[6:0] - 7'd1] : 1'b0;
        s1_cb_zero_d    = cb_cls.is_zero;
        s1_cb_bad_d     = cb_cls.is_nan || cb_cls.is_inf || cb_cls.is_unnorm;
        s1_cvt_pre_ovf_d = (cvt_shift_s < 19'sd0) ||
                           ((cvt_shift_s == 19'sd0) &&
                            ((m64[63] && (|m64[62:0])) ||
                             (!cb_cls.sign && m64 == 64'h8000_0000_0000_0000)));
    end

    // 33 (S2): post-shift exponent adjust, fixed-point rounding, range check, and packet assembly.
    always_comb begin : fp_cvt_stage2
        logic [67:0] b_m68;
        logic [6:0]  shl_amt;

        res_d          = '0;
        assist_d       = 1'b0;
        assist_exp17_d = 17'd0;
        b_m68          = {s1_b_fp_q.dtype, s1_b_data_q};
        shl_amt        = s1_clz_q - 7'd1;

        case (s1_op_q)
            FP_PIPE_NORM_SIGEXP: begin
                // 227h FNORM.SIGEXP(0, b): normalize M68[67:0] onto bit 66 and adjust EXP17.
                logic [67:0] out68;
                logic [16:0] e17;
                if (s1_clz_q == 7'd68) begin
                    out68 = 68'd0;
                    e17   = 17'd0;
                end else if (s1_clz_q == 7'd0) begin
                    out68 = {1'b0, b_m68[67:1]};
                    e17   = s1_b_exp17_q + 17'd1;
                end else begin
                    out68 = s1_shl_q;
                    e17   = s1_b_exp17_q - {10'd0, shl_amt};
                end
                res_d.data  = out68[63:0];
                res_d.fp_hi = '{sign: s1_b_sign_q, exp17: e17, dtype: {1'b0, out68[66:64]}};
            end

            FP_PIPE_SHIFT_EXP: begin
                // 229h FSHR.EXP17.JAM (0), 22Ah FSHR.EXP17 (1), 22Bh FSHL.EXP17 (2).
                logic [67:0] out68;
                logic [16:0] e17;
                logic        active;
                out68  = 68'd0;
                active = 1'b0;
                case (s1_submode_q)
                    2'd0: begin // 229h FSHR.EXP17.JAM
                        out68 = s1_shr_q | {67'd0, s1_shr_stk_q};
                        e17   = (out68 != 68'd0) ? s1_a_exp17_q : 17'd0;
                    end
                    2'd1: begin // 22Ah FSHR.EXP17 (no jam; active checks M68[67:n-1])
                        out68 = s1_shr_q;
                        if (s1_shift_n17_q == 17'd0)
                            active = s1_a_nz_q;
                        else if (s1_shift_n17_q <= 17'd68)
                            active = (s1_shr_q != 68'd0) || s1_shr_bit_m1_q;
                        else
                            active = 1'b0;
                        e17 = active ? s1_a_exp17_q : 17'd0;
                    end
                    default: begin // 22Bh FSHL.EXP17
                        out68 = (s1_shift_n17_q >= 17'd68) ? 68'd0 : s1_shl_q;
                        e17   = (out68 != 68'd0) ? s1_a_exp17_q : 17'd0;
                    end
                endcase
                res_d.data  = out68[63:0];
                res_d.fp_hi = '{sign: s1_a_sign_q, exp17: e17, dtype: out68[67:64]};
            end

            FP_PIPE_NORM_SINT: begin
                // 465h/565h/665h/765h FNORM.SINT*(seed, prep): normalize signed integer magnitude.
                logic [67:0] out68;
                logic [16:0] e17;
                if (s1_clz_q == 7'd68) begin
                    out68 = 68'd0;
                    e17   = 17'd0;
                end else begin
                    out68 = s1_shl_q;
                    e17   = ((s1_a_exp17_q == 17'd0) ? 17'h10041 : s1_a_exp17_q) - 17'd3 - {10'd0, shl_amt};
                end
                res_d.data  = out68[63:0];
                res_d.fp_hi = '{sign: s1_b_sign_q, exp17: e17, dtype: {1'b0, out68[66:64]}};
            end

            FP_PIPE_CVT_FIX: begin
                // 4E7h TRUNC (0), 567h RC16 (1), 667h RC32 (2), 767h RC64 (3).
                logic [1:0]  rc;
                logic [63:0] q64, signed_q64;
                logic [64:0] q_rnd;
                logic [67:0] out68;
                logic        guard, stk, inexact, inc, ovf_range;

                rc         = (s1_submode_q == 2'd0) ? FP_RC_RZ : s1_fcw_rc_q;
                q64        = 64'd0;
                signed_q64 = 64'd0;
                q_rnd      = 65'd0;
                out68      = 68'd0;
                guard      = 1'b0;
                stk        = 1'b0;
                inexact    = 1'b0;
                inc        = 1'b0;
                ovf_range  = 1'b0;

                if (s1_st0_empty_q && s1_submode_q != 2'd0) begin
                    assist_d       = 1'b1;
                    assist_exp17_d = 17'h00e00;
                end else if (s1_cb_zero_q) begin
                    out68       = s1_b_sign_q ? (68'd1 << 67) : 68'd0;
                    res_d.data  = out68[63:0];
                    res_d.fp_hi = '{sign: s1_b_sign_q, exp17: 17'd0, dtype: out68[67:64]};
                end else if (s1_cb_bad_q || s1_cvt_pre_ovf_q) begin
                    assist_d       = 1'b1;
                    assist_exp17_d = 17'h00c40;
                    res_d.data     = s1_b_data_q;
                    res_d.fp_hi    = s1_b_fp_q;
                end else begin
                    q64     = s1_shr_q[67:4];
                    guard   = s1_shr_q[3];
                    stk     = (|s1_shr_q[2:0]) | s1_shr_stk_q;
                    inexact = guard | stk;
                    case (rc)
                        FP_RC_RN: inc = guard && (stk || q64[0]);
                        FP_RC_RD: inc = inexact && s1_b_sign_q;
                        FP_RC_RU: inc = inexact && !s1_b_sign_q;
                        default:  inc = 1'b0;
                    endcase
                    // Parallel 65b unsigned round + 1-adder signed magnitude (`-(q64+inc) == ~q64 + !inc`).
                    q_rnd      = {1'b0, q64} + {64'd0, inc};
                    signed_q64 = (s1_b_sign_q ? ~q64 : q64) + {63'd0, s1_b_sign_q ^ inc};
                    case (s1_submode_q)
                        2'd1:    ovf_range = (|q_rnd[64:16]) || (q_rnd[15] && (!s1_b_sign_q || (|q_rnd[14:0])));
                        2'd2:    ovf_range = (|q_rnd[64:32]) || (q_rnd[31] && (!s1_b_sign_q || (|q_rnd[30:0])));
                        default: ovf_range = q_rnd[64]       || (q_rnd[63] && (!s1_b_sign_q || (|q_rnd[62:0])));
                    endcase
                    out68         = (q_rnd[63:0] == 64'd0) ? (s1_b_sign_q ? (68'd1 << 67) : 68'd0) :
                                                             {(ovf_range && s1_b_sign_q), signed_q64, 3'b000};
                    res_d.data    = out68[63:0];
                    res_d.fp_hi   = '{sign: s1_b_sign_q, exp17: 17'd0, dtype: out68[67:64]};
                    res_d.c1      = inc;
                    res_d.inexact = inexact;
                    if (ovf_range && s1_submode_q != 2'd0) begin
                        assist_d       = 1'b1;
                        assist_exp17_d = 17'h00c40;
                    end else begin
                        if (inexact) res_d.exc[FP_EXC_PE] = 1'b1;
                    end
                end
            end

            FP_PIPE_ADD_FIX: begin
                // 6E0h FADD.FIX.RCPC (0), 760h FADD.FIX.RC53 (1), 7E0h FADD.FIX.RC64 (2), 660h FADD.FIX.RC24 (3).
                logic [1:0]  cut_sel;
                logic [67:0] q68, q68_inc, out68;
                logic        guard, stk, inexact, up;
                logic [16:0] e17;
                case (s1_submode_q)
                    2'd1: cut_sel = 2'd1;
                    2'd2: cut_sel = 2'd0;
                    2'd3: cut_sel = 2'd2;
                    default: begin
                        case (s1_fcw_pc_q)
                            2'b00:   cut_sel = 2'd2;
                            2'b10:   cut_sel = 2'd1;
                            default: cut_sel = 2'd0;
                        endcase
                    end
                endcase
                case (cut_sel)
                    2'd2: begin
                        q68   = {43'd0, b_m68[67:43]};
                        guard = b_m68[42];
                        stk   = |b_m68[41:0];
                    end
                    2'd1: begin
                        q68   = {14'd0, b_m68[67:14]};
                        guard = b_m68[13];
                        stk   = |b_m68[12:0];
                    end
                    default: begin
                        q68   = {3'd0, b_m68[67:3]};
                        guard = b_m68[2];
                        stk   = |b_m68[1:0];
                    end
                endcase
                inexact = guard | stk;
                case (s1_fcw_rc_q)
                    FP_RC_RN: up = guard && (stk || q68[0]);
                    FP_RC_RD: up = inexact && s1_b_sign_q;
                    FP_RC_RU: up = inexact && !s1_b_sign_q;
                    default:  up = 1'b0;
                endcase
                // E198: zero-test precedes rounding increment!
                e17     = (q68 == 68'd0) ? 17'd0 : s1_b_exp17_q;
                q68_inc = q68 + {67'd0, up};
                case (cut_sel)
                    2'd2:    out68 = {q68_inc[24:0], 43'd0};
                    2'd1:    out68 = {q68_inc[53:0], 14'd0};
                    default: out68 = {q68_inc[64:0], 3'd0};
                endcase
                res_d.data    = out68[63:0];
                res_d.fp_hi   = '{sign: s1_b_sign_q, exp17: e17, dtype: out68[67:64]};
                res_d.c1      = up;
                res_d.inexact = inexact;
                if (inexact) res_d.exc[FP_EXC_PE] = 1'b1;
            end

            default: ;
        endcase
    end

    // 33: advance 2-stage conversion pipeline valid flags.
    always_ff @(posedge clk) begin : fp_cvt_valids
        if (!reset_n || clear) begin
            s1_valid_q <= 1'b0;
            valid_q    <= 1'b0;
        end else if (pipe_en) begin
            s1_valid_q <= in_valid;
            valid_q    <= s1_valid_q;
        end
    end

    // 33: advance resetless 2-stage conversion datapath registers on pipe_en.
    always_ff @(posedge clk) begin : fp_cvt_datapath
        if (pipe_en) begin
            s1_tag_q         <= in_tag;
            s1_meta_q        <= in_meta;
            s1_op_q          <= in_op;
            s1_submode_q     <= in_submode;
            s1_st0_empty_q   <= in_st0_empty;
            s1_fcw_rc_q      <= in_fcw[11:10];
            s1_fcw_pc_q      <= in_fcw[9:8];
            s1_a_sign_q      <= in_a_fp.sign;
            s1_a_exp17_q     <= in_a_fp.exp17;
            s1_b_sign_q      <= in_b_fp.sign;
            s1_b_exp17_q     <= in_b_fp.exp17;
            s1_b_data_q      <= in_b_data;
            s1_b_fp_q        <= in_b_fp;
            s1_shift_n17_q   <= s1_shift_n17_d;
            s1_clz_q         <= s1_clz_d;
            s1_shl_q         <= s1_shl_d;
            s1_shr_q         <= s1_shr_d;
            s1_shr_stk_q     <= s1_shr_stk_d;
            s1_shr_bit_m1_q  <= s1_shr_bit_m1_d;
            s1_a_nz_q        <= s1_a_nz_d;
            s1_cb_zero_q     <= s1_cb_zero_d;
            s1_cb_bad_q      <= s1_cb_bad_d;
            s1_cvt_pre_ovf_q <= s1_cvt_pre_ovf_d;

            tag_q          <= s1_tag_q;
            meta_q         <= s1_meta_q;
            res_q          <= res_d;
            assist_q       <= assist_d;
            assist_exp17_q <= assist_exp17_d;
        end
    end

    assign out_valid        = valid_q;
    assign out_tag          = tag_q;
    assign out_meta         = meta_q;
    assign out_res          = res_q;
    assign out_assist       = assist_q;
    assign out_assist_exp17 = assist_exp17_q;
    assign early_valid      = s1_valid_q;
    assign early_tag        = s1_tag_q;
    assign busy             = s1_valid_q || valid_q;
endmodule
