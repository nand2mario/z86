// 4-Cycle Pipelined DSP48E2 67x67->134-Bit x87 Floating-Point Multiplier:
// Shen & Lipasti §7.4.1 / Fig. 7.14 (Port-0 FP execution); US5574942; US6282554.
//
// Splits 67-bit normalized significands into 3 x 23-bit and 4 x 17-bit unsigned chunks
// (12 parallel DSP48E2 slices with registered MREG outputs), sums into a 134-bit product,
// and rounds via shared `fp_round_pack` at 1/clk throughput (4 cycles latency).
module fp_mul_dsp
    import z86_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter int META_W = 16,
    parameter bit USE_EXT_NORM = 1'b0,
    parameter bit USE_EXT_ROUND_FINISH = 1'b0,
    parameter bit USE_EXT_ROUND_PREP = 1'b0
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              pipe_en,

    input  logic              in_valid,
    input  uop_tag_t          in_tag,
    input  logic [META_W-1:0] in_meta,
    input  logic              in_is_mant36 = 1'b0,
    input  logic              in_src_empty = 1'b0,
    input  logic [2:0]        in_rmode,
    input  logic [15:0]       in_fcw,
    input  logic [63:0]       in_a_data,
    input  fp_hi22_t          in_a_fp,
    input  logic [63:0]       in_b_data,
    input  fp_hi22_t          in_b_fp,
    input  logic [66:0]       in_a_norm_m67 = 67'd0,
    input  logic signed [18:0] in_a_norm_ea = 19'sd0,
    input  logic [66:0]       in_b_norm_m67 = 67'd0,
    input  logic signed [18:0] in_b_norm_eb = 19'sd0,

    output logic              out_valid,
    output uop_tag_t          out_tag,
    output logic [META_W-1:0] out_meta,
    output fp_result_t        out_res,
    output logic              out_bypass,
    output fp_result_t        out_bypass_res,
    output fp_round_prep_t    out_rprep,
    output fp_round_prep_in_t out_rprep_in,
    input  fp_round_prep_t    in_ext_rprep = '0,
    output logic              early_valid,
    output uop_tag_t          early_tag,
    output logic              busy
);
    // Stage 1 -> Stage 2: normalized operand chunks & metadata.
    logic               s1_valid_q;
    (* extract_reset = "no" *) uop_tag_t           s1_tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0]  s1_meta_q;
    (* extract_reset = "no" *) logic               s1_special_q;
    (* extract_reset = "no" *) fp_result_t         s1_special_res_q;
    (* extract_reset = "no" *) logic               s1_sign_q;
    (* extract_reset = "no" *) logic signed [18:0] s1_exp_q;
    (* extract_reset = "no" *) logic [22:0]        s1_a0_q, s1_a1_q, s1_a2_q;
    (* extract_reset = "no" *) logic [16:0]        s1_b0_q, s1_b1_q, s1_b2_q, s1_b3_q;
    (* extract_reset = "no" *) logic [2:0]         s1_rmode_q;
    (* extract_reset = "no" *) logic [15:0]        s1_fcw_q;
    (* extract_reset = "no" *) logic [6:0]         s1_pre_exc_q;
    (* extract_reset = "no" *) logic               s1_mant36_q, s1_raw_trunc_q, s1_c35_q, s1_dneg_q;
    (* extract_reset = "no" *) logic [31:0]        s1_ma32_q;

    // Stage 2 -> Stage 2b: 12 registered DSP48E2 23x17->40-bit partial products.
    logic               s2_valid_q;
    (* extract_reset = "no" *) uop_tag_t           s2_tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0]  s2_meta_q;
    (* extract_reset = "no" *) logic               s2_special_q;
    (* extract_reset = "no" *) fp_result_t         s2_special_res_q;
    (* extract_reset = "no" *) logic               s2_sign_q;
    (* extract_reset = "no" *) logic signed [18:0] s2_exp_q;
    (* extract_reset = "no" *) logic [2:0]         s2_rmode_q;
    (* extract_reset = "no" *) logic [15:0]        s2_fcw_q;
    (* extract_reset = "no" *) logic [6:0]         s2_pre_exc_q;
    (* extract_reset = "no" *) logic               s2_mant36_q, s2_raw_trunc_q, s2_c35_q, s2_dneg_q;
    (* extract_reset = "no" *) logic [31:0]        s2_ma32_q;
    (* use_dsp = "yes", extract_reset = "no" *) logic [39:0] p00_q, p01_q, p02_q, p03_q;
    (* use_dsp = "yes", extract_reset = "no" *) logic [39:0] p10_q, p11_q, p12_q, p13_q;
    (* use_dsp = "yes", extract_reset = "no" *) logic [39:0] p20_q, p21_q, p22_q, p23_q;

    // Stage 2b -> Stage 3: registered 134-bit product reduction (decouples 12-DSP CARRY8
    // adder tree from shared Stage-3 fp_round_prep 68b subnormal barrel shifter, #8 34->16 lvls).
    logic               s2b_valid_q;
    (* extract_reset = "no" *) uop_tag_t           s2b_tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0]  s2b_meta_q;
    (* extract_reset = "no" *) logic               s2b_special_q;
    (* extract_reset = "no" *) fp_result_t         s2b_special_res_q;
    (* extract_reset = "no" *) logic               s2b_sign_q;
    (* extract_reset = "no" *) logic signed [18:0] s2b_exp_q;
    (* extract_reset = "no" *) logic [2:0]         s2b_rmode_q;
    (* extract_reset = "no" *) logic [15:0]        s2b_fcw_q;
    (* extract_reset = "no" *) logic [6:0]         s2b_pre_exc_q;
    (* extract_reset = "no" *) logic               s2b_mant36_q, s2b_raw_trunc_q;
    (* extract_reset = "no" *) logic [69:0]        s2b_prod_hi_q;
    (* extract_reset = "no" *) logic               s2b_prod_stk_q;
    (* extract_reset = "no" *) logic [67:0]        s2b_p68_q;

    // Stage 3 -> Stage 4: pre-shifted rounding packet + bypass result (mant36/raw_trunc/special).
    logic               s3_valid_q;
    (* extract_reset = "no" *) uop_tag_t           s3_tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0]  s3_meta_q;
    (* extract_reset = "no" *) logic               s3_bypass_q;
    (* extract_reset = "no" *) fp_result_t         s3_bypass_res_q;
    (* extract_reset = "no" *) fp_round_prep_t     s3_rprep_q;

    // 33 (S1): classify, handle specials, and pre-normalize denormals for 67x67 multiply.
    logic               s1_special_d, s1_sign_d, s1_raw_trunc_d;
    fp_result_t         s1_special_res_d;
    logic signed [18:0] s1_exp_d;
    logic [66:0]        s1_ma_d, s1_mb_d;
    logic [6:0]         s1_pre_exc_d;

    always_comb begin : mul_stage1_comb
        fp_class_t ca, cb;
        fp_pkt_t   pkt;
        logic [6:0]  prec_u, lza, lzb;
        logic [1:0]  rc_u;
        logic        ext_u;
        logic signed [18:0] ea, eb;

        ca = fp_classify(in_a_data, in_a_fp);
        cb = fp_classify(in_b_data, in_b_fp);
        fp_decode_mode(in_rmode, in_fcw, prec_u, rc_u, ext_u);

        pkt              = '0;
        s1_special_d     = 1'b0;
        s1_raw_trunc_d   = 1'b0;
        s1_special_res_d = '0;
        s1_sign_d        = ca.sign ^ cb.sign;
        s1_exp_d         = 19'sd0;
        s1_ma_d          = ca.m67;
        s1_mb_d          = cb.m67;
        s1_pre_exc_d     = 7'd0;
        lza              = 7'd0;
        lzb              = 7'd0;
        ea               = 19'sd0;
        eb               = 19'sd0;

        if (in_is_mant36) begin
            // 22Ch FMUL.MANT36.PART: reuse 12 DSP48E2 slices for a.M67 * b.M68[35:0].
            s1_ma_d = {in_a_fp.dtype[2:0], in_a_data};
            s1_mb_d = {31'd0, in_b_data[35:0]};
        end else if (in_src_empty) begin
            s1_special_d                    = 1'b1;
            s1_special_res_d.data           = FP_IND_DATA;
            s1_special_res_d.fp_hi          = FP_IND_HI;
            s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
            s1_special_res_d.exc[FP_EXC_SF] = 1'b1;
            s1_special_res_d.c1             = 1'b0;
            s1_special_res_d.suppress       = !in_fcw[FP_EXC_IE];
        end else if (in_rmode == FP_RMODE_TRUNC67 &&
                     (ca.is_denorm || cb.is_denorm) &&
                     !ca.is_nan && !cb.is_nan && !ca.is_inf && !cb.is_inf &&
                     !ca.is_zero && !cb.is_zero &&
                     (ca.exp17 != 17'h1ffff) && (cb.exp17 != 17'h1ffff)) begin
            // E209 raw-packet 6E9 FMUL.TRUNC67 (FBLD 24CA/24D1/24DD/24E6/24F4 & FBSTP 29A5):
            // P = M_A * (M_B & ~7), no left normalization, M = P >> (66 + P[133]),
            // EXP17 = (EA + EB - FFFF + c) mod 2^17. Must precede ca.is_unnorm for 24F4 (EA=35, J=0).
            s1_raw_trunc_d = 1'b1;
            s1_ma_d        = ca.m67;
            s1_mb_d        = {cb.m67[66:3], 3'b000};
            s1_exp_d       = signed'({2'b00, ca.exp17}) + signed'({2'b00, cb.exp17}) - FP_EXP_BIAS;
        end else if (ca.is_unnorm || cb.is_unnorm) begin
            s1_special_d                    = 1'b1;
            s1_special_res_d.data           = FP_IND_DATA;
            s1_special_res_d.fp_hi          = FP_IND_HI;
            s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
            s1_special_res_d.suppress       = !in_fcw[FP_EXC_IE];
        end else if (ca.is_nan || cb.is_nan) begin
            s1_special_d     = 1'b1;
            s1_special_res_d = fp_nan_binary(ca, cb, in_a_data, in_a_fp, in_b_data, in_b_fp, in_fcw);
        end else if ((ca.is_inf && cb.is_zero) || (ca.is_zero && cb.is_inf)) begin
            s1_special_d                    = 1'b1;
            s1_special_res_d.data           = FP_IND_DATA;
            s1_special_res_d.fp_hi          = FP_IND_HI;
            s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
            s1_special_res_d.suppress       = !in_fcw[FP_EXC_IE];
        end else if (ca.is_inf || cb.is_inf) begin
            s1_special_d           = 1'b1;
            pkt                    = fp_pkt_inf(s1_sign_d);
            s1_special_res_d.data  = pkt.data;
            s1_special_res_d.fp_hi = pkt.fp_hi;
            if (ca.is_denorm || cb.is_denorm) begin
                s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                s1_special_res_d.suppress       = !in_fcw[FP_EXC_DE];
            end
        end else if (ca.is_zero || cb.is_zero) begin
            s1_special_d           = 1'b1;
            pkt                    = fp_pkt_zero(s1_sign_d);
            s1_special_res_d.data  = pkt.data;
            s1_special_res_d.fp_hi = pkt.fp_hi;
            if (ca.is_denorm || cb.is_denorm) begin
                s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                s1_special_res_d.suppress       = !in_fcw[FP_EXC_DE];
            end
        end else begin
            if (ca.is_denorm || cb.is_denorm) begin
                s1_pre_exc_d[FP_EXC_DE] = 1'b1;
                if (!in_fcw[FP_EXC_DE] && !ext_u) begin
                    s1_special_d                    = 1'b1;
                    s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                    s1_special_res_d.suppress       = 1'b1;
                end
            end
            if (USE_EXT_NORM) begin
                s1_ma_d = in_a_norm_m67;
                ea      = in_a_norm_ea;
                s1_mb_d = in_b_norm_m67;
                eb      = in_b_norm_eb;
            end else begin
                if (ca.is_denorm) begin
                    lza     = fp_clz68({ca.m67, 1'b0});
                    s1_ma_d = ca.m67 << lza;
                    ea      = FP_EXP_EXT_MIN - signed'({12'd0, lza});
                end else begin
                    ea      = signed'({2'b00, ca.exp17});
                end
                if (cb.is_denorm) begin
                    lzb     = fp_clz68({cb.m67, 1'b0});
                    s1_mb_d = cb.m67 << lzb;
                    eb      = FP_EXP_EXT_MIN - signed'({12'd0, lzb});
                end else begin
                    eb      = signed'({2'b00, cb.exp17});
                end
            end
            s1_exp_d = ea + eb - FP_EXP_BIAS;
        end
    end

    // 33 (S2b): sum 12 DSP48E2 partial products into registered 70b upper product + sticky + 68b mant36.
    logic [69:0] s2b_prod_hi_d;
    logic        s2b_prod_stk_d;
    logic [67:0] s2b_p68_d;

    always_comb begin : mul_stage2b_comb
        logic [133:0] sum_a, sum_b, sum_c, prod134;
        sum_a   = {94'd0, p00_q} + {77'd0, p01_q, 17'd0} + {60'd0, p02_q, 34'd0} + {43'd0, p03_q, 51'd0};
        sum_b   = {71'd0, p10_q, 23'd0} + {54'd0, p11_q, 40'd0} + {37'd0, p12_q, 57'd0} + {20'd0, p13_q, 74'd0};
        sum_c   = {48'd0, p20_q, 46'd0} + {31'd0, p21_q, 63'd0} + {14'd0, p22_q, 80'd0} + {p23_q[36:0], 97'd0};
        prod134 = sum_a + sum_b + sum_c;
        s2b_p68_d      = prod134[67:0]
                       - (s2_c35_q  ? {s2_ma32_q, 36'd0} : 68'd0)
                       - (s2_dneg_q ? (68'd1 << 33)      : 68'd0);
        s2b_prod_hi_d  = prod134[133:64];
        s2b_prod_stk_d = |prod134[63:0];
    end

    // 33 (S3): 1-bit normalize from registered product and prepare rounding packet
    // (subnormal right-shift + 19-bit exponent bounds) ahead of Stage-4 incrementer.
    logic              s3_bypass_d;
    fp_result_t        s3_bypass_res_d;
    fp_round_prep_t    s3_rprep_d;
    fp_round_prep_in_t s3_rprep_in_d;

    always_comb begin : mul_stage3_comb
        logic [67:0]        r_sig68;
        logic               r_stk;
        logic [66:0]        raw_m67;
        logic [16:0]        raw_e17;
        logic signed [18:0] r_exp;

        r_exp   = s2b_prod_hi_q[69] ? (s2b_exp_q + 19'sd1) : s2b_exp_q;
        r_sig68 = s2b_prod_hi_q[69] ? s2b_prod_hi_q[69:2]  : s2b_prod_hi_q[68:1];
        r_stk   = (s2b_prod_hi_q[69] ? (|s2b_prod_hi_q[1:0]) : s2b_prod_hi_q[0]) | s2b_prod_stk_q;
        s3_rprep_in_d = '{
            sign:      s2b_sign_q,
            exp_s:     r_exp,
            sig68:     r_sig68,
            sticky_in: r_stk,
            rmode:     s2b_rmode_q,
            fcw:       s2b_fcw_q,
            pre_exc:   s2b_pre_exc_q
        };
        s3_rprep_d = USE_EXT_ROUND_PREP ? in_ext_rprep :
                     fp_round_prep(s2b_sign_q, r_exp, r_sig68, r_stk,
                                   s2b_rmode_q, s2b_fcw_q, s2b_pre_exc_q);

        raw_m67 = s2b_prod_hi_q[69] ? s2b_prod_hi_q[69:3] : s2b_prod_hi_q[68:2];
        raw_e17 = (raw_m67 != 67'd0) ? (s2b_exp_q[16:0] + {16'd0, s2b_prod_hi_q[69]}) : 17'd0;
        s3_bypass_d     = s2b_mant36_q || s2b_raw_trunc_q || s2b_special_q;
        s3_bypass_res_d = '0;
        if (s2b_mant36_q) begin
            s3_bypass_res_d.data  = s2b_p68_q[63:0];
            s3_bypass_res_d.fp_hi = '{sign: 1'b0, exp17: 17'd0, dtype: s2b_p68_q[67:64]};
        end else if (s2b_raw_trunc_q) begin
            s3_bypass_res_d.data  = raw_m67[63:0];
            s3_bypass_res_d.fp_hi = '{sign: s2b_sign_q, exp17: raw_e17, dtype: {1'b0, raw_m67[66:64]}};
        end else if (s2b_special_q) begin
            s3_bypass_res_d = s2b_special_res_q;
        end
    end

    // 33 (S4): finalize 64-bit rounding increment + 1-bit carry mux directly into WB
    // (or hand pre-shifted packet to shared execute_fp_pipe rounder when USE_EXT_ROUND_FINISH=1).
    fp_result_t s4_res_d;

    always_comb begin : mul_stage4_comb
        s4_res_d = USE_EXT_ROUND_FINISH ? '0 :
                   (s3_bypass_q ? s3_bypass_res_q : fp_round_finish(s3_rprep_q));
    end

    // 33: advance 4-stage DSP48E2 FP multiplier pipeline on pipe_en (S4 round/pack
    // flows directly into WB Stage 83L without a redundant output flop).
    always_ff @(posedge clk) begin : mul_pipeline_valids
        if (!reset_n || clear) begin
            s1_valid_q  <= 1'b0;
            s2_valid_q  <= 1'b0;
            s2b_valid_q <= 1'b0;
            s3_valid_q  <= 1'b0;
        end else if (pipe_en) begin
            s1_valid_q  <= in_valid;
            s2_valid_q  <= s1_valid_q;
            s2b_valid_q <= s2_valid_q;
            s3_valid_q  <= s2b_valid_q;
        end
    end

    // 33: advance resetless FP multiplier datapath registers on pipe_en (preserves DSP48E2 PREG=1).
    always_ff @(posedge clk) begin : mul_pipeline_datapath
        if (pipe_en) begin
            s1_tag_q         <= in_tag;
            s1_meta_q        <= in_meta;
            s1_special_q     <= s1_special_d;
            s1_special_res_q <= s1_special_res_d;
            s1_sign_q        <= s1_sign_d;
            s1_exp_q         <= s1_exp_d;
            s1_a0_q          <= s1_ma_d[22:0];
            s1_a1_q          <= s1_ma_d[45:23];
            s1_a2_q          <= {2'b00, s1_ma_d[66:46]};
            s1_b0_q          <= s1_mb_d[16:0];
            s1_b1_q          <= s1_mb_d[33:17];
            s1_b2_q          <= s1_mb_d[50:34];
            s1_b3_q          <= {1'b0, s1_mb_d[66:51]};
            s1_rmode_q       <= in_rmode;
            s1_fcw_q         <= in_fcw;
            s1_pre_exc_q     <= s1_pre_exc_d;
            s1_mant36_q      <= in_is_mant36;
            s1_raw_trunc_q   <= s1_raw_trunc_d;
            s1_c35_q         <= in_b_data[35];
            s1_dneg_q        <= in_b_data[35] && !(in_b_data[34] && in_b_data[33] && in_b_data[32]);
            s1_ma32_q        <= in_a_data[31:0];

            s2_tag_q         <= s1_tag_q;
            s2_meta_q        <= s1_meta_q;
            s2_special_q     <= s1_special_q;
            s2_special_res_q <= s1_special_res_q;
            s2_sign_q        <= s1_sign_q;
            s2_exp_q         <= s1_exp_q;
            s2_rmode_q       <= s1_rmode_q;
            s2_fcw_q         <= s1_fcw_q;
            s2_pre_exc_q     <= s1_pre_exc_q;
            s2_mant36_q      <= s1_mant36_q;
            s2_raw_trunc_q   <= s1_raw_trunc_q;
            s2_c35_q         <= s1_c35_q;
            s2_dneg_q        <= s1_dneg_q;
            s2_ma32_q        <= s1_ma32_q;
            p00_q <= s1_a0_q * s1_b0_q;
            p01_q <= s1_a0_q * s1_b1_q;
            p02_q <= s1_a0_q * s1_b2_q;
            p03_q <= s1_a0_q * s1_b3_q;
            p10_q <= s1_a1_q * s1_b0_q;
            p11_q <= s1_a1_q * s1_b1_q;
            p12_q <= s1_a1_q * s1_b2_q;
            p13_q <= s1_a1_q * s1_b3_q;
            p20_q <= s1_a2_q * s1_b0_q;
            p21_q <= s1_a2_q * s1_b1_q;
            p22_q <= s1_a2_q * s1_b2_q;
            p23_q <= s1_a2_q * s1_b3_q;

            s2b_tag_q         <= s2_tag_q;
            s2b_meta_q        <= s2_meta_q;
            s2b_special_q     <= s2_special_q;
            s2b_special_res_q <= s2_special_res_q;
            s2b_sign_q        <= s2_sign_q;
            s2b_exp_q         <= s2_exp_q;
            s2b_rmode_q       <= s2_rmode_q;
            s2b_fcw_q         <= s2_fcw_q;
            s2b_pre_exc_q     <= s2_pre_exc_q;
            s2b_mant36_q      <= s2_mant36_q;
            s2b_raw_trunc_q   <= s2_raw_trunc_q;
            s2b_prod_hi_q     <= s2b_prod_hi_d;
            s2b_prod_stk_q    <= s2b_prod_stk_d;
            s2b_p68_q         <= s2b_p68_d;

            s3_tag_q         <= s2b_tag_q;
            s3_meta_q        <= s2b_meta_q;
            s3_bypass_q      <= s3_bypass_d;
            s3_bypass_res_q  <= s3_bypass_res_d;
            s3_rprep_q       <= s3_rprep_d;
        end
    end

    assign out_valid       = s3_valid_q;
    assign out_tag         = s3_tag_q;
    assign out_meta        = s3_meta_q;
    assign out_res         = s4_res_d;
    assign out_bypass      = s3_bypass_q;
    assign out_bypass_res  = s3_bypass_res_q;
    assign out_rprep       = s3_rprep_q;
    assign out_rprep_in    = s3_rprep_in_d;
    assign early_valid     = s2b_valid_q;
    assign early_tag       = s2b_tag_q;
    assign busy            = s1_valid_q || s2_valid_q || s2b_valid_q || s3_valid_q;
endmodule
