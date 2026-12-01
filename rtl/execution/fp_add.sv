// 4-Cycle Pipelined 86-Bit x87 Floating-Point Adder / Subtractor / Normalizer:
// Shen & Lipasti §7.4.1 / Fig. 7.14 (Port-0 FP execution); US5574942; US6282554.
//
// Supports FADD, FSUB, and unary FPNORM across TRUNC67, RNE64, RC64, RC53, RC24, and RCPC
// at 1/clk throughput (4 cycles latency, global pipe_en stall). Splitting S3 normalize
// from S4 IEEE-754/x87 round-and-pack cuts the 38-level s2_clz_q -> s3_res_q path for 100 MHz.
module fp_add
    import z86_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter int META_W = 16,
    parameter bit USE_EXT_ROUND_FINISH = 1'b0,
    parameter bit USE_EXT_ROUND_PREP = 1'b0
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              pipe_en,

    // Stage 1 inputs (Port 0 dispatch).
    input  logic              in_valid,
    input  uop_tag_t          in_tag,
    input  logic [META_W-1:0] in_meta,
    input  logic              in_is_sub,
    input  logic              in_is_norm,
    input  logic              in_src_empty = 1'b0,
    input  logic [2:0]        in_rmode,
    input  logic [15:0]       in_fcw,
    input  logic [63:0]       in_a_data,
    input  fp_hi22_t          in_a_fp,
    input  logic [63:0]       in_b_data,
    input  fp_hi22_t          in_b_fp,

    // Stage 3 registered outputs + Stage 2 1-cycle-early wakeup tag.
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
    // -------------------------------------------------------------------------
    // Stage 1 -> Stage 2 pipeline registers (unpack, special screen, swap)
    // -------------------------------------------------------------------------
    logic               s1_valid_q;
    uop_tag_t           s1_tag_q;
    logic [META_W-1:0]  s1_meta_q;
    logic               s1_special_q;
    fp_result_t         s1_special_res_q;
    logic               s1_sign_q;
    logic               s1_eff_sub_q;
    logic signed [18:0] s1_big_exp_q;
    logic [66:0]        s1_big_m_q;
    logic [66:0]        s1_small_m_q;
    logic [6:0]         s1_exp_diff_q;
    logic [2:0]         s1_rmode_q;
    logic [15:0]        s1_fcw_q;
    logic [6:0]         s1_pre_exc_q;

    // -------------------------------------------------------------------------
    // Stage 2 -> Stage 3 pipeline registers (aligned add/sub + LZC)
    // -------------------------------------------------------------------------
    logic               s2_valid_q;
    uop_tag_t           s2_tag_q;
    logic [META_W-1:0]  s2_meta_q;
    logic               s2_special_q;
    fp_result_t         s2_special_res_q;
    logic               s2_sign_q;
    logic signed [18:0] s2_exp_q;
    logic [70:0]        s2_sum71_q;
    logic [6:0]         s2_clz_q;
    logic [2:0]         s2_rmode_q;
    logic [15:0]        s2_fcw_q;
    logic [6:0]         s2_pre_exc_q;

    // -------------------------------------------------------------------------
    // Stage 3 -> Stage 4 pipeline registers (pre-shifted rounding packet + bypass)
    // -------------------------------------------------------------------------
    logic               s3_valid_q;
    uop_tag_t           s3_tag_q;
    logic [META_W-1:0]  s3_meta_q;
    logic               s3_bypass_q;
    fp_result_t         s3_bypass_res_q;
    fp_round_prep_t     s3_rprep_q;

    // 33 (S1): classify operands, handle specials, and order magnitudes.
    logic               s1_special_d, s1_sign_d, s1_eff_sub_d;
    fp_result_t         s1_special_res_d;
    logic signed [18:0] s1_big_exp_d;
    logic [66:0]        s1_big_m_d, s1_small_m_d;
    logic [6:0]         s1_exp_diff_d;
    logic [6:0]         s1_pre_exc_d;

    always_comb begin : add_stage1_comb
        fp_class_t ca, cb;
        fp_pkt_t   pkt;
        logic sb_eff, eff_sub, a_ge_b, zsign;
        logic signed [18:0] ea, eb, diff_s;
        logic [6:0] prec_u;
        logic [1:0] rc_u;
        logic ext_u;

        ca = fp_classify(in_a_data, in_a_fp);
        cb = fp_classify(in_b_data, in_b_fp);
        fp_decode_mode(in_rmode, in_fcw, prec_u, rc_u, ext_u);

        pkt              = '0;
        sb_eff           = 1'b0;
        eff_sub          = 1'b0;
        a_ge_b           = 1'b0;
        zsign            = 1'b0;
        ea               = 19'sd0;
        eb               = 19'sd0;
        diff_s           = 19'sd0;
        s1_special_d     = 1'b0;
        s1_special_res_d = '0;
        s1_sign_d        = 1'b0;
        s1_eff_sub_d     = 1'b0;
        s1_big_exp_d     = 19'sd0;
        s1_big_m_d       = 67'd0;
        s1_small_m_d     = 67'd0;
        s1_exp_diff_d    = 7'd0;
        s1_pre_exc_d     = 7'd0;

        if (in_is_norm) begin
            // Unary FPNORM(b): normalize & round source B (accepts unnormalized finite packets e.g. FREM.TRUNC 1124).
            if (cb.is_unnorm && cb.exp17 == 17'h1ffff) begin
                s1_special_d = 1'b1;
                s1_special_res_d.data            = FP_IND_DATA;
                s1_special_res_d.fp_hi           = FP_IND_HI;
                s1_special_res_d.exc[FP_EXC_IE]  = 1'b1;
                s1_special_res_d.suppress        = !in_fcw[FP_EXC_IE];
            end else if (cb.is_nan) begin
                s1_special_d = 1'b1;
                if (cb.is_snan) s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
                pkt                    = fp_pkt_quiet_nan(in_b_data, in_b_fp);
                s1_special_res_d.data  = pkt.data;
                s1_special_res_d.fp_hi = pkt.fp_hi;
                s1_special_res_d.suppress = cb.is_snan && !in_fcw[FP_EXC_IE];
            end else if (cb.is_inf || cb.is_zero) begin
                s1_special_d           = 1'b1;
                s1_special_res_d.data  = in_b_data;
                s1_special_res_d.fp_hi = in_b_fp;
            end else begin
                if (cb.is_denorm) begin
                    s1_pre_exc_d[FP_EXC_DE] = 1'b1;
                    if (!in_fcw[FP_EXC_DE]) begin
                        s1_special_d                    = 1'b1;
                        s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                        s1_special_res_d.suppress       = 1'b1;
                    end
                end
                s1_sign_d     = cb.sign;
                s1_eff_sub_d  = 1'b0;
                s1_big_exp_d  = cb.is_denorm ? FP_EXP_EXT_MIN : signed'({2'b00, cb.exp17});
                s1_big_m_d    = cb.m67;
                s1_small_m_d  = 67'd0;
                s1_exp_diff_d = 7'd0;
            end
        end else if (in_src_empty) begin
            s1_special_d                    = 1'b1;
            s1_special_res_d.data           = FP_IND_DATA;
            s1_special_res_d.fp_hi          = FP_IND_HI;
            s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
            s1_special_res_d.exc[FP_EXC_SF] = 1'b1;
            s1_special_res_d.c1             = 1'b0;
            s1_special_res_d.suppress       = !in_fcw[FP_EXC_IE];
        end else begin
            sb_eff  = cb.sign ^ in_is_sub;
            eff_sub = ca.sign ^ sb_eff;

            if (ca.is_unnorm || cb.is_unnorm) begin
                s1_special_d                    = 1'b1;
                s1_special_res_d.data           = FP_IND_DATA;
                s1_special_res_d.fp_hi          = FP_IND_HI;
                s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
                s1_special_res_d.suppress       = !in_fcw[FP_EXC_IE];
            end else if (ca.is_nan || cb.is_nan) begin
                s1_special_d     = 1'b1;
                s1_special_res_d = fp_nan_binary(ca, cb, in_a_data, in_a_fp, in_b_data, in_b_fp, in_fcw);
            end else if (ca.is_inf && cb.is_inf) begin
                s1_special_d = 1'b1;
                if (eff_sub) begin
                    s1_special_res_d.data           = FP_IND_DATA;
                    s1_special_res_d.fp_hi          = FP_IND_HI;
                    s1_special_res_d.exc[FP_EXC_IE] = 1'b1;
                    s1_special_res_d.suppress       = !in_fcw[FP_EXC_IE];
                end else begin
                    pkt                    = fp_pkt_inf(ca.sign);
                    s1_special_res_d.data  = pkt.data;
                    s1_special_res_d.fp_hi = pkt.fp_hi;
                end
            end else if (ca.is_inf) begin
                s1_special_d           = 1'b1;
                pkt                    = fp_pkt_inf(ca.sign);
                s1_special_res_d.data  = pkt.data;
                s1_special_res_d.fp_hi = pkt.fp_hi;
                if (cb.is_denorm) begin
                    s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                    s1_special_res_d.suppress       = !in_fcw[FP_EXC_DE];
                end
            end else if (cb.is_inf) begin
                s1_special_d           = 1'b1;
                pkt                    = fp_pkt_inf(sb_eff);
                s1_special_res_d.data  = pkt.data;
                s1_special_res_d.fp_hi = pkt.fp_hi;
                if (ca.is_denorm) begin
                    s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                    s1_special_res_d.suppress       = !in_fcw[FP_EXC_DE];
                end
            end else if (ca.is_zero && cb.is_zero) begin
                s1_special_d           = 1'b1;
                zsign                  = (ca.sign == sb_eff) ? ca.sign : (rc_u == FP_RC_RD);
                pkt                    = fp_pkt_zero(zsign);
                s1_special_res_d.data  = pkt.data;
                s1_special_res_d.fp_hi = pkt.fp_hi;
            end else begin
                if (ca.is_denorm || cb.is_denorm) begin
                    s1_pre_exc_d[FP_EXC_DE] = 1'b1;
                    if (!in_fcw[FP_EXC_DE] && !ext_u) begin
                        s1_special_d                    = 1'b1;
                        s1_special_res_d.exc[FP_EXC_DE] = 1'b1;
                        s1_special_res_d.suppress       = 1'b1;
                    end
                end
                ea = ca.is_zero ? 19'sd0 : (ca.is_denorm ? FP_EXP_EXT_MIN : signed'({2'b00, ca.exp17}));
                eb = cb.is_zero ? 19'sd0 : (cb.is_denorm ? FP_EXP_EXT_MIN : signed'({2'b00, cb.exp17}));

                if (ca.is_zero) begin
                    a_ge_b = 1'b0;
                end else if (cb.is_zero) begin
                    a_ge_b = 1'b1;
                end else if (ea != eb) begin
                    a_ge_b = (ea > eb);
                end else begin
                    a_ge_b = (ca.m67 >= cb.m67);
                end

                s1_eff_sub_d = (ca.is_zero || cb.is_zero) ? 1'b0 : eff_sub;
                if (a_ge_b) begin
                    s1_sign_d    = ca.sign;
                    s1_big_exp_d = ea;
                    s1_big_m_d   = ca.m67;
                    s1_small_m_d = cb.m67;
                    diff_s       = cb.is_zero ? 19'sd0 : (ea - eb);
                end else begin
                    s1_sign_d    = sb_eff;
                    s1_big_exp_d = eb;
                    s1_big_m_d   = cb.m67;
                    s1_small_m_d = ca.m67;
                    diff_s       = ca.is_zero ? 19'sd0 : (eb - ea);
                end
                s1_exp_diff_d = (diff_s >= 19'sd70) ? 7'd70 : diff_s[6:0];
            end
        end
    end

    // 33 (S2): right-shift align small operand with sticky jam, add/sub, and count leading zeros.
    logic [70:0] s2_sum71_d;
    logic [6:0]  s2_clz_d;

    always_comb begin : add_stage2_comb
        logic [69:0] big70, small_raw70, small70, shr70;
        logic        stk;
        big70       = {s1_big_m_q, 3'b000};
        small_raw70 = {s1_small_m_q, 3'b000};
        fp_shr70_sticky(small_raw70, s1_exp_diff_q, shr70, stk);
        small70     = shr70 | {69'd0, stk};
        s2_sum71_d  = s1_eff_sub_q ? ({1'b0, big70} - {1'b0, small70}) :
                                     ({1'b0, big70} + {1'b0, small70});
        s2_clz_d    = fp_clz71(s2_sum71_d);
    end

    // 33 (S3): normalize sum71 and prepare rounding packet (subnormal right-shift
    // + 19-bit exponent bounds) ahead of Stage-4 incrementer.
    logic              s3_bypass_d;
    fp_result_t        s3_bypass_res_d;
    fp_round_prep_t    s3_rprep_d;
    fp_round_prep_in_t s3_rprep_in_d;

    always_comb begin : add_stage3_norm
        logic [6:0]         lshift, prec_u;
        logic [1:0]         rc_u;
        logic               ext_u, is_zero, r_stk;
        logic [70:0]        norm71;
        logic signed [18:0] exp_norm, r_exp;
        logic [67:0]        r_sig68;
        fp_pkt_t            zpkt;

        lshift   = s2_clz_q - 7'd1;
        norm71   = s2_sum71_q << lshift;
        exp_norm = s2_exp_q - signed'({12'd0, lshift});
        is_zero  = (s2_sum71_q == 71'd0);

        if (s2_sum71_q[70]) begin
            r_exp   = s2_exp_q + 19'sd1;
            r_sig68 = s2_sum71_q[70:3];
            r_stk   = |s2_sum71_q[2:0];
        end else begin
            r_exp   = exp_norm;
            r_sig68 = norm71[69:2];
            r_stk   = |norm71[1:0];
        end

        s3_rprep_in_d = '{
            sign:      s2_sign_q,
            exp_s:     r_exp,
            sig68:     r_sig68,
            sticky_in: r_stk,
            rmode:     s2_rmode_q,
            fcw:       s2_fcw_q,
            pre_exc:   s2_pre_exc_q
        };
        s3_rprep_d = USE_EXT_ROUND_PREP ? in_ext_rprep :
                     fp_round_prep(s2_sign_q, r_exp, r_sig68, r_stk,
                                   s2_rmode_q, s2_fcw_q, s2_pre_exc_q);

        fp_decode_mode(s2_rmode_q, s2_fcw_q, prec_u, rc_u, ext_u);
        zpkt            = fp_pkt_zero(rc_u == FP_RC_RD);
        s3_bypass_d     = s2_special_q || is_zero;
        s3_bypass_res_d = '0;
        if (s2_special_q) begin
            s3_bypass_res_d = s2_special_res_q;
        end else if (is_zero) begin
            // Exact cancellation: +0 except round-down (-inf) produces -0.
            s3_bypass_res_d.exc   = s2_pre_exc_q;
            s3_bypass_res_d.data  = zpkt.data;
            s3_bypass_res_d.fp_hi = zpkt.fp_hi;
        end
    end

    // 33 (S4): finalize 64-bit rounding increment + 1-bit carry mux directly into WB
    // (or hand pre-shifted packet to shared execute_fp_pipe rounder when USE_EXT_ROUND_FINISH=1).
    fp_result_t s4_res_d;

    always_comb begin : add_stage4_round
        s4_res_d = USE_EXT_ROUND_FINISH ? '0 :
                   (s3_bypass_q ? s3_bypass_res_q : fp_round_finish(s3_rprep_q));
    end

    // 33: advance 3-stage FP adder pipeline on pipe_en (S4 round/pack flows
    // directly into WB Stage 83L without a redundant output flop).
    always_ff @(posedge clk) begin : add_pipeline_regs
        if (!reset_n || clear) begin
            s1_valid_q <= 1'b0;
            s2_valid_q <= 1'b0;
            s3_valid_q <= 1'b0;
        end else if (pipe_en) begin
            s1_valid_q       <= in_valid;
            s1_tag_q         <= in_tag;
            s1_meta_q        <= in_meta;
            s1_special_q     <= s1_special_d;
            s1_special_res_q <= s1_special_res_d;
            s1_sign_q        <= s1_sign_d;
            s1_eff_sub_q     <= s1_eff_sub_d;
            s1_big_exp_q     <= s1_big_exp_d;
            s1_big_m_q       <= s1_big_m_d;
            s1_small_m_q     <= s1_small_m_d;
            s1_exp_diff_q    <= s1_exp_diff_d;
            s1_rmode_q       <= in_rmode;
            s1_fcw_q         <= in_fcw;
            s1_pre_exc_q     <= s1_pre_exc_d;

            s2_valid_q       <= s1_valid_q;
            s2_tag_q         <= s1_tag_q;
            s2_meta_q        <= s1_meta_q;
            s2_special_q     <= s1_special_q;
            s2_special_res_q <= s1_special_res_q;
            s2_sign_q        <= s1_sign_q;
            s2_exp_q         <= s1_big_exp_q;
            s2_sum71_q       <= s2_sum71_d;
            s2_clz_q         <= s2_clz_d;
            s2_rmode_q       <= s1_rmode_q;
            s2_fcw_q         <= s1_fcw_q;
            s2_pre_exc_q     <= s1_pre_exc_q;

            s3_valid_q       <= s2_valid_q;
            s3_tag_q         <= s2_tag_q;
            s3_meta_q        <= s2_meta_q;
            s3_bypass_q      <= s3_bypass_d;
            s3_bypass_res_q  <= s3_bypass_res_d;
            s3_rprep_q       <= s3_rprep_d;
        end
    end

    assign out_valid      = s3_valid_q;
    assign out_tag        = s3_tag_q;
    assign out_meta       = s3_meta_q;
    assign out_res        = s4_res_d;
    assign out_bypass     = s3_bypass_q;
    assign out_bypass_res = s3_bypass_res_q;
    assign out_rprep      = s3_rprep_q;
    assign out_rprep_in   = s3_rprep_in_d;
    assign early_valid    = s2_valid_q;
    assign early_tag   = s2_tag_q;
    assign busy        = s1_valid_q || s2_valid_q || s3_valid_q;
endmodule
