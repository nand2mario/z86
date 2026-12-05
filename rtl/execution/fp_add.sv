// 3-Cycle Pipelined 86-Bit x87 Floating-Point Adder / Subtractor / Normalizer:
// Shen & Lipasti §7.4.1 / Fig. 7.14 (Port-0 FP execution, 3-cycle FADD latency);
// US5574942; US6282554.
//
// Supports FADD, FSUB, and unary FPNORM across TRUNC67, RNE64, RC64, RC53, RC24, and RCPC
// at 1/clk throughput (3 cycles latency on all normal/denormal/ext-exp ops):
// - Stage 1 (in -> s1_q): classify, exponent diff, parallel 67b magnitude compare, and 70b align shift.
// - Stage 2 (s1_q -> s2_q): 71b add/sub, CLZ71, capped left-shift normalize (exact masked-UF shift
//   identity when big_exp >= FP_EXP_EXT_MIN), and fast round-prep (no serial right-shifter).
// - Stage 3 (s2_q -> WB/eu_bypass3): shared 64b rounding increment + pack (`fp_round_finish`).
// Rare extended-exponent subnormal inputs (`big_exp < FP_EXP_EXT_MIN` with architectural masked UF)
// take 1 extra cycle via `s2_sub_valid_q` through the shared `fp_shr68_sticky` rounder.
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
    output logic              in_ready,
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

    // Stage 2 registered outputs + Stage 1 1-cycle-early wakeup tag.
    output logic              out_valid,
    output uop_tag_t          out_tag,
    output logic [META_W-1:0] out_meta,
    output fp_result_t        out_res,
    output logic              out_bypass,
    output fp_result_t        out_bypass_res,
    output fp_round_prep_t    out_rprep,
    output logic              rprep_req,
    output fp_round_prep_in_t out_rprep_in,
    input  logic              rprep_grant = 1'b1,
    input  fp_round_prep_t    in_ext_rprep = '0,
    output logic              early_valid,
    output uop_tag_t          early_tag,
    output logic              busy
);
    // -------------------------------------------------------------------------
    // Stage 1 -> Stage 2 pipeline registers (unpack, special screen, aligned operands)
    // -------------------------------------------------------------------------
    logic               s1_valid_q;
    uop_tag_t           s1_tag_q;
    logic [META_W-1:0]  s1_meta_q;
    logic               s1_special_q;
    fp_result_t         s1_special_res_q;
    logic               s1_sign_q;
    logic               s1_eff_sub_q;
    logic signed [18:0] s1_big_exp_q;
    logic [69:0]        s1_big70_q;
    logic [69:0]        s1_small70_q;
    logic [6:0]         s1_max_lshift_q;
    logic               s1_need_sub_q;
    logic [2:0]         s1_rmode_q;
    logic [15:0]        s1_fcw_q;
    logic [6:0]         s1_pre_exc_q;

    // -------------------------------------------------------------------------
    // Rare Stage 2b hold register (only when big_exp < FP_EXP_EXT_MIN && masked UF)
    // -------------------------------------------------------------------------
    logic               s2_sub_valid_q;
    uop_tag_t           s2_sub_tag_q;
    logic [META_W-1:0]  s2_sub_meta_q;
    logic               s2_sub_bypass_q;
    fp_result_t         s2_sub_bypass_res_q;
    fp_round_prep_in_t  s2_sub_rprep_in_q;

    // -------------------------------------------------------------------------
    // Stage 2 -> Stage 3 pipeline registers (pre-shifted rounding packet + bypass)
    // -------------------------------------------------------------------------
    logic               s2_valid_q;
    uop_tag_t           s2_tag_q;
    logic [META_W-1:0]  s2_meta_q;
    logic               s2_bypass_q;
    fp_result_t         s2_bypass_res_q;
    fp_round_prep_t     s2_rprep_q;

    // 33 (S1): classify operands, handle specials, order magnitudes, and right-shift align small operand.
    logic               s1_special_d, s1_sign_d, s1_eff_sub_d, s1_need_sub_d;
    fp_result_t         s1_special_res_d;
    logic signed [18:0] s1_big_exp_d;
    logic [69:0]        s1_big70_d, s1_small70_d;
    logic [6:0]         s1_max_lshift_d;
    logic [6:0]         s1_pre_exc_d;

    always_comb begin : add_stage1_comb
        fp_class_t ca, cb;
        fp_pkt_t   pkt;
        logic sb_eff, eff_sub, ea_gt_eb, ea_eq_eb, m_a_ge_b, a_ge_b, zsign, stk;
        logic signed [18:0] ea, eb, diff_ab, diff_ba, raw_diff, min_headroom;
        logic [6:0] prec_u, exp_diff;
        logic [1:0] rc_u;
        logic ext_u;
        logic [69:0] shr_in70, shr70, small_shifted70;

        ca = fp_classify(in_a_data, in_a_fp);
        cb = fp_classify(in_b_data, in_b_fp);
        fp_decode_mode(in_rmode, in_fcw, prec_u, rc_u, ext_u);

        pkt              = '0;
        sb_eff           = 1'b0;
        eff_sub          = 1'b0;
        ea_gt_eb         = 1'b0;
        ea_eq_eb         = 1'b0;
        m_a_ge_b         = 1'b0;
        a_ge_b           = 1'b0;
        zsign            = 1'b0;
        stk              = 1'b0;
        ea               = 19'sd0;
        eb               = 19'sd0;
        diff_ab          = 19'sd0;
        diff_ba          = 19'sd0;
        raw_diff         = 19'sd0;
        min_headroom     = 19'sd0;
        exp_diff         = 7'd0;
        shr_in70         = 70'd0;
        shr70            = 70'd0;
        small_shifted70  = 70'd0;
        s1_special_d     = 1'b0;
        s1_special_res_d = '0;
        s1_sign_d        = 1'b0;
        s1_eff_sub_d     = 1'b0;
        s1_big_exp_d     = 19'sd0;
        s1_big70_d       = 70'd0;
        s1_small70_d     = 70'd0;
        s1_max_lshift_d  = 7'd0;
        s1_need_sub_d    = 1'b0;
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
                s1_sign_d    = cb.sign;
                s1_eff_sub_d = 1'b0;
                s1_big_exp_d = cb.is_denorm ? FP_EXP_EXT_MIN : signed'({2'b00, cb.exp17});
                s1_big70_d   = {cb.m67, 3'b000};
                s1_small70_d = 70'd0;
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

                diff_ab  = ea - eb;
                diff_ba  = eb - ea;
                ea_gt_eb = (ea > eb);
                ea_eq_eb = (ea == eb);
                m_a_ge_b = (ca.m67 >= cb.m67);

                // Shift runs strictly from exponent sign (ea_gt_eb) in parallel with 67b magnitude compare;
                // when ea == eb the shift amount is 0 and the final mux selects big/small directly.
                shr_in70 = ea_gt_eb ? {cb.m67, 3'b000} : {ca.m67, 3'b000};
                raw_diff = ea_gt_eb ? diff_ab : diff_ba;
                exp_diff = (raw_diff >= 19'sd70) ? 7'd70 : raw_diff[6:0];
                fp_shr70_sticky(shr_in70, exp_diff, shr70, stk);
                small_shifted70 = shr70 | {69'd0, stk};

                if (ca.is_zero) begin
                    s1_eff_sub_d = 1'b0;
                    s1_sign_d    = sb_eff;
                    s1_big_exp_d = eb;
                    s1_big70_d   = {cb.m67, 3'b000};
                    s1_small70_d = 70'd0;
                end else if (cb.is_zero) begin
                    s1_eff_sub_d = 1'b0;
                    s1_sign_d    = ca.sign;
                    s1_big_exp_d = ea;
                    s1_big70_d   = {ca.m67, 3'b000};
                    s1_small70_d = 70'd0;
                end else begin
                    a_ge_b       = ea_eq_eb ? m_a_ge_b : ea_gt_eb;
                    s1_eff_sub_d = eff_sub;
                    s1_sign_d    = a_ge_b ? ca.sign : sb_eff;
                    s1_big_exp_d = ea_gt_eb ? ea : eb;
                    s1_big70_d   = a_ge_b ? {ca.m67, 3'b000} : {cb.m67, 3'b000};
                    s1_small70_d = ea_eq_eb ? (a_ge_b ? {cb.m67, 3'b000} : {ca.m67, 3'b000}) : small_shifted70;
                end
            end
        end

        min_headroom    = s1_big_exp_d - FP_EXP_EXT_MIN;
        s1_need_sub_d   = !s1_special_d && !ext_u && in_fcw[FP_EXC_UE] && (s1_big_exp_d < FP_EXP_EXT_MIN);
        s1_max_lshift_d = (s1_big_exp_d < FP_EXP_EXT_MIN) ? 7'd0 :
                          (min_headroom >= 19'sd70)       ? 7'd70 : min_headroom[6:0];
    end

    // 33 (S2): 71-bit add/sub, CLZ71, capped left-shift normalize, and fast round-prep.
    // For s1_big_exp_q >= FP_EXP_EXT_MIN, clamping lshift to s1_max_lshift_q under masked UF
    // yields the exact bit-identical subnormal significand and sticky bit without a right shifter.
    logic              s2_bypass_d;
    fp_result_t        s2_bypass_res_d;
    fp_round_prep_t    s2_rprep_fast_d;
    fp_round_prep_in_t s2_rprep_in_d;

    always_comb begin : add_stage2_comb
        logic [70:0]        sum71, norm71;
        logic [6:0]         clz, lshift, eff_lshift, prec_u;
        logic [1:0]         rc_u;
        logic               ext_u, is_zero, is_masked_uf_fast, r_stk;
        logic signed [18:0] exp_norm, r_exp;
        logic [67:0]        r_sig68;
        fp_pkt_t            zpkt;

        sum71 = s1_eff_sub_q ? ({1'b0, s1_big70_q} - {1'b0, s1_small70_q}) :
                               ({1'b0, s1_big70_q} + {1'b0, s1_small70_q});
        clz   = fp_clz71(sum71);

        fp_decode_mode(s1_rmode_q, s1_fcw_q, prec_u, rc_u, ext_u);
        is_zero           = (sum71 == 71'd0);
        lshift            = clz - 7'd1;
        is_masked_uf_fast = !s1_need_sub_q && !ext_u && s1_fcw_q[FP_EXC_UE] &&
                            !sum71[70] && (lshift > s1_max_lshift_q);
        eff_lshift        = is_masked_uf_fast ? s1_max_lshift_q : lshift;
        norm71            = sum71 << eff_lshift;
        exp_norm          = s1_big_exp_q - signed'({12'd0, lshift});

        if (sum71[70]) begin
            r_exp   = s1_big_exp_q + 19'sd1;
            r_sig68 = sum71[70:3];
            r_stk   = |sum71[2:0];
        end else begin
            r_exp   = exp_norm;
            r_sig68 = norm71[69:2];
            r_stk   = |norm71[1:0];
        end

        s2_rprep_in_d = '{
            sign:      s1_sign_q,
            exp_s:     r_exp,
            sig68:     r_sig68,
            sticky_in: r_stk,
            rmode:     s1_rmode_q,
            fcw:       s1_fcw_q,
            pre_exc:   s1_pre_exc_q
        };
        s2_rprep_fast_d = fp_round_prep_ext_shr(
            s1_sign_q, r_exp, r_sig68, r_stk,
            s1_rmode_q, s1_fcw_q, s1_pre_exc_q,
            r_sig68, 1'b0
        );

        zpkt            = fp_pkt_zero(rc_u == FP_RC_RD);
        s2_bypass_d     = s1_special_q || is_zero;
        s2_bypass_res_d = '0;
        if (s1_special_q) begin
            s2_bypass_res_d = s1_special_res_q;
        end else if (is_zero) begin
            // Exact cancellation: +0 except round-down (-inf) produces -0.
            s2_bypass_res_d.exc   = s1_pre_exc_q;
            s2_bypass_res_d.data  = zpkt.data;
            s2_bypass_res_d.fp_hi = zpkt.fp_hi;
        end
    end

    // 33 (S3): finalize 64-bit rounding increment + 1-bit carry mux directly into WB/eu_bypass3
    // (or hand pre-shifted packet to shared execute_fp_pipe rounder when USE_EXT_ROUND_FINISH=1).
    fp_result_t s3_res_d;

    always_comb begin : add_stage3_round
        s3_res_d = USE_EXT_ROUND_FINISH ? '0 :
                   (s2_bypass_q ? s2_bypass_res_q : fp_round_finish(s2_rprep_q));
    end

    // 33: advance 2-stage FP adder pipeline (plus rare 1-cycle extended-UF hold) on pipe_en.
    always_ff @(posedge clk) begin : add_pipeline_regs
        if (!reset_n || clear) begin
            s1_valid_q     <= 1'b0;
            s2_sub_valid_q <= 1'b0;
            s2_valid_q     <= 1'b0;
        end else if (pipe_en) begin
            if (s2_sub_valid_q) begin
                if (rprep_grant) begin
                    s2_sub_valid_q  <= 1'b0;
                    s2_valid_q      <= 1'b1;
                    s2_tag_q        <= s2_sub_tag_q;
                    s2_meta_q       <= s2_sub_meta_q;
                    s2_bypass_q     <= s2_sub_bypass_q;
                    s2_bypass_res_q <= s2_sub_bypass_res_q;
                    s2_rprep_q      <= USE_EXT_ROUND_PREP ? in_ext_rprep :
                                       fp_round_prep(s2_sub_rprep_in_q.sign, s2_sub_rprep_in_q.exp_s,
                                                     s2_sub_rprep_in_q.sig68, s2_sub_rprep_in_q.sticky_in,
                                                     s2_sub_rprep_in_q.rmode, s2_sub_rprep_in_q.fcw,
                                                     s2_sub_rprep_in_q.pre_exc);
                end else begin
                    s2_valid_q <= 1'b0;
                end
            end else begin
                s1_valid_q       <= in_valid;
                s1_tag_q         <= in_tag;
                s1_meta_q        <= in_meta;
                s1_special_q     <= s1_special_d;
                s1_special_res_q <= s1_special_res_d;
                s1_sign_q        <= s1_sign_d;
                s1_eff_sub_q     <= s1_eff_sub_d;
                s1_big_exp_q     <= s1_big_exp_d;
                s1_big70_q       <= s1_big70_d;
                s1_small70_q     <= s1_small70_d;
                s1_max_lshift_q  <= s1_max_lshift_d;
                s1_need_sub_q    <= s1_need_sub_d;
                s1_rmode_q       <= in_rmode;
                s1_fcw_q         <= in_fcw;
                s1_pre_exc_q     <= s1_pre_exc_d;

                if (s1_valid_q && s1_need_sub_q) begin
                    s2_sub_valid_q      <= 1'b1;
                    s2_sub_tag_q        <= s1_tag_q;
                    s2_sub_meta_q       <= s1_meta_q;
                    s2_sub_bypass_q     <= s2_bypass_d;
                    s2_sub_bypass_res_q <= s2_bypass_res_d;
                    s2_sub_rprep_in_q   <= s2_rprep_in_d;
                    s2_valid_q          <= 1'b0;
                end else begin
                    s2_valid_q      <= s1_valid_q;
                    s2_tag_q        <= s1_tag_q;
                    s2_meta_q       <= s1_meta_q;
                    s2_bypass_q     <= s2_bypass_d;
                    s2_bypass_res_q <= s2_bypass_res_d;
                    s2_rprep_q      <= s2_rprep_fast_d;
                end
            end
        end
    end

    assign in_ready       = pipe_en && !s2_sub_valid_q;
    assign out_valid      = s2_valid_q;
    assign out_tag        = s2_tag_q;
    assign out_meta       = s2_meta_q;
    assign out_res        = s3_res_d;
    assign out_bypass     = s2_bypass_q;
    assign out_bypass_res = s2_bypass_res_q;
    assign out_rprep      = s2_rprep_q;
    assign rprep_req      = s2_sub_valid_q;
    assign out_rprep_in   = s2_sub_rprep_in_q;
    assign early_valid    = s2_sub_valid_q ? 1'b1 : (s1_valid_q && !s1_need_sub_q);
    assign early_tag      = s2_sub_valid_q ? s2_sub_tag_q : s1_tag_q;
    assign busy           = s1_valid_q || s2_sub_valid_q || s2_valid_q;
endmodule
