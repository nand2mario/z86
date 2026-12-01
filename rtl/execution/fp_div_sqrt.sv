// Iterative Non-Blocking 86-Bit x87 Divider, Square Root & Partial Remainder:
// Shen & Lipasti §7.4.1 / Fig. 7.14 (shared Port-0 FDIV/FSQRT unit); US5574942.
//
// - FDIV (mode 0): DSP48E2 prescaled radix-128 (7 bits/cycle, 3x DSP48E2 + 1x RAMB18E2)
//   -> 68 quotient bits + exact sticky in 13 cycles (64b) / 11 cycles (53b) / 7 cycles (24b).
// - FSQRT (mode 1): exact radix-4 restoring digit-recurrence (2 bits/cycle)
//   -> 68 root bits + exact sticky in 35 cycles (64b) / 29 cycles (53b) / 14 cycles (24b).
// - FREM (mode 2): radix-2 partial remainder step (up to 64 quotient bits) returning unnormalized
//   remainder + low 6 bits of quotient magnitude for unmodified msrom619 FPREM/FPREM1.
module fp_div_sqrt
    import z86_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter int META_W = 16,
    parameter bit USE_EXT_NORM = 1'b0,
    parameter bit USE_EXT_ROUND_FINISH = 1'b0,
    parameter bit USE_EXT_ROUND_PREP = 1'b0,
    parameter bit COMPACT_FP_DIV = 1'b0
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,

    input  logic              req_valid,
    output logic              req_ready,
    input  uop_tag_t          req_tag,
    input  logic [META_W-1:0] req_meta,
    input  logic [1:0]        req_mode,   // 0=FDIV, 1=FSQRT, 2=FREM
    input  logic [2:0]        req_rmode,
    input  logic [15:0]       req_fcw,
    input  logic              req_src_empty = 1'b0,
    input  logic [63:0]       req_a_data,
    input  fp_hi22_t          req_a_fp,
    input  logic [63:0]       req_b_data,
    input  fp_hi22_t          req_b_fp,
    input  logic [66:0]       req_a_norm_m67 = 67'd0,
    input  logic signed [18:0] req_a_norm_ea = 19'sd0,
    input  logic [66:0]       req_b_norm_m67 = 67'd0,
    input  logic signed [18:0] req_b_norm_eb = 19'sd0,

    output logic              resp_valid,
    input  logic              resp_ready,
    output uop_tag_t          resp_tag,
    output logic [META_W-1:0] resp_meta,
    output fp_result_t        resp_res,
    output logic              resp_bypass,
    output fp_round_prep_t    resp_rprep,
    output logic              round_req_out,
    output fp_round_prep_in_t resp_rprep_in,
    input  fp_round_prep_t    in_ext_rprep = '0,
    output logic [5:0]        resp_rem_q6, // FREM low 6 bits of quotient magnitude
    output logic              busy
);
    localparam logic [1:0] MODE_DIV  = 2'd0,
                           MODE_SQRT = 2'd1,
                           MODE_REM  = 2'd2;

    typedef enum logic [3:0] {
        ST_IDLE      = 4'd0,
        ST_PREP      = 4'd10,
        ST_DIV_K1    = 4'd1,
        ST_DIV_K2    = 4'd2,
        ST_DIV_PRE_B = 4'd3,
        ST_DIV_PRE_A = 4'd4,
        ST_DIV       = 4'd5,
        ST_SQRT      = 4'd6,
        ST_REM       = 4'd7,
        ST_ROUND     = 4'd8,
        ST_DONE      = 4'd9
    } state_t;

    state_t             state_q;
    (* extract_reset = "no" *) uop_tag_t           tag_q;
    (* extract_reset = "no" *) logic [META_W-1:0]  meta_q;
    (* extract_reset = "no" *) logic [1:0]         mode_q;
    logic [1:0]         prec_sel_q;
    (* extract_reset = "no" *) logic [2:0]         rmode_q;
    (* extract_reset = "no" *) logic [15:0]        fcw_q;
    (* extract_reset = "no" *) logic               sign_q;
    (* extract_reset = "no" *) logic signed [18:0] exp_q;
    (* extract_reset = "no" *) logic signed [18:0] prep_eb_q;
    (* extract_reset = "no" *) logic [6:0]         pre_exc_q;
    (* extract_reset = "no" *) logic [6:0]         iter_q;

    // Shared iterative datapath registers.
    (* extract_reset = "no" *) logic [84:0] rem_q;        // running remainder (85b for prescaled FDIV, low 71b for SQRT/REM)
    (* extract_reset = "no" *) logic [77:0] d1_q;         // prescaled divisor B (78b) for FDIV, raw 67b divisor for FREM
    (* extract_reset = "no" *) logic [69:0] q_q;          // quotient (up to 70b for 10x7b FDIV) or 68b square root bits
    (* extract_reset = "no" *) logic [67:0] rad_q;        // remaining radicand bits for FSQRT (shifted left 4/cycle)
    logic [11:0] k_q;          // 12-bit reciprocal prescale factor from 1024x12b ROM
    (* extract_reset = "no" *) fp_result_t  res_q;
    (* extract_reset = "no" *) logic        bypass_q;
    (* extract_reset = "no" *) fp_round_prep_t rprep_q;
    logic [5:0]  rem_q6_q;
    (* max_fanout = 32 *) logic resp_valid_q;

    // 1024x12b reciprocal prescale ROM (1 RAMB18E2): omitted when COMPACT_FP_DIV=1.
    generate
        if (!COMPACT_FP_DIV) begin : gen_k_rom
            (* ram_style = "block" *) logic [11:0] k_rom[1024];
            logic [11:0] k_raw_q, k_reg_q;
            initial begin
                for (int i = 0; i < 1024; i++) begin
                    k_rom[i] = 12'((22'd2097152 + 22'(1024 + i) - 22'd1) / 22'(1024 + i));
                end
            end
            // 33: 2-stage registered 1024x12b reciprocal ROM read from `d1_q[65:56]`
            // (unconditional CE=1/R=0 absorbs `DOA_REG=1` inside RAMB18E2).
            always_ff @(posedge clk) begin : k_rom_read
                k_raw_q <= k_rom[d1_q[65:56]];
                k_reg_q <= k_raw_q;
            end
            assign k_q = k_reg_q;
        end else begin : no_k_rom
            assign k_q = 12'd0;
        end
    endgenerate

    assign req_ready   = (state_q == ST_IDLE);
    assign resp_valid  = resp_valid_q;
    assign resp_tag    = tag_q;
    assign resp_meta   = meta_q;
    assign resp_res    = res_q;
    assign resp_bypass = bypass_q;
    assign resp_rprep  = rprep_q;
    assign resp_rem_q6 = rem_q6_q;
    assign busy        = (state_q != ST_IDLE);

    // 33: combinational next-cycle rounding inputs (local fp_round_prep when USE_EXT_ROUND_FINISH=1,
    // or full fp_round_pack when standalone).
    logic [67:0]       q_aligned_c;
    logic              sticky_rem_c;
    fp_result_t        round_res_c;
    fp_round_prep_t    round_prep_c;
    fp_round_prep_in_t round_prep_in_c;
    always_comb begin : div_sqrt_round
        fp_pkt_t zpkt;
        logic    div_extra_sticky;
        zpkt = fp_pkt_zero(sign_q);
        div_extra_sticky = 1'b0;
        if (mode_q == MODE_DIV && !COMPACT_FP_DIV) begin
            case (prec_sel_q)
                2'd1: begin
                    q_aligned_c      = {q_q[27:2], 42'd0};
                    div_extra_sticky = |q_q[1:0];
                end
                2'd2: begin
                    q_aligned_c      = {q_q[55:0], 12'd0};
                    div_extra_sticky = 1'b0;
                end
                default: begin
                    q_aligned_c      = q_q[69:2];
                    div_extra_sticky = |q_q[1:0];
                end
            endcase
        end else begin
            case (prec_sel_q)
                2'd1:    q_aligned_c = {q_q[25:0], 42'd0};
                2'd2:    q_aligned_c = {q_q[55:0], 12'd0};
                default: q_aligned_c = q_q[67:0];
            endcase
        end
        sticky_rem_c = (|rem_q) || div_extra_sticky || (mode_q == MODE_SQRT && (|rad_q));
        round_prep_in_c = '{
            sign:      sign_q,
            exp_s:     exp_q,
            sig68:     q_aligned_c,
            sticky_in: sticky_rem_c,
            rmode:     rmode_q,
            fcw:       fcw_q,
            pre_exc:   pre_exc_q
        };
        round_prep_c = '0;
        if (mode_q == MODE_REM) begin
            round_res_c = '0;
            if (rem_q[66:0] == 67'd0) begin
                round_res_c.data  = zpkt.data;
                round_res_c.fp_hi = zpkt.fp_hi;
            end else begin
                round_res_c.data  = rem_q[63:0];
                round_res_c.fp_hi = '{sign: sign_q, exp17: exp_q[16:0], dtype: {1'b0, rem_q[66:64]}};
            end
        end else if (USE_EXT_ROUND_FINISH) begin
            round_res_c  = '0;
            round_prep_c = USE_EXT_ROUND_PREP ? in_ext_rprep :
                fp_round_prep(
                    sign_q,
                    exp_q,
                    q_aligned_c,
                    sticky_rem_c,
                    rmode_q,
                    fcw_q,
                    pre_exc_q
                );
        end else begin
            // q_q[67] == 1 for both normalized FDIV and FSQRT; rem_q != 0 (plus any
            // unconsumed FSQRT radicand bits on precision-early-exit) is exact sticky!
            round_res_c = fp_round_pack(
                sign_q,
                exp_q,
                q_aligned_c,
                sticky_rem_c,
                rmode_q,
                fcw_q,
                pre_exc_q
            );
        end
    end
    assign round_req_out = (state_q == ST_ROUND) && (mode_q != MODE_REM);
    assign resp_rprep_in = round_prep_in_c;

    // 33: combinational launch classification and pre-normalization (mantissa compare &
    // exponent alignment deferred to registered ST_PREP to sever 36-level Cone 4).
    logic               launch_special;
    fp_result_t         launch_special_res;
    logic               launch_sign;
    logic signed [18:0] launch_ea, launch_eb;
    logic [6:0]         launch_pre_exc;
    logic [66:0]        launch_ma, launch_mb;
    logic [1:0]         launch_prec_sel;

    // 33: combinational launch classification, precision-step selection, and pre-normalization.
    always_comb begin : div_sqrt_launch_prep
        fp_class_t ca, cb;
        fp_pkt_t   pkt;
        logic [6:0] prec_u, lza, lzb;
        logic [1:0] rc_u;
        logic       ext_u;
        logic signed [18:0] ea, eb;

        ca = fp_classify(req_a_data, req_a_fp);
        cb = fp_classify(req_b_data, req_b_fp);
        fp_decode_mode(req_rmode, req_fcw, prec_u, rc_u, ext_u);
        // Early-exit iteration selection when rounding to 24-bit (single) or 53-bit (double) PC.
        launch_prec_sel = (!ext_u && prec_u == 7'd24) ? 2'd1 :
                          (!ext_u && prec_u == 7'd53) ? 2'd2 : 2'd0;

        pkt                = '0;
        launch_special     = 1'b0;
        launch_special_res = '0;
        launch_sign        = 1'b0;
        launch_ea          = 19'sd0;
        launch_eb          = 19'sd0;
        launch_pre_exc     = 7'd0;
        launch_ma          = ca.m67;
        launch_mb          = cb.m67;
        lza                = 7'd0;
        lzb                = 7'd0;
        ea                 = 19'sd0;
        eb                 = 19'sd0;

        if (req_src_empty && req_mode != MODE_REM) begin
            launch_special                    = 1'b1;
            launch_special_res.data           = req_fcw[FP_EXC_IE] ? FP_IND_DATA : req_a_data;
            launch_special_res.fp_hi          = req_fcw[FP_EXC_IE] ? FP_IND_HI   : req_a_fp;
            launch_special_res.exc[FP_EXC_IE] = 1'b1;
            launch_special_res.exc[FP_EXC_SF] = 1'b1;
            launch_special_res.c1             = 1'b0;
            launch_special_res.suppress       = !req_fcw[FP_EXC_IE];
        end else if (req_mode == MODE_SQRT) begin
            launch_sign = ca.sign;
            if (ca.is_unnorm || (!ca.is_nan && ca.sign && !ca.is_zero)) begin
                launch_special                    = 1'b1;
                launch_special_res.data           = req_fcw[FP_EXC_IE] ? FP_IND_DATA : req_a_data;
                launch_special_res.fp_hi          = req_fcw[FP_EXC_IE] ? FP_IND_HI   : req_a_fp;
                launch_special_res.exc[FP_EXC_IE] = 1'b1;
                launch_special_res.suppress       = !req_fcw[FP_EXC_IE];
            end else if (ca.is_nan) begin
                launch_special = 1'b1;
                if (ca.is_snan) launch_special_res.exc[FP_EXC_IE] = 1'b1;
                pkt                      = fp_pkt_quiet_nan(req_a_data, req_a_fp);
                launch_special_res.data  = pkt.data;
                launch_special_res.fp_hi = pkt.fp_hi;
                launch_special_res.suppress = ca.is_snan && !req_fcw[FP_EXC_IE];
                if (launch_special_res.suppress) begin
                    launch_special_res.data  = req_a_data;
                    launch_special_res.fp_hi = req_a_fp;
                end
            end else if (ca.is_inf || ca.is_zero) begin
                launch_special           = 1'b1;
                launch_special_res.data  = req_a_data;
                launch_special_res.fp_hi = req_a_fp;
            end else begin
                if (ca.is_denorm) begin
                    launch_pre_exc[FP_EXC_DE] = 1'b1;
                    if (!req_fcw[FP_EXC_DE]) begin
                        launch_special                    = 1'b1;
                        launch_special_res.data           = req_a_data;
                        launch_special_res.fp_hi          = req_a_fp;
                        launch_special_res.exc[FP_EXC_DE] = 1'b1;
                        launch_special_res.suppress       = 1'b1;
                    end
                    if (USE_EXT_NORM) begin
                        launch_ma = req_a_norm_m67;
                        ea        = req_a_norm_ea;
                    end else begin
                        lza       = fp_clz68({ca.m67, 1'b0});
                        launch_ma = ca.m67 << lza;
                        ea        = FP_EXP_EXT_MIN - signed'({12'd0, lza});
                    end
                end else begin
                    ea        = signed'({2'b00, ca.exp17});
                end
                launch_ea = ea;
            end
        end else if (req_mode == MODE_REM) begin
            // FREM.TRUNC: a = dividend, b = divisor, both normalized finite positive/signed packets.
            launch_sign = ca.sign;
            ea = signed'({2'b00, ca.exp17});
            eb = signed'({2'b00, cb.exp17});
            if (ca.is_zero || cb.is_zero || ea < eb) begin
                launch_special           = 1'b1;
                launch_special_res.data  = req_a_data;
                launch_special_res.fp_hi = req_a_fp;
            end else begin
                launch_ea = ea;
                launch_eb = eb;
            end
        end else begin
            // MODE_DIV: a / b
            launch_sign = ca.sign ^ cb.sign;
            if (ca.is_unnorm || cb.is_unnorm) begin
                launch_special                    = 1'b1;
                launch_special_res.data           = FP_IND_DATA;
                launch_special_res.fp_hi          = FP_IND_HI;
                launch_special_res.exc[FP_EXC_IE] = 1'b1;
                launch_special_res.suppress       = !req_fcw[FP_EXC_IE];
            end else if (ca.is_nan || cb.is_nan) begin
                launch_special     = 1'b1;
                launch_special_res = fp_nan_binary(ca, cb, req_a_data, req_a_fp, req_b_data, req_b_fp, req_fcw);
            end else if ((ca.is_inf && cb.is_inf) || (ca.is_zero && cb.is_zero)) begin
                launch_special                    = 1'b1;
                launch_special_res.data           = FP_IND_DATA;
                launch_special_res.fp_hi          = FP_IND_HI;
                launch_special_res.exc[FP_EXC_IE] = 1'b1;
                launch_special_res.suppress       = !req_fcw[FP_EXC_IE];
            end else if (cb.is_zero) begin
                // Finite nonzero / 0 -> #ZE, ±Inf.
                launch_special                    = 1'b1;
                pkt                               = fp_pkt_inf(launch_sign);
                launch_special_res.data           = pkt.data;
                launch_special_res.fp_hi          = pkt.fp_hi;
                launch_special_res.exc[FP_EXC_ZE] = 1'b1;
                if (ca.is_denorm) launch_special_res.exc[FP_EXC_DE] = 1'b1;
                launch_special_res.suppress       = !req_fcw[FP_EXC_ZE] || (ca.is_denorm && !req_fcw[FP_EXC_DE]);
            end else if (ca.is_inf) begin
                launch_special           = 1'b1;
                pkt                      = fp_pkt_inf(launch_sign);
                launch_special_res.data  = pkt.data;
                launch_special_res.fp_hi = pkt.fp_hi;
                if (cb.is_denorm) begin
                    launch_special_res.exc[FP_EXC_DE] = 1'b1;
                    launch_special_res.suppress       = !req_fcw[FP_EXC_DE];
                end
            end else if (ca.is_zero || cb.is_inf) begin
                launch_special           = 1'b1;
                pkt                      = fp_pkt_zero(launch_sign);
                launch_special_res.data  = pkt.data;
                launch_special_res.fp_hi = pkt.fp_hi;
                if (ca.is_denorm || cb.is_denorm) begin
                    launch_special_res.exc[FP_EXC_DE] = 1'b1;
                    launch_special_res.suppress       = !req_fcw[FP_EXC_DE];
                end
            end else begin
                if (ca.is_denorm || cb.is_denorm) begin
                    launch_pre_exc[FP_EXC_DE] = 1'b1;
                    if (!req_fcw[FP_EXC_DE] && !ext_u) begin
                        launch_special                    = 1'b1;
                        launch_special_res.exc[FP_EXC_DE] = 1'b1;
                        launch_special_res.suppress       = 1'b1;
                    end
                end
                if (ca.is_denorm) begin
                    if (USE_EXT_NORM) begin
                        launch_ma = req_a_norm_m67;
                        ea        = req_a_norm_ea;
                    end else begin
                        lza       = fp_clz68({ca.m67, 1'b0});
                        launch_ma = ca.m67 << lza;
                        ea        = FP_EXP_EXT_MIN - signed'({12'd0, lza});
                    end
                end else begin
                    ea        = signed'({2'b00, ca.exp17});
                end
                if (cb.is_denorm) begin
                    if (USE_EXT_NORM) begin
                        launch_mb = req_b_norm_m67;
                        eb        = req_b_norm_eb;
                    end else begin
                        lzb       = fp_clz68({cb.m67, 1'b0});
                        launch_mb = cb.m67 << lzb;
                        eb        = FP_EXP_EXT_MIN - signed'({12'd0, lzb});
                    end
                end else begin
                    eb        = signed'({2'b00, cb.exp17});
                end
                launch_ea = ea;
                launch_eb = eb;
            end
        end
    end

    // 33: shared 3x DSP48E2 prescale/quotient multiplier (26b x 12b) + parallel 3:2 CSA subtractors
    // for radix-128 FDIV, radix-4 FSQRT, and radix-2 FREM (compact Radix-2 FDIV/FSQRT when COMPACT_FP_DIV=1).
    logic [77:0] div_mul_x;
    logic [11:0] div_mul_y;
    (* use_dsp = "yes" *) logic [37:0] div_p0, div_p1, div_p2;
    logic [89:0] pre_prod_c;
    logic [85:0] div_r_plus_b, div_p_even, div_p_odd;
    logic [85:0] div_s_try, div_c_try, div_r_try;
    logic [85:0] div_s_fix, div_c_fix, div_r_fix;
    logic [6:0]  div_q_dig;
    logic [77:0] div_next_rem;

    logic [70:0] sqrt_lhs1, sqrt_rhs1, sqrt_sub1, sqrt_rem1;
    logic [67:0] sqrt_q1;
    logic        sqrt_b1;
    logic [70:0] sqrt_lhs2, sqrt_rhs2, sqrt_sub2, sqrt_rem2;
    logic [67:0] sqrt_q2;
    logic        sqrt_b2;
    logic [70:0] rem_sub1;

    generate
        if (!COMPACT_FP_DIV) begin : gen_fast_div_sqrt
            // 33: prescaled Radix-128 FDIV + second Radix-4 FSQRT step.
            always_comb begin : fast_div_sqrt_comb
                if (state_q == ST_DIV_PRE_B) begin
                    div_mul_x = {11'd0, d1_q[66:0]};
                    div_mul_y = k_q;
                end else if (state_q == ST_DIV_PRE_A) begin
                    div_mul_x = {10'd0, rem_q[67:0]};
                    div_mul_y = k_q;
                end else begin
                    div_mul_x = d1_q;
                    div_mul_y = {4'd0, rem_q[84:77]};
                end
                div_p0     = {12'd0, div_mul_x[25:0]} * {26'd0, div_mul_y};
                div_p1     = {12'd0, div_mul_x[51:26]} * {26'd0, div_mul_y};
                div_p2     = {12'd0, div_mul_x[77:52]} * {26'd0, div_mul_y};
                pre_prod_c = ({52'd0, div_p0} + {26'd0, div_p1, 26'd0}) + {div_p2, 52'd0};

                div_r_plus_b = {1'b0, rem_q} + {8'd0, d1_q};
                div_p_even   = {div_p2[33:0], 18'd0, div_p0[33:0]};
                div_p_odd    = {26'd0, div_p1[33:0], 26'd0};
                div_s_try    = {1'b0, rem_q} ^ (~div_p_even) ^ (~div_p_odd);
                div_c_try    = (({1'b0, rem_q} & (~div_p_even)) | ({1'b0, rem_q} & (~div_p_odd)) |
                                ((~div_p_even) & (~div_p_odd)));
                div_r_try    = div_s_try + {div_c_try[84:0], 1'b1} + 86'd1;
                div_s_fix    = div_r_plus_b ^ (~div_p_even) ^ (~div_p_odd);
                div_c_fix    = ((div_r_plus_b & (~div_p_even)) | (div_r_plus_b & (~div_p_odd)) |
                                ((~div_p_even) & (~div_p_odd)));
                div_r_fix    = div_s_fix + {div_c_fix[84:0], 1'b1} + 86'd1;
                if (!div_r_try[85]) begin
                    div_q_dig    = rem_q[83:77];
                    div_next_rem = div_r_try[77:0];
                end else begin
                    div_q_dig    = rem_q[83:77] - 7'd1;
                    div_next_rem = div_r_fix[77:0];
                end

                sqrt_lhs2 = {sqrt_rem1[68:0], rad_q[65:64]};
                sqrt_rhs2 = {1'b0, sqrt_q1, 2'b01};
                sqrt_sub2 = sqrt_lhs2 - sqrt_rhs2;
                sqrt_b2   = !sqrt_sub2[70];
                sqrt_rem2 = sqrt_b2 ? sqrt_sub2 : sqrt_lhs2;
                sqrt_q2   = {sqrt_q1[66:0], sqrt_b2};
            end
        end else begin : gen_compact_div_sqrt
            assign div_mul_x    = 78'd0;
            assign div_mul_y    = 12'd0;
            assign div_p0       = 38'd0;
            assign div_p1       = 38'd0;
            assign div_p2       = 38'd0;
            assign pre_prod_c   = 90'd0;
            assign div_r_plus_b = 86'd0;
            assign div_p_even   = 86'd0;
            assign div_p_odd    = 86'd0;
            assign div_s_try    = 86'd0;
            assign div_c_try    = 86'd0;
            assign div_r_try    = 86'd0;
            assign div_s_fix    = 86'd0;
            assign div_c_fix    = 86'd0;
            assign div_r_fix    = 86'd0;
            assign div_q_dig    = 7'd0;
            assign div_next_rem = 78'd0;
            assign sqrt_lhs2    = 71'd0;
            assign sqrt_rhs2    = 71'd0;
            assign sqrt_sub2    = 71'd0;
            assign sqrt_b2      = 1'b0;
            assign sqrt_rem2    = 71'd0;
            assign sqrt_q2      = 68'd0;
        end
    endgenerate

    // 33: shared Radix-2 FSQRT step 1 and Radix-2 FREM / compact FDIV subtractor.
    // Under COMPACT_FP_DIV, share one 71-bit subtractor across ST_SQRT and ST_DIV/MODE_REM.
    always_comb begin : div_sqrt_datapaths
        sqrt_lhs1 = {rem_q[68:0], rad_q[67:66]};
        sqrt_rhs1 = {1'b0, q_q[67:0], 2'b01};
        if (COMPACT_FP_DIV) begin
            logic [70:0] shared_lhs, shared_rhs, shared_sub;
            shared_lhs = (state_q == ST_SQRT) ? sqrt_lhs1 : rem_q[70:0];
            shared_rhs = (state_q == ST_SQRT) ? sqrt_rhs1 : {4'd0, d1_q[66:0]};
            shared_sub = shared_lhs - shared_rhs;
            sqrt_sub1  = shared_sub;
            rem_sub1   = shared_sub;
        end else begin
            sqrt_sub1 = sqrt_lhs1 - sqrt_rhs1;
            rem_sub1  = rem_q[70:0] - {4'd0, d1_q[66:0]};
        end
        sqrt_b1   = !sqrt_sub1[70];
        sqrt_rem1 = sqrt_b1 ? sqrt_sub1 : sqrt_lhs1;
        sqrt_q1   = {q_q[66:0], sqrt_b1};
    end

    // 33: iterative prescaled radix-128 division, radix-4 square root, and partial remainder FSM.
    always_ff @(posedge clk) begin : div_sqrt_fsm
        if (!reset_n || clear) begin
            state_q      <= ST_IDLE;
            resp_valid_q <= 1'b0;
            rem_q6_q     <= 6'd0;
            prec_sel_q   <= 2'd0;
        end else begin
            case (state_q)
                ST_IDLE: begin
                    if (req_valid) begin
                        tag_q      <= req_tag;
                        meta_q     <= req_meta;
                        mode_q     <= req_mode;
                        prec_sel_q <= launch_prec_sel;
                        rmode_q    <= req_rmode;
                        fcw_q      <= req_fcw;
                        sign_q     <= launch_sign;
                        exp_q      <= launch_ea;
                        prep_eb_q  <= launch_eb;
                        pre_exc_q  <= launch_pre_exc;
                        rem_q6_q   <= 6'd0;

                        if (launch_special) begin
                            res_q        <= launch_special_res;
                            bypass_q     <= 1'b1;
                            state_q      <= ST_DONE;
                            resp_valid_q <= 1'b1;
                        end else begin
                            rem_q   <= {18'd0, launch_ma};
                            d1_q    <= {11'd0, launch_mb};
                            q_q     <= 70'd0;
                            state_q <= ST_PREP;
                        end
                    end
                end

                ST_PREP: begin
                    if (mode_q == MODE_DIV) begin
                        // Pre-align so a_aligned in [b, 2*b) -> quotient MSB q[67] == 1!
                        automatic logic        ma_lt_mb  = (rem_q[66:0] < d1_q[66:0]);
                        automatic logic [67:0] a_aligned = ma_lt_mb ? {rem_q[66:0], 1'b0} : {1'b0, rem_q[66:0]};
                        exp_q <= exp_q - prep_eb_q + FP_EXP_BIAS - (ma_lt_mb ? 19'sd1 : 19'sd0);
                        rem_q <= {17'd0, a_aligned};
                        if (COMPACT_FP_DIV) begin
                            iter_q  <= (prec_sel_q == 2'd1) ? 7'd26 :
                                       (prec_sel_q == 2'd2) ? 7'd56 : 7'd68;
                            state_q <= ST_DIV;
                        end else begin
                            iter_q  <= (prec_sel_q == 2'd1) ? 7'd4 :
                                       (prec_sel_q == 2'd2) ? 7'd8 : 7'd10;
                            state_q <= ST_DIV_K1;
                        end
                    end else if (mode_q == MODE_SQRT) begin
                        automatic logic signed [18:0] e_unb = exp_q - FP_EXP_BIAS;
                        exp_q <= (e_unb >>> 1) + FP_EXP_BIAS;
                        rad_q <= e_unb[0] ? {rem_q[66:0], 1'b0} : {1'b0, rem_q[66:0]};
                        rem_q <= 85'd0;
                        if (COMPACT_FP_DIV) begin
                            iter_q <= (prec_sel_q == 2'd1) ? 7'd26 :
                                      (prec_sel_q == 2'd2) ? 7'd56 : 7'd68;
                        end else begin
                            iter_q <= (prec_sel_q == 2'd1) ? 7'd13 :
                                      (prec_sel_q == 2'd2) ? 7'd28 : 7'd34;
                        end
                        state_q <= ST_SQRT;
                    end else begin
                        // MODE_REM: 1 bit/cycle restoring subtraction for up to 64 steps.
                        automatic logic signed [18:0] diff_s    = exp_q - prep_eb_q;
                        automatic logic [6:0]         rem_iters = (diff_s >= 19'sd63) ? 7'd64 : (diff_s[6:0] + 7'd1);
                        exp_q   <= exp_q - signed'({12'd0, rem_iters}) + 19'sd1;
                        iter_q  <= rem_iters;
                        state_q <= COMPACT_FP_DIV ? ST_DIV : ST_REM;
                    end
                end

                ST_DIV_K1: if (!COMPACT_FP_DIV) begin
                    state_q <= ST_DIV_K2;
                end

                ST_DIV_K2: if (!COMPACT_FP_DIV) begin
                    state_q <= ST_DIV_PRE_B;
                end

                ST_DIV_PRE_B: begin
                    // Cycle 1: compute prescaled divisor B = K * b_norm in [2^77, 1.00147*2^77).
                    d1_q    <= pre_prod_c[77:0];
                    state_q <= ST_DIV_PRE_A;
                end

                ST_DIV_PRE_A: begin
                    // Cycle 2: compute prescaled dividend A = K * a_aligned and pre-shift by 6
                    // so step 0 produces top 7 quotient bits with MSB = 1.
                    rem_q   <= {pre_prod_c[78:0], 6'd0};
                    state_q <= ST_DIV;
                end

                ST_DIV: begin
                    if (COMPACT_FP_DIV) begin
                        // Exact 1-bit/cycle restoring division shared across FDIV and FREM.
                        automatic logic [70:0] next_rem = !rem_sub1[70] ? rem_sub1 : rem_q[70:0];
                        automatic logic        qbit     = !rem_sub1[70];
                        q_q <= {q_q[68:0], qbit};
                        rem_q6_q <= {rem_q6_q[4:0], qbit};
                        if (iter_q == 7'd1) begin
                            rem_q   <= {14'd0, next_rem};
                            state_q <= ST_ROUND;
                        end else begin
                            rem_q  <= {14'd0, next_rem[69:0], 1'b0};
                            iter_q <= iter_q - 7'd1;
                        end
                    end else begin
                        // Prescaled radix-128 step: 7 exact quotient bits per cycle.
                        q_q <= {q_q[62:0], div_q_dig};
                        if (iter_q == 7'd1) begin
                            rem_q   <= {7'd0, div_next_rem};
                            state_q <= ST_ROUND;
                        end else begin
                            rem_q  <= {div_next_rem, 7'd0};
                            iter_q <= iter_q - 7'd1;
                        end
                    end
                end

                ST_SQRT: begin
                    if (COMPACT_FP_DIV) begin
                        // Exact 1-bit/cycle radix-2 restoring square root.
                        rad_q <= {rad_q[65:0], 2'd0};
                        rem_q <= {14'd0, sqrt_rem1};
                        q_q   <= {2'd0, sqrt_q1};
                    end else begin
                        // Exact 2-bit/cycle radix-4 restoring square root.
                        rad_q <= {rad_q[63:0], 4'd0};
                        rem_q <= {14'd0, sqrt_rem2};
                        q_q   <= {2'd0, sqrt_q2};
                    end
                    if (iter_q == 7'd1) begin
                        state_q <= ST_ROUND;
                    end else begin
                        iter_q <= iter_q - 7'd1;
                    end
                end

                ST_REM: if (!COMPACT_FP_DIV) begin
                    // Partial remainder step using dedicated 71-bit subtractor.
                    automatic logic [70:0] next_rem = rem_q[70:0];
                    automatic logic        qbit     = 1'b0;
                    if (!rem_sub1[70]) begin
                        qbit     = 1'b1;
                        next_rem = rem_sub1;
                    end
                    rem_q6_q <= {rem_q6_q[4:0], qbit};
                    if (iter_q == 7'd1) begin
                        rem_q   <= {14'd0, next_rem};
                        state_q <= ST_ROUND;
                    end else begin
                        rem_q  <= {14'd0, next_rem[69:0], 1'b0};
                        iter_q <= iter_q - 7'd1;
                    end
                end

                ST_ROUND: begin
                    if (USE_EXT_ROUND_FINISH && mode_q != MODE_REM) begin
                        rprep_q      <= round_prep_c;
                        bypass_q     <= 1'b0;
                        state_q      <= ST_DONE;
                        resp_valid_q <= 1'b1;
                    end else begin
                        res_q        <= round_res_c;
                        bypass_q     <= 1'b1;
                        state_q      <= ST_DONE;
                        resp_valid_q <= 1'b1;
                    end
                end

                ST_DONE: begin
                    if (resp_ready) begin
                        state_q      <= ST_IDLE;
                        resp_valid_q <= 1'b0;
                    end
                end

                default: begin
                    state_q      <= ST_IDLE;
                    resp_valid_q <= 1'b0;
                end
            endcase
        end
    end
endmodule
