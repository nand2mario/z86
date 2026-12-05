// Port 4 Store Data Converter: US5721855 Fig. 25 MIU store-data path and
// Shen & Lipasti Ch. 7 Fig. 7.14 / §7.6.3 Port 4 STD deposit into the SDB.
// Integer and non-rounding FSTDs pass through in 0 cycles; rounding IEEE
// binary32/64 stores (`FP_STD_REAL32/64[_RAW]`) split across one registered
// pipeline stage (`fp_std_pipe_q`) sharing a single `fp_round_sig` to break
// the 38-level RS P4 -> fp_pack_real_store -> store_queue timing cone.
module std_converter
    import z86_pkg::*;
    import z86_fp_pkg::*;
(
    input  logic               clk,
    input  logic               reset_n,
    input  logic               init_valid,
    input  logic               rat_clear,
    input  logic               std_valid,
    input  logic               std_execute,
    input  execution_payload_t std_payload,
    input  logic               std_consume,
    input  logic               sb_sta_rot_busy,
    input  logic [15:0]        fp_fcw,
    output logic               std_ready_now,
    output logic               std_ready_raw,
    output logic [63:0]        std_packed_data,
    output logic               std_status_request,
    output writeback_t         std_status_candidate
);
    typedef struct packed {
        logic               valid;
        uop_tag_t           tag;
        logic               is_f64;
        logic               is_raw;
        logic               pub;
        logic               sign;
        logic [16:0]        exp17;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
        logic               is_denorm;
        logic               is_unnorm;
        logic [50:0]        nan_frac; // m64[61:11]
        logic signed [18:0] exp_target;
        logic               is_uf;
        logic [67:0]        r_sig;
        logic               r_stk;
    } fp_std_pipe_t;

    fp_std_pipe_t fp_std_pipe_q, fp_std_pipe_d;
    logic         std_is_fp_real, std_is_fp_real_raw, std_fp_pipe_hit;

    assign std_is_fp_real_raw = std_valid && std_payload.u.op[4] &&
        (std_payload.u.aux.stdata.fp_mode inside {FP_STD_REAL32, FP_STD_REAL64, FP_STD_REAL32_RAW, FP_STD_REAL64_RAW});
    assign std_is_fp_real  = std_execute && std_payload.u.op[4] &&
        (std_payload.u.aux.stdata.fp_mode inside {FP_STD_REAL32, FP_STD_REAL64, FP_STD_REAL32_RAW, FP_STD_REAL64_RAW});
    assign std_fp_pipe_hit = fp_std_pipe_q.valid && (fp_std_pipe_q.tag == std_payload.tag);
    assign std_ready_now   = std_execute && (!std_is_fp_real || std_fp_pipe_hit) && !sb_sta_rot_busy;
    assign std_ready_raw   = std_valid && (!std_is_fp_real_raw || std_fp_pipe_hit) && !sb_sta_rot_busy;

    // Stage 41a (Port 4): classify 86-bit FP store operand and perform underflow right-shift + sticky.
    always_comb begin : fp_std_stage1
        fp_class_t          c;
        logic               is_f64, is_raw, is_uf, den_stk;
        logic signed [18:0] exp_unbiased, exp_target, diff_s;
        logic [6:0]         ushift;
        logic [67:0]        sig_in, den_sig;
        fp_std_pipe_d = '0;
        c      = fp_classify(std_payload.a, std_payload.a_fp);
        is_raw = std_payload.u.aux.stdata.fp_mode inside {FP_STD_REAL32_RAW, FP_STD_REAL64_RAW};
        is_f64 = std_payload.u.aux.stdata.fp_mode inside {FP_STD_REAL64, FP_STD_REAL64_RAW};
        exp_unbiased = c.is_denorm ? -19'sd16382 : (signed'({2'b00, c.exp17}) - FP_EXP_BIAS);
        exp_target   = exp_unbiased + (is_f64 ? 19'sd1023 : 19'sd127);
        is_uf        = !is_raw && (exp_target <= 19'sd0);
        diff_s       = 19'sd1 - exp_target;
        ushift       = (diff_s >= 19'sd68) ? 7'd68 : diff_s[6:0];
        sig_in       = {c.m67, 1'b0};
        fp_shr68_sticky(sig_in, ushift, den_sig, den_stk);

        fp_std_pipe_d.valid      = 1'b1;
        fp_std_pipe_d.tag        = std_payload.tag;
        fp_std_pipe_d.is_f64     = is_f64;
        fp_std_pipe_d.is_raw     = is_raw;
        fp_std_pipe_d.pub        = std_payload.u.high8;
        fp_std_pipe_d.sign       = c.sign;
        fp_std_pipe_d.exp17      = c.exp17;
        fp_std_pipe_d.is_zero    = c.is_zero;
        fp_std_pipe_d.is_inf     = c.is_inf;
        fp_std_pipe_d.is_nan     = c.is_nan;
        fp_std_pipe_d.is_snan    = c.is_snan;
        fp_std_pipe_d.is_denorm  = c.is_denorm;
        fp_std_pipe_d.is_unnorm  = c.is_unnorm;
        fp_std_pipe_d.nan_frac   = c.m67[64:14];
        fp_std_pipe_d.exp_target = exp_target;
        fp_std_pipe_d.is_uf      = is_uf;
        fp_std_pipe_d.r_sig      = is_uf ? den_sig : sig_in;
        fp_std_pipe_d.r_stk      = is_uf ? den_stk : 1'b0;
    end

    // Stage 41a -> 41b (Port 4): register pre-rounded FP store packet for 1 cycle.
    always_ff @(posedge clk) begin : fp_std_pipe_reg
        if (!reset_n) begin
            fp_std_pipe_q <= '0;
        end else if (init_valid || rat_clear) begin
            fp_std_pipe_q.valid <= 1'b0;
        end else if (std_is_fp_real && !std_fp_pipe_hit) begin
            fp_std_pipe_q <= fp_std_pipe_d;
        end else if (std_consume || !std_is_fp_real) begin
            fp_std_pipe_q.valid <= 1'b0;
        end
    end

    // Stage 41b (Port 4): shared `fp_round_sig` + IEEE binary32/64 pack for pipelined FSTD,
    // plus 0-cycle passthrough for integer and non-rounding FP stores.
    always_comb begin : std_completion
        fp_result_t         fp_st_r;
        logic [1:0]         rc;
        logic [6:0]         prec;
        logic [63:0]        q64;
        logic               carry, inc, inexact, to_inf;
        logic signed [18:0] max_exp, e_out;
        logic [10:0]        e11;
        logic [7:0]         e8;
        std_status_request = std_ready_now;
        std_status_candidate = '0;
        std_status_candidate.tag = std_payload.tag;
        std_packed_data = std_payload.a;
        fp_st_r = '0;
        rc      = fp_fcw[11:10];
        prec    = fp_std_pipe_q.is_f64 ? 7'd53 : 7'd24;
        max_exp = fp_std_pipe_q.is_f64 ? 19'sd2046 : 19'sd254;
        to_inf  = 1'b0;
        fp_round_sig(fp_std_pipe_q.sign, fp_std_pipe_q.r_sig, fp_std_pipe_q.r_stk,
                     prec, rc, q64, carry, inc, inexact);
        e_out = fp_std_pipe_q.exp_target + (carry ? 19'sd1 : 19'sd0);
        e11   = {fp_std_pipe_q.exp17[16], fp_std_pipe_q.exp17[9:0]} + (carry ? 11'd1 : 11'd0);
        e8    = {fp_std_pipe_q.exp17[16], fp_std_pipe_q.exp17[6:0]} + (carry ? 8'd1 : 8'd0);

        if (std_payload.u.op[4]) begin
            case (std_payload.u.aux.stdata.fp_mode)
                FP_STD_REAL32, FP_STD_REAL64: begin // FSTD.REAL32 / FSTD.REAL64 (Stage 41b)
                    if (fp_std_pipe_q.is_unnorm) begin
                        fp_st_r.exc[FP_EXC_IE] = 1'b1;
                        fp_st_r.data = fp_std_pipe_q.is_f64 ? 64'hfff8_0000_0000_0000 : 64'h0000_0000_ffc0_0000;
                        if (!fp_fcw[FP_EXC_IE]) fp_st_r.suppress = 1'b1;
                    end else if (fp_std_pipe_q.is_zero) begin
                        fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, 63'd0} : {32'd0, fp_std_pipe_q.sign, 31'd0};
                    end else if (fp_std_pipe_q.is_inf) begin
                        fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, 11'h7ff, 52'd0} : {32'd0, fp_std_pipe_q.sign, 8'hff, 23'd0};
                    end else if (fp_std_pipe_q.is_nan) begin
                        if (fp_std_pipe_q.is_snan) fp_st_r.exc[FP_EXC_IE] = 1'b1;
                        fp_st_r.data = fp_std_pipe_q.is_f64 ?
                            {fp_std_pipe_q.sign, 11'h7ff, 1'b1, fp_std_pipe_q.nan_frac} :
                            {32'd0, fp_std_pipe_q.sign, 8'hff, 1'b1, fp_std_pipe_q.nan_frac[50:29]};
                        if (fp_std_pipe_q.is_snan && !fp_fcw[FP_EXC_IE]) fp_st_r.suppress = 1'b1;
                    end else begin
                        if (fp_std_pipe_q.is_denorm) begin
                            fp_st_r.exc[FP_EXC_DE] = 1'b1;
                            if (!fp_fcw[FP_EXC_DE]) fp_st_r.suppress = 1'b1;
                        end
                        if (fp_std_pipe_q.is_uf) begin
                            fp_st_r.c1      = inc;
                            fp_st_r.inexact = inexact;
                            if (inexact) fp_st_r.exc[FP_EXC_PE] = 1'b1;
                            if (inexact || !fp_fcw[FP_EXC_UE]) fp_st_r.exc[FP_EXC_UE] = 1'b1;
                            if (!fp_fcw[FP_EXC_UE]) fp_st_r.suppress = 1'b1;
                            if (carry || q64[63])
                                fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, 11'd1, q64[62:11]} :
                                                                      {32'd0, fp_std_pipe_q.sign, 8'd1, q64[62:40]};
                            else
                                fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, 11'd0, q64[62:11]} :
                                                                      {32'd0, fp_std_pipe_q.sign, 8'd0, q64[62:40]};
                        end else if (e_out > max_exp) begin
                            fp_st_r.exc[FP_EXC_OE] = 1'b1;
                            fp_st_r.exc[FP_EXC_PE] = 1'b1;
                            fp_st_r.inexact        = 1'b1;
                            if (!fp_fcw[FP_EXC_OE]) fp_st_r.suppress = 1'b1;
                            to_inf = (rc == FP_RC_RN) || (rc == FP_RC_RU && !fp_std_pipe_q.sign) ||
                                     (rc == FP_RC_RD && fp_std_pipe_q.sign);
                            if (to_inf) begin
                                fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, 11'h7ff, 52'd0} :
                                                                      {32'd0, fp_std_pipe_q.sign, 8'hff, 23'd0};
                                fp_st_r.c1   = 1'b1;
                            end else begin
                                fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, 11'h7fe, 52'hffff_ffff_ffff_f} :
                                                                      {32'd0, fp_std_pipe_q.sign, 8'hfe, 23'h7fffff};
                                fp_st_r.c1   = 1'b0;
                            end
                        end else begin
                            fp_st_r.c1      = inc;
                            fp_st_r.inexact = inexact;
                            if (inexact) fp_st_r.exc[FP_EXC_PE] = 1'b1;
                            fp_st_r.data = fp_std_pipe_q.is_f64 ? {fp_std_pipe_q.sign, e_out[10:0], q64[62:11]} :
                                                                  {32'd0, fp_std_pipe_q.sign, e_out[7:0], q64[62:40]};
                        end
                    end
                    std_packed_data = fp_st_r.data;
                    std_status_candidate.suppressed   = fp_st_r.suppress;
                    std_status_candidate.flags[6:0]   = fp_std_pipe_q.pub ? fp_st_r.exc : 7'd0;
                    std_status_candidate.flags[10:7]  = {2'b00, fp_st_r.c1, 1'b0};
                    std_status_candidate.flags[14:11] = (fp_std_pipe_q.pub && !fp_st_r.suppress) ? 4'b0010 : 4'b0000;
                    std_status_candidate.flags[15]    = fp_std_pipe_q.pub && (|fp_st_r.exc);
                end
                FP_STD_REAL32_RAW, FP_STD_REAL64_RAW: begin // Raw IEEE binary32/64 store (Stage 41b)
                    std_packed_data = fp_std_pipe_q.is_f64 ?
                        {fp_std_pipe_q.sign, e11, q64[62:11]} :
                        {32'd0, fp_std_pipe_q.sign, e8, q64[62:40]};
                end
                FP_STD_DSZ: begin // Raw integer / low 16/32/64 bits
                    std_packed_data = std_payload.a;
                end
                FP_STD_SEXPT16: begin // FSTD.SEXPT16 -> {sign, exp15}
                    std_packed_data = {48'd0, fp_pack_sexpt16(std_payload.a_fp)};
                end
                FP_STD_MANT64: begin // FSTD.MANT64 -> M68[66:3] (ext80 mantissa & FCVT.FIX int)
                    std_packed_data = {std_payload.a_fp.dtype[2:0], std_payload.a[63:3]};
                end
                default: std_packed_data = std_payload.a;
            endcase
        end
    end
endmodule
