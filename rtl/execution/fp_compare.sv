// 1-Cycle Registered 86-Bit x87 Comparator (FCOMPARE.X87 223h / FCOMPARE 22Fh):
// Shen & Lipasti §7.4.1; IA-32 Vol. 1 §8.1.3 & Vol. 2 FCOM/FUCOM/FTST/FCOMI/FUCOMI.
//
// Ordered (unordered==0): raises IE on any NaN (QNaN or SNaN) or unsupported operand.
// Unordered (unordered==1): raises IE only on SNaN or unsupported operand; QNaN yields unordered without IE.
// Sets C3/C2/C0 (x87) or ZF/PF/CF (EFLAGS) = {111 unordered, 100 equal, 001 less, 000 greater}.
module fp_compare
    import z86_pkg::*;
    import z86_fp_pkg::*;
#(
    parameter int META_W = 16,
    parameter bit USE_EXT_NORM = 1'b0
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              clear,
    input  logic              pipe_en,

    input  logic              in_valid,
    input  uop_tag_t          in_tag,
    input  logic [META_W-1:0] in_meta,
    input  logic              in_eflags_mode, // 0=FCOMPARE.X87 (223h), 1=FCOMPARE (22Fh)
    input  logic              in_unordered,   // 0=ordered (FCOM/FCOMI/FTST), 1=unordered (FUCOM/FUCOMI)
    input  logic              in_cmp_zero,    // 1=FTST (compare src1 against +0.0)
    input  logic              in_src_empty = 1'b0,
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
    output logic [3:0]        out_fcc,        // {C3, C2, C1(=0), C0}
    output logic [6:0]        out_exc,        // {SF, PE, UE, OE, ZE, DE, IE}
    output logic              out_suppress,   // suppress CC/EFLAGS/pop on unmasked IE/DE
    output logic              out_eflags_mode,
    output logic              busy
);
    logic              valid_q, eflags_q, suppress_q;
    uop_tag_t          tag_q;
    logic [META_W-1:0] meta_q;
    logic [3:0]        fcc_q;
    logic [6:0]        exc_q;

    logic [3:0] fcc_d;
    logic [6:0] exc_d;
    logic       suppress_d;

    // 33: classify and compare two 86-bit FP packets (handling ±0, denormals, ±Inf, QNaN/SNaN).
    always_comb begin : fp_compare_comb
        fp_class_t ca, cb;
        logic [63:0] b_d;
        fp_hi22_t    b_h;
        logic signed [18:0] ea, eb;
        logic [66:0] ma, mb;
        logic [6:0]  lza, lzb;
        logic        mag_gt, mag_lt;

        b_d = in_cmp_zero ? 64'd0 : in_b_data;
        b_h = in_cmp_zero ? '0    : in_b_fp;
        ca  = fp_classify(in_a_data, in_a_fp);
        cb  = fp_classify(b_d, b_h);

        fcc_d      = 4'b0000; // {C3, C2, C1, C0}
        exc_d      = 7'd0;
        suppress_d = 1'b0;
        ea         = 19'sd0;
        eb         = 19'sd0;
        ma         = 67'd0;
        mb         = 67'd0;
        lza        = 7'd0;
        lzb        = 7'd0;
        mag_gt     = 1'b0;
        mag_lt     = 1'b0;

        if (in_src_empty) begin
            fcc_d            = 4'b1101; // C3=1, C2=1, C1=0, C0=1 (#IS)
            exc_d[FP_EXC_IE] = 1'b1;
            exc_d[FP_EXC_SF] = 1'b1;
            suppress_d       = !in_fcw[FP_EXC_IE];
        end else if (ca.is_unnorm || cb.is_unnorm) begin
            fcc_d            = 4'b1101; // C3=1, C2=1, C1=0, C0=1
            exc_d[FP_EXC_IE] = 1'b1;
            suppress_d       = !in_fcw[FP_EXC_IE];
        end else if (ca.is_nan || cb.is_nan) begin
            fcc_d = 4'b1101; // Unordered: C3=1, C2=1, C1=0, C0=1
            if (!in_unordered || ca.is_snan || cb.is_snan) begin
                exc_d[FP_EXC_IE] = 1'b1;
                suppress_d       = !in_fcw[FP_EXC_IE];
            end
        end else begin
            if (ca.is_denorm || cb.is_denorm) begin
                exc_d[FP_EXC_DE] = 1'b1;
                suppress_d       = !in_fcw[FP_EXC_DE];
            end
            if (ca.is_zero && cb.is_zero) begin
                fcc_d = 4'b1000; // +0 == -0 -> C3=1, C2=0, C1=0, C0=0
            end else if (ca.sign != cb.sign) begin
                fcc_d = ca.sign ? 4'b0001 : 4'b0000; // negative < positive
            end else if (ca.is_inf && cb.is_inf) begin
                fcc_d = 4'b1000; // same-sign infinities are equal
            end else if (ca.is_inf) begin
                fcc_d = ca.sign ? 4'b0001 : 4'b0000;
            end else if (cb.is_inf) begin
                fcc_d = ca.sign ? 4'b0000 : 4'b0001;
            end else if (ca.is_zero) begin
                fcc_d = cb.sign ? 4'b0000 : 4'b0001;
            end else if (cb.is_zero) begin
                fcc_d = ca.sign ? 4'b0001 : 4'b0000;
            end else begin
                // Both finite nonzero with same sign: normalize denormals for exact comparison.
                if (USE_EXT_NORM) begin
                    ma = in_a_norm_m67;
                    ea = in_a_norm_ea;
                    mb = in_b_norm_m67;
                    eb = in_b_norm_eb;
                end else begin
                    if (ca.is_denorm) begin
                        lza = fp_clz68({ca.m67, 1'b0});
                        ma  = ca.m67 << lza;
                        ea  = FP_EXP_EXT_MIN - signed'({12'd0, lza});
                    end else begin
                        ma  = ca.m67;
                        ea  = signed'({2'b00, ca.exp17});
                    end
                    if (cb.is_denorm) begin
                        lzb = fp_clz68({cb.m67, 1'b0});
                        mb  = cb.m67 << lzb;
                        eb  = FP_EXP_EXT_MIN - signed'({12'd0, lzb});
                    end else begin
                        mb  = cb.m67;
                        eb  = signed'({2'b00, cb.exp17});
                    end
                end
                mag_gt = (ea > eb) || (ea == eb && ma > mb);
                mag_lt = (ea < eb) || (ea == eb && ma < mb);
                if (!mag_gt && !mag_lt)
                    fcc_d = 4'b1000; // equal
                else if (ca.sign ? mag_gt : mag_lt)
                    fcc_d = 4'b0001; // a < b
                else
                    fcc_d = 4'b0000; // a > b
            end
        end
    end

    // 33: register comparison outputs for Port-0 writeback.
    always_ff @(posedge clk) begin : fp_compare_reg
        if (!reset_n || clear) begin
            valid_q <= 1'b0;
        end else if (pipe_en) begin
            valid_q    <= in_valid;
            tag_q      <= in_tag;
            meta_q     <= in_meta;
            eflags_q   <= in_eflags_mode;
            fcc_q      <= fcc_d;
            exc_q      <= exc_d;
            suppress_q <= suppress_d;
        end
    end

    assign out_valid       = valid_q;
    assign out_tag         = tag_q;
    assign out_meta        = meta_q;
    assign out_fcc         = fcc_q;
    assign out_exc         = exc_q;
    assign out_suppress    = suppress_q;
    assign out_eflags_mode = eflags_q;
    assign busy            = valid_q;
endmodule
