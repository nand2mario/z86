// Port-0 Multi-Cycle / Pipelined x87 Floating-Point Execution Controller:
// Shen & Lipasti §7.4.1 / Fig. 7.14 (Port-0 FP execution & shared FDIV/FSQRT);
// US5574942 Figs. 3-5; US6282554; IA-32 Vol. 1 §8.
//
// Coordinates five sub-units behind Port 0 (`kind == U_FP_PIPE`):
// - `fprom` (1-cycle synchronous 512x86 BRAM for FREADROM 030h)
// - `fp_compare` (1-cycle registered FCOMPARE.X87 223h / FCOMPARE 22Fh)
// - `fp_add` (3-cycle pipelined 86-bit FADD/FSUB/FPNORM, 1/clk throughput)
// - `fp_mul_dsp` (4-cycle pipelined 12x DSP48E2 67x67 FMUL, 1/clk throughput)
// - `fp_div_sqrt` (iterative non-blocking FDIV/FSQRT/FREM)
// Uses per-unit pipe_en backpressure with a fixed-priority exit mux so zero extra
// WB lanes or output FIFOs are required, and dead squashed responses drain cleanly.
module execute_fp_pipe
    import z86_pkg::*;
    import z86_fp_pkg::*;
(
    input  logic               clk,
    input  logic               reset_n,
    input  logic               clear,
    input  logic               execute_valid,
    input  logic               wake_execute_valid,
    input  execution_payload_t payload,
    input  logic [15:0]        fcw,
    output logic               execute_ready,
    output logic               request_valid,
    output logic               div_ready,
    output logic               response_valid,
    output uop_tag_t           response_tag,
    input  logic               response_live,
    input  logic               grant,
    output writeback_t         candidate,
    output logic               early_wake_valid,
    output uop_tag_t           early_wake_tag,
    output logic               drained
);
    // Per-operation publication metadata carried alongside tag through each pipeline:
    // meta[0] = pub_c1, meta[1] = pub_pe, meta[2] = pub_fcc, meta[3] = pub_eflags, meta[4] = is_rem
    localparam int META_W = 5;

    logic        is_fp_pipe;
    logic [4:0]  op;
    logic [2:0]  rmode;
    logic [META_W-1:0] req_meta;
    logic        is_rom, is_cmp, is_add, is_mul, is_ds, is_cvt;
    logic        out_ready;

    assign is_fp_pipe = (payload.u.kind == U_FP_PIPE);
    assign op         = payload.u.op;
    assign rmode      = payload.u.address.displacement[20:18];
    assign req_meta   = {
        (op == FP_PIPE_REM),
        payload.u.address.displacement[24], // pub_eflags
        payload.u.address.displacement[23], // pub_fcc
        payload.u.address.displacement[22], // pub_pe
        payload.u.address.displacement[21]  // pub_c1
    };

    assign is_rom = is_fp_pipe && (op == FP_PIPE_READROM);
    assign is_cmp = is_fp_pipe && (op inside {FP_PIPE_CMP_X87, FP_PIPE_CMP_EF});
    assign is_add = is_fp_pipe && (op inside {FP_PIPE_ADD, FP_PIPE_SUB, FP_PIPE_NORM});
    assign is_mul = is_fp_pipe && (op inside {FP_PIPE_MUL, FP_PIPE_MUL_PART});
    assign is_ds  = is_fp_pipe && (op inside {FP_PIPE_DIV, FP_PIPE_SQRT, FP_PIPE_REM});
    assign is_cvt = is_fp_pipe && (op inside {FP_PIPE_NORM_SIGEXP, FP_PIPE_SHIFT_EXP,
                                              FP_PIPE_NORM_SINT, FP_PIPE_CVT_FIX, FP_PIPE_ADD_FIX});

    // Sub-unit output & stall signals.
    logic              ds_req_ready, ds_resp_valid, ds_busy;
    uop_tag_t          ds_resp_tag;
    logic [META_W-1:0] ds_resp_meta;
    fp_result_t        ds_resp_res;
    logic [5:0]        ds_rem_q6;

    logic              mul_out_valid, mul_busy, mul_early_valid;
    uop_tag_t          mul_out_tag, mul_early_tag;
    logic [META_W-1:0] mul_out_meta;
    fp_result_t        mul_out_res;

    logic              add_out_valid, add_busy, add_early_valid, add_in_ready, add_rprep_req;
    uop_tag_t          add_out_tag, add_early_tag;
    logic [META_W-1:0] add_out_meta;
    fp_result_t        add_out_res;

    logic              cvt_out_valid, cvt_busy, cvt_out_assist, cvt_early_valid;
    uop_tag_t          cvt_out_tag, cvt_early_tag;
    logic [META_W-1:0] cvt_out_meta;
    fp_result_t        cvt_out_res;
    logic [16:0]       cvt_out_assist_exp17;

    logic              cmp_out_valid, cmp_out_suppress, cmp_out_eflags, cmp_busy;
    uop_tag_t          cmp_out_tag;
    logic [META_W-1:0] cmp_out_meta;
    logic [3:0]        cmp_out_fcc;
    logic [6:0]        cmp_out_exc;

    logic              rom_valid_q;
    uop_tag_t          rom_tag_q;
    logic [META_W-1:0] rom_meta_q;
    logic [63:0]       rom_data;
    fp_hi22_t          rom_hi;

    // Fixed-priority exit arbitration: ds > mul > add > cvt > cmp > rom.
    // Also arbitrate single shared Stage-3 fp_round_prep across ds > fair(mul, add)
    // (1-bit toggle guarantees starvation-free progress if add stalled behind mul).
    logic ds_resp_ready, ds_round_req;
    logic mul_base_en, add_base_en, mul_want_rprep, add_want_rprep, rprep_any_grant, cvt_need_shr;
    logic ds_rprep_grant, mul_rprep_grant, add_rprep_grant;
    logic rprep_turn_q;
    logic mul_pipe_en, add_pipe_en, cvt_pipe_en, cmp_pipe_en, rom_pipe_en;
    assign out_ready       = !response_live || grant;
    assign ds_resp_ready   = out_ready;
    assign mul_base_en     = !mul_out_valid || (!ds_resp_valid && out_ready);
    assign add_base_en     = !add_out_valid || (!ds_resp_valid && !mul_out_valid && out_ready);
    assign mul_want_rprep  = mul_base_en && mul_early_valid;
    assign add_want_rprep  = add_base_en && add_rprep_req;
    assign ds_rprep_grant  = ds_round_req;
    assign mul_rprep_grant = !ds_round_req && mul_want_rprep && (!add_want_rprep || !rprep_turn_q);
    assign add_rprep_grant = !ds_round_req && add_want_rprep && (!mul_want_rprep ||  rprep_turn_q);
    assign rprep_any_grant = ds_rprep_grant || mul_rprep_grant || add_rprep_grant;
    assign cvt_need_shr    = execute_valid && is_cvt && (op inside {FP_PIPE_SHIFT_EXP, FP_PIPE_CVT_FIX});
    assign mul_pipe_en     = mul_base_en && (!mul_early_valid || mul_rprep_grant);
    assign add_pipe_en     = add_base_en;
    assign cvt_pipe_en     = (!cvt_out_valid || (!ds_resp_valid && !mul_out_valid && !add_out_valid && out_ready)) &&
                             !(cvt_need_shr && rprep_any_grant);
    assign cmp_pipe_en     = !cmp_out_valid || (!ds_resp_valid && !mul_out_valid && !add_out_valid && !cvt_out_valid && out_ready);
    assign rom_pipe_en     = !rom_valid_q   || (!ds_resp_valid && !mul_out_valid && !add_out_valid && !cvt_out_valid && !cmp_out_valid && out_ready);

    // 33: fair round-robin tie-breaker for shared Stage-3 fp_round_prep between mul and add.
    always_ff @(posedge clk) begin : rprep_turn_reg
        if (!reset_n || clear)
            rprep_turn_q <= 1'b0;
        else if (!ds_round_req && mul_want_rprep && add_want_rprep)
            rprep_turn_q <= !rprep_turn_q;
    end

    // 33: per-unit acceptance handshake for Port 0 execute_slot.
    logic denorm_a_ready;
    always_comb begin : fp_pipe_ready_mux
        if (!is_fp_pipe) execute_ready = 1'b1;
        else if (is_rom) execute_ready = rom_pipe_en;
        else if (is_cmp) execute_ready = cmp_pipe_en && denorm_a_ready;
        else if (is_cvt) execute_ready = cvt_pipe_en;
        else if (is_add) execute_ready = add_in_ready;
        else if (is_mul) execute_ready = mul_pipe_en && denorm_a_ready;
        else if (is_ds)  execute_ready = ds_req_ready && denorm_a_ready;
        else             execute_ready = 1'b1;
    end

    assign request_valid = execute_valid && execute_ready && is_fp_pipe;
    assign div_ready     = ds_req_ready;
    assign drained       = !ds_busy && !mul_busy && !add_busy && !cvt_busy && !cmp_busy && !rom_valid_q;

    // 33: 1-cycle-early speculative RS wakeup tag from purely registered pipeline FFs
    // (off WB grant/backpressure and `rat_clear` cones) matching exit-mux priority: mul > add > 1-cycle units.
    always_comb begin : fp_pipe_early_wake
        early_wake_valid = 1'b0;
        early_wake_tag   = '0;
        if (mul_early_valid) begin
            early_wake_valid = 1'b1;
            early_wake_tag   = mul_early_tag;
        end else if (add_early_valid) begin
            early_wake_valid = 1'b1;
            early_wake_tag   = add_early_tag;
        end else if (cvt_early_valid) begin
            early_wake_valid = 1'b1;
            early_wake_tag   = cvt_early_tag;
        end else if (wake_execute_valid && ((is_cmp && denorm_a_ready) || is_rom)) begin
            early_wake_valid = 1'b1;
            early_wake_tag   = payload.tag;
        end
    end

    // 1. Synchronous FPROM619 lookup (1-cycle BRAM).
    logic [8:0] fprom_addr;
    assign fprom_addr = payload.u.address.displacement[25] ?
        payload.a[8:0] : {payload.u.address.displacement[18], payload.u.address.displacement[7:0]};

    fprom u_fprom (
        .clk   (clk),
        .en    (rom_pipe_en),
        .addr  (fprom_addr),
        .data  (rom_data),
        .fp_hi (rom_hi)
    );

    // 33: track synchronous FPROM619 lookup validity & metadata.
    always_ff @(posedge clk) begin : rom_pipe_reg
        if (!reset_n || clear) begin
            rom_valid_q <= 1'b0;
        end else if (rom_pipe_en) begin
            rom_valid_q <= request_valid && is_rom;
            rom_tag_q   <= payload.tag;
            rom_meta_q  <= req_meta;
        end
    end

    // 33: shared denormal pre-normalizers for Port-0 fp_mul_dsp, fp_div_sqrt, and fp_compare.
    // On KV260 (COMPACT_FP_DIV == 1), a single `fp_clz68` + 68-bit left barrel shifter serves
    // Operand A denorm, Operand B denorm, and u_cvt Stage 1, pre-registering any denormal
    // FCOM/FMUL/FDIV/FSQRT operand into `denorm_{a,b}_*_q` (0 extra clocks on all normal/zero/
    // Inf/NaN ops) so zero combinational shifter cone crosses into u_cmp/u_mul/u_ds.
    logic [66:0]        shared_norm_a_m67, shared_norm_b_m67;
    logic signed [18:0] shared_norm_a_ea,  shared_norm_b_eb;
    fp_class_t          shared_cb_cls;
    logic [67:0]        cvt_clz_in, cvt_shl_in, cvt_ext_shl;
    logic [6:0]         cvt_shl_exp_amt, cvt_ext_clz;
    logic               denorm_a_valid_q, denorm_b_valid_q;
    logic               denorm_cap_a, denorm_cap_b;
    (* extract_reset = "no" *) uop_tag_t           denorm_pre_tag_q;
    (* extract_reset = "no" *) logic [66:0]        denorm_a_m67_q, denorm_b_m67_q;
    (* extract_reset = "no" *) logic signed [18:0] denorm_a_ea_q,  denorm_b_eb_q;
    logic [66:0]        denorm_norm_m67_d;
    logic signed [18:0] denorm_norm_exp_d;
    always_comb begin : shared_denorm_norm
        fp_class_t   ca, cb;
        logic [6:0]  lza, lzb_raw, shl68_amt;
        logic [67:0] clz68_in, shl68_in, shl68_out;
        logic        use_cvt_b, need_denorm_op, eff_cb_denorm;
        logic        need_denorm_a, need_denorm_b, tag_match, have_a, have_b, norm_sel_a;
        ca = fp_classify(payload.a, payload.a_fp);
        cb = fp_classify(payload.b, payload.b_fp);
        shared_cb_cls     = cb;
        denorm_a_ready    = 1'b1;
        denorm_cap_a      = 1'b0;
        denorm_cap_b      = 1'b0;
        denorm_norm_m67_d = 67'd0;
        denorm_norm_exp_d = 19'sd0;
        lza               = 7'd0;
        need_denorm_op    = is_cmp || is_mul || (is_ds && op != FP_PIPE_REM);
        eff_cb_denorm     = cb.is_denorm && !(is_cmp && payload.u.address.displacement[19]) &&
                            !(is_ds && op == FP_PIPE_SQRT);
        need_denorm_a     = need_denorm_op && ca.is_denorm;
        need_denorm_b     = need_denorm_op && eff_cb_denorm;
        tag_match         = (denorm_pre_tag_q == payload.tag);
        have_a            = !need_denorm_a || (denorm_a_valid_q && tag_match);
        have_b            = !need_denorm_b || (denorm_b_valid_q && tag_match);

        if (COMPACT_FP_DIV) begin
            use_cvt_b      = is_cvt;
            denorm_a_ready = have_a && have_b;
            denorm_cap_a   = execute_valid && !have_a;
            denorm_cap_b   = execute_valid && have_a && !have_b;
            norm_sel_a     = !use_cvt_b && !have_a;

            clz68_in  = use_cvt_b  ? cvt_clz_in :
                        norm_sel_a ? {ca.m67, 1'b0} : {cb.m67, 1'b0};
            lzb_raw   = fp_clz68(clz68_in);
            shl68_in  = use_cvt_b  ? cvt_shl_in :
                        norm_sel_a ? {1'b0, ca.m67} : {1'b0, cb.m67};
            shl68_amt = use_cvt_b ? ((op == FP_PIPE_SHIFT_EXP) ? cvt_shl_exp_amt : (lzb_raw - 7'd1))
                                  : lzb_raw;
            shl68_out   = shl68_in << shl68_amt;
            cvt_ext_clz = lzb_raw;
            cvt_ext_shl = shl68_out;

            denorm_norm_m67_d = shl68_out[66:0];
            denorm_norm_exp_d = FP_EXP_EXT_MIN - signed'({12'd0, lzb_raw});

            shared_norm_a_m67 = ca.is_denorm ? denorm_a_m67_q : ca.m67;
            shared_norm_a_ea  = ca.is_denorm ? denorm_a_ea_q  : signed'({2'b00, ca.exp17});
            shared_norm_b_m67 = cb.is_denorm ? denorm_b_m67_q : cb.m67;
            shared_norm_b_eb  = cb.is_denorm ? denorm_b_eb_q  : signed'({2'b00, cb.exp17});
        end else begin
            if (ca.is_denorm) begin
                lza               = fp_clz68({ca.m67, 1'b0});
                shared_norm_a_m67 = ca.m67 << lza;
                shared_norm_a_ea  = FP_EXP_EXT_MIN - signed'({12'd0, lza});
            end else begin
                shared_norm_a_m67 = ca.m67;
                shared_norm_a_ea  = signed'({2'b00, ca.exp17});
            end

            use_cvt_b  = is_cvt;
            norm_sel_a = 1'b0;
            clz68_in   = use_cvt_b ? cvt_clz_in : {cb.m67, 1'b0};
            lzb_raw    = fp_clz68(clz68_in);
            shl68_in   = use_cvt_b ? cvt_shl_in : {1'b0, cb.m67};
            shl68_amt  = use_cvt_b ? ((op == FP_PIPE_SHIFT_EXP) ? cvt_shl_exp_amt : (lzb_raw - 7'd1))
                                   : lzb_raw;
            shl68_out  = shl68_in << shl68_amt;
            cvt_ext_clz = lzb_raw;
            cvt_ext_shl = shl68_out;

            if (cb.is_denorm) begin
                shared_norm_b_m67 = shl68_out[66:0];
                shared_norm_b_eb  = FP_EXP_EXT_MIN - signed'({12'd0, lzb_raw});
            end else begin
                shared_norm_b_m67 = cb.m67;
                shared_norm_b_eb  = signed'({2'b00, cb.exp17});
            end
        end
    end

    // 33: pre-normalization operand latches for rare denormal ops under COMPACT_FP_DIV=1.
    always_ff @(posedge clk) begin : denorm_pre_reg
        if (!reset_n || clear || !COMPACT_FP_DIV || !execute_valid || request_valid) begin
            denorm_a_valid_q <= 1'b0;
            denorm_b_valid_q <= 1'b0;
        end else begin
            if (denorm_cap_a) begin
                denorm_a_valid_q <= 1'b1;
                if (denorm_pre_tag_q != payload.tag)
                    denorm_b_valid_q <= 1'b0;
            end
            if (denorm_cap_b) begin
                denorm_b_valid_q <= 1'b1;
                if (denorm_pre_tag_q != payload.tag)
                    denorm_a_valid_q <= 1'b0;
            end
        end
        if (COMPACT_FP_DIV && (denorm_cap_a || denorm_cap_b))
            denorm_pre_tag_q <= payload.tag;
        if (COMPACT_FP_DIV && denorm_cap_a) begin
            denorm_a_m67_q <= denorm_norm_m67_d;
            denorm_a_ea_q  <= denorm_norm_exp_d;
        end
        if (COMPACT_FP_DIV && denorm_cap_b) begin
            denorm_b_m67_q <= denorm_norm_m67_d;
            denorm_b_eb_q  <= denorm_norm_exp_d;
        end
    end
`ifndef SYNTHESIS
    // 33: simulation check that shared single-shifter pre-normalizer matches dual-shifter reference.
    always_ff @(posedge clk) if (reset_n && !clear && COMPACT_FP_DIV && request_valid &&
                                 (is_cmp || is_mul || (is_ds && op != FP_PIPE_REM))) begin
        fp_class_t ca_r, cb_r;
        logic [6:0] lza_r, lzb_r;
        ca_r  = fp_classify(payload.a, payload.a_fp);
        cb_r  = fp_classify(payload.b, payload.b_fp);
        lza_r = fp_clz68({ca_r.m67, 1'b0});
        lzb_r = fp_clz68({cb_r.m67, 1'b0});
        if (ca_r.is_denorm) begin
            assert (shared_norm_a_m67 == (ca_r.m67 << lza_r) &&
                    shared_norm_a_ea  == (FP_EXP_EXT_MIN - signed'({12'd0, lza_r})))
                else $fatal(1, "execute_fp_pipe: shared Operand A denormal normalization mismatch");
        end
        if (cb_r.is_denorm && !(is_cmp && payload.u.address.displacement[19]) && !(is_ds && op == FP_PIPE_SQRT)) begin
            assert (shared_norm_b_m67 == (cb_r.m67 << lzb_r) &&
                    shared_norm_b_eb  == (FP_EXP_EXT_MIN - signed'({12'd0, lzb_r})))
                else $fatal(1, "execute_fp_pipe: shared Operand B denormal normalization mismatch");
        end
    end
`endif

    // 2. 1-cycle registered FP comparator (FCOMPARE.X87 / FCOMPARE).
    fp_compare #(.META_W(META_W), .USE_EXT_NORM(1'b1)) u_cmp (
        .clk             (clk),
        .reset_n         (reset_n),
        .clear           (clear),
        .pipe_en         (cmp_pipe_en),
        .in_valid        (request_valid && is_cmp),
        .in_tag          (payload.tag),
        .in_meta         (req_meta),
        .in_eflags_mode  (op == FP_PIPE_CMP_EF),
        .in_unordered    (payload.u.address.displacement[18]),
        .in_cmp_zero     (payload.u.address.displacement[19]),
        .in_src_empty    (payload.u.address.displacement[26]),
        .in_fcw          (fcw),
        .in_a_data       (payload.a),
        .in_a_fp         (payload.a_fp),
        .in_b_data       (payload.b),
        .in_b_fp         (payload.b_fp),
        .in_a_norm_m67   (shared_norm_a_m67),
        .in_a_norm_ea    (shared_norm_a_ea),
        .in_b_norm_m67   (shared_norm_b_m67),
        .in_b_norm_eb    (shared_norm_b_eb),
        .out_valid       (cmp_out_valid),
        .out_tag         (cmp_out_tag),
        .out_meta        (cmp_out_meta),
        .out_fcc         (cmp_out_fcc),
        .out_exc         (cmp_out_exc),
        .out_suppress    (cmp_out_suppress),
        .out_eflags_mode (cmp_out_eflags),
        .busy            (cmp_busy)
    );

    // 3. 3-cycle pipelined 86-bit adder / subtractor / normalizer (shares Stage-3 fp_round_prep
    // and Stage-4 fp_round_finish with u_mul and u_ds).
    logic              add_out_bypass, mul_out_bypass, ds_resp_bypass;
    fp_result_t        add_out_bypass_res, mul_out_bypass_res;
    fp_round_prep_t    add_out_rprep, mul_out_rprep, ds_resp_rprep;
    fp_round_prep_in_t add_rprep_in, mul_rprep_in, ds_rprep_in, shared_rprep_in;
    fp_round_prep_t    shared_rprep_out;

    // 33: single shared Stage-3 fp_round_prep + 68-bit `fp_shr68_sticky` barrel shifter
    // across u_ds, u_mul, u_add, and u_cvt Stage 1 (eliminates 3 duplicate 68-bit right shifters).
    logic [67:0]        cvt_shr_in, shared_shr_out;
    logic [6:0]         cvt_shr_amt, rprep_ushift;
    logic signed [18:0] rprep_diff_s;
    logic               shared_shr_stk;
    assign shared_rprep_in = ds_rprep_grant ? ds_rprep_in :
                             mul_rprep_grant ? mul_rprep_in : add_rprep_in;
    assign rprep_diff_s    = FP_EXP_EXT_MIN - shared_rprep_in.exp_s;
    assign rprep_ushift    = (rprep_diff_s >= 19'sd68) ? 7'd68 : rprep_diff_s[6:0];
    always_comb begin : shared_fp_shr68
        fp_shr68_sticky(
            rprep_any_grant ? shared_rprep_in.sig68 : cvt_shr_in,
            rprep_any_grant ? rprep_ushift          : cvt_shr_amt,
            shared_shr_out,
            shared_shr_stk
        );
    end
    assign shared_rprep_out = fp_round_prep_ext_shr(
        shared_rprep_in.sign,
        shared_rprep_in.exp_s,
        shared_rprep_in.sig68,
        shared_rprep_in.sticky_in,
        shared_rprep_in.rmode,
        shared_rprep_in.fcw,
        shared_rprep_in.pre_exc,
        shared_shr_out,
        shared_shr_stk
    );

    fp_add #(.META_W(META_W), .USE_EXT_ROUND_FINISH(1'b1), .USE_EXT_ROUND_PREP(1'b1)) u_add (
        .clk            (clk),
        .reset_n        (reset_n),
        .clear          (clear),
        .pipe_en        (add_pipe_en),
        .in_valid       (request_valid && is_add),
        .in_ready       (add_in_ready),
        .in_tag         (payload.tag),
        .in_meta        (req_meta),
        .in_is_sub      (op == FP_PIPE_SUB),
        .in_is_norm     (op == FP_PIPE_NORM),
        .in_src_empty   (payload.u.address.displacement[26]),
        .in_rmode       (rmode),
        .in_fcw         (fcw),
        .in_a_data      (payload.a),
        .in_a_fp        (payload.a_fp),
        .in_b_data      (payload.b),
        .in_b_fp        (payload.b_fp),
        .out_valid      (add_out_valid),
        .out_tag        (add_out_tag),
        .out_meta       (add_out_meta),
        .out_res        (add_out_res),
        .out_bypass     (add_out_bypass),
        .out_bypass_res (add_out_bypass_res),
        .out_rprep      (add_out_rprep),
        .rprep_req      (add_rprep_req),
        .out_rprep_in   (add_rprep_in),
        .rprep_grant    (add_rprep_grant),
        .in_ext_rprep   (shared_rprep_out),
        .early_valid    (add_early_valid),
        .early_tag      (add_early_tag),
        .busy           (add_busy)
    );

    // 4. 4-cycle pipelined 12x DSP48E2 67x67 multiplier (also serves FMUL.MANT36.PART,
    // shares Stage-3 fp_round_prep and Stage-4 fp_round_finish with u_add and u_ds).
    fp_mul_dsp #(.META_W(META_W), .USE_EXT_NORM(1'b1),
                 .USE_EXT_ROUND_FINISH(1'b1), .USE_EXT_ROUND_PREP(1'b1)) u_mul (
        .clk               (clk),
        .reset_n           (reset_n),
        .clear             (clear),
        .pipe_en           (mul_pipe_en),
        .in_valid          (request_valid && is_mul),
        .in_tag            (payload.tag),
        .in_meta           (req_meta),
        .in_is_mant36      (op == FP_PIPE_MUL_PART),
        .in_src_empty      (payload.u.address.displacement[26]),
        .in_rmode          (rmode),
        .in_fcw            (fcw),
        .in_a_data         (payload.a),
        .in_a_fp           (payload.a_fp),
        .in_b_data         (payload.b),
        .in_b_fp           (payload.b_fp),
        .in_a_norm_m67     (shared_norm_a_m67),
        .in_a_norm_ea      (shared_norm_a_ea),
        .in_b_norm_m67     (shared_norm_b_m67),
        .in_b_norm_eb      (shared_norm_b_eb),
        .out_valid         (mul_out_valid),
        .out_tag           (mul_out_tag),
        .out_meta          (mul_out_meta),
        .out_res           (mul_out_res),
        .out_bypass        (mul_out_bypass),
        .out_bypass_res    (mul_out_bypass_res),
        .out_rprep         (mul_out_rprep),
        .out_rprep_in      (mul_rprep_in),
        .in_ext_rprep      (shared_rprep_out),
        .early_valid       (mul_early_valid),
        .early_tag         (mul_early_tag),
        .busy              (mul_busy)
    );

    // 4b. 2-cycle registered shift / normalize / int-to-fp / fp-to-fix converter
    // (shares B-channel CLZ68 + left shifter across all profiles; mutually exclusive with cmp/mul/ds).
    fp_convert #(
        .META_W(META_W),
        .USE_EXT_NORM(1'b1),
        .USE_EXT_SHR(1'b1),
        .USE_EXT_CB_CLS(1'b1)
    ) u_cvt (
        .clk              (clk),
        .reset_n          (reset_n),
        .clear            (clear),
        .pipe_en          (cvt_pipe_en),
        .in_valid         (request_valid && is_cvt),
        .in_tag           (payload.tag),
        .in_meta          (req_meta),
        .in_op            (op),
        .in_submode       (payload.u.address.displacement[19:18]),
        .in_size          (payload.u.size),
        .in_has_src2      (payload.u.address.displacement[25]),
        .in_st0_empty     (payload.u.address.displacement[3]),
        .in_fcw           (fcw),
        .in_a_data        (payload.a),
        .in_a_fp          (payload.a_fp),
        .in_b_data        (payload.b),
        .in_b_fp          (payload.b_fp),
        .in_ext_clz       (cvt_ext_clz),
        .in_ext_shl       (cvt_ext_shl),
        .out_clz_in       (cvt_clz_in),
        .out_shl_in       (cvt_shl_in),
        .out_shl_exp_amt  (cvt_shl_exp_amt),
        .in_ext_cb_cls    (shared_cb_cls),
        .out_shr_in       (cvt_shr_in),
        .out_shr_amt      (cvt_shr_amt),
        .in_ext_shr       (shared_shr_out),
        .in_ext_shr_stk   (shared_shr_stk),
        .out_valid        (cvt_out_valid),
        .out_tag          (cvt_out_tag),
        .out_meta         (cvt_out_meta),
        .out_res          (cvt_out_res),
        .out_assist       (cvt_out_assist),
        .out_assist_exp17 (cvt_out_assist_exp17),
        .early_valid      (cvt_early_valid),
        .early_tag        (cvt_early_tag),
        .busy             (cvt_busy)
    );

    // 5. Iterative non-blocking divider / square root / partial remainder.
    // Preserve hierarchy so Vivado Synthesis Defaults does not duplicate iterative cones (+1.5k LUTs).
    logic [1:0] ds_mode;
    assign ds_mode = (op == FP_PIPE_SQRT) ? 2'd1 : (op == FP_PIPE_REM) ? 2'd2 : 2'd0;

    (* keep_hierarchy = "yes" *) fp_div_sqrt #(.META_W(META_W), .USE_EXT_NORM(1'b1),
                  .USE_EXT_ROUND_FINISH(1'b1), .USE_EXT_ROUND_PREP(1'b1),
                  .COMPACT_FP_DIV(COMPACT_FP_DIV)) u_ds (
        .clk               (clk),
        .reset_n           (reset_n),
        .clear             (clear),
        .req_valid         (request_valid && is_ds),
        .req_ready         (ds_req_ready),
        .req_tag           (payload.tag),
        .req_meta          (req_meta),
        .req_mode          (ds_mode),
        .req_rmode         (rmode),
        .req_fcw           (fcw),
        .req_src_empty     (payload.u.address.displacement[26]),
        .req_a_data        (payload.a),
        .req_a_fp          (payload.a_fp),
        .req_b_data        (payload.b),
        .req_b_fp          (payload.b_fp),
        .req_a_norm_m67    (shared_norm_a_m67),
        .req_a_norm_ea     (shared_norm_a_ea),
        .req_b_norm_m67    (shared_norm_b_m67),
        .req_b_norm_eb     (shared_norm_b_eb),
        .resp_valid        (ds_resp_valid),
        .resp_ready        (ds_resp_ready),
        .resp_tag          (ds_resp_tag),
        .resp_meta         (ds_resp_meta),
        .resp_res          (ds_resp_res),
        .resp_bypass       (ds_resp_bypass),
        .resp_rprep        (ds_resp_rprep),
        .round_req_out     (ds_round_req),
        .resp_rprep_in     (ds_rprep_in),
        .in_ext_rprep      (shared_rprep_out),
        .resp_rem_q6       (ds_rem_q6),
        .busy              (ds_busy)
    );

    // 82/83: single shared fp_round_finish across u_ds, u_mul, and u_add
    // (only one arithmetic unit wins the fixed-priority exit mux each cycle).
    fp_round_prep_t shared_exit_rprep;
    fp_result_t     shared_exit_rounded;
    assign shared_exit_rprep   = ds_resp_valid ? ds_resp_rprep :
                                 mul_out_valid ? mul_out_rprep : add_out_rprep;
    assign shared_exit_rounded = fp_round_finish(shared_exit_rprep);

    // Helper: pack arithmetic fp_result_t into writeback_t.
    function automatic writeback_t pack_arith_wb(
        input uop_tag_t          tag,
        input logic [META_W-1:0] meta,
        input fp_result_t        res,
        input logic [5:0]        rem_q6
    );
        writeback_t wb;
        logic pub_c1, pub_pe, is_rem;
        pub_c1 = meta[0];
        pub_pe = meta[1];
        is_rem = meta[4];
        wb = '0;
        wb.tag        = tag;
        wb.data       = res.data;
        wb.fp_hi      = res.fp_hi;
        wb.suppressed = res.suppress;
        if (is_rem) begin
            wb.local_flags = '{value: rem_q6, valid: 6'h3f};
        end else begin
            // Bit 1 = PF = C1, Bit 4 = SF = PE (FP local C1/PE flags).
            wb.local_flags = '{value: {1'b0, res.inexact, 2'b00, res.c1, 1'b0}, valid: 6'h3f};
            wb.flags[6:0]   = pub_pe ? res.exc : 7'd0;
            wb.flags[10:7]  = {2'b00, res.c1, 1'b0};
            wb.flags[14:11] = (pub_c1 && (!res.suppress || res.exc[FP_EXC_SF] || res.exc[FP_EXC_IE])) ? 4'b0010 : 4'b0000;
            wb.flags[15]    = pub_pe && (|res.exc);
        end
        return wb;
    endfunction

    // 82/83: fixed-priority exit mux formatting writeback_t for Port-0 WB_MULDIV lane
    // (mux arithmetic inputs first and call `pack_arith_wb` once instead of 4x).
    always_comb begin : fp_pipe_exit_mux
        logic pub_pe, pub_fcc, pub_ef, use_arith_wb;
        uop_tag_t          arith_tag;
        logic [META_W-1:0] arith_meta;
        fp_result_t        arith_res;
        logic [5:0]        arith_rem_q6;
        pub_pe         = 1'b0;
        pub_fcc        = 1'b0;
        pub_ef         = 1'b0;
        use_arith_wb   = 1'b0;
        arith_tag      = '0;
        arith_meta     = '0;
        arith_res      = '0;
        arith_rem_q6   = 6'd0;
        response_valid = ds_resp_valid || mul_out_valid || add_out_valid || cvt_out_valid || cmp_out_valid || rom_valid_q;
        response_tag   = '0;
        candidate      = '0;

        if (ds_resp_valid) begin
            response_tag = ds_resp_tag;
            use_arith_wb = 1'b1;
            arith_tag    = ds_resp_tag;
            arith_meta   = ds_resp_meta;
            arith_res    = ds_resp_bypass ? ds_resp_res : shared_exit_rounded;
            arith_rem_q6 = ds_rem_q6;
        end else if (mul_out_valid) begin
            response_tag = mul_out_tag;
            use_arith_wb = 1'b1;
            arith_tag    = mul_out_tag;
            arith_meta   = mul_out_meta;
            arith_res    = mul_out_bypass ? mul_out_bypass_res : shared_exit_rounded;
        end else if (add_out_valid) begin
            response_tag = add_out_tag;
            use_arith_wb = 1'b1;
            arith_tag    = add_out_tag;
            arith_meta   = add_out_meta;
            arith_res    = add_out_bypass ? add_out_bypass_res : shared_exit_rounded;
        end else if (cvt_out_valid) begin
            response_tag = cvt_out_tag;
            if (cvt_out_assist) begin
                candidate.tag         = cvt_out_tag;
                candidate.data        = cvt_out_res.data;
                candidate.fp_hi       = cvt_out_res.fp_hi;
                candidate.local_flags = '{value: {1'b0, cvt_out_res.inexact, 2'b00, cvt_out_res.c1, 1'b0}, valid: 6'h3f};
                candidate.flags[16:0] = cvt_out_assist_exp17;
                candidate.fault       = FAULT_FP_ASSIST;
            end else begin
                use_arith_wb = 1'b1;
                arith_tag    = cvt_out_tag;
                arith_meta   = cvt_out_meta;
                arith_res    = cvt_out_res;
            end
        end else if (cmp_out_valid) begin
            pub_pe       = cmp_out_meta[1];
            pub_fcc      = cmp_out_meta[2];
            pub_ef       = cmp_out_meta[3];
            response_tag = cmp_out_tag;
            candidate.tag        = cmp_out_tag;
            // Carry {suppress, sticky_exc[6:0], fcc[3:0]} in data[11:0] so a
            // following FMERGE (FNSTSW AX) can bypass FCOMPARE.X87 out-of-order.
            candidate.data       = {52'd0, cmp_out_suppress, pub_fcc ? cmp_out_exc : 7'd0, cmp_out_fcc};
            candidate.suppressed = cmp_out_suppress;
            candidate.local_flags = '{value: {2'b00, cmp_out_fcc}, valid: 6'h3f};
            if (cmp_out_eflags) begin
                // FCOMPARE (22Fh, FCOMI/FUCOMI): write integer EFLAGS (ZF=C3, PF=C2, CF=C0),
                // clear OF/SF/AF, retain x87 FCC, carry FP exceptions in flags[23:16].
                candidate.flags[0]     = cmp_out_fcc[0]; // CF
                candidate.flags[2]     = cmp_out_fcc[2]; // PF
                candidate.flags[6]     = cmp_out_fcc[3]; // ZF
                candidate.flags[22:16] = pub_ef ? cmp_out_exc : 7'd0;
                candidate.flags[23]    = pub_ef && (|cmp_out_exc);
                candidate.flag_mask    = (pub_ef && !cmp_out_suppress) ? 6'h3f : 6'd0;
            end else begin
                // FCOMPARE.X87 (223h, FCOM/FUCOM/FTST): write x87 FCC + sticky exceptions.
                candidate.flags[6:0]   = pub_fcc ? cmp_out_exc : 7'd0;
                candidate.flags[10:7]  = cmp_out_fcc;
                candidate.flags[14:11] = (pub_fcc && !cmp_out_suppress) ? 4'b1111 : 4'b0000;
                candidate.flags[15]    = pub_fcc && (|cmp_out_exc);
            end
        end else if (rom_valid_q) begin
            response_tag = rom_tag_q;
            candidate.tag         = rom_tag_q;
            candidate.data        = rom_data;
            candidate.fp_hi       = rom_hi;
            candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
            if (rom_meta_q[0]) begin
                // FLDPI/FLDL2T/FLDL2E/FLDLG2/FLDLN2 (U2.49): clear C1.
                candidate.flags[10:7]  = 4'b0000;
                candidate.flags[14:11] = 4'b0010;
            end
        end
        if (use_arith_wb) begin
            candidate = pack_arith_wb(arith_tag, arith_meta, arith_res, arith_rem_q6);
        end
    end
endmodule
