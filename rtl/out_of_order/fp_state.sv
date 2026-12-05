// Architectural x87 Control, Status, Tag Reconstruction & Environment Owner (Stage 93):
// PPro Developer's Manual Vol. 2 §§7.3.6-7.3.9; Shen & Lipasti §7.5.1.1;
// E33 (occupancy-to-FTW reconstruction), E170 (FMERGE), E172 (FCW CREG.1D8),
// E173 (FNCLEX), E174-E176 (FNINIT/stack), E211/E219 (deferred FDP/FDS CREG.130-134).
//
// Maintains private working state within a multi-uop macro and publishes to
// architectural snapshots on macro boundary (`publish`); fault `discard`
// restores architectural state precisely.
// Reconstructs 16-bit FTW on demand from physical occupancy + RRF slot classes
// (`fp_slot_class[rfrat[p]]`) so stale tag bits never override payload bits (E33).
module fp_state
    import z86_pkg::*;
#(
    parameter int RETIRE_LANES = z86_pkg::RETIRE_LANES,
    parameter int NR           = z86_pkg::NR,
    parameter bit SHARED_AGU   = 1'b0
) (
    input  logic                    clk,
    input  logic                    reset_n,
    input  logic                    init_valid,
    input  logic [31:0]             cr0,

    // Stage 93 retiring uops (ordered oldest-first).
    input  logic [RETIRE_LANES-1:0] retire_valid,
    input  logic [RETIRE_LANES-1:0] retire_suppressed = '0,
    input  logic [RETIRE_LANES-1:0] retire_is_fp_uop = '0,
    input  fp_retire_t              retire_fp[RETIRE_LANES],
    input  logic [63:0]             retire_data[RETIRE_LANES],
    input  logic [31:0]             retire_flags[RETIRE_LANES] = '{default: '0},
    input  logic [5:0]              retire_slot[RETIRE_LANES],
    input  logic [31:0]             retire_macro_pc[RETIRE_LANES],
    input  logic [10:0]             retire_macro_fop11[RETIRE_LANES],
    input  logic [15:0]             arch_cs_selector,

    // Stage 41 AGU FP data-pointer captures (indexed by ROB slot).
    input  logic [5:0]              rob_bias,
    input  logic                    fp_dp_ld_we,
    input  uop_tag_t                fp_dp_ld_tag,
    input  logic [31:0]             fp_dp_ld_offset,
    input  logic [31:0]             fp_dp_ld_linear,
    input  logic [15:0]             fp_dp_ld_sel,
    input  logic                    fp_dp_sta_we,
    input  uop_tag_t                fp_dp_sta_tag,
    input  logic [31:0]             fp_dp_sta_offset,
    input  logic [31:0]             fp_dp_sta_linear,
    input  logic [15:0]             fp_dp_sta_sel,

    // CRBUS / segment-field / SET_FP_DP writes committed at Stage 93.
    input  logic                    creg_fcw_we,
    input  logic [15:0]             creg_fcw_data,
    input  logic                    creg_1ca_we,
    input  logic [10:0]             creg_1ca_data,
    input  logic                    creg_1cb_we,
    input  logic [31:0]             creg_1cb_data,
    input  logic                    creg_130_we,
    input  logic [31:0]             creg_130_data,
    input  logic                    creg_134_we = 1'b0,
    input  logic [31:0]             creg_134_data = 32'd0,
    input  logic                    seg_fcs_we,
    input  logic [15:0]             seg_fcs_data,
    input  logic                    seg_fds_we,
    input  logic [15:0]             seg_fds_data,
    input  logic                    seg_fp_dbase_we = 1'b0,
    input  logic [31:0]             seg_fp_dbase_data = 32'd0,
    input  logic                    set_dp_valid,
    input  logic [31:0]             set_dp_offset,
    input  logic [31:0]             set_dp_linear,
    input  logic [15:0]             set_dp_sel,

    // RfRAT, occupancy, and RRF 2-bit slot classes for E33 FTW reconstruction.
    input  logic [2:0]              rfrat[8],
    input  logic [7:0]              arch_occ,
    input  logic [1:0]              fp_slot_class[8],

    // Macro boundary publication and precise fault discard.
    input  logic                    publish,
    input  logic                    discard,

    // Active (private-working) views for in-macro readers & RRF/CRBUS.
    output logic [15:0]             fcw_out,
    output logic [15:0]             fsw_out,
    output logic [3:0]              fcc_out,
    output logic [15:0]             ftw_out,
    output logic                    fsw_es_out,
    output logic                    ferr_n,
    output logic [31:0]             fip_out,
    output logic [15:0]             fcs_out,
    output logic [10:0]             fop_out,
    output logic [31:0]             fdp_out,
    output logic [31:0]             fdp_linear_out,
    output logic [15:0]             fds_out,
    output logic [31:0]             cfg_130_out,
    output logic [31:0]             fp_data_base_out,
    output logic                    fp_dp_invalid_out,

    // Strictly committed architectural views.
    output logic [15:0]             arch_fcw,
    output logic [15:0]             arch_fsw,
    output logic [15:0]             arch_ftw,
    output logic [31:0]             arch_fip,
    output logic [15:0]             arch_fcs,
    output logic [10:0]             arch_fop,
    output logic [31:0]             arch_fdp,
    output logic [15:0]             arch_fds
);
    localparam logic [15:0] FCW_RESET = 16'h037f;
    localparam int ROB_IDX_BITS = $clog2(NR);

    // 41 -> 93: per-ROB-slot FP data-pointer distributed RAMs (LD + STA banks).
    // Under SHARED_AGU=1, `fp_dp_ld_we` and `fp_dp_sta_we` share the single AGU output port.
    (* ram_style = "distributed" *) logic [79:0] fp_dp_ld_bank [0:NR-1];
    (* ram_style = "distributed" *) logic [79:0] fp_dp_sta_bank [0:NR-1];
    logic [NR-1:0]           fp_dp_from_sta_q;
    logic [ROB_IDX_BITS-1:0] fp_dp_ld_slot, fp_dp_sta_slot, fp_dp_ret_slot;
    logic [79:0]             fp_dp_ret_rec;
    assign fp_dp_ld_slot  = ROB_IDX_BITS'(rob_slot(fp_dp_ld_tag, rob_bias));
    assign fp_dp_sta_slot = ROB_IDX_BITS'(rob_slot(fp_dp_sta_tag, rob_bias));

    // 41: capture AGU FP data-pointer record into the ROB-indexed distributed RAM.
    always_ff @(posedge clk) begin : fp_dp_bank_write
        if (!reset_n || init_valid) begin
            fp_dp_from_sta_q <= '0;
        end else if (SHARED_AGU) begin
            if (fp_dp_ld_we || fp_dp_sta_we)
                fp_dp_ld_bank[fp_dp_ld_slot] <= {fp_dp_ld_sel, fp_dp_ld_linear, fp_dp_ld_offset};
        end else begin
            if (fp_dp_ld_we) begin
                fp_dp_ld_bank[fp_dp_ld_slot]    <= {fp_dp_ld_sel, fp_dp_ld_linear, fp_dp_ld_offset};
                fp_dp_from_sta_q[fp_dp_ld_slot] <= 1'b0;
            end
            if (fp_dp_sta_we) begin
                fp_dp_sta_bank[fp_dp_sta_slot]   <= {fp_dp_sta_sel, fp_dp_sta_linear, fp_dp_sta_offset};
                fp_dp_from_sta_q[fp_dp_sta_slot] <= 1'b1;
            end
        end
    end

    // 93: single-read-port FP data-pointer lookup for the youngest retiring `env_mem` lane.
    always_comb begin : fp_dp_ret_slot_sel
        fp_dp_ret_slot = retire_slot[0][ROB_IDX_BITS-1:0];
        for (int r = 1; r < RETIRE_LANES; r++) begin
            if (retire_valid[r] && retire_fp[r].env_mem)
                fp_dp_ret_slot = retire_slot[r][ROB_IDX_BITS-1:0];
        end
    end
    assign fp_dp_ret_rec = (!SHARED_AGU && fp_dp_from_sta_q[fp_dp_ret_slot]) ?
        fp_dp_sta_bank[fp_dp_ret_slot] : fp_dp_ld_bank[fp_dp_ret_slot];

    // Working (private within macro) registers.
    logic [15:0] fcw_q, fcw_d;
    logic [15:0] fsw_q, fsw_d;
    logic [31:0] fip_q, fip_d;
    logic [15:0] fcs_q, fcs_d;
    logic [10:0] fop_q, fop_d;
    logic [31:0] fdp_q, fdp_d;
    logic [31:0] fdp_linear_pending_q, fdp_linear_pending_d;
    logic [15:0] fds_q, fds_d;
    logic [31:0] cfg_130_q, cfg_130_d;
    logic [31:0] fp_data_base_q, fp_data_base_d;
    logic        fp_dp_invalid_q, fp_dp_invalid_d;

    // Architectural (committed at macro publish) registers.
    // E219: CREG.134 reads the committed `arch_fdp_linear_q` through in-flow SET_FP_DP updates,
    // publishing `fdp_linear_pending_d` only on macro completion.
    logic [15:0] arch_fcw_q, arch_fsw_q;
    logic [31:0] arch_fip_q, arch_fdp_q, arch_fdp_linear_q;
    logic [15:0] arch_fcs_q, arch_fds_q;
    logic [10:0] arch_fop_q;
    logic [31:0] arch_cfg_130_q, arch_fp_data_base_q;
    logic        arch_fp_dp_invalid_q;

    // Recompute FSW.ES (bit 7) and FSW.B (bit 15) from sticky flags [5:0] and FCW masks [5:0].
    function automatic logic [15:0] normalize_fsw(input logic [15:0] sw, input logic [15:0] cw);
        logic es;
        logic [15:0] out;
        es = |(sw[5:0] & ~cw[5:0]);
        out = sw;
        out[7]  = es;
        out[15] = es;
        return out;
    endfunction

    // 93: E33 on-demand 16-bit FTW reconstruction from physical occupancy + RRF classes.
    always_comb begin : reconstruct_ftw
        for (int p = 0; p < 8; p++)
            ftw_out[2*p +: 2] = !arch_occ[p] ? 2'b11 : fp_slot_class[rfrat[p]];
    end

    assign fcw_out        = fcw_q;
    assign fsw_out        = fsw_q;
    assign fcc_out        = {fsw_q[14], fsw_q[10], fsw_q[9], fsw_q[8]};
    assign fsw_es_out     = fsw_q[7];
    // Legacy PC FERR# (active-low) asserts when ES=1 and CR0.NE (bit 5) is clear.
    assign ferr_n         = !(arch_fsw_q[7] && !cr0[5]);
    assign fip_out        = fip_q;
    assign fcs_out        = fcs_q;
    assign fop_out        = fop_q;
    assign fdp_out        = fdp_q;
    assign fdp_linear_out = arch_fdp_linear_q;
    assign fds_out           = fds_q;
    assign cfg_130_out       = cfg_130_q;
    assign fp_data_base_out  = fp_data_base_q;
    assign fp_dp_invalid_out = fp_dp_invalid_q;

    assign arch_fcw = arch_fcw_q;
    assign arch_fsw = arch_fsw_q;
    assign arch_ftw = ftw_out;
    assign arch_fip = arch_fip_q;
    assign arch_fcs = arch_fcs_q;
    assign arch_fop = arch_fop_q;
    assign arch_fdp = arch_fdp_q;
    assign arch_fds = arch_fds_q;

    // 93: apply ordered Stage-93 retirement updates to FCW, FSW, and deferred environment pointers.
    always_comb begin : next_fp_state
        fcw_d                = fcw_q;
        fsw_d                = fsw_q;
        fip_d                = fip_q;
        fcs_d                = fcs_q;
        fop_d                = fop_q;
        fdp_d                = fdp_q;
        fdp_linear_pending_d = fdp_linear_pending_q;
        fds_d                = fds_q;
        cfg_130_d            = cfg_130_q;
        fp_data_base_d       = fp_data_base_q;
        fp_dp_invalid_d      = fp_dp_invalid_q;

        // Apply CRBUS / segment-field / SET_FP_DP control writes.
        if (creg_fcw_we) begin
            fcw_d = creg_fcw_data;
            fsw_d = normalize_fsw(fsw_d, fcw_d);
        end
        if (creg_1ca_we)
            fop_d = creg_1ca_data;
        if (creg_1cb_we) begin
            fp_dp_invalid_d = creg_1cb_data[5];
            if (creg_1cb_data[5]) begin
                // E175 24BA: MOVETOCREG(CREG.1CB, #32) clears FDP.
                fdp_d                = 32'd0;
                fdp_linear_pending_d = 32'd0;
                fp_data_base_d       = 32'd0;
            end
        end
        if (creg_130_we)
            cfg_130_d = creg_130_data;
        if (creg_134_we) begin
            fdp_linear_pending_d = creg_134_data;
            fdp_d                = creg_134_data;
            fp_dp_invalid_d      = 1'b0;
        end
        if (seg_fcs_we)
            fcs_d = seg_fcs_data;
        if (seg_fds_we)
            fds_d = seg_fds_data;
        if (seg_fp_dbase_we)
            fp_data_base_d = seg_fp_dbase_data;

        // Apply ordered retiring uops (lanes 0..RETIRE_LANES-1).
        for (int r = 0; r < RETIRE_LANES; r++) begin
            if (retire_valid[r]) begin
                if (retire_fp[r].env_reg ^ retire_fp[r].env_mem) begin
                    fip_d = retire_macro_pc[r];
                    fcs_d = arch_cs_selector;
                    fop_d = retire_macro_fop11[r];
                end
                if (retire_fp[r].env_mem) begin
                    fdp_d                = fp_dp_ret_rec[31:0];
                    fdp_linear_pending_d = fp_dp_ret_rec[63:32];
                    fds_d                = fp_dp_ret_rec[79:64];
                    fp_data_base_d       = fp_dp_ret_rec[63:32] - fp_dp_ret_rec[31:0];
                    fp_dp_invalid_d      = 1'b0;
                end
                if (retire_fp[r].fcc_write == 2'd1 && !retire_suppressed[r])
                    fsw_d[9] = 1'b0;

                if (retire_is_fp_uop[r]) begin
                    if (retire_flags[r][14]) fsw_d[14] = retire_flags[r][10]; // C3
                    if (retire_flags[r][13]) fsw_d[10] = retire_flags[r][9];  // C2
                    if (retire_flags[r][12]) fsw_d[9]  = retire_flags[r][8];  // C1
                    if (retire_flags[r][11]) fsw_d[8]  = retire_flags[r][7];  // C0
                    if (retire_flags[r][15]) begin
                        fsw_d[6:0] = fsw_d[6:0] | retire_flags[r][6:0];
                        fsw_d      = normalize_fsw(fsw_d, fcw_d);
                    end
                    if (retire_flags[r][23]) begin
                        // FCOMI/FUCOMI (22Fh): exceptions carried in flags[22:16].
                        fsw_d[6:0] = fsw_d[6:0] | retire_flags[r][22:16];
                        fsw_d      = normalize_fsw(fsw_d, fcw_d);
                    end
                end

                if (!retire_suppressed[r]) begin
                    case (retire_fp[r].op)
                        FP_RET_PUSH, FP_RET_DEC_TOP:
                            fsw_d[13:11] = fsw_d[13:11] - 3'd1;
                        FP_RET_POP_MARK, FP_RET_FSTP, FP_RET_FREE_POP, FP_RET_INC_TOP:
                            fsw_d[13:11] = fsw_d[13:11] + 3'd1;
                        FP_RET_TOP_RESET:
                            fsw_d[13:11] = 3'd0;
                        FP_RET_FIP_WRITE:
                            fip_d = retire_data[r][63:32];
                        FP_RET_FCC_CLEAR: begin
                            if (retire_flags[r][14:11] == 4'd0 && retire_fp[r].fcc_write == 2'd3) begin
                                fsw_d[14]   = 1'b0;
                                fsw_d[10:8] = 3'b000;
                            end
                        end
                        FP_RET_FSW_AND: begin
                            // E173 FNCLEX (AND) and 363C/14BD (OR): write low status byte, normalize ES/B.
                            fsw_d = normalize_fsw({fsw_d[15:8], retire_data[r][7:0]}, fcw_d);
                        end
                        FP_RET_FSW_WRITE: begin
                            // E175 24BC: FSW := MOVE.DSZ16(src) -> writes low status and normalizes B/ES.
                            fsw_d = normalize_fsw(retire_data[r][15:0], fcw_d);
                        end
                        default: ;
                    endcase
                end
            end
        end

        if (set_dp_valid) begin
            fdp_d                = set_dp_offset;
            fdp_linear_pending_d = set_dp_linear;
            fds_d                = set_dp_sel;
            fp_data_base_d       = set_dp_linear - set_dp_offset;
            fp_dp_invalid_d      = 1'b0;
        end
    end

    // 93: commit working and architectural x87 state; reset/init/discard win cleanly.
`ifdef Z86_SIM_ARCH_LOAD
    // Simulation-only x87 FCW/FSW load for z86_pc portable snapshots.
    int unsigned sim_fp_req = 0, sim_fp_ack = 0;
    wire         sim_fp_pending = sim_fp_req != sim_fp_ack;
    logic [15:0] sim_fcw = FCW_RESET, sim_fsw = 16'h0000;
    export "DPI-C" task z86_sim_fp_state_load;
    task z86_sim_fp_state_load(input int unsigned v_fcw, v_fsw);
        sim_fcw = v_fcw[15:0];
        sim_fsw = v_fsw[15:0];
        sim_fp_req++;
    endtask
`endif
    always_ff @(posedge clk) begin : commit_fp_state
        if (!reset_n || init_valid) begin
            fcw_q                <= FCW_RESET;
            fsw_q                <= 16'h0000;
            fip_q                <= 32'd0;
            fcs_q                <= 16'd0;
            fop_q                <= 11'd0;
            fdp_q                <= 32'd0;
            fdp_linear_pending_q <= 32'd0;
            fds_q                <= 16'd0;
            cfg_130_q            <= 32'd0;
            fp_data_base_q       <= 32'd0;
            fp_dp_invalid_q      <= 1'b0;

            arch_fcw_q           <= FCW_RESET;
            arch_fsw_q           <= 16'h0000;
            arch_fip_q           <= 32'd0;
            arch_fcs_q           <= 16'd0;
            arch_fop_q           <= 11'd0;
            arch_fdp_q           <= 32'd0;
            arch_fdp_linear_q    <= 32'd0;
            arch_fds_q           <= 16'd0;
            arch_cfg_130_q       <= 32'd0;
            arch_fp_data_base_q  <= 32'd0;
            arch_fp_dp_invalid_q <= 1'b0;
`ifdef Z86_SIM_ARCH_LOAD
            if (reset_n && init_valid && sim_fp_pending) begin
                fcw_q      <= sim_fcw;
                arch_fcw_q <= sim_fcw;
                fsw_q      <= normalize_fsw(sim_fsw, sim_fcw);
                arch_fsw_q <= normalize_fsw(sim_fsw, sim_fcw);
                sim_fp_ack <= sim_fp_req;
            end
`endif
        end else if (discard) begin
            fcw_q                <= arch_fcw_q;
            fsw_q                <= arch_fsw_q;
            fip_q                <= arch_fip_q;
            fcs_q                <= arch_fcs_q;
            fop_q                <= arch_fop_q;
            fdp_q                <= arch_fdp_q;
            fdp_linear_pending_q <= arch_fdp_linear_q;
            fds_q                <= arch_fds_q;
            cfg_130_q            <= arch_cfg_130_q;
            fp_data_base_q       <= arch_fp_data_base_q;
            fp_dp_invalid_q      <= arch_fp_dp_invalid_q;
        end else begin
            fcw_q                <= fcw_d;
            fsw_q                <= fsw_d;
            fip_q                <= fip_d;
            fcs_q                <= fcs_d;
            fop_q                <= fop_d;
            fdp_q                <= fdp_d;
            fdp_linear_pending_q <= fdp_linear_pending_d;
            fds_q                <= fds_d;
            cfg_130_q            <= cfg_130_d;
            fp_data_base_q       <= fp_data_base_d;
            fp_dp_invalid_q      <= fp_dp_invalid_d;

            if (publish) begin
                arch_fcw_q           <= fcw_d;
                arch_fsw_q           <= fsw_d;
                arch_fip_q           <= fip_d;
                arch_fcs_q           <= fcs_d;
                arch_fop_q           <= fop_d;
                arch_fdp_q           <= fdp_d;
                arch_fdp_linear_q    <= fdp_linear_pending_d;
                arch_fds_q           <= fds_d;
                arch_cfg_130_q       <= cfg_130_d;
                arch_fp_data_base_q  <= fp_data_base_d;
                arch_fp_dp_invalid_q <= fp_dp_invalid_d;
            end
        end
    end
endmodule
