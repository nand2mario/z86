// Integer execution unit: US5721855 Fig. 1 IEU 144, stages 33 and 83
// (Fig. 23). Owns the integer port's datapath (ALU, shifter, flags), the jump
// execution unit's branch resolution (C7 §7.3.3.2 / §7.4.1: the JEU computes
// and compares a branch result from its operands), the mul/div unit, and the
// control-register file read by SYSTEM_READ_CREG.
// z86 deviations: Fig. 24c issues control-register operations through the AGU;
// z86 executes them on the integer port, so the register file lives here.
// Integer multiply/divide share the integer port rather than the P6 FP/complex
// units. The serialized far-branch selector and event binding are held here
// until retirement, beside the result that produced them.
//
// Signal map: integer result → integer_candidate; mul/div result →
// md_candidate; JEU misprediction → branch_redirect/redirect_*; BTB/RSB
// training → predictor_*/rsb_restore*.
module ieu
    import z86_pkg::*;
    import z86_fetch_pkg::*;
#(
    parameter bit ENABLE_LEGACY_619  = 0
) (
    input  logic                      clk,
    input  logic                      reset_n,
    input  logic                      init_valid,
    input  logic                      init_vm = 1'b0,
    input  logic                      rat_clear,
    input  logic                      micro_clear = 1'b0,
    input  logic                      segment_discard,

    // RS dispatch (32->33): the integer port's held operands and branch context.
    input  execution_payload_t        execution_payload[DISPATCH_PORTS],
    input  logic [DISPATCH_PORTS-1:0] execution_valid,
    input  logic [DISPATCH_PORTS-1:0] execution_kill,
    input  logic [31:0]               branch_nextip_q,
    input  logic [31:0]               branch_nlip_q,
    input  logic [31:0]               branch_prediction_q,
    input  logic [31:0]               branch_static_target_q,
    input  logic                      branch_conditional_q,
    input  logic                      branch_streaming_q,
    input  logic [1:0]                branch_type_q,
    input  logic [4:0]                branch_rsb_used_q,
    input  logic [10:0]               branch_train_ghr_q,
    input  logic [10:0]               branch_restore_ghr_q,
    input  uop_tag_t                  branch_last_tag_q,

    // Architectural and platform context read by integer operations.
    input  logic [31:0]               cr0,
    input  logic [31:0]               rrf_flags,
    input  logic                      system_flags_written,
    input  logic [31:0]               eflags,
    input  logic [31:0]               cs_base,
    input  logic [31:0]               segment_cs_base,
    input  logic [31:0]               segment_cs_limit,
    input  logic [1:0]                segment_cpl,
    input  logic [15:0]               segments[6],
    input  control_protocol_t         control_protocol,
    input  logic                      a20_enable,
    input  logic                      serial_active,
    input  logic                      single_step,
    input  logic [5:0]                pmc_inc0,
    input  logic [5:0]                pmc_inc1,
    output logic [31:0]               perfevtsel0,
    output logic [31:0]               perfevtsel1,

    // Writeback (81/82): candidates offered, grants received.
    input  logic [WB_SOURCES-1:0]     wb_grants,
    output writeback_t                integer_candidate,
    output writeback_t                integer_bypass_candidate,
    output logic                      integer_supported,
    output writeback_t                integer1_candidate,
    output writeback_t                integer1_bypass_candidate,
    output logic                      integer1_supported,
    output writeback_t                md_candidate,

    // Mul/div and multi-cycle FP pipe handshakes (RS scheduling and ROB ownership).
    input  logic                      md_response_live,
    output logic                      md_execute_ready,
    output logic                      md_req,
    output logic                      md_ready,
    output logic                      fp_div_ready,
    output logic                      p0_async_accept,
    output logic                      md_resp,
    output uop_tag_t                  md_rtag,
    output logic                      md_drained,
    output logic                      md_wake_valid,
    output uop_tag_t                  md_wake_tag,

    // JEU resolution (US5721855 Fig. 23; C7 §7.3.3.2) and BTB/RSB training.
    input  logic                      recovery_accept,
    output logic                      branch_resolved,
    output uop_tag_t                  branch_tag,
    output logic                      branch_redirect,
    output uop_tag_t                  redirect_tag,
    output uop_tag_t                  redirect_last_tag,
    output logic [31:0]               redirect_target,
    // Speculative microbranch resolution (US5729728 Fig. 4 JEClear).
    output logic                      micro_br_mispred,
    output uop_tag_t                  micro_br_tag,
    output logic [15:0]               micro_br_target,
    output predictor_train_t          predictor,
    output logic                      rsb_restore,
    output logic [4:0]                rsb_restore_used,
    output logic [10:0]               ghr_restore_val,
    output logic                      iret_begin,

    // Serialized far-branch selector and event binding, held until retirement.
    input  logic                      retirement_serial_release,
    input  logic [15:0]               desc_lookup_sel,
    input  logic                      sasz_sync_consume,
    input  logic                      hw_db_we,
    input  logic [15:0]               hw_db_conditions,
    input  logic                      hw_cr2_we,
    input  logic [31:0]               hw_cr2_data,
    input  logic                      native_event_seed,
    input  logic [31:0]               native_event_reg37,
    output logic [31:0]               cr2_out,
    output logic [31:0]               cr3_out,
    output logic [31:0]               cr4_out,
    output logic [31:0]               dr0_out,
    output logic [31:0]               dr1_out,
    output logic [31:0]               dr2_out,
    output logic [31:0]               dr3_out,
    output logic [31:0]               dr6_out,
    output logic [31:0]               dr7_out,
    output logic                      debugctl_btf,
    output logic                      altdr6_bt_armed,
    output logic                      sasz_override_pending,
    output logic                      sasz_override_stack32,
    output logic                      itlb_inv_valid,
    output logic [3:0]                itlb_inv_cmd,
    output logic                      cache_maint_valid,
    output logic                      cache_maint_wb,
    output logic                      mtrr_wr_valid,
    output logic [8:0]                mtrr_wr_index,
    output logic [31:0]               mtrr_wr_data,
    output logic [31:0]               live_reg37,
    output logic                      tentative_vm,
    output logic                      cr0_write_valid,
    output logic [31:0]               cr0_write_data,
    output logic                      cpl_write_valid,
    output logic [1:0]                cpl_write_value,

    // x87 architectural/working state reads and CRBUS write strobes.
    input  logic [15:0]               fp_fcw = 16'h037f,
    input  logic [15:0]               fp_fsw = 16'd0,
    input  logic [15:0]               fp_ftw = 16'hffff,
    input  logic [7:0]                fp_arch_occ = 8'd0,
    input  logic [10:0]               fp_fop = 11'd0,
    input  logic [31:0]               fp_fdp_linear = 32'd0,
    input  logic [31:0]               fp_cfg_130 = 32'd0,
    input  logic                      fp_dp_invalid = 1'b0,
    output logic                      fp_fcw_we,
    output logic [15:0]               fp_fcw_wdata,
    output logic                      fp_1a3_we,
    output logic [15:0]               fp_1a3_wdata,
    output logic                      fp_1ca_we,
    output logic [10:0]               fp_1ca_wdata,
    output logic                      fp_1cb_we,
    output logic [31:0]               fp_1cb_wdata,
    output logic                      fp_130_we,
    output logic [31:0]               fp_130_wdata,
    output logic                      fp_134_we,
    output logic [31:0]               fp_134_wdata
);
    // -------------------------------------------------------------------------
    // Local datapath state: JEU target/fault, CR read/write, event binding
    // -------------------------------------------------------------------------
    logic [31:0] branch_target, control_read_data;
    logic [31:0] cr4_local;
    logic [31:0] dr_local[4], dr6_local, dr7_local;
    logic [31:0] live_reg37_q;
    logic        tentative_vm_q;
    logic [31:0] inst_bp_linear;
    logic [3:0]  inst_bp_hits;
    logic [7:0] branch_fault;
    logic [31:0] branch_predicted;
    logic control_read_supported, control_write_supported;
    logic itlb_cmd_armed, sig_cc_uop;
    logic [1:0] effective_cpl;
    logic [4:0] rsb_restore_used_q;
    logic [31:0] seg_cs_base_q, cs_limit_plus1_q;

    // 33: register working CS base and `(limit + 1)` locally for Port-0 serialized
    // far/IRET diagnostic checks so `segment_state -> execute_integer -> early0_valid`
    // does not cross AGU, IEU, and RS in one clock.
    always_ff @(posedge clk) begin : latch_cs_bounds
        if (!reset_n || init_valid) begin
            seg_cs_base_q    <= 32'hffff_0000;
            cs_limit_plus1_q <= 32'h0001_0000;
        end else begin
            seg_cs_base_q    <= segment_cs_base;
            cs_limit_plus1_q <= segment_cs_limit + 32'd1;
        end
    end

    // 83: latch live REG.37 and tentative EFLAGS.VM on accepted Port-0 head updates.
    // On micro_clear (US5729728 ROClear), preserve in-macro live_reg37_q / tentative_vm_q
    // (including native_event_seed); rs_ready blocks any post-microbranch writes.
    always_ff @(posedge clk) begin : latch_live_mode_state
        if (!reset_n || init_valid) begin
            live_reg37_q   <= 32'd0;
            tentative_vm_q <= (!reset_n) ? 1'b0 : init_vm;
        end else if (rat_clear && !micro_clear) begin
            live_reg37_q   <= !segment_discard ? control_protocol.reg37_value : 32'd0;
            tentative_vm_q <= !segment_discard ? rrf_flags[17] : eflags[17];
        end else if (native_event_seed) begin
            live_reg37_q   <= native_event_reg37;
            tentative_vm_q <= 1'b0;
        end else begin
            if (retirement_serial_release) begin
                live_reg37_q <= 32'd0;
            end
            if (wb_grants[WB_INTEGER] && integer_candidate.fault == 8'd0) begin
                if (execution_payload[PORT_P0].u.reg37_write)
                    live_reg37_q <= integer_candidate.data[31:0];
                if (execution_payload[PORT_P0].u.kind == U_FLAGS &&
                    (execution_payload[PORT_P0].u.op inside {
                        FLAGS_MOV_SYS, FLAGS_OR_SYS, FLAGS_AND_SYS,
                        FLAGS_BTS_SYS, FLAGS_BTR_SYS, FLAGS_CMOV_SYS}))
                    tentative_vm_q <= integer_candidate.flags[17];
            end
        end
    end

    // 33: compare CS:src1+src2 against enabled DR0..DR3 R/W=00b execute breakpoints for CHECK_INST_BP.
    assign inst_bp_linear = segment_cs_base +
        execution_payload[PORT_P0].a[31:0] + execution_payload[PORT_P0].b[31:0];
    always_comb begin : check_inst_bp_comparators
        for (int i = 0; i < 4; i++) begin
            inst_bp_hits[i] = (dr7_local[i*2 +: 2] != 2'b00) &&
                (dr7_local[16 + i*4 +: 4] == 4'b0000) &&
                (dr_local[i] == inst_bp_linear);
        end
    end

    assign live_reg37 = live_reg37_q;
    assign tentative_vm = tentative_vm_q;
    assign dr0_out = dr_local[0];
    assign dr1_out = dr_local[1];
    assign dr2_out = dr_local[2];
    assign dr3_out = dr_local[3];
    assign dr6_out = dr6_local;
    assign dr7_out = dr7_local;
    assign effective_cpl = !cr0[0] ? 2'd0 : tentative_vm_q ? 2'd3 : segment_cpl;
    assign cr4_out = cr4_local;
    assign cpl_write_valid = wb_grants[WB_INTEGER] && execution_payload[PORT_P0].u.kind == U_SYSTEM &&
        execution_payload[PORT_P0].u.op == SYSTEM_WRITE_CREG && control_write_supported &&
        execution_payload[PORT_P0].b[8:0] == CREG_CPL;
    assign cpl_write_value = execution_payload[PORT_P0].a[1:0];
    assign sig_cc_uop = execution_payload[PORT_P0].u.kind == U_SYSTEM &&
        execution_payload[PORT_P0].u.op == SYSTEM_SIGEVENT && !execution_payload[PORT_P0].u.counted &&
        ((execution_payload[PORT_P0].b[31:0] != 32'd0 ?
          execution_payload[PORT_P0].b[8:0] : execution_payload[PORT_P0].a[8:0]) == 9'h0cc);

    writeback_t int0_candidate, int0_bypass_candidate, fp_candidate;
    logic int0_supported, fp_supported;

    execute_integer #(.PORT1_ALU(1'b0)) integer_unit (
        .cr0,
        .cr4       (cr4_local),
        .control_read_data,
        .control_read_supported,
        .control_write_supported,
        .itlb_cmd_armed,
        .payload   (execution_payload[PORT_P0]),
        .branch_target (SINGLE_ALU ? branch_target : 32'd0),
        .branch_fault  (SINGLE_ALU ? branch_fault  : 8'd0),
        .rrf_flags,
        .system_flags_written,
        .cs_base,
        .segment_cs_base        (seg_cs_base_q),
        .segment_cs_limit_plus1 (cs_limit_plus1_q),
        .control_protocol,
        .live_reg37             (live_reg37_q),
        .desc_lookup_sel,
        .tentative_vm           (tentative_vm_q),
        .segment_cpl            (effective_cpl),
        .segments,
        .candidate        (int0_candidate),
        .bypass_candidate (int0_bypass_candidate),
        .supported        (int0_supported)
    );
    execute_fp #(.ENABLE_LEGACY_619(ENABLE_LEGACY_619)) fp_unit (
        .payload   (execution_payload[PORT_P0]),
        .cr0,
        .fsw       (fp_fsw),
        .fcw       (fp_fcw),
        .candidate (fp_candidate),
        .supported (fp_supported)
    );
    assign integer_candidate = (execution_payload[PORT_P0].u.kind == U_FP) ?
        fp_candidate : int0_candidate;
    assign integer_bypass_candidate = (execution_payload[PORT_P0].u.kind == U_FP) ?
        fp_candidate : int0_bypass_candidate;
    assign integer_supported = (execution_payload[PORT_P0].u.kind == U_FP) ?
        fp_supported : int0_supported;
    generate
        if (!SINGLE_ALU) begin : gen_int1_unit
            execute_integer #(.PORT1_ALU(1'b1)) integer1_unit (
                .cr0,
                .cr4       (cr4_local),
                .control_read_data (32'd0),
                .control_read_supported (1'b0),
                .control_write_supported (1'b0),
                .itlb_cmd_armed (1'b0),
                .payload   (execution_payload[PORT_P1]),
                .branch_target,
                .branch_fault,
                .rrf_flags,
                .system_flags_written,
                .cs_base,
                .segment_cs_base        (32'd0),
                .segment_cs_limit_plus1 (32'd0),
                .control_protocol,
                .live_reg37             (32'd0),
                .desc_lookup_sel        (16'd0),
                .tentative_vm           (tentative_vm_q),
                .segment_cpl            (effective_cpl),
                .segments,
                .candidate        (integer1_candidate),
                .bypass_candidate (integer1_bypass_candidate),
                .supported        (integer1_supported)
            );
        end else begin : no_int1_unit
            assign integer1_candidate        = '0;
            assign integer1_bypass_candidate = '0;
            assign integer1_supported        = 1'b0;
        end
    endgenerate
    // 33: local fault-free predicates for control-register commands and SIGEVENT(#204),
    // keeping full integer_candidate.fault (ALU/EA/MMIO) off the PMH/TLB invalidate path.
    logic p0_req_flags_ok, cmd_1ce_accept_fast, sig_cc_accept_fast, inst_bp_accept_fast;
    assign p0_req_flags_ok = (execution_payload[PORT_P0].flags_valid &
                              execution_payload[PORT_P0].u.required_flags) ==
                             execution_payload[PORT_P0].u.required_flags;
    assign cmd_1ce_accept_fast = wb_grants[WB_INTEGER] &&
        execution_payload[PORT_P0].u.kind == U_SYSTEM &&
        execution_payload[PORT_P0].u.op == SYSTEM_COMMAND_CREG &&
        execution_payload[PORT_P0].b[8:0] == CREG_1CE && p0_req_flags_ok;
    assign sig_cc_accept_fast = wb_grants[WB_INTEGER] && sig_cc_uop &&
        itlb_cmd_armed && p0_req_flags_ok;
    assign inst_bp_accept_fast = wb_grants[WB_INTEGER] &&
        execution_payload[PORT_P0].u.kind == U_SYSTEM &&
        execution_payload[PORT_P0].u.op == SYSTEM_CHECK_INST_BP && p0_req_flags_ok;
`ifndef SYNTHESIS
    // Simulation check: local control-register accept predicates match integer_candidate.fault == 0.
    always_ff @(posedge clk) if (reset_n && !init_valid && wb_grants[WB_INTEGER]) begin
        if (execution_payload[PORT_P0].u.kind == U_SYSTEM &&
            execution_payload[PORT_P0].u.op == SYSTEM_COMMAND_CREG)
            assert (cmd_1ce_accept_fast == (integer_candidate.fault == 8'd0))
                else $fatal(1, "cmd_1ce_accept_fast diverged from integer_candidate.fault");
        if (sig_cc_uop)
            assert (sig_cc_accept_fast == (integer_candidate.fault == 8'd0))
                else $fatal(1, "sig_cc_accept_fast diverged from integer_candidate.fault");
        if (execution_payload[PORT_P0].u.kind == U_SYSTEM &&
            execution_payload[PORT_P0].u.op == SYSTEM_CHECK_INST_BP)
            assert (inst_bp_accept_fast == (integer_candidate.fault == 8'd0))
                else $fatal(1, "inst_bp_accept_fast diverged from integer_candidate.fault");
    end
`endif
    control_registers control_registers (
        .clk, .reset_n(reset_n && !init_valid), .clear(rat_clear && !micro_clear),
        .read_accept     (wb_grants[WB_INTEGER] && execution_payload[PORT_P0].u.kind == U_SYSTEM &&
                          execution_payload[PORT_P0].u.op == SYSTEM_READ_CREG),
        .read_index      (execution_payload[PORT_P0].a[8:0]),
        .write_accept    (wb_grants[WB_INTEGER] && execution_payload[PORT_P0].u.kind == U_SYSTEM &&
                          execution_payload[PORT_P0].u.op == SYSTEM_WRITE_CREG && control_write_supported),
        .write_index     (execution_payload[PORT_P0].b[8:0]),
        .write_data      (execution_payload[PORT_P0].a[31:0]),
        .cmd_1ce_accept  (cmd_1ce_accept_fast),
        .sig_cc_accept   (sig_cc_accept_fast),
        .inst_bp_accept  (inst_bp_accept_fast),
        .inst_bp_hits,
        .sasz_sync_consume,
        .hw_db_we,
        .hw_db_conditions,
        .hw_cr2_we,
        .hw_cr2_data,
        .cr0,
        .cpl             (effective_cpl),
        .a20_enable,
        .single_step     (single_step || eflags[8] || rrf_flags[8]),
        .pmc_inc0,
        .pmc_inc1,
        .perfevtsel0,
        .perfevtsel1,
        .read_data       (control_read_data),
        .read_supported  (control_read_supported),
        .write_supported (control_write_supported),
        .cr2             (cr2_out),
        .cr3             (cr3_out),
        .cr4             (cr4_local),
        .dr0             (dr_local[0]),
        .dr1             (dr_local[1]),
        .dr2             (dr_local[2]),
        .dr3             (dr_local[3]),
        .dr6             (dr6_local),
        .dr7             (dr7_local),
        .debugctl_btf,
        .altdr6_bt_armed,
        .sasz_override_pending,
        .sasz_override_stack32,
        .itlb_cmd_armed,
        .itlb_inv_valid,
        .itlb_inv_cmd,
        .cache_maint_valid,
        .cache_maint_wb,
        .mtrr_wr_valid,
        .mtrr_wr_index,
        .mtrr_wr_data,
        .cr0_write_valid,
        .cr0_write_data,
        .fp_fcw,
        .fp_ftw,
        .fp_arch_occ,
        .fp_fop,
        .fp_fdp_linear,
        .fp_cfg_130,
        .fp_dp_invalid,
        .fp_fcw_we,
        .fp_fcw_wdata,
        .fp_1a3_we,
        .fp_1a3_wdata,
        .fp_1ca_we,
        .fp_1ca_wdata,
        .fp_1cb_we,
        .fp_1cb_wdata,
        .fp_130_we,
        .fp_130_wdata,
        .fp_134_we,
        .fp_134_wdata
    );
    logic       int_md_execute_ready, int_md_req, int_md_ready, int_md_resp, int_md_drained, int_md_early_valid;
    uop_tag_t   int_md_rtag, int_md_early_tag;
    writeback_t int_md_candidate;

    logic       fp_pipe_execute_ready, fp_pipe_req, fp_pipe_resp, fp_pipe_drained, fp_pipe_early_valid;
    uop_tag_t   fp_pipe_rtag, fp_pipe_early_tag;
    writeback_t fp_pipe_candidate;

    // 33/82: WB_MULDIV has unconditional highest priority on dedicated Lane 0 (ready=1),
    // so grant is deterministic locally from reset/init and `!int_md_resp` — severing the
    // cross-die `fp_pipe_unit -> writeback -> fp_pipe_unit -> rs` timing loop.
    logic md_lane0_ready;
    assign md_lane0_ready = reset_n && !init_valid;

    execute_muldiv muldiv_unit (
        .clk,
        .reset_n,
        .execute_valid    (execution_valid[PORT_P0] && !execution_kill[PORT_P0] && !rat_clear),
        .payload          (execution_payload[PORT_P0]),
        .execute_ready    (int_md_execute_ready),
        .request_valid    (int_md_req),
        .arithmetic_ready (int_md_ready),
        .response_valid   (int_md_resp),
        .response_tag     (int_md_rtag),
        .response_live    (1'b1),
        .grant            (int_md_resp && md_lane0_ready),
        .candidate        (int_md_candidate),
        .early_wake_valid (int_md_early_valid),
        .early_wake_tag   (int_md_early_tag),
        .drained          (int_md_drained)
    );
    logic p0_wake_live, int_mul_wake_valid;
    assign p0_wake_live       = execution_valid[PORT_P0] && !execution_kill[PORT_P0];
    assign int_mul_wake_valid = p0_wake_live && (execution_payload[PORT_P0].u.kind == U_MUL);

    execute_fp_pipe fp_pipe_unit (
        .clk,
        .reset_n,
        .clear              (init_valid),
        .execute_valid      (p0_wake_live && !rat_clear),
        .wake_execute_valid (p0_wake_live),
        .payload            (execution_payload[PORT_P0]),
        .fcw                (fp_fcw),
        .execute_ready      (fp_pipe_execute_ready),
        .request_valid      (fp_pipe_req),
        .div_ready          (fp_div_ready),
        .response_valid     (fp_pipe_resp),
        .response_tag       (fp_pipe_rtag),
        .response_live      (1'b1),
        .grant              (!int_md_resp && md_lane0_ready),
        .candidate          (fp_pipe_candidate),
        .early_wake_valid   (fp_pipe_early_valid),
        .early_wake_tag     (fp_pipe_early_tag),
        .drained            (fp_pipe_drained)
    );
`ifndef SYNTHESIS
    // Simulation check: dedicated Lane 0 always grants WB_MULDIV when md_resp is asserted.
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        if (int_md_resp || fp_pipe_resp)
            assert (wb_grants[WB_MULDIV] == 1'b1)
                else $fatal(1, "WB_MULDIV did not receive unconditional Lane-0 grant");
    end
`endif

    // 33/82: unify integer mul/div and multi-cycle Port-0 FP pipe onto WB_MULDIV lane.
    assign md_execute_ready = (execution_payload[PORT_P0].u.kind inside {U_MUL, U_DIV}) ? int_md_execute_ready :
                              (execution_payload[PORT_P0].u.kind == U_FP_PIPE)          ? fp_pipe_execute_ready : 1'b1;
    assign md_ready        = int_md_ready;
    assign md_req          = int_md_req;
    assign p0_async_accept = (int_md_req && int_md_execute_ready) || (fp_pipe_req && fp_pipe_execute_ready);
    assign md_resp         = int_md_resp || fp_pipe_resp;
    assign md_rtag         = int_md_resp ? int_md_rtag : fp_pipe_rtag;
    assign md_candidate    = int_md_resp ? int_md_candidate : fp_pipe_candidate;
    assign md_drained      = int_md_drained && fp_pipe_drained;
    assign md_wake_valid   = int_mul_wake_valid || fp_pipe_early_valid;
    assign md_wake_tag     = int_mul_wake_valid ? execution_payload[PORT_P0].tag : fp_pipe_early_tag;
    // Shen & Lipasti §7.3.3.2 / §7.4.1 / Fig. 7.14: the JEU sits on port 1
    // alongside IEU1 (or port 0 when SINGLE_ALU=1), computing and comparing a branch result.
    localparam int BR_PORT = SINGLE_ALU ? PORT_P0 : PORT_P1;
    localparam int BR_WB   = SINGLE_ALU ? WB_INTEGER : WB_INTEGER1;
    // 33: form branch target and limit/alignment checks in JEU.
    always_comb begin : branch_candidate
        logic taken;
        execute_t u;
        u = execution_payload[BR_PORT].u;
        taken = cond(u.op, unpack_execution_flags(execution_payload[BR_PORT].flags));
        branch_target = taken ? (u.flags_local || u.op == BR_ABSOLUTE ?
            execution_payload[BR_PORT].b[31:0] : execution_payload[BR_PORT].a[31:0]) : branch_nextip_q;
        if (taken && u.size == 1) branch_target = {16'd0, branch_target[15:0]};
        branch_fault = taken && branch_target > segment_cs_limit ? 8'd14 : 8'd0;
        if (u.op == BR_ABSOLUTE && execution_payload[BR_PORT].a[31:0] != cs_base)
            branch_fault = 8'd255;
        if ((execution_payload[BR_PORT].flags_valid & u.required_flags) != u.required_flags)
            branch_fault = 8'd255;
    end
    assign branch_tag = execution_payload[BR_PORT].tag;
    assign branch_predicted = branch_prediction_q;
    // A younger streamed macro may coexist with this ordinary branch. Its
    // admission state must not suppress this branch's recovery decision.
    assign branch_resolved = wb_grants[BR_WB] &&
        execution_payload[BR_PORT].u.kind == U_BR && branch_fault == 0 && !branch_streaming_q;

    branch_resolution branch_resolution (
        .clk,
        .reset_n,
        .clear             (init_valid),
        .resolved_valid    (branch_resolved),
        .resolved_tag      (branch_tag),
        .resolved_last_tag (branch_last_tag_q),
        .resolved_target   (branch_target),
        .predicted_target  (branch_predicted),
        .redirect_valid    (branch_redirect),
        .redirect_tag,
        .redirect_last_tag,
        .redirect_target
    );
    // 83 -> 84: JEU speculative microbranch resolution (US5729728 Fig. 4).
    // Direct U_JCC_T (high8=1) / U_JCC_N (high8=0) with counted=1 compare actual
    // condition against static MS hint and register a 1-cycle JEClear mispredict pulse.
    logic        micro_br_exec_c, micro_br_taken_c, micro_br_mispred_q;
    uop_tag_t    micro_br_tag_q;
    logic [15:0] micro_br_target_q;
    assign micro_br_exec_c = wb_grants[BR_WB] &&
        (execution_payload[BR_PORT].u.kind == U_MICROBRANCH) &&
        execution_payload[BR_PORT].u.counted &&
        ((execution_payload[BR_PORT].flags_valid & execution_payload[BR_PORT].u.required_flags) ==
         execution_payload[BR_PORT].u.required_flags);
    assign micro_br_taken_c = cond(execution_payload[BR_PORT].u.op,
        unpack_execution_flags(execution_payload[BR_PORT].flags));
    always_ff @(posedge clk) begin : micro_branch_resolution
        if (!reset_n || init_valid || rat_clear) begin
            micro_br_mispred_q <= 1'b0;
            micro_br_tag_q     <= '0;
            micro_br_target_q  <= 16'd0;
        end else begin
            micro_br_mispred_q <= micro_br_exec_c && (micro_br_taken_c != execution_payload[BR_PORT].u.high8);
            if (micro_br_exec_c) begin
                micro_br_tag_q    <= execution_payload[BR_PORT].tag;
                micro_br_target_q <= micro_br_taken_c ?
                    execution_payload[BR_PORT].b[15:0] : execution_payload[BR_PORT].b[31:16];
            end
        end
    end
    assign micro_br_mispred = micro_br_mispred_q;
    assign micro_br_tag     = micro_br_tag_q;
    assign micro_br_target  = micro_br_target_q;
    // C7 §7.3.2: allocate/update the BTB when JEU resolves the branch, not at
    // retirement. Ending-byte index matches US5574871 Fig. 7.
    wire predictor_taken_w = branch_target != branch_nextip_q;
    // Capture the RSB pointer and post-branch GHR on the resolve cycle. recovery_accept is the
    // following cycle, after a younger branch may have overwritten the slot.
    logic [10:0] ghr_restore_q;
    always_ff @(posedge clk) begin : branch_restore_capture
        if (!reset_n || init_valid) begin
            rsb_restore_used_q <= 0;
            ghr_restore_q      <= 11'd0;
        end else if (branch_resolved) begin
            rsb_restore_used_q <= branch_rsb_used_q;
            ghr_restore_q      <= branch_conditional_q ?
                {branch_restore_ghr_q[9:0], predictor_taken_w} : branch_restore_ghr_q;
        end
    end
    assign rsb_restore      = recovery_accept;
    assign rsb_restore_used = rsb_restore_used_q;
    assign ghr_restore_val  = ghr_restore_q;
    assign predictor = '{
        clear:       1'b0,
        train:       branch_resolved,
        conditional: branch_conditional_q,
        train_type:  branch_type_q,
        taken:       predictor_taken_w,
        mispredict:  branch_target != branch_predicted,
        pc:          branch_nlip_q,
        target:      branch_conditional_q ? branch_static_target_q : branch_target,
        ghr:         branch_train_ghr_q
    };

    // 83: Port-0 NMI-unblock pulse on IRET_BEGIN or CREG_1CF=4 writeback.
    assign iret_begin = wb_grants[WB_INTEGER] && execution_payload[0].u.kind == U_SYSTEM &&
        (execution_payload[0].u.op == SYSTEM_IRET_BEGIN ||
         (execution_payload[0].u.op == SYSTEM_WRITE_CREG &&
          execution_payload[0].b[8:0] == CREG_1CF &&
          execution_payload[0].a[31:0] == 32'd4));

endmodule
