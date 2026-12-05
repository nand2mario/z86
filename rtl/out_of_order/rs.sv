// Reservation station: US5721855 Fig. 1 unit 138, organised as Fig. 14 —
// RS buffer 1410 (rs_buffer), CAM logic 1420 and bypass logic 1450 (rs_cam),
// ready bit generation 1430 (rs_ready), micro-op scheduler 1440
// (rs_scheduler) and dispatch (dispatch_read). Fig. 15 stages: 21L control,
// 22L initial data, 83L WB data, 31H ready, 31L schedule, 32H dispatch.
// Shen & Lipasti §7.4.1 / Fig. 7.14. FPGA adaptation: parameterized row count
// (RS_ENTRIES, default 16 FULL / 12 LITE) and four interfaces; rising-edge
// 21/22 and 31/32 cuts. A schedule token reserves a row; only accepted operand
// transfer releases it.
//
// Signal map (Fig. 14): RS buffer 1410 → rs_entries (rows) and
// rs_dispatch_control (RAM-held controls); CAM 1420 / bypass 1450 lines →
// wb_match_*, early_match_*, insert_match_*; entry ready info (1430 → 1440) →
// rs_eligible[port]; priority pointer → rs_priority_pointer; "Dispatch" →
// dispatch_valid/dispatch_index tokens and rs_release. Read the body top to
// bottom in figure order: 1410, 1420/1450, 1430, 1440, then stage-32 dispatch.
module rs
    import z86_pkg::*;
(
    // Clock, reset and recovery/stop.
    input logic clk,
    input logic reset_n,
    input logic init_valid,
    input logic rat_clear,
    input logic faulted,
    input logic halted,
    input logic recovery_active,
    input uop_tag_t recovery_cutoff,

    // RAT/ALLOC-facing stage 21: accepted control, names, AIMM and capacity.
    input logic [RENAME_LANES-1:0] rs_insert_valid,
    input logic [$clog2(NS)-1:0] rs_insert_index[RENAME_LANES],
    input rs_entry_t rs_insert_entry[RENAME_LANES],
    input source_names_t rs_insert_sources[RENAME_LANES],
    input issue_immediate_t rs_insert_immediate[RENAME_LANES],
    input logic [5:0] rs_insert_macro_slot[RENAME_LANES],
    output logic [RENAME_LANES-1:0] rs_free_valid,
    output logic [$clog2(NS)-1:0] rs_free_index[RENAME_LANES],

    // ROB-facing stage 22: registered names and returned source values.
    output source_names_t source_request[RENAME_LANES],
    input source_values_t source_response[RENAME_LANES],
    output logic [RENAME_LANES-1:0] source_pending,

    // Completion-facing stage 31/32/83: accepted WB, granted integer results
    // and Stage-33 EU-to-EU/STD bypass (US6101597).
    input logic [WB_LANES-1:0] wb_valid,
    input writeback_t wb_payload[WB_LANES],
    input logic early0_valid,
    input writeback_t early0_payload,
    input logic early1_valid = 1'b0,
    input writeback_t early1_payload = '0,
    input logic early2_valid = 1'b0,
    input writeback_t early2_payload = '0,
    input logic eu_bypass0_valid = 1'b0,
    input writeback_t eu_bypass0_payload = '0,
    input logic eu_bypass1_valid = 1'b0,
    input writeback_t eu_bypass1_payload = '0,
    input logic load_wake_valid = 1'b0,
    input uop_tag_t load_wake_tag = '0,
    input logic eu_bypass2_valid = 1'b0,
    input writeback_t eu_bypass2_payload = '0,
    input logic eu_bypass2_int_valid = 1'b0,
    input uop_tag_t eu_bypass2_int_tag = '0,
    input logic [63:0] eu_bypass2_int_data = 64'd0,
    input logic md_wake_valid = 1'b0,
    input uop_tag_t md_wake_tag = '0,
    input logic eu_bypass3_valid = 1'b0,
    input writeback_t eu_bypass3_payload = '0,
    input logic load_spec_wake_valid = 1'b0,
    input uop_tag_t load_spec_wake_tag = '0,
    input logic eu_bypass4_valid = 1'b0,
    input uop_tag_t eu_bypass4_tag = '0,
    input logic [31:0] eu_bypass4_data = 32'd0,

    // Stage-31 resource state and simulation membership checks.
    input logic flags_state_busy,
    input uop_tag_t flags_state_tag,
    input logic pe_mode = 1'b0,
    input logic serial_active = 1'b0,
    input uop_tag_t serial_start_tag = '0,
    input logic wb_p0_valid = 1'b0,
    input uop_tag_t wb_p0_tag = '0,
    input logic seg_busy = 1'b0,
    input logic spec_microbr_inflight = 1'b0,
    input logic cache_maint_busy = 1'b0,
    output logic has_spec_microbr,
    input uop_tag_t rob_oldest_tag,
    input logic md_ready,
    input logic md_reserved,
    input logic fp_div_ready = 1'b1,
    input logic paired_store_ready,
    input uop_tag_t paired_store_tag,
    input logic [NS-1:0] issue_live,

    // Stage-32 ROB/BIT metadata queries for held dispatch identities.
    output uop_tag_t dispatch_tag[DISPATCH_PORTS],
    output logic [5:0] dispatch_macro_slot_p1,
    output logic [5:0] next_dispatch_macro_slot_p1,
    output logic       dispatch_br_valid,
    input uop_tag_t dispatch_macro[DISPATCH_PORTS],
    input logic [DISPATCH_PORTS-1:0] dispatch_live,
    input logic [31:0] macro_dispatch_nextip,
    input logic [31:0] macro_dispatch_predicted,
    input logic macro_dispatch_conditional,
    input logic macro_dispatch_streaming,
    input logic [1:0] macro_dispatch_branch_type,
    input logic [4:0] branch_bit_dispatch_rsb_used,
    input logic [10:0] branch_bit_dispatch_train_ghr,
    input logic [10:0] branch_bit_dispatch_restore_ghr,
    input logic [31:0] branch_bit_dispatch_nlip,
    input logic [31:0] macro_dispatch_branch_target,
    input uop_tag_t macro_dispatch_last_tag,

    // Branch context follows the same 32->33 edge as its operands.
    output logic [1:0] branch_type_q,
    output logic [4:0] branch_rsb_used_q,
    output logic [10:0] branch_train_ghr_q,
    output logic [10:0] branch_restore_ghr_q,
    output logic [31:0] branch_nextip_q,
    output logic [31:0] branch_nlip_q,
    output logic [31:0] branch_prediction_q,
    output logic branch_conditional_q,
    output logic branch_streaming_q,
    output logic [31:0] branch_static_target_q,
    output uop_tag_t branch_last_tag_q,

    // Execution-facing stage 32->33: integer/STD payloads and LDA/STA handoffs.
    output logic [DISPATCH_PORTS-1:0] execution_valid,
    output logic [DISPATCH_PORTS-1:0] execution_kill,
    output execution_payload_t execution_payload[DISPATCH_PORTS],
    input logic [DISPATCH_PORTS-1:0] execution_consume,
    input logic address_ready,
    input logic sta_ready,
    output logic [DISPATCH_PORTS-1:0] execution_capture,
    output execution_payload_t execution_input[DISPATCH_PORTS],
    output logic issue_drained
);
    /* verilator no_inline_module */
    rs_entry_t rs_entries[NS], preview_entries[3], integer_preview, bound_insert_entry[RENAME_LANES];
    logic [31:0] rs_agu_a_data[2];
    logic [63:0] rs_agu_b_data[2];
    logic [1:0] rs_agu_a_ready, rs_agu_b_ready, rs_agu_f_ready, rs_agu_a_device;
    logic [NS-1:0] rs_release, rs_schedule_ready, rs_schedule_ready_early;
    logic [NS-1:0] rs_resident, rs_allocate, rs_age_poll[DISPATCH_PORTS], rs_eligible[DISPATCH_PORTS];
    logic [NS-1:0] rs_int0_available, rs_int1_available, rs_int_available;
    logic [NS-1:0] rs_mem_available, rs_sta_available, rs_std_available;
    logic [DISPATCH_PORTS-1:0] rs_selected_valid, dispatch_valid, dispatch_ready;
    logic [$clog2(NS)-1:0] rs_selected[DISPATCH_PORTS], dispatch_index[DISPATCH_PORTS];
    logic [$clog2(NS)-1:0] rs_priority_pointer[DISPATCH_PORTS];
    execute_t rs_dispatch_control[DISPATCH_PORTS];
    logic [1:0] rs_control_lane[NS], dispatch_control_lane[DISPATCH_PORTS];
    logic [5:0] rs_macro_slot[NS];
    logic ordered_issue;
    uop_tag_t rs_release_tag[NS];
    logic [$clog2(NS)-1:0] rs_preview_indices[3], rs_preview_index;
    logic [WB_LANES-1:0] wb_match_a[NS], wb_match_b[NS], wb_match_f[NS];
    logic [WB_LANES-1:0] wb_early_lane_a[NS], wb_early_lane_b[NS];
    (* extract_reset = "no" *) logic [WB_LANES-1:0] agu_wb_sel_a_q[2], agu_wb_sel_b_q[2];
    (* extract_reset = "no" *) logic [1:0]          agu_wb_sel_f_q;
    (* extract_reset = "no" *) logic [1:0]          agu_ld_bypass_a_q, agu_ld_bypass_b_q, agu_ld_bypass_f_q;
    logic [NS-1:0] early_match_a, early_match_b, early_match_f;
    logic [NS-1:0] wb_early_match_a, wb_early_match_b, wb_early_match_f;
    logic [NS-1:0] ld_early_match_a, ld_early_match_b, ld_early_match_f;
    logic [7:0] early_sources_valid;
    writeback_t early_sources_payload[8];
    logic [4:0] p0_resident_count, p1_resident_count;
    logic signed [5:0] port_load_diff;
    logic [2:0] dual_port_assign_p1;

    assign integer_preview = preview_entries[0];
    assign rs_preview_index = rs_preview_indices[0];
    assign rs_int_available = rs_int0_available | rs_int1_available;

    // 21L: US5689674 Fig. 3 / Table I port-load balancer for dual-port integer µops.
    always_comb begin : integer_port_balance
        p0_resident_count   = 5'd0;
        p1_resident_count   = 5'd0;
        port_load_diff      = 6'sd0;
        dual_port_assign_p1 = 3'b000;
        if (!SINGLE_ALU) begin
            for (int row = 0; row < NS; row++) begin
                if (rs_entries[row].valid && !is_port234_uop(rs_entries[row].u.kind, rs_entries[row].u.op)) begin
                    if (rs_entries[row].port1) p1_resident_count = p1_resident_count + 5'd1;
                    else p0_resident_count = p0_resident_count + 5'd1;
                end
            end
            port_load_diff = signed'({1'b0, p1_resident_count}) - signed'({1'b0, p0_resident_count});
            if (port_load_diff >= 6'sd2) dual_port_assign_p1 = 3'b000;
            else if (port_load_diff == 6'sd1) dual_port_assign_p1 = 3'b100;
            else if (port_load_diff >= -6'sd1) dual_port_assign_p1 = 3'b101;
            else dual_port_assign_p1 = 3'b111;
        end
        for (int lane = 0; lane < RENAME_LANES; lane++) begin
            bound_insert_entry[lane] = rs_insert_entry[lane];
            bound_insert_entry[lane].port1 = !SINGLE_ALU && (
                is_port1_only_uop(rs_insert_entry[lane].u.kind, rs_insert_entry[lane].u.op) ||
                (!is_port0_only_uop(rs_insert_entry[lane].u.kind, rs_insert_entry[lane].u.op) &&
                 !is_port234_uop(rs_insert_entry[lane].u.kind, rs_insert_entry[lane].u.op) &&
                 !rs_insert_entry[lane].u.reg37_write &&
                 rs_insert_entry[lane].u.size != 2'd3 &&
                 rs_insert_entry[lane].u.a.size != 2'd3 &&
                 rs_insert_entry[lane].u.b.size != 2'd3 &&
                 dual_port_assign_p1[lane]));
        end
    end

    // 31H/32: combine Stage-82 WB grants (Lane 0 INT/MULDIV/FP, Lane 1 INT1, Lane 2 LOAD)
    // with Stage-32 speculative wakeup tokens on P0/P1 (US6101597).
    always_comb begin : early_wakeup_sources
        early_sources_valid[0]   = early0_valid;
        early_sources_payload[0] = early0_payload;
        early_sources_valid[1]   = early1_valid;
        early_sources_payload[1] = early1_payload;
        early_sources_valid[2]   = early2_valid;
        early_sources_payload[2] = early2_payload;
        early_sources_valid[3]   = dispatch_valid[PORT_P0] &&
            is_eu_bypass_producer(rs_entries[dispatch_index[PORT_P0]].u);
        early_sources_payload[3] = '0;
        early_sources_payload[3].tag = dispatch_tag[PORT_P0];
        early_sources_valid[4]   = !SINGLE_ALU && dispatch_valid[PORT_P1] &&
            is_eu_bypass_producer(rs_entries[dispatch_index[PORT_P1]].u);
        early_sources_payload[4] = '0;
        early_sources_payload[4].tag = dispatch_tag[PORT_P1];
        early_sources_valid[5]   = load_wake_valid;
        early_sources_payload[5] = '0;
        early_sources_payload[5].tag = load_wake_tag;
        early_sources_valid[6]   = md_wake_valid;
        early_sources_payload[6] = '0;
        early_sources_payload[6].tag = md_wake_tag;
        early_sources_valid[7]   = L1D_VIPT_FAST_HIT_EN && load_spec_wake_valid;
        early_sources_payload[7] = '0;
        early_sources_payload[7].tag = load_spec_wake_tag;
    end

    // 21/22 install, 31 selection and 32 release share the resident row identity.
    for (genvar row = 0; row < NS; row++) begin : rs_identity
        assign rs_release_tag[row] = rs_entries[row].tag;
    end

    // -------------------------------------------------------------------------
    // Fig. 14 blocks, in figure order
    // -------------------------------------------------------------------------
    // Fig. 14 RS buffer 1410: rows, 21L/22L/83L writes and deallocation.
    rs_buffer #(.LANES(RENAME_LANES), .LANE_BITS(2),
                .PREVIEW_PORTS(3), .PORT1_32BIT(1'b1), .WB_LANE1_32BIT(WB_LANES == 3),
                .USE_REG_AGU_BYPASS(WB_LANES >= 2), .AGU_LD_BYPASS(RS_AGU_LD_BYPASS),
                .SHARED_AGU(SHARED_AGU),
                .CIRCULAR_ALLOC(1'b0)) buffer (
        .clk,
        .reset_n              (reset_n && !init_valid),
        .clear                (rat_clear),
        .insert_valid         (rs_insert_valid),
        .insert_index         (rs_insert_index),
        .insert_entry         (bound_insert_entry),
        .insert_sources       (rs_insert_sources),
        .insert_immediate     (rs_insert_immediate),
        .insert_macro_slot    (rs_insert_macro_slot),
        .source_request,
        .source_response,
        .source_pending,
        .release_valid        (rs_release),
        .release_tag          (rs_release_tag),
        .wb_bank_valid        (wb_valid),
        .wb_payload           (wb_payload),
        .wb_match_a,
        .wb_match_b,
        .wb_match_f,
        .agu_wb_sel_a         (agu_wb_sel_a_q),
        .agu_wb_sel_b         (agu_wb_sel_b_q),
        .agu_wb_sel_f         (agu_wb_sel_f_q),
        .agu_ld_bypass_a      (agu_ld_bypass_a_q),
        .agu_ld_bypass_b      (agu_ld_bypass_b_q),
        .agu_ld_bypass_f      (agu_ld_bypass_f_q),
        .eu_bypass0_valid,
        .eu_bypass0_payload,
        .eu_bypass1_valid,
        .eu_bypass1_payload,
        .eu_bypass2_valid,
        .eu_bypass2_payload,
        .eu_bypass2_int_valid,
        .eu_bypass2_int_tag,
        .eu_bypass2_int_data,
        .eu_bypass3_valid,
        .eu_bypass3_payload,
        .eu_bypass4_valid,
        .eu_bypass4_tag,
        .eu_bypass4_data,
        .preview_index        (rs_preview_indices),
        .dispatch_read_index  (dispatch_index),
        .dispatch_control_lane(dispatch_control_lane),
        .control_lane         (rs_control_lane),
        .macro_slot           (rs_macro_slot),
        .dispatch_control     (rs_dispatch_control),
        .agu_a_data           (rs_agu_a_data),
        .agu_b_data           (rs_agu_b_data),
        .agu_a_ready          (rs_agu_a_ready),
        .agu_b_ready          (rs_agu_b_ready),
        .agu_f_ready          (rs_agu_f_ready),
        .agu_a_device         (rs_agu_a_device),
        .resident             (rs_entries),
        .preview_entry        (preview_entries),
        .free_valid           (rs_free_valid),
        .free_index           (rs_free_index)
    );

    // Fig. 14 CAM logic 1420 and bypass logic 1450: WB tag and early/bypass
    // wakeup identities ("Internal Pdst") against every stored PSrc.
    rs_cam #(.EARLY_SOURCES(8), .WB_EARLY_SOURCES(3), .EARLY_FAULT_FREE(1'b1), .NARROW_TAG_CAM(1'b1)) cam (
        .resident       (rs_entries),
        .wb_valid       (wb_valid),
        .wb_payload     (wb_payload),
        .early_valid    (early_sources_valid),
        .early_payload  (early_sources_payload),
        .wb_match_a,
        .wb_match_b,
        .wb_match_f,
        .early_match_a,
        .early_match_b,
        .early_match_f,
        .wb_early_match_a,
        .wb_early_match_b,
        .wb_early_match_f,
        .ld_early_match_a,
        .ld_early_match_b,
        .ld_early_match_f,
        .wb_early_lane_a,
        .wb_early_lane_b
    );

    // Fig. 14 ready bit generation 1430: CAM lines, row controls and
    // EU/MEM arbitration become per-interface entry ready vectors.
    rs_ready #(.NARROW_TAG_COMPARE(1'b1)) ready (
        .clk,
        .reset_n,
        .init_valid,
        .clear (rat_clear),
        .faulted,
        .halted,
        .recovery_active,
        .recovery_cutoff,
        .flags_state_busy,
        .flags_state_tag,
        .pe_mode,
        .serial_active,
        .serial_start_tag,
        .wb_p0_valid,
        .wb_p0_tag,
        .mem_slot_busy ((execution_valid[PORT_P2] && !execution_kill[PORT_P2]) ||
                        (!SHARED_AGU && execution_valid[PORT_P3] && !execution_kill[PORT_P3])),
        .seg_busy (seg_busy || (execution_valid[PORT_P2] && !execution_kill[PORT_P2] &&
                                is_agu_segment_op(execution_payload[PORT_P2].u.kind, execution_payload[PORT_P2].u.op))),
        .spec_microbr_inflight,
        .cache_maint_busy,
        .has_spec_microbr,
        .oldest_tag (rob_oldest_tag),
        .md_ready,
        .md_reserved,
        .p0_slot_md_busy (execution_valid[PORT_P0] && !execution_kill[PORT_P0] &&
                          (execution_payload[PORT_P0].u.kind == U_DIV)),
        .fp_div_ready,
        .p0_slot_fp_div_busy (execution_valid[PORT_P0] && !execution_kill[PORT_P0] &&
                              execution_payload[PORT_P0].u.kind == U_FP_PIPE &&
                              (execution_payload[PORT_P0].u.op inside {
                                  FP_PIPE_DIV, FP_PIPE_SQRT, FP_PIPE_REM})),
        .paired_store_ready,
        .paired_store_tag,
        .rs_entries,
        .wb_match_a,
        .wb_match_b,
        .wb_match_f,
        .early_match_a,
        .early_match_b,
        .early_match_f,
        .wb_early_match_a,
        .wb_early_match_b,
        .wb_early_match_f,
        .ld_early_match_a (RS_AGU_LD_BYPASS ? ld_early_match_a : '0),
        .ld_early_match_b (RS_AGU_LD_BYPASS ? ld_early_match_b : '0),
        .ld_early_match_f (RS_AGU_LD_BYPASS ? ld_early_match_f : '0),
        .rs_schedule_ready,
        .rs_schedule_ready_early,
        .rs_release,
        .p0_capture     (execution_capture[PORT_P0]),
        .rs_live (issue_live),
        .dispatch_valid,
        .dispatch_index,
        .ordered_issue,
        .rs_int0_available,
        .rs_int1_available,
        .rs_mem_available,
        .rs_sta_available,
        .rs_std_available,
        .rs_age_poll,
        .rs_eligible
    );

    // 21L: rows entering the buffer restart their scheduler age.
    for (genvar row = 0; row < NS; row++) begin : rs_admission
        assign rs_resident[row] = rs_entries[row].valid;
        always_comb begin
            rs_allocate[row] = 0;
            for (int lane = 0; lane < RENAME_LANES; lane++)
                rs_allocate[row] |= rs_insert_valid[lane] && rs_insert_index[lane] == $clog2(NS)'(row) && !rat_clear;
        end
    end

    // Fig. 14 micro-op scheduler 1440, stage 31L: one scheduler per
    // interface, scanning from its priority pointer (US5519864 Figs. 5-6).
    rs_scheduler #(
        .ENTRIES          (NS),
        .PORTS            (DISPATCH_PORTS),
        .GROUP_SIZE       ((SINGLE_ALU && SHARED_AGU) ? 2 : 1),
        .PORT_ACTIVE_MASK ({1'b1, !SHARED_AGU, 1'b1, !SINGLE_ALU, 1'b1}),
        .MAX_AGE          ((SINGLE_ALU && SHARED_AGU) ? 7 : 15),
        .RR_TIEBREAK      (!(SINGLE_ALU && SHARED_AGU))
    ) scheduler (
        .clk,
        .reset_n,
        .clear          (init_valid),
        .resident       (rs_resident),
        .allocate       (rs_allocate),
        .age_poll       (rs_age_poll),
        .eligible       (rs_eligible),
        .valid          (rs_selected_valid),
        .index          (rs_selected),
        .priority_start (rs_priority_pointer)
    );

    // -------------------------------------------------------------------------
    // Stage 32H — dispatch
    // -------------------------------------------------------------------------
    // Fig. 14 dispatch, stage 32H: held tokens read and bypass operands,
    // hand off to the execution units and deallocate the row.
    dispatch_read issue (
        .clk,
        .reset_n,
        .init_valid,
        .rat_clear,
        .faulted,
        .halted,
        .recovery_active,
        .recovery_cutoff,
        .rs_entries,
        .rs_dispatch_control,
        .rs_control_lane,
        .dispatch_control_lane,
        .preview_entries,
        .agu_a_data     (rs_agu_a_data),
        .agu_b_data     (rs_agu_b_data),
        .agu_a_ready    (rs_agu_a_ready),
        .agu_b_ready    (rs_agu_b_ready),
        .agu_f_ready    (rs_agu_f_ready),
        .agu_a_device   (rs_agu_a_device),
        .rs_release,
        .preview_index  (rs_preview_indices),
        .rs_resident,
        .rs_int0_available,
        .rs_int1_available,
        .rs_mem_available,
        .rs_sta_available,
        .rs_std_available,
        .rs_selected_valid,
        .rs_selected,
        .dispatch_valid,
        .dispatch_ready_out (dispatch_ready),
        .dispatch_index,
        .ordered_issue,
        .dispatch_tag,
        .dispatch_macro,
        .dispatch_live,
        .macro_dispatch_nextip,
        .macro_dispatch_predicted,
        .macro_dispatch_conditional,
        .macro_dispatch_streaming,
        .macro_dispatch_branch_type,
        .macro_dispatch_rsb_used    (branch_bit_dispatch_rsb_used),
        .macro_dispatch_train_ghr   (branch_bit_dispatch_train_ghr),
        .macro_dispatch_restore_ghr (branch_bit_dispatch_restore_ghr),
        .macro_dispatch_nlip        (branch_bit_dispatch_nlip),
        .branch_type_q,
        .branch_rsb_used_q,
        .branch_train_ghr_q,
        .branch_restore_ghr_q,
        .macro_dispatch_branch_target,
        .macro_dispatch_last_tag,
        .branch_nextip_q,
        .branch_nlip_q,
        .branch_prediction_q,
        .branch_conditional_q,
        .branch_streaming_q,
        .branch_static_target_q,
        .branch_last_tag_q,
        .execution_valid,
        .execution_kill,
        .execution_payload,
        .execution_consume,
        .lda_ready      (address_ready),
        .sta_ready      (sta_ready),
        .execution_capture,
        .execution_input,
        .drained        (issue_drained)
    );

    // 31L -> 32H: pre-register branch-port (P1, or P0 when SINGLE_ALU=1) macro_table slot
    // alongside dispatch_index and export next-cycle Stage-31L slot for macro_table sync BRAM reads.
    localparam int BR_PORT = SINGLE_ALU ? PORT_P0 : PORT_P1;
    assign dispatch_br_valid = dispatch_valid[BR_PORT];
    assign next_dispatch_macro_slot_p1 = (!reset_n || init_valid) ? 6'd0 :
        ((rs_selected_valid[BR_PORT] && dispatch_ready[BR_PORT]) ?
            rs_macro_slot[rs_selected[BR_PORT]] : dispatch_macro_slot_p1);
    always_ff @(posedge clk) begin : register_p1_macro_slot
        dispatch_macro_slot_p1 <= next_dispatch_macro_slot_p1;
    end

    // 31L -> 32H: register AGU WB bypass lane selects alongside dispatch_index[P2..P3]
    // so Stage-32 AGU operand bypass reads registered FFs instead of wb_payload.tag -> rs_cam -> 16:1 MUX.
    // Overwritten on every accepted P2/P3 dispatch, so late `rat_clear` need not drive these R pins.
    always_ff @(posedge clk) begin : agu_wb_sel_reg
        if (!reset_n || init_valid) begin
            agu_wb_sel_a_q <= '{default: '0};
            agu_wb_sel_b_q <= '{default: '0};
            agu_wb_sel_f_q <= 2'b00;
            agu_ld_bypass_a_q <= 2'b00;
            agu_ld_bypass_b_q <= 2'b00;
            agu_ld_bypass_f_q <= 2'b00;
        end else begin
            for (int k = 0; k < 2; k++) begin
                int p;
                logic [$clog2(NS)-1:0] sel;
                p = (k == 0) ? PORT_P2 : PORT_P3;
                sel = rs_selected[p];
                if (rs_selected_valid[p] && dispatch_ready[p]) begin
                    agu_wb_sel_a_q[k] <= (!rs_entries[sel].a.ready && !(|wb_match_a[sel])) ? wb_early_lane_a[sel] : '0;
                    agu_wb_sel_b_q[k] <= (!rs_entries[sel].b.ready && !(|wb_match_b[sel])) ? wb_early_lane_b[sel] : '0;
                    agu_wb_sel_f_q[k] <= (!rs_entries[sel].f.ready && !(|wb_match_f[sel])) ? wb_early_match_f[sel] : 1'b0;
                    agu_ld_bypass_a_q[k] <= (RS_AGU_LD_BYPASS && !rs_entries[sel].a.ready && !(|wb_match_a[sel]) && !(|wb_early_lane_a[sel])) ? ld_early_match_a[sel] : 1'b0;
                    agu_ld_bypass_b_q[k] <= (RS_AGU_LD_BYPASS && !rs_entries[sel].b.ready && !(|wb_match_b[sel]) && !(|wb_early_lane_b[sel])) ? ld_early_match_b[sel] : 1'b0;
                    agu_ld_bypass_f_q[k] <= (RS_AGU_LD_BYPASS && !rs_entries[sel].f.ready && !(|wb_match_f[sel]) && !wb_early_match_f[sel]) ? ld_early_match_f[sel] : 1'b0;
                end else begin
                    agu_wb_sel_a_q[k] <= '0;
                    agu_wb_sel_b_q[k] <= '0;
                    agu_wb_sel_f_q[k] <= 1'b0;
                    agu_ld_bypass_a_q[k] <= 1'b0;
                    agu_ld_bypass_b_q[k] <= 1'b0;
                    agu_ld_bypass_f_q[k] <= 1'b0;
                end
            end
        end
    end

`ifndef SYNTHESIS
    // 32H simulation check: pre-registered AGU WB/load bypass selects match live CAM on every captured AGU op.
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear && (WB_LANES >= 2)) begin
        for (int k = 0; k < (SHARED_AGU ? 1 : 2); k++) begin
            int p;
            logic [$clog2(NS)-1:0] idx;
            p = (k == 0) ? PORT_P2 : PORT_P3;
            idx = dispatch_index[p];
            if (execution_capture[p]) begin
                if (agu_ld_bypass_a_q[k])
                    assert (eu_bypass2_int_valid && buffer.src_tag_eq(rs_entries[idx].a.tag, eu_bypass2_int_tag))
                        else $fatal(1, "Pre-registered AGU A load-bypass missed live load payload");
                else
                    assert (agu_wb_sel_a_q[k] == (rs_entries[idx].a.ready ? '0 : wb_match_a[idx]))
                        else $fatal(1, "Pre-registered AGU A bypass select diverged from WB CAM");
                if (agu_ld_bypass_b_q[k])
                    assert (eu_bypass2_int_valid && buffer.src_tag_eq(rs_entries[idx].b.tag, eu_bypass2_int_tag))
                        else $fatal(1, "Pre-registered AGU B load-bypass missed live load payload");
                else
                    assert (agu_wb_sel_b_q[k] == (rs_entries[idx].b.ready ? '0 : wb_match_b[idx]))
                        else $fatal(1, "Pre-registered AGU B bypass select diverged from WB CAM");
                if (agu_ld_bypass_f_q[k])
                    assert (eu_bypass2_int_valid && buffer.src_tag_eq(rs_entries[idx].f.tag, eu_bypass2_int_tag))
                        else $fatal(1, "Pre-registered AGU F load-bypass missed live load payload");
                else
                    assert (agu_wb_sel_f_q[k] == (rs_entries[idx].f.ready ? 1'b0 : (|wb_match_f[idx])))
                        else $fatal(1, "Pre-registered AGU F bypass select diverged from WB CAM");
            end
        end
    end
`endif

`ifndef SYNTHESIS
    // 21L -> 22H simulation check. The 21L write carries names only, so a
    // ROB-named source whose producer broadcasts on its allocation edge must
    // be supplied by the next clock's 22H read: the ROB writes the result and
    // sets done on that same edge.
    logic [RENAME_LANES-1:0] edge_a_q, edge_b_q, edge_f_q;
    logic [63:0] edge_a_data_q[RENAME_LANES], edge_b_data_q[RENAME_LANES];
    always_ff @(posedge clk) begin
        for (int lane = 0; lane < RENAME_LANES; lane++) begin
            if (reset_n && !init_valid && !rat_clear) begin
                if (edge_a_q[lane])
                    assert (source_response[lane].a.ready && source_response[lane].a.data == edge_a_data_q[lane])
                        else $fatal(1, "Allocation-edge broadcast missed the 22H source read");
                if (edge_b_q[lane])
                    assert (source_response[lane].b.ready && source_response[lane].b.data == edge_b_data_q[lane])
                        else $fatal(1, "Allocation-edge broadcast missed the 22H source read");
                if (edge_f_q[lane])
                    assert (source_response[lane].f.ready)
                        else $fatal(1, "Allocation-edge flag broadcast missed the 22H source read");
            end
            edge_a_q[lane] <= 0;
            edge_b_q[lane] <= 0;
            edge_f_q[lane] <= 0;
            if (reset_n && !init_valid && !rat_clear && rs_insert_valid[lane])
                for (int wb = 0; wb < WB_LANES; wb++)
                    if (wb_valid[wb] && wb_payload[wb].fault == 0) begin
                        if (!rs_insert_sources[lane].a.imm && !rs_insert_sources[lane].a.name.rrf &&
                                rs_insert_sources[lane].a.name.address == wb_payload[wb].tag) begin
                            edge_a_q[lane] <= 1;
                            edge_a_data_q[lane] <= wb_payload[wb].data;
                        end
                        if (!rs_insert_sources[lane].b.imm && !rs_insert_sources[lane].b.name.rrf &&
                                rs_insert_sources[lane].b.name.address == wb_payload[wb].tag) begin
                            edge_b_q[lane] <= 1;
                            edge_b_data_q[lane] <= wb_payload[wb].data;
                        end
                        if (rs_insert_sources[lane].flags_in_rob &&
                                rs_insert_sources[lane].flags_tag == wb_payload[wb].tag)
                            edge_f_q[lane] <= 1;
                    end
        end
    end
`endif
endmodule
