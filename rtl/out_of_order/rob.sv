// ROB functional unit: speculative results, retirement, event/IP control and RRF.
// Shen & Lipasti §7.5.1; US5721855 Figs. 1, 16–17; US5627985 Figs. 4, 6.
// Authored whole-macro preflight preserves precise publication; 92 reads precede
// 93 writes. Successful preflight and first-result capture share stage 92;
// fault decisions are registered before stage-93 event handling.
//
// Organised as US5721855 Fig. 16. Signal map: result buffer 1610 →
// result_buffer (with macro_table for per-instruction context); "Write back
// data"/"Event info" → wb_broadcast/wb_payload; "ROB Sources" →
// source_response; retirement control logic 1620 → retirement_scan,
// retirement_data and retirement_control (retire_commit); "Retired data" →
// rrf_write*; "Retired macro instruction length" → retirement_context.length;
// IP calculation 1630 → ip_calculation (committed_ip, retirement_redirect_pc);
// event detection 1640 → event_detection with recovery and events ("RO Clear"
// → rat_clear, "Event signalling" → event_*); RRF 137 → committed_registers.
// Non-renamed state published at retirement → committed_state. Read the body
// in figure order: 1610, 1620, 1630, 1640, RRF.
module rob
    import z86_pkg::*;
#(
    parameter int ROB_READ_PORTS = 27,
    parameter int RP_DISPATCH = 6,
    parameter int RP_REDIRECT = 5,
    parameter logic [ROB_READ_PORTS-1:0] PORT_ACTIVE_MASK = '1
) (
    // Clock, reset and fixture initialization.
    input  logic        clk,
    input  logic        reset_n,
    input  logic        init_valid,
    input  logic [31:0] init_ip,
    input  logic [31:0] init_gpr[8],
    input  logic [31:0] init_flags,
    input  logic [31:0] init_cr0,

    // RAT/ALLOC-facing 21: accepted allocation, macro context and capacity.
    input  logic                    rob_restart,
    input  uop_tag_t                next_tag,
    input  logic [RENAME_LANES-1:0] rs_insert_valid,
    input  uop_tag_t                emitting_tag[RENAME_LANES],
    input  uop_tag_t                template_macro_tag[RENAME_LANES],
    input  retire_t                 rob_install_metadata[RENAME_LANES],
    input  logic [RENAME_LANES-1:0] decode_accept,
    input  logic [5:0]              template_macro_slot[RENAME_LANES],
    input  macro_descriptor_t       macro_reservation[RENAME_LANES],
    input  logic [31:0]             macro_prediction[RENAME_LANES],
    input  logic [4:0]              macro_close_count[RENAME_LANES],
    input  logic [RENAME_LANES-1:0] template_last,
    output logic [5:0]              rob_tail,
    output logic [5:0]              rob_used,
    output logic [5:0]              rob_bias,

    // RS-facing 22H: registered PSrc request and speculative/committed values.
    input  source_names_t           source_request[RENAME_LANES],
    output source_values_t          source_response[RENAME_LANES],

    // Dispatch/execution-facing 32/83: identity queries and accepted completions.
    input  uop_tag_t            rob_query_tag[ROB_READ_PORTS],
    output rob_owner_t          rob_query[ROB_READ_PORTS],
    output uop_tag_t            dispatch_macro_out[DISPATCH_PORTS],
    input  logic                dispatch_macro_use_slot,
    input  logic [5:0]          dispatch_macro_slot_p1,
    input  logic [5:0]          next_dispatch_macro_slot_p1 = 6'd0,
    input  uop_tag_t            md_owner_macro,
    output logic                rob_query_macro_match[ROB_READ_PORTS],
    output uop_tag_t            rob_oldest_macro_tag,
    output uop_tag_t            rob_oldest_tag,
    input  logic [WB_LANES-1:0] wb_broadcast,
    input  writeback_t          wb_payload[WB_LANES],
    output logic [WB_LANES-1:0] rob_wb_accepted,
    input  logic                sta_wb_valid = 1'b0,
    input  uop_tag_t            sta_wb_tag = '0,
    input  logic [7:0]          sta_wb_fault = '0,
    output logic                rob_sta_wb_accepted,
    input  logic                std_wb_valid = 1'b0,
    input  uop_tag_t            std_wb_tag = '0,
    input  logic [15:0]         std_wb_fp_flags = 16'd0,
    input  logic                std_wb_suppressed = 1'b0,
    output logic                rob_std_wb_accepted,
    output logic [COMPLETE_LANES-1:0] rob_older_load,
    output logic [COMPLETE_LANES-1:0] rob_older_divide,
    input  uop_tag_t            memory_macro_tag,
    output logic                rob_memory_fault,
    input  uop_tag_t            sta_macro_tag,
    output logic                rob_sta_fault,
    output logic                rob_oldest_fault_valid_d,
    output uop_tag_t            rob_oldest_fault_tag_d,
    output logic [31:0]         macro_dispatch_predicted,
    output logic                macro_dispatch_conditional,
    output logic                macro_dispatch_streaming,
    output logic [1:0]          macro_dispatch_branch_type,
    output logic [31:0]         macro_dispatch_branch_target,
    output uop_tag_t            macro_dispatch_last_tag,

    // Completion observation: instruction identity accompanies accepted WB.
    input  uop_tag_t                  macro_observation_tag[COMPLETE_LANES],
    output logic [COMPLETE_LANES-1:0] macro_observation_valid,
    output logic [31:0]               macro_observation_pc[COMPLETE_LANES],

    // RAT/MOB-facing 93: accepted retirement prefix and publication.
    output logic         rob_release,
    output logic [4:0]   rob_release_count,
    output uop_tag_t     retirement_release_tag,
    output uop_tag_t     retirement_release_macro,
    output uop_tag_t     retirement_publish_end_tag,
    output logic                    rrf_publish,
    output logic [RETIRE_LANES-1:0] rat_retire,
    output logic [RETIRE_LANES-1:0] rat_retire_flags,
    output logic [RETIRE_LANES-1:0] rat_retire_flags_raw,
    output uop_tag_t                rat_retire_tag[RETIRE_LANES],
    output logic [RETIRE_LANES-1:0] rrf_write,
    output logic [5:0]              rrf_destination[RETIRE_LANES],
    output logic         retirement_serial_release,
    output logic         retirement_flags_state_release,
    output logic         retirement_muldiv_release,

    // JEU/recovery-facing: speculative cutoff, precise clear and restart.
    input  logic        branch_redirect,
    input  uop_tag_t    redirect_tag,
    input  uop_tag_t    redirect_last_tag,
    input  logic [31:0] redirect_target,
    output logic        recovery_accept,
    output logic        recovery_active,
    output uop_tag_t    recovery_cutoff,
    output logic        rat_clear,
    output logic        retirement_redirect,
    output logic [31:0] retirement_redirect_pc,
    output logic        predictor_clear,

    // Segment/control-facing 93: prepared state and authorized publication.
    input  logic        segment_prepared,
    input  logic        segment_owned,
    input  uop_tag_t    segment_prepared_tag,
    input  uop_tag_t    segment_prepared_macro,
    input  logic        segment_code_changed,
    input  logic [31:0] segment_cs_base,
    input  logic [31:0] cs_base,
    input  logic        code32,
    input  logic        native_event_delivery,
    output control_protocol_t control_protocol,
    output logic        checkpoint_publish,
    output logic        checkpoint_publish_raw,
    output uop_tag_t    checkpoint_publish_tag,
    output logic        atomic_store_publish,
    output uop_tag_t    atomic_store_tag,
    output logic        sb_commit_range_raw,
    output logic        sb_commit_checkpoint_raw,
    output logic        segment_discard,
    output logic        segment_legacy_valid,
    output uop_tag_t    segment_legacy_tag,
    output uop_tag_t    segment_legacy_macro,
    input  logic        far_branch_valid,
    input  uop_tag_t    far_branch_tag,
    input  logic        cr0_write_valid,
    input  logic [31:0] cr0_write_data,
    output logic [31:0] cr0,
    output logic [31:0] active_cr0,
    output logic [31:0] rrf_flags,
    output logic        system_flags_written,

    // Debug registers, watchpoints and STA fault error sideband.
    input  logic [31:0] dr0,
    input  logic [31:0] dr1,
    input  logic [31:0] dr2,
    input  logic [31:0] dr3,
    input  logic [31:0] dr7,
    input  logic        debugctl_btf,
    input  logic        altdr6_bt_armed,
    input  logic        memory_wp_we,
    input  uop_tag_t    memory_wp_tag,
    input  logic [3:0]  memory_wp_hits,
    input  logic        sta_wp_we,
    input  uop_tag_t    sta_wp_tag,
    input  logic [3:0]  sta_wp_hits,
    input  logic        sta_err_we,
    input  uop_tag_t    sta_err_tag,
    input  logic [15:0] sta_err_code,
    input  logic [31:0] sta_err_cr2,
    output logic        d0_nonspec,
    output logic        d1_nonspec,
    output logic        rob_exec_idle,
    output logic        rob_any_fault,
    output uop_tag_t    rob_oldest_fault_tag,
    output logic        hw_db_we,
    output logic [15:0] hw_db_conditions,
    output logic        hw_cr2_we,
    output logic [31:0] hw_cr2_data,
    output logic        native_event_seed_out,

    // MS/event-facing 93: ordered checkpoint, event selection and drain.
    output logic        checkpoint,
    output logic        ms_checkpoint,
    output uop_tag_t    checkpoint_tag,
    output uop_tag_t    checkpoint_macro,
    output logic        checkpoint_valid,
    output logic        checkpoint_continue,
    output logic [5:0]  checkpoint_elements,
    output logic        retirement_pending,
    output logic        retirement_data_pending,
    input  logic        diagnostic_events,
    input  logic        single_step,
    input  logic [31:0] event_flags,
    output logic        fault_request,
    output logic        assist_request,
    output logic [4:0]  assist_length,
    output logic        replay_request,
    output logic        software_request,
    input  logic        intr,
    input  logic        nmi,
    input  logic        iret_begin,
    input  logic        event_drained,
    output logic        event_busy,
    output logic        event_flush,
    output logic        event_inject_valid,
    input  logic        event_inject_ready,
    output logic [7:0]  event_vector,
    output logic [31:0] event_saved_ip,
    output logic [4:0]  event_length,
    output logic        event_ack_valid,
    input  logic        event_ack_ready,
    input  logic        event_ack_response,
    input  logic [7:0]  event_ack_vector,
    output logic        triple_fault_reset,
    output logic        event_delivered,
    // Self-modifying-code clear control (US5721855 Fig. 4 / US5434987).
    input  logic        smc_flush = 1'b0,
    input  logic        smc_hold = 1'b0,
    input  logic        smc_busy = 1'b0,
    input  logic        smc_block_pair = 1'b0,
    input  logic        smc_force_single = 1'b0,
    input  logic        smc_done = 1'b0,
    output logic        smc_at_boundary,

    // Architectural state and retirement trace; private microcode state stays in RRF.
    output logic [31:0] committed_ip,
    output logic [31:0] gpr[8],
    output logic [7:0]  rrf_hi24_zero,
    output logic [7:0]  rrf_hi16_zero,
    output logic [3:0]  rrf_hi8_zero,
    output logic [31:0] rrf_working_gpr[8],
    output logic [31:0] eflags,
    output logic        halted,
    output logic        faulted,
    output logic [7:0]  fault_vector,
    output logic        retire_valid,
    output logic        retire_valid1,
    output logic        retire_valid2,
    output logic [31:0] retire_pc,
    output logic [31:0] retire_next,
    output logic [31:0] retire_pc1,
    output logic [31:0] retire_next1,
    output logic [31:0] retire_pc2,
    output logic [31:0] retire_next2,
    output logic [31:0] retired,
    output logic [31:0] uops_retired,
    output logic [31:0] prefix_gpr[8],
    output logic [31:0] prefix_flags,
    output logic [31:0] prefix1_gpr[8],
    output logic [31:0] prefix1_flags,

    // x87 fRAT/RfRAT retirement bridge, CRBUS/segment writes, and committed FP state.
    input  logic [2:0]  fp_rfrat[8] = '{3'd0, 3'd1, 3'd2, 3'd3, 3'd4, 3'd5, 3'd6, 3'd7},
    input  logic [7:0]  fp_arch_occ = 8'd0,
    input  logic [2:0]  fp_retire_rrf_slot[RETIRE_LANES] = '{default: 3'd0},
    input  logic [15:0] arch_cs_selector = 16'hf000,
    input  logic        fp_fcw_we = 1'b0,
    input  logic [15:0] fp_fcw_wdata = 16'd0,
    input  logic        fp_1ca_we = 1'b0,
    input  logic [10:0] fp_1ca_wdata = 11'd0,
    input  logic        fp_1cb_we = 1'b0,
    input  logic [31:0] fp_1cb_wdata = 32'd0,
    input  logic        fp_130_we = 1'b0,
    input  logic [31:0] fp_130_wdata = 32'd0,
    input  logic        fp_134_we = 1'b0,
    input  logic [31:0] fp_134_wdata = 32'd0,
    input  logic        seg_fcs_we = 1'b0,
    input  logic        seg_fds_we = 1'b0,
    input  logic        seg_fp_dbase_we = 1'b0,
    input  logic [15:0] seg_fp_sel_data = 16'd0,
    input  logic [31:0] seg_fp_dbase_data = 32'd0,
    input  logic        fp_dp_ld_we = 1'b0,
    input  uop_tag_t    fp_dp_ld_tag = '0,
    input  logic [31:0] fp_dp_ld_offset = 32'd0,
    input  logic [31:0] fp_dp_ld_linear = 32'd0,
    input  logic [15:0] fp_dp_ld_sel = 16'd0,
    input  logic        fp_dp_sta_we = 1'b0,
    input  uop_tag_t    fp_dp_sta_tag = '0,
    input  logic [31:0] fp_dp_sta_offset = 32'd0,
    input  logic [31:0] fp_dp_sta_linear = 32'd0,
    input  logic [15:0] fp_dp_sta_sel = 16'd0,
    output fp_retire_t              rat_retire_fp[RETIRE_LANES],
    output logic [RETIRE_LANES-1:0] rat_retire_suppressed,
    output logic [RETIRE_LANES-1:0] rat_retire_fp_dest_valid,
    output logic [2:0]              rat_retire_fp_dest_phys[RETIRE_LANES],
    output logic [3:0]              rat_retire_fcc_mask[RETIRE_LANES],
    output logic [2:0]              rat_retire_fsw_top[RETIRE_LANES],
    output logic        fp_publish_out,
    output logic        fp_discard_out,
    output logic [15:0] fp_fcw,
    output logic [15:0] fp_fsw,
    output logic [15:0] fp_ftw,
    output logic [15:0] fp_fcs,
    output logic [15:0] fp_fds,
    output logic [10:0] fp_fop,
    output logic [31:0] fp_fip,
    output logic [31:0] fp_fdp,
    output logic [31:0] fp_fdp_linear,
    output logic [31:0] fp_cfg_130,
    output logic [31:0] fp_data_base,
    output logic        fp_dp_invalid,
    output logic        ferr_n,
    output logic [15:0] arch_fcw,
    output logic [15:0] arch_fsw,
    output logic [15:0] arch_ftw,
    output logic [31:0] arch_fip,
    output logic [15:0] arch_fcs,
    output logic [10:0] arch_fop,
    output logic [31:0] arch_fdp,
    output logic [15:0] arch_fds
);
    logic [5:0] rob_head;
    logic [5:0] source_a_address[RENAME_LANES];
    logic [5:0] source_b_address[RENAME_LANES];
    logic [63:0] rrf_a[RENAME_LANES];
    logic [63:0] rrf_b[RENAME_LANES];
    fp_hi22_t rrf_a_fp[RENAME_LANES];
    fp_hi22_t rrf_b_fp[RENAME_LANES];
    logic [1:0] fp_slot_class[8];
    local_flags_t rrf_local_flags[RENAME_LANES];
    count_packet_t rrf_count_packet[RENAME_LANES];
    logic [15:0] retirement_window_done;
    logic [15:0] retirement_window_has_fault;
    logic [7:0] retirement_window_fault[16];
    logic [3:0] retirement_fault0_offset;
    logic [7:0] retirement_fault0, retirement_fault1, retirement_fault2;
    uop_tag_t retirement_query_tag;
    logic retirement_stream_valid;
    logic retirement_eom;
    logic [2:0] retirement_stream_valid_vec, retirement_stream_eom_vec, retirement_stream_exclusive_vec;
    logic [2:0] retirement_stream_fl3_vec;
    uop_tag_t retirement_data_tag0;
    rob_entry_t rob_commit_entry0;
    uop_tag_t retirement_data_tag1;
    rob_entry_t rob_commit_entry1;
    uop_tag_t retirement_data_tag2;
    rob_entry_t rob_commit_entry2;
    macro_descriptor_t macro_oldest;
    macro_descriptor_t retirement_query_macro;
    uop_tag_t retirement_query_tag1, retirement_query_tag2;
    logic [5:0] retirement_query_slot, retirement_query_slot1, retirement_query_slot2;
    macro_descriptor_t retirement_query_macro1, retirement_query_macro2;
    // 93: registered scanner head; never the same-clock read preview.
    logic retirement_queued_valid;
    macro_descriptor_t retirement_queued_macro;
    uop_tag_t retirement_queued_tag;
    logic [4:0] retirement_queued_count;
    logic retirement_queued_eom;
    logic [7:0] retirement_queued_fault;
    logic [3:0] retirement_queued_fault_offset;
    logic retirement_queued1_valid;
    macro_descriptor_t retirement_queued1_macro;
    uop_tag_t retirement_queued1_tag;
    logic [4:0] retirement_queued1_count;
    logic retirement_queued1_eom;
    logic [7:0] retirement_queued1_fault;
    uop_tag_t commit_query_tag0;
    // 92: checked read offers, including successful fall-through.
    logic retirement_candidate_valid;
    macro_descriptor_t retirement_candidate_macro;
    uop_tag_t retirement_candidate_tag;
    logic [4:0] retirement_candidate_count;
    logic retirement_candidate_eom;
    logic [7:0] retirement_candidate_fault;
    logic retirement_candidate1_valid;
    macro_descriptor_t retirement_candidate1_macro;
    uop_tag_t retirement_candidate1_tag;
    logic [4:0] retirement_candidate1_count;
    logic retirement_candidate1_eom;
    logic [7:0] retirement_candidate1_fault;
    logic retirement_candidate2_valid;
    macro_descriptor_t retirement_candidate2_macro;
    uop_tag_t retirement_candidate2_tag;
    logic [4:0] retirement_candidate2_count;
    logic retirement_candidate2_eom;
    logic [7:0] retirement_candidate2_fault;
    logic retirement_candidate3_valid;
    macro_descriptor_t retirement_candidate3_macro;
    uop_tag_t retirement_candidate3_tag;
    logic [4:0] retirement_candidate3_count;
    logic retirement_candidate3_eom;
    logic [7:0] retirement_candidate3_fault;
    logic retirement_candidate4_valid;
    macro_descriptor_t retirement_candidate4_macro;
    uop_tag_t retirement_candidate4_tag;
    logic [4:0] retirement_candidate4_count;
    logic retirement_candidate4_eom;
    logic [7:0] retirement_candidate4_fault;
    logic retirement_start;
    logic [2:0] retirement_start_cand_idx;
    logic retirement_start_ready;
    logic retirement_fault_ready;
    logic retirement_walk_active;
    uop_tag_t retirement_walk_next_tag;
    logic [5:0] retirement_walk_next_slot;
    logic [5:0] commit_payload_slot0, commit_payload_slot1, commit_payload_slot2;
    logic [5:0] retirement_queued_slot0, retirement_queued_slot1, retirement_queued_slot2;
    logic [5:0] retirement_next_queued_slot0, retirement_next_queued_slot1, retirement_next_queued_slot2;
    logic [2:0] retirement_queued_stream;
    logic [5:0] retirement_fault_slot, retirement_walk_slot;
    logic [5:0] retirement_cand0_slot, retirement_cand1_slot, retirement_cand2_slot;
    logic [5:0] retirement_base_slot, retirement_commit_slot0, retirement_commit_slot1, retirement_commit_slot2;
    logic [5:0] retirement_start_slot;
    uop_tag_t retirement_start_tag;
    uop_tag_t retirement_start_macro;
    logic [4:0] retirement_start_count;
    logic retirement_data_read0;
    logic retirement_data_read1;
    logic retirement_data_read2;
    logic [2:0] retirement_data_valid;
    logic [2:0] retirement_data_ready;
    retirement_payload_t commit_payload0, commit_payload1, commit_payload2;
    logic retirement_prefetch_valid;
    logic [1:0] retirement_prefetch_count;
    uop_tag_t retirement_prefetch_tag;
    uop_tag_t retirement_prefetch_macro, retirement_prefetch1_macro;
    logic restore_repeat_flags;
    logic [31:0] repeat_flags;
    logic event_running;
    logic event_software;
    logic event_hold;
    logic debug_trap;
    logic [7:0] requested_vector;
    logic [4:0] software_length;
    logic interrupt_shadow;
    logic debug_shadow;
    logic retirement_pair, retirement_triple, retirement_macro0_ends_at_lane1;
    logic [63:0] rrf_write_data[RETIRE_LANES];
    fp_hi22_t rrf_write_fp_hi[RETIRE_LANES];
    extraction_t rrf_write_lane[RETIRE_LANES];
    local_flags_t rrf_write_local_flags[RETIRE_LANES];
    count_packet_t rrf_write_count_packet[RETIRE_LANES];
    logic [RETIRE_LANES-1:0] rrf_flags_write;
    logic [31:0] rrf_flags_mask[RETIRE_LANES];
    logic [31:0] rrf_flags_data[RETIRE_LANES];
    logic rrf_publish_older, rrf_publish_older1;
    logic publish_prefix;
    logic fl3_checkpoint, checkpoint_continue_next, retirement_context_eom;
    logic [1:0] fl3_lane;
    uop_tag_t fl3_tag;
    logic [31:0] rrf_current_ecx;
    logic rrf_tmp2_zf, rrf_next_tf;
    logic event_fault_delivery, native_event_seed;
    logic macro_target_write;
    logic [4:0] commit_index;
    logic [4:0] commit_left;
    logic [31:0] recovery_target;
    // Stage-93 edge qualifiers and context shared by the Fig. 16 owners.
    macro_descriptor_t retirement_context;
    retirement_payload_t retirement_last_payload;
    logic retirement_accept0, retirement_accept1, retirement_accept2;
    logic retirement_same_macro1, retirement_same_macro2;
    logic retirement_accept_edge, retirement_publish_edge;
    logic retirement_context_start, retirement_finish_ready, retirement_pair_ok, retirement_triple_ok;
    logic retirement_branch_in_macro, retirement_younger_recovery, retirement_branch_in_younger;
    logic retirement_younger2_recovery, retirement_branch_in_younger2;
    logic retirement_software_marker, retirement_stop, retirement_enabled, fault_event;
    logic retirement_tf_active, retirement_fe_sync_pending;
    logic debug_shadow_requested, debug_shadow_result;
    logic inst_bp_fault, rep_in_progress, taking_debug, event_entry_btf, df_escalated;
    logic task_commit_edge, post_e7_edge, sig_e7_retired;
    logic [31:0] post_e7_eip, fault_checkpoint_ip, dr_arr[4];
    logic [31:0] sta_fault_cr2_q, active_fault_cr2;
    logic [15:0] debug_trap_conditions, sta_fault_error_q, captured_fault_error_q, active_fault_error;
    logic        sta_fault_valid_q, event_has_error, rb_memory_nonspec, rb_sta_nonspec;
    uop_tag_t    sta_fault_tag_q;
    logic [3:0]  fetch_inst_bp_hits, enabled_wp_mask;
    logic [3:0]  wp_hits_q[NR];
    logic [5:0]  retire_wp_slot0, retire_wp_slot1, retire_wp_slot2;

    assign native_event_seed_out = native_event_seed;
    assign dr_arr[0] = dr0;
    assign dr_arr[1] = dr1;
    assign dr_arr[2] = dr2;
    assign dr_arr[3] = dr3;
    assign enabled_wp_mask = {|dr7[7:6], |dr7[5:4], |dr7[3:2], |dr7[1:0]};

    logic [31:0] bp_offset_q[4];
    logic [3:0]  bp_enabled_q;
    logic [3:0]  fetch_inst_bp_hits_q;
    // 93: precompute CS-relative breakpoint offsets (`DRx - cs_base`) and register
    // `fetch_inst_bp_hits_q` from parallel comparisons against `committed_ip`,
    // `retirement_redirect_pc`, and `fault_checkpoint_ip` so Stage-93 `inst_bp_fault ->
    // retirement_redirect -> stream_clear` starts with 0 CARRY8 levels (Cone 10).
    logic [31:0] next_bp_offset[4];
    logic [3:0]  next_bp_enabled, bp_hit_cur, bp_hit_next, bp_hit_fchk, bp_hit_init;
    always_comb begin : precompute_next_inst_bp
        for (int idx = 0; idx < 4; idx++) begin
            next_bp_offset[idx]  = dr_arr[idx] - cs_base;
            next_bp_enabled[idx] = (dr7[2*idx +: 2] != 2'b00) && (dr7[16 + 4*idx +: 4] == 4'b0000);
            bp_hit_cur[idx]      = next_bp_enabled[idx] && (committed_ip == next_bp_offset[idx]);
            bp_hit_next[idx]     = next_bp_enabled[idx] && (retirement_redirect_pc == next_bp_offset[idx]);
            bp_hit_fchk[idx]     = next_bp_enabled[idx] && (fault_checkpoint_ip == next_bp_offset[idx]);
            bp_hit_init[idx]     = next_bp_enabled[idx] && (init_ip == next_bp_offset[idx]);
        end
    end
    always_ff @(posedge clk) begin : latch_inst_bp_hits
        if (!reset_n) begin
            bp_offset_q          <= '{default: 32'd0};
            bp_enabled_q         <= 4'd0;
            fetch_inst_bp_hits_q <= 4'd0;
        end else begin
            for (int idx = 0; idx < 4; idx++) begin
                bp_offset_q[idx]  <= next_bp_offset[idx];
                bp_enabled_q[idx] <= next_bp_enabled[idx];
            end
            if (init_valid)
                fetch_inst_bp_hits_q <= bp_hit_init;
            else if (retirement_publish_edge)
                fetch_inst_bp_hits_q <= bp_hit_next;
            else if (fault_event && (control_protocol.task_committed || control_protocol.post_e7_committed ||
                                     post_e7_edge || task_commit_edge))
                fetch_inst_bp_hits_q <= bp_hit_fchk;
            else
                fetch_inst_bp_hits_q <= bp_hit_cur;
        end
    end
    assign fetch_inst_bp_hits = fetch_inst_bp_hits_q;
`ifndef SYNTHESIS
    // Simulation check: registered `fetch_inst_bp_hits_q` agrees with combinational `cs_base + committed_ip == DRx`.
    always_ff @(posedge clk) if (reset_n && !init_valid && inst_bp_fault) begin
        for (int idx = 0; idx < 4; idx++) begin
            logic ref_hit;
            ref_hit = (dr7[2*idx +: 2] != 2'b00) && (dr7[16 + 4*idx +: 4] == 4'b0000) &&
                ((cs_base + committed_ip) == dr_arr[idx]);
            assert (fetch_inst_bp_hits[idx] == ref_hit)
                else $fatal(1, "Registered CS-relative instruction breakpoint diverged from linear CS:EIP");
        end
    end
`endif

    // 41 -> 42: 1-cycle pipeline registers on AGU/MOB watchpoint & STA-fault sidebands
    // (consumed only at Stage-93 retirement, >= 3 cycles after Stage 41; severs 64 failing
    // `agu/address_generation -> rob/wp_hits_q` families, WNS -1.898 ns / 26 lvls).
    logic                      mem_wp_we_q, sta_wp_we_q, sta_err_we_q;
    (* extract_reset = "no" *) uop_tag_t    mem_wp_tag_q, sta_wp_tag_q, sta_err_tag_q;
    (* extract_reset = "no" *) logic [3:0]  mem_wp_hits_q, sta_wp_hits_q;
    (* extract_reset = "no" *) logic [15:0] sta_err_code_q;
    (* extract_reset = "no" *) logic [31:0] sta_err_cr2_q;

    // 21 install, 42 AGU watchpoint/STA-fault capture, 93 clear: per-ROB-slot watchpoint hits and oldest STA fault info.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || rat_clear || rob_restart) begin
            wp_hits_q <= '{default: '0};
            sta_fault_valid_q <= 1'b0;
            sta_fault_tag_q <= '0;
            sta_fault_error_q <= 16'd0;
            sta_fault_cr2_q <= 32'd0;
            mem_wp_we_q  <= 1'b0;
            sta_wp_we_q  <= 1'b0;
            sta_err_we_q <= 1'b0;
        end else begin
            logic sta_fault_live, mem_wp_live, sta_wp_live, sta_err_live;
            sta_fault_live = sta_fault_valid_q && (!recovery_active || sta_fault_tag_q <= recovery_cutoff);
            mem_wp_live    = mem_wp_we_q  && (!recovery_active || mem_wp_tag_q  <= recovery_cutoff);
            sta_wp_live    = sta_wp_we_q  && (!recovery_active || sta_wp_tag_q  <= recovery_cutoff);
            sta_err_live   = sta_err_we_q && (!recovery_active || sta_err_tag_q <= recovery_cutoff);

            mem_wp_we_q  <= memory_wp_we && (memory_wp_hits != 4'd0);
            sta_wp_we_q  <= sta_wp_we    && (sta_wp_hits    != 4'd0);
            sta_err_we_q <= sta_err_we;
            if (memory_wp_we) begin
                mem_wp_tag_q  <= memory_wp_tag;
                mem_wp_hits_q <= memory_wp_hits;
            end
            if (sta_wp_we) begin
                sta_wp_tag_q  <= sta_wp_tag;
                sta_wp_hits_q <= sta_wp_hits;
            end
            if (sta_err_we) begin
                sta_err_tag_q  <= sta_err_tag;
                sta_err_code_q <= sta_err_code;
                sta_err_cr2_q  <= sta_err_cr2;
            end

            for (int lane = 0; lane < RENAME_LANES; lane++) begin
                if (rs_insert_valid[lane]) begin
                    wp_hits_q[ROB_IDX_BITS'(rob_add_wrap(rob_tail, 6'(lane)))] <= 4'd0;
                end
            end
            if (mem_wp_live) begin
                wp_hits_q[ROB_IDX_BITS'(rob_slot(mem_wp_tag_q, rob_bias))] <=
                    wp_hits_q[ROB_IDX_BITS'(rob_slot(mem_wp_tag_q, rob_bias))] | mem_wp_hits_q;
            end
            if (sta_wp_live) begin
                wp_hits_q[ROB_IDX_BITS'(rob_slot(sta_wp_tag_q, rob_bias))] <=
                    wp_hits_q[ROB_IDX_BITS'(rob_slot(sta_wp_tag_q, rob_bias))] | sta_wp_hits_q;
            end
            if (sta_err_live && (!sta_fault_live || sta_err_tag_q < sta_fault_tag_q)) begin
                sta_fault_valid_q <= 1'b1;
                sta_fault_tag_q <= sta_err_tag_q;
                sta_fault_error_q <= sta_err_code_q;
                sta_fault_cr2_q <= sta_err_cr2_q;
            end else if (sta_fault_valid_q && !sta_fault_live) begin
                sta_fault_valid_q <= 1'b0;
            end
        end
    end
    assign retire_wp_slot0 = commit_payload_slot0;
    assign retire_wp_slot1 = commit_payload_slot1;
    assign retire_wp_slot2 = commit_payload_slot2;

    // 93: select 16-bit architectural error code and 32-bit CR2 for faulting ROB entry.
    always_comb begin : select_fault_error
        uop_tag_t fault_tag;
        fault_tag = retirement_queued_tag + uop_tag_t'(retirement_queued_fault_offset);
        active_fault_error = 16'd0;
        active_fault_cr2   = 32'd0;
        if (inst_bp_fault) begin
            active_fault_error = 16'd0;
        end else if (sta_fault_valid_q && sta_fault_tag_q == fault_tag &&
                     rob_commit_entry0.u.kind == U_STA) begin
            active_fault_error = sta_fault_error_q;
            active_fault_cr2   = sta_fault_cr2_q;
        end else if ((rob_commit_entry0.u.kind inside {U_SEG, U_LD, U_EA}) ||
                     (rob_commit_entry0.u.kind == U_CHECK_ADDR && rob_commit_entry0.u.op != 5'd1) ||
                     (rob_commit_entry0.u.kind == U_SYSTEM && rob_commit_entry0.u.op == SYSTEM_SIGEVENT) ||
                     (rob_commit_entry0.u.kind == U_BAD && rob_commit_entry0.u.op[4])) begin
            active_fault_error = rob_commit_entry0.data[15:0];
            active_fault_cr2   = rob_commit_entry0.data[63:32];
        end
    end
    // 93: latch fault error code on fault_event; #DF escalation forces error code 0.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid)
            captured_fault_error_q <= 16'd0;
        else if (fault_event)
            captured_fault_error_q <= active_fault_error;
    end
`ifndef SYNTHESIS
    // Simulation check: a faulting U_STA must always have its matching error/CR2 retained in sta_fault_*_q.
    always_ff @(posedge clk) if (reset_n && !init_valid && fault_event && !inst_bp_fault &&
                                 rob_commit_entry0.u.kind == U_STA) begin
        uop_tag_t expected_sta_tag;
        expected_sta_tag = retirement_queued_tag + uop_tag_t'(retirement_queued_fault_offset);
        assert (sta_fault_valid_q && sta_fault_tag_q == expected_sta_tag)
            else $fatal(1, "ROB U_STA fault missing matching sta_fault tag (valid=%0d latched=%0d expected=%0d fault=%0d)",
                        sta_fault_valid_q, sta_fault_tag_q, expected_sta_tag, retirement_queued_fault);
    end
`endif
    assign event_has_error = event_fault_delivery &&
        (event_vector inside {8'd8, 8'd10, 8'd11, 8'd12, 8'd13, 8'd14, 8'd17});
    assign hw_db_we = (inst_bp_fault && fault_request) || taking_debug;
    assign hw_db_conditions = inst_bp_fault ? {12'd0, fetch_inst_bp_hits} : debug_trap_conditions;
    assign hw_cr2_we = fault_event && !inst_bp_fault && (retirement_queued_fault == FAULT_PF);
    assign hw_cr2_data = active_fault_cr2;
    logic        macro_mid_retire;
    wire event_flush_eff = event_flush || smc_flush;
    wire event_hold_eff  = event_hold  || smc_hold;
    assign smc_at_boundary = !event_busy && !macro_mid_retire &&
        !control_protocol.task_committed && !control_protocol.post_e7_committed;
    assign d0_nonspec = rb_memory_nonspec && !event_hold_eff && !event_flush_eff && !recovery_active && !faulted && !halted;
    assign d1_nonspec = rb_sta_nonspec && !event_hold_eff && !event_flush_eff && !recovery_active && !faulted && !halted;

    // 93: MS feedback identifies the accepted checkpoint, without its RRF data.
    assign ms_checkpoint = checkpoint && !fl3_checkpoint;
    assign checkpoint_tag = fl3_checkpoint ? fl3_tag : commit_payload0.tag;
    assign checkpoint_macro = commit_payload0.macrotag;
    // 93: when retirement_data is idle at a fault boundary, reuse commit_tag0 to
    // read the faulting uop's uip from result_buffer without an extra LUTRAM port.
    assign commit_query_tag0 =
        (retirement_fault_ready && retirement_queued_valid && retirement_queued_fault != 0) ?
        (retirement_queued_tag + uop_tag_t'(retirement_queued_fault_offset)) :
        retirement_data_tag0;
    // 92: reuse registered ROB slots from retire_scan/retire_data directly instead of
    // recomputing 5x 16-bit modulo-40 `rob_slot()` dividers.
    logic fault_want;
    assign retirement_fault_slot = rob_add_wrap(retirement_queued_slot0, {2'd0, retirement_queued_fault_offset});
    assign retirement_walk_slot  = retirement_walk_next_slot;
    assign retirement_cand0_slot = retirement_queued_slot0;
    assign retirement_cand1_slot = retirement_queued_slot1;
    assign retirement_cand2_slot = retirement_queued_slot2;
    assign retirement_start_slot =
        (retirement_start_cand_idx == 3'd2 ? retirement_cand2_slot :
         retirement_start_cand_idx == 3'd1 ? retirement_cand1_slot : retirement_cand0_slot);
    assign retirement_base_slot  = retirement_walk_active ? retirement_walk_slot : retirement_start_slot;
    assign fault_want            = retirement_fault_ready && retirement_queued_valid && (retirement_queued_fault != 8'd0);
    assign retirement_commit_slot0 = fault_want ? retirement_fault_slot : retirement_base_slot;
    assign retirement_commit_slot1 = rob_add_wrap(retirement_base_slot, 6'd1);
    assign retirement_commit_slot2 = rob_add_wrap(retirement_base_slot, 6'd2);

    // -------------------------------------------------------------------------
    // Fig. 16 result buffer 1610 and per-instruction context
    // -------------------------------------------------------------------------
    // 21 install, 22 source reads, 83 completion and 91/93 release.
    uop_tag_t dispatch_macro_query_tag[DISPATCH_PORTS];
    for (genvar dp = 0; dp < DISPATCH_PORTS; dp++) begin : pack_dispatch_macro_tags
        assign dispatch_macro_query_tag[dp] = rob_query_tag[RP_DISPATCH + dp];
    end
    result_buffer #(
        .LANES             (RENAME_LANES),
        .READ_PORTS        (ROB_READ_PORTS),
        .SOURCE_LANES      (RENAME_LANES),
        .WB_LANE1_33BIT    (WB_LANES == 3),
        .ANY_OLDER_FAULT   (1'b1),
        .PORT_ACTIVE_MASK  (PORT_ACTIVE_MASK)
    ) result_buffer (
        .clk,
        .reset_n              (reset_n && !init_valid),
        .clear                (rat_clear),
        .restart_identity     (rob_restart),
        .reserve_valid        (|rs_insert_valid),
        .reserve_count        (5'($countones(rs_insert_valid))),
        .reserve_tag          (next_tag),
        .install_valid        (rs_insert_valid),
        .install_tag          (emitting_tag),
        .install_macro        (template_macro_tag),
        .install_metadata     (rob_install_metadata),
        .release_valid        (rob_release),
        .release_count        (rob_release_count),
        .head                 (rob_head),
        .tail                 (rob_tail),
        .used                 (rob_used),
        .tag_bias             (rob_bias),
        .source_request,
        .source_response,
        .rrf_a_address        (source_a_address),
        .rrf_b_address        (source_b_address),
        .rrf_a,
        .rrf_b,
        .rrf_a_fp,
        .rrf_b_fp,
        .rrf_flags,
        .rrf_local_flags,
        .rrf_count_packet,
        .query_tag            (rob_query_tag),
        .query                (rob_query),
        .query_macro_tag      (md_owner_macro),
        .query_macro_match    (rob_query_macro_match),
        .dispatch_macro_tag   (dispatch_macro_query_tag),
        .dispatch_macro_out   (dispatch_macro_out),
        .retirement_done      (retirement_window_done),
        .retirement_has_fault (retirement_window_has_fault),
        .retirement_fault     (retirement_window_fault),
        .retirement_fault0_offset (retirement_fault0_offset),
        .retirement_fault0    (retirement_fault0),
        .retirement_fault1    (retirement_fault1),
        .retirement_fault2    (retirement_fault2),
        .oldest_macro_tag     (rob_oldest_macro_tag),
        .oldest_tag           (rob_oldest_tag),
        .retirement_tag       (retirement_query_tag),
        .retirement_stream_valid,
        .retirement_eom,
        .retirement_stream_valid_vec,
        .retirement_stream_eom_vec,
        .retirement_stream_exclusive_vec,
        .retirement_stream_fl3_vec,
        .retirement_base      (retirement_query_slot),
        .commit_tag0          (commit_query_tag0),
        .commit_entry0        (rob_commit_entry0),
        .commit_tag1          (retirement_data_tag1),
        .commit_entry1        (rob_commit_entry1),
        .commit_tag2          (retirement_data_tag2),
        .commit_entry2        (rob_commit_entry2),
        .commit_use_slots     (1'b1),
        .commit_slot0_in      (retirement_commit_slot0),
        .commit_slot1_in      (retirement_commit_slot1),
        .commit_slot2_in      (retirement_commit_slot2),
        .wb_valid             (wb_broadcast),
        .wb_payload,
        .wb_accepted          (rob_wb_accepted),
        .sta_wb_valid,
        .sta_wb_tag,
        .sta_wb_fault,
        .sta_wb_accepted      (rob_sta_wb_accepted),
        .std_wb_valid,
        .std_wb_tag,
        .std_wb_fp_flags,
        .std_wb_suppressed,
        .std_wb_accepted      (rob_std_wb_accepted),
        .memory_macro_tag     (memory_macro_tag),
        .memory_req_tag       (memory_wp_tag),
        .memory_macro_fault   (rob_memory_fault),
        .memory_nonspec       (rb_memory_nonspec),
        .sta_macro_tag        (sta_macro_tag),
        .sta_req_tag          (sta_wp_tag),
        .sta_macro_fault      (rob_sta_fault),
        .sta_nonspec          (rb_sta_nonspec),
        .exec_idle            (rob_exec_idle),
        .any_fault_out        (rob_any_fault),
        .oldest_fault_tag_out (rob_oldest_fault_tag),
        .oldest_fault_valid_next (rob_oldest_fault_valid_d),
        .oldest_fault_tag_next   (rob_oldest_fault_tag_d),
        .older_pending_load   (rob_older_load),
        .older_pending_divide (rob_older_divide)
    );
    // 21 context installation; 32 dispatch (P1 JEU) and 91 scan / 92-93 retirement lookup.
    // Merge fast local control bits from retire_scan (`queue_cmacro` + `queue_tag`/`stream_tag`)
    // with slow data payload fields from macro_table LUTRAM so Stage-93 critical paths never
    // traverse `queue_slot -> macro_table.ctrl_q[32]`.
    uop_tag_t   macro_stream_tag;
    macro_descriptor_t scan_queued_ctrl0, scan_queued_ctrl1, scan_cand2_ctrl;
    macro_descriptor_t mt_queued_pay0, mt_queued_pay1, mt_cand2_pay;

    function automatic macro_descriptor_t merge_queued_macro(
        input macro_descriptor_t pay,
        input macro_descriptor_t ctrl,
        input uop_tag_t          st_tag
    );
        macro_descriptor_t m;
        m             = pay;
        m.valid       = ctrl.valid;
        m.closed      = ctrl.closed;
        m.streaming   = ctrl.streaming;
        m.serial      = ctrl.serial;
        m.flags_state = ctrl.flags_state;
        m.count       = ctrl.count;
        m.tag         = ctrl.streaming ? st_tag : ctrl.tag;
        return m;
    endfunction

    assign retirement_queued_macro     = merge_queued_macro(mt_queued_pay0, scan_queued_ctrl0, macro_stream_tag);
    assign retirement_queued1_macro    = merge_queued_macro(mt_queued_pay1, scan_queued_ctrl1, macro_stream_tag);
    assign retirement_candidate_macro  = retirement_queued_macro;
    assign retirement_candidate1_macro = retirement_queued1_macro;
    assign retirement_candidate2_macro = merge_queued_macro(mt_cand2_pay, scan_cand2_ctrl, macro_stream_tag);

    macro_table #(
        .LANES(RENAME_LANES),
        .USE_SCAN_PORTS(1'b1),
        .SYNC_BRAM(1'b1)
    ) macro_table (
        .clk,
        .reset_n            (reset_n && !init_valid),
        .clear              (rat_clear),
        .bias               (rob_bias),
        .reserve_valid      (decode_accept),
        .reserve_index      (template_macro_slot),
        .reserve_payload    (macro_reservation),
        .reserve_prediction (macro_prediction),
        .close_valid        (rs_insert_valid & template_last),
        .close_index        (template_macro_slot),
        .close_tag          (template_macro_tag),
        .close_count        (macro_close_count),
        .release_valid      (rrf_publish),
        .release_index      (rob_head),
        .release_tag        (retirement_release_macro),
        .release_valid1     (rrf_publish && retirement_pair),
        .release_index1     (retirement_queued_slot0),
        .release_tag1       (retirement_queued_macro.tag),
        .release_valid2     (rrf_publish && retirement_triple),
        .release_index2     (retirement_queued_slot1),
        .release_tag2       (retirement_queued1_macro.tag),
        .head_index         (rob_head),
        .head_tag           (rob_oldest_tag),
        .oldest             (macro_oldest),
        .retirement_tag     (retirement_queued_tag),
        .retirement_macro   (mt_queued_pay0),
        .retirement_tag1    (retirement_queued1_tag),
        .retirement_macro1  (mt_queued_pay1),
        .retirement_tag2    (retirement_candidate2_tag),
        .retirement_macro2  (mt_cand2_pay),
        .retirement_use_slots(1'b1),
        .retirement_slot    (retirement_queued_slot0),
        .retirement_slot1   (retirement_queued_slot1),
        .retirement_slot2   (retirement_queued_slot2),
        .next_retirement_slot (retirement_next_queued_slot0),
        .next_retirement_slot1(retirement_next_queued_slot1),
        .next_retirement_slot2(retirement_next_queued_slot2),
        .retirement_stream  (retirement_queued_stream),
        .scan_tag           (retirement_query_tag),
        .scan_tag1          (retirement_query_tag1),
        .scan_tag2          (retirement_query_tag2),
        .scan_slot          (retirement_query_slot),
        .scan_slot1         (retirement_query_slot1),
        .scan_slot2         (retirement_query_slot2),
        .scan_owns          (retirement_stream_valid_vec),
        .scan_macro         (retirement_query_macro),
        .scan_macro1        (retirement_query_macro1),
        .scan_macro2        (retirement_query_macro2),
        .stream_tag         (macro_stream_tag),
        .dispatch_tag       (dispatch_macro_out[SINGLE_ALU ? PORT_P0 : PORT_P1]),
        .dispatch_use_slot  (dispatch_macro_use_slot),
        .dispatch_slot      (dispatch_macro_slot_p1),
        .next_dispatch_slot (next_dispatch_macro_slot_p1),
        .dispatch_predicted      (macro_dispatch_predicted),
        .dispatch_conditional    (macro_dispatch_conditional),
        .dispatch_streaming      (macro_dispatch_streaming),
        .dispatch_branch_type    (macro_dispatch_branch_type),
        .dispatch_branch_target  (macro_dispatch_branch_target),
        .dispatch_last_tag       (macro_dispatch_last_tag),
        .observation_tag    (macro_observation_tag),
        .observation_valid  (macro_observation_valid),
        .observation_pc     (macro_observation_pc)
    );
`ifndef SYNTHESIS
    // Simulation check: pre-registered Stage-31L->32H dispatch_macro_slot_p1 matches
    // rob_slot(dispatch_macro_out[BR_PORT], rob_bias) for every live bounded branch-port dispatch.
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear &&
                                 dispatch_macro_use_slot &&
                                 rob_query[RP_DISPATCH + (SINGLE_ALU ? PORT_P0 : PORT_P1)].valid) begin
        logic [5:0] ref_dslot;
        uop_tag_t br_dmacro;
        br_dmacro = dispatch_macro_out[SINGLE_ALU ? PORT_P0 : PORT_P1];
        ref_dslot = rob_slot(br_dmacro, rob_bias);
        if (macro_table.ctrl_q[ref_dslot[ROB_IDX_BITS-1:0]].valid &&
            macro_table.sim_tag_q[ref_dslot[ROB_IDX_BITS-1:0]] == br_dmacro) begin
            assert (dispatch_macro_slot_p1 == ref_dslot)
                else $fatal(1, "ROB dispatch_macro_slot_p1 %0d diverged from rob_slot(%h)=%0d",
                            dispatch_macro_slot_p1, br_dmacro, ref_dslot);
        end
    end
`endif
    // -------------------------------------------------------------------------
    // Fig. 16 retirement control logic 1620, stages 91/92
    // -------------------------------------------------------------------------
    // 91/92: parallel lookup of the adjacent retirement row (C7 §7.5.1.1,
    // US5721855 Fig. 17c). The scanner accepts this context only when both
    // macros are single-uop. A count-dependent successor address serialized
    // two macro-table reads without enabling any additional legal pairing.
    logic [5:0] retirement_restart_slot;
    assign retirement_restart_slot = rob_restart ? rob_tail : rob_slot(next_tag, rob_bias);
    assign retirement_query_tag1 = retirement_query_tag + uop_tag_t'(1);
    assign retirement_query_tag2 = retirement_query_tag + uop_tag_t'(2);
`ifndef SYNTHESIS
    // Simulation-only check: pre-registered Stage-91 `retirement_query_slot*` matches `rob_slot`,
    // and compact 1-bit `has_fault` + indexed LUTRAM fault codes match full `retirement_window_fault`.
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear && !rob_restart) begin
        assert (retirement_query_slot  == rob_slot(retirement_query_tag,  rob_bias) &&
                retirement_query_slot1 == rob_slot(retirement_query_tag1, rob_bias) &&
                retirement_query_slot2 == rob_slot(retirement_query_tag2, rob_bias))
            else $fatal(1, "Pre-registered retirement_query_slot diverged from rob_slot");
        for (int i = 0; i < 16; i++)
            if (retirement_window_done[i])
                assert (retirement_window_has_fault[i] == (retirement_window_fault[i] != 8'd0))
                    else $fatal(1, "Compact retirement_window_has_fault diverged from full fault");
        if (retirement_window_done[retirement_fault0_offset])
            assert (retirement_fault0 == retirement_window_fault[retirement_fault0_offset])
                else $fatal(1, "Indexed fault0 code diverged from full fault");
        if (RETIRE_LANES >= 2 && retirement_window_done[1])
            assert (retirement_fault1 == retirement_window_fault[1])
                else $fatal(1, "Indexed fault1 code diverged from full fault");
        if (RETIRE_LANES >= 3 && retirement_window_done[2])
            assert (retirement_fault2 == retirement_window_fault[2])
                else $fatal(1, "Indexed fault2 code diverged from full fault");
    end
`endif
    retire_scan #(
        .USE_COMPACT_FAULT(1'b1),
        .STORE_FULL_MACRO(1'b0)
    ) retirement_scan (
        .clk,
        .reset_n             (reset_n && !init_valid),
        .clear               (rat_clear),
        .restart_identity    (rob_restart),
        .restart_tag         (next_tag),
        .restart_slot        (retirement_restart_slot),
        .stop                (faulted || halted),
        .query_tag           (retirement_query_tag),
        .query_slot          (retirement_query_slot),
        .query_slot1         (retirement_query_slot1),
        .query_slot2         (retirement_query_slot2),
        .query_macro         (retirement_query_macro),
        .query_macro1        (retirement_query_macro1),
        .query_macro2        (retirement_query_macro2),
        .stream_valid        (retirement_stream_valid),
        .stream_eom          (retirement_eom),
        .stream_vec_enable   (1'b1),
        .stream_valid_vec    (retirement_stream_valid_vec),
        .stream_eom_vec      (retirement_stream_eom_vec),
        .stream_exclusive_vec(retirement_stream_exclusive_vec),
        .stream_fl3_vec      (retirement_stream_fl3_vec),
        .uop_done            (retirement_window_done),
        .uop_has_fault       (retirement_window_has_fault),
        .uop_fault           (retirement_window_fault),
        .fault0_offset       (retirement_fault0_offset),
        .uop_fault0          (retirement_fault0),
        .uop_fault1          (retirement_fault1),
        .uop_fault2          (retirement_fault2),
        .pending             (retirement_pending),
        .queued_slot0        (retirement_queued_slot0),
        .queued_slot1        (retirement_queued_slot1),
        .queued_slot2        (retirement_queued_slot2),
        .next_queued_slot0   (retirement_next_queued_slot0),
        .next_queued_slot1   (retirement_next_queued_slot1),
        .next_queued_slot2   (retirement_next_queued_slot2),
        .queued_stream       (retirement_queued_stream),
        .queued_valid        (retirement_queued_valid),
        .queued_macro        (scan_queued_ctrl0),
        .queued_tag          (retirement_queued_tag),
        .queued_count        (retirement_queued_count),
        .queued_eom          (retirement_queued_eom),
        .queued_fault        (retirement_queued_fault),
        .queued_fault_offset (retirement_queued_fault_offset),
        .queued1_valid       (retirement_queued1_valid),
        .queued1_macro       (scan_queued_ctrl1),
        .queued1_tag         (retirement_queued1_tag),
        .queued1_count       (retirement_queued1_count),
        .queued1_eom         (retirement_queued1_eom),
        .queued1_fault       (retirement_queued1_fault),
        .candidate_valid     (retirement_candidate_valid),
        .candidate_ready     (retirement_start || retirement_pair),
        .candidate1_ready    ((retirement_start && retirement_pair) || retirement_triple),
        .candidate2_ready    (retirement_start && retirement_triple),
        .candidate_macro     (),
        .candidate_tag       (retirement_candidate_tag),
        .candidate_count     (retirement_candidate_count),
        .candidate_eom       (retirement_candidate_eom),
        .candidate_fault     (retirement_candidate_fault),
        .candidate1_valid    (retirement_candidate1_valid),
        .candidate1_macro    (),
        .candidate1_tag      (retirement_candidate1_tag),
        .candidate1_count    (retirement_candidate1_count),
        .candidate1_eom      (retirement_candidate1_eom),
        .candidate1_fault    (retirement_candidate1_fault),
        .candidate2_valid    (retirement_candidate2_valid),
        .candidate2_macro    (scan_cand2_ctrl),
        .candidate2_tag      (retirement_candidate2_tag),
        .candidate2_count    (retirement_candidate2_count),
        .candidate2_eom      (retirement_candidate2_eom),
        .candidate2_fault    (retirement_candidate2_fault),
        .candidate3_valid    (retirement_candidate3_valid),
        .candidate3_macro    (retirement_candidate3_macro),
        .candidate3_tag      (retirement_candidate3_tag),
        .candidate3_count    (retirement_candidate3_count),
        .candidate3_eom      (retirement_candidate3_eom),
        .candidate3_fault    (retirement_candidate3_fault),
        .candidate4_valid    (retirement_candidate4_valid),
        .candidate4_macro    (retirement_candidate4_macro),
        .candidate4_tag      (retirement_candidate4_tag),
        .candidate4_count    (retirement_candidate4_count),
        .candidate4_eom      (retirement_candidate4_eom),
        .candidate4_fault    (retirement_candidate4_fault)
    );
    // 92: hold ordered result payloads until stage 93 accepts them.
    retire_data retirement_data (
        .clk,
        .reset_n,
        .clear          (init_valid || rat_clear),
        .start_valid    (retirement_start),
        .start_ready    (retirement_start_ready),
        .fault_ready    (retirement_fault_ready),
        .start_tag      (retirement_start_tag),
        .start_slot     (retirement_start_slot),
        .start_macro    (retirement_start_macro),
        .start_count    (retirement_start_count),
        .read_tag0      (retirement_data_tag0),
        .read_tag1      (retirement_data_tag1),
        .read_tag2      (retirement_data_tag2),
        .read_enable0   (retirement_data_read0),
        .read_enable1   (retirement_data_read1),
        .read_enable2   (retirement_data_read2),
        .read_entry0    (rob_commit_entry0),
        .read_entry1    (rob_commit_entry1),
        .read_entry2    (rob_commit_entry2),
        .payload_valid  (retirement_data_valid),
        .payload_ready  (retirement_data_ready),
        .payload0       (commit_payload0),
        .payload1       (commit_payload1),
        .payload2       (commit_payload2),
        .payload_slot0  (commit_payload_slot0),
        .payload_slot1  (commit_payload_slot1),
        .payload_slot2  (commit_payload_slot2),
        .prefetch_valid (retirement_prefetch_valid),
        .prefetch_count (retirement_prefetch_count),
        .prefetch_tag   (retirement_prefetch_tag),
        .prefetch_macro (retirement_prefetch_macro),
        .prefetch1_macro(retirement_prefetch1_macro),
        .walk_active    (retirement_walk_active),
        .walk_next_tag  (retirement_walk_next_tag),
        .walk_next_slot (retirement_walk_next_slot),
        .pending        (retirement_data_pending)
    );
`ifndef SYNTHESIS
    // Simulation-only proof: registered Stage-92/93 ROB slots match `rob_slot()`.
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear && !rob_restart) begin
        if (retirement_walk_active)
            assert (retirement_walk_slot == rob_slot(retirement_walk_next_tag, rob_bias))
                else $fatal(1, "retire_data walk_next_slot diverged from rob_slot");
        if (retirement_candidate_valid)
            assert (retirement_cand0_slot == rob_slot(retirement_candidate_tag, rob_bias))
                else $fatal(1, "retire_scan cand0 slot diverged from rob_slot");
        if (retirement_candidate1_valid)
            assert (retirement_cand1_slot == rob_slot(retirement_candidate1_tag, rob_bias))
                else $fatal(1, "retire_scan cand1 slot diverged from rob_slot");
        if (retirement_candidate2_valid)
            assert (retirement_cand2_slot == rob_slot(retirement_candidate2_tag, rob_bias))
                else $fatal(1, "retire_scan cand2 slot diverged from rob_slot");
        if (retirement_queued_valid && retirement_queued_fault != 0)
            assert (retirement_fault_slot == rob_slot(retirement_queued_tag + uop_tag_t'(retirement_queued_fault_offset), rob_bias))
                else $fatal(1, "retirement_fault_slot diverged from rob_slot");
        if (retirement_data_valid[0])
            assert (commit_payload_slot0 == rob_slot(commit_payload0.tag, rob_bias))
                else $fatal(1, "commit_payload_slot0 diverged from rob_slot");
        if (retirement_data_valid[1])
            assert (commit_payload_slot1 == rob_slot(commit_payload1.tag, rob_bias))
                else $fatal(1, "commit_payload_slot1 diverged from rob_slot");
        if (retirement_data_valid[2])
            assert (commit_payload_slot2 == rob_slot(commit_payload2.tag, rob_bias))
                else $fatal(1, "commit_payload_slot2 diverged from rob_slot");
        for (int lane = 0; lane < RENAME_LANES; lane++)
            if (rs_insert_valid[lane])
                assert (rob_add_wrap(rob_tail, 6'(lane)) == rob_slot(emitting_tag[lane], rob_bias))
                    else $fatal(1, "wp_hits_q rob_tail+lane diverged from rob_slot");
    end
`endif
    // -------------------------------------------------------------------------
    // Fig. 16 retirement control logic 1620, stage 93 commit
    // -------------------------------------------------------------------------
    retire_commit retirement_control (
        .clk,
        .reset_n,
        .init_valid,
        .single_step,
        .tf_active            (retirement_tf_active),
        .fe_sync_pending      (retirement_fe_sync_pending),
        .smc_block_pair,
        .smc_force_single,
        .wp_active            (dr7[7:0] != 8'd0),
        .inst_bp_fault,
        .retirement_enabled,
        .event_flush          (event_flush_eff),
        .event_hold           (event_hold_eff),
        .fault_event(fault_event),
        .software_request(software_request),
        .assist_request(assist_request),
        .replay_request(replay_request),
        .clear                (rat_clear),
        .halted,
        .faulted,
        .oldest               (macro_oldest),
        .oldest_tag           (rob_oldest_tag),
        .queued_valid         (retirement_queued_valid),
        .queued_macro         (retirement_queued_macro),
        .queued_tag           (retirement_queued_tag),
        .queued_count         (retirement_queued_count),
        .queued_eom           (retirement_queued_eom),
        .queued_fault         (retirement_queued_fault),
        .queued1_valid        (retirement_queued1_valid),
        .queued1_macro        (retirement_queued1_macro),
        .queued1_tag          (retirement_queued1_tag),
        .queued1_count        (retirement_queued1_count),
        .queued1_eom          (retirement_queued1_eom),
        .queued1_fault        (retirement_queued1_fault),
        .candidate_valid      (retirement_candidate_valid),
        .candidate_macro      (retirement_candidate_macro),
        .candidate_tag        (retirement_candidate_tag),
        .candidate_count      (retirement_candidate_count),
        .candidate_eom        (retirement_candidate_eom),
        .candidate_fault      (retirement_candidate_fault),
        .candidate1_valid     (retirement_candidate1_valid),
        .candidate1_macro     (retirement_candidate1_macro),
        .candidate1_tag       (retirement_candidate1_tag),
        .candidate1_count     (retirement_candidate1_count),
        .candidate1_eom       (retirement_candidate1_eom),
        .candidate1_fault     (retirement_candidate1_fault),
        .candidate2_valid     (retirement_candidate2_valid),
        .candidate2_macro     (retirement_candidate2_macro),
        .candidate2_tag       (retirement_candidate2_tag),
        .candidate2_count     (retirement_candidate2_count),
        .candidate2_eom       (retirement_candidate2_eom),
        .candidate2_fault     (retirement_candidate2_fault),
        .candidate3_valid     (retirement_candidate3_valid),
        .candidate3_macro     (retirement_candidate3_macro),
        .candidate3_tag       (retirement_candidate3_tag),
        .candidate3_count     (retirement_candidate3_count),
        .candidate3_eom       (retirement_candidate3_eom),
        .candidate3_fault     (retirement_candidate3_fault),
        .candidate4_valid     (retirement_candidate4_valid),
        .candidate4_macro     (retirement_candidate4_macro),
        .candidate4_tag       (retirement_candidate4_tag),
        .candidate4_count     (retirement_candidate4_count),
        .candidate4_eom       (retirement_candidate4_eom),
        .candidate4_fault     (retirement_candidate4_fault),
        .start_ready          (retirement_start_ready),
        .start_valid          (retirement_start),
        .start_cand_idx       (retirement_start_cand_idx),
        .start_tag            (retirement_start_tag),
        .start_macro_tag      (retirement_start_macro),
        .start_count          (retirement_start_count),
        .payload_valid        (retirement_data_valid),
        .payload_ready        (retirement_data_ready),
        .payload0             (commit_payload0),
        .payload1             (commit_payload1),
        .payload2             (commit_payload2),
        .recovery_active,
        .recovery_cutoff,
        .serial_release       (retirement_serial_release),
        .flags_state_release  (retirement_flags_state_release),
        .muldiv_release       (retirement_muldiv_release),
        .release_valid        (rob_release),
        .release_tag          (retirement_release_tag),
        .release_macro        (retirement_release_macro),
        .publish_end_tag      (retirement_publish_end_tag),
        .release_count        (rob_release_count),
        .pair_macro           (retirement_pair),
        .triple_macro         (retirement_triple),
        .macro0_ends_at_lane1 (retirement_macro0_ends_at_lane1),
        .prefetch_valid       (retirement_prefetch_valid),
        .prefetch_count       (retirement_prefetch_count),
        .prefetch_tag         (retirement_prefetch_tag),
        .prefetch_macro       (retirement_prefetch_macro),
        .prefetch1_macro      (retirement_prefetch1_macro),
        .rat_retire,
        .rat_retire_flags,
        .rat_retire_flags_raw,
        .rat_retire_tag,
        .rrf_write,
        .rrf_destination,
        .rrf_write_data,
        .rrf_write_fp_hi,
        .rrf_write_lane,
        .rrf_write_local_flags,
        .rrf_write_count_packet,
        .rrf_flags_write,
        .rrf_flags_mask,
        .rrf_flags_data,
        .event_flags,
        .current_ecx          (rrf_current_ecx),
        .tmp2_zf              (rrf_tmp2_zf),
        .publish              (rrf_publish),
        .publish_older        (rrf_publish_older),
        .publish_older1       (rrf_publish_older1),
        .target_write         (macro_target_write),
        .checkpoint,
        .checkpoint_raw       (sb_commit_checkpoint_raw),
        .fl3_checkpoint,
        .fl3_lane,
        .fl3_tag,
        .checkpoint_continue_next,
        .checkpoint_valid,
        .checkpoint_continue,
        .checkpoint_elements,
        .eom_out              (retirement_context_eom),
        .commit_index,
        .commit_left,
        .uops_retired,
        .context_macro        (retirement_context),
        .accept0              (retirement_accept0),
        .accept1              (retirement_accept1),
        .accept2              (retirement_accept2),
        .same_macro1_out      (retirement_same_macro1),
        .same_macro2_out      (retirement_same_macro2),
        .retire_accept        (retirement_accept_edge),
        .retire_publish       (retirement_publish_edge),
        .context_start        (retirement_context_start),
        .finish_ready         (retirement_finish_ready),
        .pair_ok              (retirement_pair_ok),
        .triple_ok            (retirement_triple_ok),
        .branch_in_macro      (retirement_branch_in_macro),
        .younger_has_recovery (retirement_younger_recovery),
        .branch_in_younger    (retirement_branch_in_younger),
        .younger2_has_recovery(retirement_younger2_recovery),
        .branch_in_younger2   (retirement_branch_in_younger2),
        .software_marker      (retirement_software_marker),
        .stop_retired         (retirement_stop),
        .rep_in_progress,
        .macro_mid_retire,
        .last_payload         (retirement_last_payload)
    );

    // -------------------------------------------------------------------------
    // Fig. 16 IP calculation 1630
    // -------------------------------------------------------------------------
    ip_calculation ip_calculation (
        .clk,
        .reset_n,
        .init_valid,
        .init_ip,
        .context_macro       (retirement_context),
        .queued_macro        (retirement_queued_macro),
        .queued1_macro       (retirement_queued1_macro),
        .payload0            (commit_payload0),
        .payload1            (commit_payload1),
        .payload2            (commit_payload2),
        .last_payload        (retirement_last_payload),
        .accept0             (retirement_accept0),
        .pair_macro          (retirement_pair),
        .triple_macro        (retirement_triple),
        .macro0_ends_at_lane1(retirement_macro0_ends_at_lane1),
        .target_write        (macro_target_write),
        .retire_accept       (retirement_accept_edge),
        .retire_publish      (retirement_publish_edge),
        .context_start       (retirement_context_start),
        .event_running,
        .event_software,
        .fault_event,
        .post_commit_active  (control_protocol.task_committed || control_protocol.post_e7_committed),
        .task_commit_edge,
        .incoming_task_eip   (control_protocol.incoming_task_eip),
        .post_e7_edge,
        .post_e7_eip,
        .committed_ip,
        .fault_checkpoint_ip,
        .next_ip             (retirement_redirect_pc),
        .retire_valid,
        .retire_valid1,
        .retire_valid2,
        .retire_pc,
        .retire_next,
        .retire_pc1,
        .retire_next1,
        .retire_pc2,
        .retire_next2,
        .retired
    );

    // -------------------------------------------------------------------------
    // Fig. 16 event detection 1640 (decisions; recovery and events below)
    // -------------------------------------------------------------------------
    event_detection event_detection (
        .clk,
        .reset_n,
        .init_valid,
        .diagnostic_events,
        .single_step,
        .architectural_flags  (eflags),
        .next_tf              (rrf_next_tf),
        .event_running,
        .event_software,
        .event_hold           (event_hold_eff),
        .event_flush          (event_flush_eff),
        .taking_debug         (taking_debug),
        .commit_left,
        .queued_valid         (retirement_queued_valid),
        .queued_macro         (retirement_queued_macro),
        .queued_tag           (retirement_queued_tag),
        .queued_count         (retirement_queued_count),
        .queued_fault         (retirement_queued_fault),
        .fault_ready          (retirement_fault_ready),
        .oldest               (macro_oldest),
        .oldest_tag           (rob_oldest_tag),
        .oldest_macro_tag     (rob_oldest_macro_tag),
        .context_macro        (retirement_context),
        .payload0             (commit_payload0),
        .payload1             (commit_payload1),
        .payload2             (commit_payload2),
        .accept1              (retirement_accept1),
        .accept2              (retirement_accept2),
        .same_macro1          (retirement_same_macro1),
        .same_macro2          (retirement_same_macro2),
        .software_marker      (retirement_software_marker),
        .stop_retired         (retirement_stop),
        .checkpoint,
        .checkpoint_continue_in(checkpoint_continue_next),
        .eom                  (retirement_context_eom),
        .finish_ready         (retirement_finish_ready),
        .pair_ok              (retirement_pair_ok),
        .pair_macro           (retirement_pair),
        .triple_ok            (retirement_triple_ok),
        .triple_macro         (retirement_triple),
        .branch_in_macro      (retirement_branch_in_macro),
        .younger_has_recovery (retirement_younger_recovery),
        .branch_in_younger    (retirement_branch_in_younger),
        .younger2_has_recovery(retirement_younger2_recovery),
        .branch_in_younger2   (retirement_branch_in_younger2),
        .publish              (rrf_publish),
        .retire_accept        (retirement_accept_edge),
        .retire_publish       (retirement_publish_edge),
        .context_start        (retirement_context_start),
        .debug_shadow,
        .debug_shadow_requested,
        .debug_shadow_result,
        .debugctl_btf,
        .altdr6_bt_armed,
        .event_entry_btf,
        .rep_in_progress,
        .sig_e7_retired,
        .post_commit_active   (control_protocol.task_committed || control_protocol.post_e7_committed),
        .fetch_inst_bp_hits,
        .enabled_wp_mask,
        .retire_wp_hits0      (wp_hits_q[retire_wp_slot0[ROB_IDX_BITS-1:0]]),
        .retire_wp_hits1      (wp_hits_q[retire_wp_slot1[ROB_IDX_BITS-1:0]]),
        .retire_wp_hits2      (wp_hits_q[retire_wp_slot2[ROB_IDX_BITS-1:0]]),
        .retirement_enabled,
        .inst_bp_fault,
        .fault_event,
        .fault_request(fault_request),
        .assist_request(assist_request),
        .replay_request(replay_request),
        .software_request(software_request),
        .requested_vector,
        .software_length,
        .assist_length,
        .clear                (rat_clear),
        .redirect             (retirement_redirect),
        .segment_discard,
        .restore_repeat_flags,
        .repeat_flags,
        .publish_prefix,
        .halted,
        .faulted,
        .fault_vector,
        .debug_trap,
        .debug_trap_conditions,
        .tf_active            (retirement_tf_active),
        .fe_sync_pending      (retirement_fe_sync_pending)
    );

    assign native_event_seed = native_event_delivery && event_inject_valid && event_inject_ready &&
        !((event_vector inside {FAULT_ASSIST, FAULT_DESC_ASSIST, FAULT_FP_ASSIST}) && event_length != 5'd0);

    // -------------------------------------------------------------------------
    // Committed non-renamed state (CR0, shadows, BTB invalidation, segments)
    // -------------------------------------------------------------------------
    committed_state committed_state (
        .clk,
        .reset_n,
        .init_valid,
        .init_cr0,
        .payload0       (commit_payload0),
        .payload1       (commit_payload1),
        .payload2       (commit_payload2),
        .last_payload   (retirement_last_payload),
        .context_macro  (retirement_context),
        .accept0        (retirement_accept0),
        .accept1        (retirement_accept1),
        .accept2        (retirement_accept2),
        .same_macro1    (retirement_same_macro1),
        .same_macro2    (retirement_same_macro2),
        .pair_macro     (retirement_pair),
        .retire_accept  (retirement_accept_edge),
        .retire_publish (retirement_publish_edge),
        .context_start  (retirement_context_start),
        .discard        (segment_discard && !publish_prefix && !assist_request),
        .native_event_seed,
        .native_event_saved_ip (event_saved_ip),
        .committed_ip,
        .segment_cs_base,
        .segment_prepared,
        .segment_owned,
        .segment_prepared_tag,
        .segment_prepared_macro,
        .segment_code_changed,
        .far_branch_valid,
        .far_branch_tag,
        .cr0_write_valid,
        .cr0_write_data,
        .cr0,
        .active_cr0,
        .interrupt_shadow,
        .debug_shadow,
        .debug_shadow_requested,
        .debug_shadow_result,
        .btb_clear      (predictor_clear),
        .segment_legacy_valid,
        .segment_legacy_tag,
        .segment_legacy_macro,
        .checkpoint_publish,
        .checkpoint_publish_raw,
        .checkpoint_publish_tag,
        .atomic_store_publish,
        .atomic_store_tag,
        .task_commit_edge,
        .post_e7_edge,
        .post_e7_eip,
        .sig_e7_retired,
        .control_protocol
    );
    assign sb_commit_range_raw = retirement_finish_ready && retirement_context_eom;

    // -------------------------------------------------------------------------
    // Committed x87 FP state (FCW, FSW, E33 FTW, FIP/FCS/FOP/FDP/FDS, FERR#)
    // -------------------------------------------------------------------------
    logic [63:0] fp_retire_data[RETIRE_LANES];
    logic [31:0] fp_retire_flags[RETIRE_LANES];
    logic [RETIRE_LANES-1:0] fp_retire_is_fp_uop;
    logic [RETIRE_LANES-1:0] fp_retire_suppressed;
    logic [31:0] fp_retire_dp_offset[RETIRE_LANES];
    logic [31:0] fp_retire_dp_linear[RETIRE_LANES];
    logic [15:0] fp_retire_dp_sel[RETIRE_LANES];
    logic [31:0] fp_retire_macro_pc[RETIRE_LANES];
    logic [10:0] fp_retire_macro_fop11[RETIRE_LANES];
    logic [3:0]  fp_fcc_live;
    logic [RETIRE_LANES-1:0] rrf_write_eff;
    logic        fp_set_dp_valid;
    logic [31:0] fp_set_dp_linear;
    retirement_payload_t commit_payload_arr[3];
    logic [5:0]          commit_payload_slot_arr[3];
    logic [31:0]         fp_macro_pc_arr[3];
    logic [10:0]         fp_macro_fop11_arr[3];
    assign commit_payload_arr[0]      = commit_payload0;
    assign commit_payload_arr[1]      = commit_payload1;
    assign commit_payload_arr[2]      = commit_payload2;
    assign commit_payload_slot_arr[0] = commit_payload_slot0;
    assign commit_payload_slot_arr[1] = commit_payload_slot1;
    assign commit_payload_slot_arr[2] = commit_payload_slot2;
    assign fp_macro_pc_arr[0]         = retirement_context.pc;
    assign fp_macro_pc_arr[1]         = retirement_same_macro1 ? retirement_context.pc : retirement_queued_macro.pc;
    assign fp_macro_pc_arr[2]         = retirement_same_macro2 ? retirement_context.pc :
        (retirement_triple ? retirement_queued1_macro.pc : retirement_queued_macro.pc);
    assign fp_macro_fop11_arr[0]      = retirement_context.fop11;
    assign fp_macro_fop11_arr[1]      = retirement_same_macro1 ? retirement_context.fop11 : retirement_queued_macro.fop11;
    assign fp_macro_fop11_arr[2]      = retirement_same_macro2 ? retirement_context.fop11 :
        (retirement_triple ? retirement_queued1_macro.fop11 : retirement_queued_macro.fop11);

    // 33->93: distributed LUTRAM sideband for out-of-order x87 FDP/FDS capture.
    // Under SHARED_AGU=1, `fp_dp_ld_we` and `fp_dp_sta_we` share the single AGU output port.
    (* ram_style = "distributed" *) logic [79:0] fp_dp_ld_bank [0:NR-1];
    (* ram_style = "distributed" *) logic [79:0] fp_dp_sta_bank [0:NR-1];
    logic [NR-1:0] fp_dp_from_sta_q;
    logic [ROB_IDX_BITS-1:0] fp_dp_ld_slot, fp_dp_sta_slot;
    assign fp_dp_ld_slot  = ROB_IDX_BITS'(rob_slot(fp_dp_ld_tag, rob_bias));
    assign fp_dp_sta_slot = ROB_IDX_BITS'(rob_slot(fp_dp_sta_tag, rob_bias));

    always_ff @(posedge clk) begin : fp_dp_bank_write
        if (!reset_n || init_valid) begin
            fp_dp_from_sta_q <= '0;
        end else if (SHARED_AGU) begin
            if (fp_dp_ld_we || fp_dp_sta_we)
                fp_dp_ld_bank[fp_dp_ld_slot] <= {fp_dp_ld_sel, fp_dp_ld_linear, fp_dp_ld_offset};
        end else begin
            if (fp_dp_ld_we) begin
                fp_dp_ld_bank[fp_dp_ld_slot]   <= {fp_dp_ld_sel, fp_dp_ld_linear, fp_dp_ld_offset};
                fp_dp_from_sta_q[fp_dp_ld_slot] <= 1'b0;
            end
            if (fp_dp_sta_we) begin
                fp_dp_sta_bank[fp_dp_sta_slot]   <= {fp_dp_sta_sel, fp_dp_sta_linear, fp_dp_sta_offset};
                fp_dp_from_sta_q[fp_dp_sta_slot] <= 1'b1;
            end
        end
    end

    assign fp_publish_out = rrf_publish || publish_prefix;
    assign fp_discard_out = segment_discard && !publish_prefix && !assist_request;

    // 93: single-read-port FP data-pointer lookup for the youngest retiring `env_mem` lane.
    logic [ROB_IDX_BITS-1:0] fp_dp_ret_slot;
    logic [79:0]             fp_dp_ret_rec;
    always_comb begin : fp_dp_ret_slot_sel
        fp_dp_ret_slot = commit_payload_slot0[ROB_IDX_BITS-1:0];
        for (int r = 1; r < RETIRE_LANES; r++) begin
            if (rat_retire[r] && rat_retire_fp[r].env_mem)
                fp_dp_ret_slot = commit_payload_slot_arr[r][ROB_IDX_BITS-1:0];
        end
    end
    assign fp_dp_ret_rec = (!SHARED_AGU && fp_dp_from_sta_q[fp_dp_ret_slot]) ?
        fp_dp_sta_bank[fp_dp_ret_slot] : fp_dp_ld_bank[fp_dp_ret_slot];

    for (genvar r = 0; r < RETIRE_LANES; r++) begin : fp_retire_map
        assign rat_retire_fp[r]            = commit_payload_arr[r].u.fp;
        assign fp_retire_data[r]           = commit_payload_arr[r].data;
        assign fp_retire_flags[r]          = commit_payload_arr[r].flags;
        assign fp_retire_is_fp_uop[r]      = (commit_payload_arr[r].u.kind inside {U_FP, U_FP_PIPE}) ||
            (commit_payload_arr[r].u.kind == U_LD && (commit_payload_arr[r].u.op inside {LD_FP_REAL32, LD_FP_REAL64})) ||
            (commit_payload_arr[r].u.kind == U_STD && commit_payload_arr[r].u.op[4]);
        assign fp_retire_suppressed[r]     = fp_retire_is_fp_uop[r] && commit_payload_arr[r].suppressed;
        assign fp_retire_macro_pc[r]       = fp_macro_pc_arr[r];
        assign fp_retire_macro_fop11[r]    = fp_macro_fop11_arr[r];
        assign fp_retire_dp_offset[r]      = fp_dp_ret_rec[31:0];
        assign fp_retire_dp_linear[r]      = fp_dp_ret_rec[63:32];
        assign fp_retire_dp_sel[r]         = fp_dp_ret_rec[79:64];
        // Always release retiring FP ROB tag in fp_rat even when suppressed (unmasked exception),
        // so subsequent reads see the untouched RRF slot instead of the stale ROB entry.
        assign rat_retire_fp_dest_valid[r] = is_fp_phys_reg(rrf_destination[r]);
        assign rat_retire_fp_dest_phys[r]  = rrf_destination[r][2:0];
        assign rat_retire_fcc_mask[r]      =
            ((rat_retire_fp[r].fcc_write == 2'd3) ||
             (rat_retire_fp[r].op inside {FP_RET_FCC_CLEAR, FP_RET_FSW_WRITE}) ||
             (rrf_write[r] && rrf_destination[r] == REG_FCC)) ? 4'b1111 :
            (rat_retire_fp[r].fcc_write inside {2'd1, 2'd2}) ? 4'b0010 : 4'd0;
        assign rat_retire_fsw_top[r]       = fp_retire_data[r][13:11];
        assign rrf_write_eff[r]            = rrf_write[r] && !fp_retire_suppressed[r];
    end
    assign rat_retire_suppressed = fp_retire_suppressed;

    // 93: capture retiring SET_FP_DP linear address for deferred CREG.134 publication.
    logic rrf_system_flags_write;
    always_comb begin : fp_set_dp_detect
        fp_set_dp_valid  = 1'b0;
        fp_set_dp_linear = 32'd0;
        rrf_system_flags_write = 1'b0;
        for (int r = 0; r < RETIRE_LANES; r++) begin
            if (rat_retire[r] && commit_payload_arr[r].u.kind == U_FP && commit_payload_arr[r].u.op == FP_OP_SET_DP) begin
                fp_set_dp_valid  = 1'b1;
                fp_set_dp_linear = commit_payload_arr[r].data[31:0];
            end
            if (rrf_flags_write[r] && commit_payload_arr[r].u.kind == U_FLAGS)
                rrf_system_flags_write = 1'b1;
        end
    end

    fp_state #(.RETIRE_LANES(RETIRE_LANES)) committed_fp_state (
        .clk,
        .reset_n,
        .init_valid,
        .cr0                (active_cr0),
        .retire_valid       (rat_retire),
        .retire_suppressed  (fp_retire_suppressed),
        .retire_is_fp_uop   (fp_retire_is_fp_uop),
        .retire_fp          (rat_retire_fp),
        .retire_data        (fp_retire_data),
        .retire_flags       (fp_retire_flags),
        .retire_dp_offset   (fp_retire_dp_offset),
        .retire_dp_linear   (fp_retire_dp_linear),
        .retire_dp_sel      (fp_retire_dp_sel),
        .retire_macro_pc    (fp_retire_macro_pc),
        .retire_macro_fop11 (fp_retire_macro_fop11),
        .arch_cs_selector,
        .creg_fcw_we        (fp_fcw_we),
        .creg_fcw_data      (fp_fcw_wdata),
        .creg_1ca_we        (fp_1ca_we),
        .creg_1ca_data      (fp_1ca_wdata),
        .creg_1cb_we        (fp_1cb_we),
        .creg_1cb_data      (fp_1cb_wdata),
        .creg_130_we        (fp_130_we),
        .creg_130_data      (fp_130_wdata),
        .creg_134_we        (fp_134_we),
        .creg_134_data      (fp_134_wdata),
        .seg_fcs_we,
        .seg_fcs_data       (seg_fp_sel_data),
        .seg_fds_we,
        .seg_fds_data       (seg_fp_sel_data),
        .seg_fp_dbase_we,
        .seg_fp_dbase_data,
        .set_dp_valid       (fp_set_dp_valid),
        .set_dp_offset      (fp_set_dp_linear),
        .set_dp_linear      (fp_set_dp_linear),
        .set_dp_sel         (arch_cs_selector),
        .rfrat              (fp_rfrat),
        .arch_occ           (fp_arch_occ),
        .fp_slot_class,
        .publish            (fp_publish_out),
        .discard            (fp_discard_out),
        .fcw_out            (fp_fcw),
        .fsw_out            (fp_fsw),
        .fcc_out            (fp_fcc_live),
        .ftw_out            (fp_ftw),
        .fsw_es_out         (),
        .ferr_n,
        .fip_out            (fp_fip),
        .fcs_out            (fp_fcs),
        .fop_out            (fp_fop),
        .fdp_out            (fp_fdp),
        .fdp_linear_out     (fp_fdp_linear),
        .fds_out            (fp_fds),
        .cfg_130_out        (fp_cfg_130),
        .fp_data_base_out   (fp_data_base),
        .fp_dp_invalid_out  (fp_dp_invalid),
        .arch_fcw,
        .arch_fsw,
        .arch_ftw,
        .arch_fip,
        .arch_fcs,
        .arch_fop,
        .arch_fdp,
        .arch_fds
    );

    // -------------------------------------------------------------------------
    // Fig. 16 RRF 137
    // -------------------------------------------------------------------------
    logic [31:0] stage22_macro_pc_q[RENAME_LANES];
    logic [4:0]  stage22_macro_len_q[RENAME_LANES];
    // 21L: capture macro IP and length beside RS source_request for 22H RRF defaults.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || rat_clear) begin
            stage22_macro_pc_q <= '{default: '0};
            stage22_macro_len_q <= '{default: '0};
        end else begin
            for (int lane = 0; lane < RENAME_LANES; lane++) begin
                if (rs_insert_valid[lane]) begin
                    stage22_macro_pc_q[lane] <= macro_reservation[lane].pc;
                    stage22_macro_len_q[lane] <= macro_reservation[lane].length;
                end
            end
        end
    end
    // 93: ordered masked writes and architectural publication.
    rrf #(.READ_LANES(RENAME_LANES), .WRITE_LANES(RETIRE_LANES),
          .USE_WRITE_FP_SLOT(1'b1)) committed_registers (
        .clk,
        .reset_n,
        .init_valid,
        .init_gpr,
        .init_flags,
        .read_a              (source_a_address),
        .read_b              (source_b_address),
        .macro_pc            (stage22_macro_pc_q),
        .macro_length        (stage22_macro_len_q),
        .data_a              (rrf_a),
        .data_b              (rrf_b),
        .data_a_fp           (rrf_a_fp),
        .data_b_fp           (rrf_b_fp),
        .flags               (rrf_flags),
        .local_flags_a       (rrf_local_flags),
        .count_packet_a      (rrf_count_packet),
        .write_valid         (rrf_write_eff),
        .write_register      (rrf_destination),
        .write_fp_slot       (fp_retire_rrf_slot),
        .write_data          (rrf_write_data),
        .write_fp_hi         (rrf_write_fp_hi),
        .write_lane          (rrf_write_lane),
        .write_local_flags   (rrf_write_local_flags),
        .write_count_packet  (rrf_write_count_packet),
        .arch_fcc            (fp_fcc_live),
        .arch_fsw            (fp_fsw),
        .arch_fip            (fp_fip),
        .fp_slot_class       (fp_slot_class),
        .flags_valid         (rrf_flags_write),
        .flags_mask          (rrf_flags_mask),
        .flags_data          (rrf_flags_data),
        .system_flags_write  (rrf_system_flags_write),
        .system_flags_written,
        .publish             (rrf_publish || publish_prefix || checkpoint || checkpoint_publish),
        .macro_end           (rrf_publish || publish_prefix),
        .fl3_checkpoint,
        .fl3_lane,
        .checkpoint_macro    (retirement_context),
        .publish_older       (rrf_publish_older),
        .publish_older1      (rrf_publish_older1),
        .macro0_ends_at_lane1(retirement_macro0_ends_at_lane1),
        .restore_repeat_flags, .repeat_flags,
        .native_event_seed,
        .native_event_pe_mode  (active_cr0[0]),
        .native_event_vector   (event_vector),
        .native_event_saved_ip (event_saved_ip),
        .native_event_fault    (event_fault_delivery),
        .native_event_error    (df_escalated ? 16'd0 : captured_fault_error_q),
        .native_event_has_error(event_has_error),
        .task_commit_edge,
        .next_tf               (rrf_next_tf),
        .assist_request        (assist_request && requested_vector == FAULT_ASSIST),
        .fp_assist_seed        (assist_request && requested_vector == FAULT_FP_ASSIST),
        .fp_assist_r21_lo      ({retirement_queued_macro.fop11[6], 6'd0,
                                 retirement_queued_macro.fop11[10:8], 1'b0, (&retirement_queued_macro.fop11[7:6]),
                                 retirement_queued_macro.fop11[5:0], FP_ASSIST_R21_LO_TAG}),
        .fp_assist_r21_exp17   (rob_commit_entry0.flags[16:0]),
        .fp_assist_r23_data    (rob_commit_entry0.data),
        .fp_assist_r23_fp      (rob_commit_entry0.fp_hi),
        .fp_assist_r23_lflags  (rob_commit_entry0.local_flags),
        .fault_uip_valid       (fault_event || assist_request),
        .fault_uip           (rob_commit_entry0.u.uip),
        .discard             (segment_discard && !publish_prefix && !assist_request),
        .current_ecx         (rrf_current_ecx),
        .tmp2_zf             (rrf_tmp2_zf),
        .gpr_hi24_zero       (rrf_hi24_zero),
        .gpr_hi16_zero       (rrf_hi16_zero),
        .gpr_hi8_zero        (rrf_hi8_zero),
        .rrf_working_gpr     (rrf_working_gpr),
        .architectural_gpr   (gpr),
        .architectural_flags (eflags),
        .prefix_gpr,
        .prefix_flags,
        .prefix1_gpr,
        .prefix1_flags
    );
    // -------------------------------------------------------------------------
    // Fig. 16 event detection 1640: JEU recovery cutoff and MS/INTA sequencing
    // -------------------------------------------------------------------------
    // JEU resolution through 93: retain cutoff until precise recovery.
    recovery recovery (
        .clk,
        .reset_n        (reset_n && !init_valid),
        .clear          (rat_clear),
        .faulted        (faulted),
        .event_valid    (branch_redirect),
        .event_live     (rob_query[RP_REDIRECT].valid),
        .event_tag      (redirect_tag),
        .event_last_tag (redirect_last_tag),
        .event_target   (redirect_target),
        .accept         (recovery_accept),
        .active         (recovery_active),
        .cutoff         (recovery_cutoff),
        .target         (recovery_target)
    );
    // 93 event selection and subsequent MS/INTA handshake.
    event_control events (
        .clk,
        .reset_n,
        .init_valid,
        .code32,
        .diagnostic_events,
        .fault_request,
        .assist_request,
        .software_request,
        .requested_vector,
        .committed_ip    (fault_checkpoint_ip),
        .software_length,
        .assist_length,
        .boundary        (retire_valid || retire_valid1 || retire_valid2 || event_delivered || (checkpoint_valid && checkpoint_continue) || smc_done),
        .halted,
        .debug_trap,
        .debugctl_btf,
        .interrupt_shadow,
        .debug_shadow,
        .eflags,
        .intr,
        .nmi,
        .iret_begin,
        .drained         (event_drained),
        .published       (rrf_publish),
        .post_commit_fault(control_protocol.task_committed || control_protocol.post_e7_committed),
        .busy            (event_busy),
        .running         (event_running),
        .hold_retirement (event_hold),
        .flush           (event_flush),
        .taking_debug,
        .event_entry_btf,
        .df_escalated,

        .inject_valid    (event_inject_valid),
        .inject_ready    (event_inject_ready),
        .vector          (event_vector),
        .saved_ip        (event_saved_ip),
        .length          (event_length),
        .software        (event_software),
        .fault_delivery  (event_fault_delivery),
        .ack_valid       (event_ack_valid),
        .ack_ready       (event_ack_ready),
        .ack_response    (event_ack_response),
        .ack_vector      (event_ack_vector),
        .shutdown        (triple_fault_reset),
        .delivered       (event_delivered),
        .smc_busy        (smc_busy)
    );
endmodule
