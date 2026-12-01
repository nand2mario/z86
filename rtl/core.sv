// z86 out-of-order IA-32 CPU core (parameterized ROB/RS/LB/SB sizing:
// default FULL 40-ROB/16-RS/16-LB/12-SB, LITE 24-ROB/12-RS/8-LB/8-SB).
module core
    import z86_pkg::*;
#(
    parameter bit ENABLE_DEVICE_MMIO = 0,
    parameter logic [15:0] LOW_1MB_UC_MASK   = 16'h0c00,
    parameter bit WIDE_DCU           = 0,
    parameter bit WB_CACHEABLE       = 0,
    parameter logic [31:0] CACHEABLE_LIMIT   = 32'h0800_0000,
    parameter logic [31:0] ROB_TAG_LIMIT     = UOP_TAG_LIMIT,
    parameter logic [31:0] FETCH_EPOCH_LIMIT = 32'h0fffffff,
    parameter bit          HAS_I_PREDECODE   = 0
) (
    // Clock and execution controls.
    input  logic        clk,
    input  logic        reset_n,
    input  logic        a20_enable,
    input  logic        predict_enable,
    input  logic        single_step,
    input  logic        diagnostic_events,
    input  logic        intr,
    input  logic        nmi,
    output logic        event_ack_valid,
    input  logic        event_ack_ready,
    input  logic        event_ack_response,
    input  logic [7:0]  event_ack_vector,
    output logic        triple_fault_reset,
    output logic        event_delivered,
    output logic [7:0]  event_vector,
    input  logic        device_mmio_enable,
    input  logic [31:0] device_mmio_base,
    input  logic [31:0] device_mmio_mask,
    input  logic        protect_uma,
    // The D-cache, EBL and BBL hold no CPU write (registered in z86.sv):
    // serializing admission also waits for posted stores to be performed.
    input  logic        writes_drained,

    // Stage 11 VIPT lookup; stage 12 commits the same identified request.
    output logic         i_lookup_valid,
    output logic [31:0]  i_lookup_linear,
    output logic [31:0]  i_lookup_id,
    output logic         i_valid,
    input  logic         i_ready,
    output logic [31:0]  i_addr,
    output logic [31:0]  i_id,
    input  logic         i_resp_valid,
    output logic         i_resp_ready,
    input  logic [31:0]  i_resp_id,
    input  logic [127:0] i_data,
    input  ild_byte_pre_t [15:0] i_pre = '0,

    // Data requests and responses.
    output logic        d_valid,
    input  logic        d_ready,
    output logic [31:0] d_addr,
    output logic [31:0] d_id,
    output logic [63:0] d_data,
    output logic [7:0]  d_be,
    output logic        d_write,
    output logic        d_bypass,
    output logic        d_io,
    output logic        d_wide,
    output logic        d_alloc,
    output logic        d_vipt_probe_valid,
    output logic [6:0]  d_vipt_probe_set,
    output logic [3:0]  d_req_lb_idx,
    output logic        d_vipt_wake_hint,
    output logic [31:0] d_vipt_wake_addr,
    output logic [31:0] d_vipt_wake_id,
    input  logic        d_hit_wake_valid = 1'b0,
    input  logic        d_hit_wake_vipt  = 1'b0,
    input  logic [31:0] d_hit_wake_id    = 32'd0,
    input  logic [3:0]  d_hit_wake_idx   = 4'd0,
    input  logic        d_resp_valid,
    output logic        d_resp_ready,
    input  logic [31:0] d_resp_id,
    input  logic [3:0]  d_resp_slot_fast,
    input  logic [3:0][3:0] d_resp_slot_rep = '0,
    input  logic [63:0] d_rdata,

    // Committed architectural state and terminal events.
    output logic [31:0] committed_ip,
    output logic [31:0] cs_base,
    output logic [31:0] gpr[8],
    output logic [31:0] eflags,
    output logic [15:0] segments[6],
    output logic        halted,
    output logic        faulted,
    output logic [7:0]  fault_vector,

    // Retirement trace and progress counters.
    output logic        retire_valid,
    output logic        retire_valid1,
    output logic        retire_valid2,
    output logic        checkpoint_valid,
    output logic        checkpoint_continue,
    output logic [5:0]  checkpoint_elements,
    output logic [31:0] retire_pc,
    output logic [31:0] retire_next,
    output logic [31:0] retire_pc1,
    output logic [31:0] retire_next1,
    output logic [31:0] retire_pc2,
    output logic [31:0] retire_next2,
    output logic [31:0] prefix_gpr[8],
    output logic [31:0] prefix_flags,
    output logic [31:0] prefix1_gpr[8],
    output logic [31:0] prefix1_flags,
    output logic [31:0] cycles,
    output logic [31:0] retired,
    output logic [31:0] uops_retired,
    output logic [31:0] recoveries,

    // Completion trace: one event per accepted result/status lane (WB0..2, STA, STD).
    output logic [COMPLETE_LANES-1:0] complete_valid,
    output logic [COMPLETE_LANES-1:0] overlap_load,
    output logic [COMPLETE_LANES-1:0] overlap_divide,
    output logic [31:0]               complete_tag[COMPLETE_LANES],
    output logic [31:0]               complete_pc[COMPLETE_LANES],
    output logic [5:0]                complete_kind[COMPLETE_LANES],

    // Fixture initialization; inactive for ordinary reset-vector boot.
    input  logic        init_valid,
    input  logic [31:0] init_ip,
    input  logic [31:0] init_gpr[8],
    input  logic [31:0] init_flags,
    input  logic [31:0] init_cr0,
    output logic [31:0] cr0,
    input  logic [15:0] init_seg[6],

    // Senior-store drain status and cache event pulses for PMU / stop flush.
    output logic        mob_senior_drained,
    input  logic        icache_hit_pulse = 1'b0,
    input  logic        icache_miss_pulse = 1'b0,
    input  logic        dcache_hit_pulse = 1'b0,
    input  logic        dcache_miss_pulse = 1'b0,
    input  logic        dcache_wb_pulse = 1'b0,
    input  logic        dcache_coal_pulse = 1'b0,
    input  logic        l2_hit_pulse = 1'b0,
    input  logic        l2_miss_pulse = 1'b0,
    output logic [31:0] perf_fast_rep_chunks,
    output logic [31:0] perf_scalar_rep_elems,
    // Self-modifying-code snoop (US5721855 Fig. 4 snoop 455 / US5434987).
    input  logic                  smc_enable = 1'b0,
    output logic                  smc_probe_valid,
    output logic [31:0]           smc_probe_addr,
    output logic [$clog2(NST)-1:0] smc_probe_idx,
    output uop_tag_t              smc_probe_macro,
    output logic                  smc_probe_last,
    input  logic                  smc_resp_valid = 1'b0,
    input  logic                  smc_resp_hit = 1'b0,
    input  logic [$clog2(NST)-1:0] smc_resp_idx = '0,
    input  uop_tag_t              smc_resp_macro = '0,
    input  logic                  smc_resp_last = 1'b0,
    output sb_sab_t               sb_sab,
    input  logic                  i_snoop_busy = 1'b0,
    output logic                  smc_flush_recent,
    output logic                  ferr_n,

    // Read-only hardware debug inspection port (z86_pc BUFGCE debugger).
    input  logic [4:0]            dbg_sel = 5'd0,
    output logic [31:0]           dbg_data,
    output logic [15:0]           dbg_ms_uip,
    output logic                  dbg_fetch_valid,
    output logic [31:0]           dbg_fetch_pc
);
    logic [31:0] btb_lookup_next_pc, btb_lookup_pc;
    btb_block_t btb_lookup_result;
    marked_instruction_window_t marked_fetch_window;
    logic window_request_valid, window_cursor_valid, window_target_sync;
    logic [31:0] window_request_pc;
    logic window_waiting_marks;
    logic stream_clear, decode_stream_active;
    logic decode_prefetch_valid, decode_hold_sequential;
    logic [31:0] decode_prefetch_pc, decode_hold_target;
    logic [RENAME_LANES-1:0] decode_valid, decode_raw_valid, decode_consume, decode_first, decode_last;
    uop_t decode_ops[RENAME_LANES];
    rat_predec_t decode_rat_predec[RENAME_LANES];
    rat_int_predec_t emitting_int_predec[RENAME_LANES];
    fp_rat_dec_t decode_fp_predec[RENAME_LANES];
    logic [31:0] decode_tokens[RENAME_LANES];
    macro_info_t decode_info[RENAME_LANES];
    logic frontend_stop_fetch, frontend_stop_decode, frontend_redirect;
    logic frontend_retain_blocks;
    logic [31:0] frontend_redirect_pc, frontend_restart_pc;
    logic backend_frontend_redirect, decode_prediction_redirect, backend_retain_fetch;
    logic decode_prediction_request;
    logic ifu_backend_redirect, event_ifu_redirect_q, retirement_ifu_redirect_q;
    logic [31:0] ifu_backend_redirect_pc, event_ifu_pc_q, retirement_ifu_pc_q;
    typedef enum logic [1:0] {SMC_IDLE, SMC_FLUSH, SMC_DRAIN, SMC_REDIRECT} smc_state_t;
    smc_state_t smc_state;
    logic smc_pending_q;
    logic smc_block_pair, smc_senior_wait, smc_senior_hit, smc_at_boundary;
    logic smc_flush, smc_hold, smc_busy, smc_done;
    logic [31:0] decode_prediction_pc;
    logic branch_primary_valid, branch_secondary_valid, early_loop_taken;
    logic bac_busy, bac_address_valid, bac_address_secondary, bac_result_valid, bac_result_present, bac_result_secondary;
    logic bac_address_present;
    logic [4:0] branch_rsb_used;
    z86_pkg::bac_request_t branch_primary, branch_secondary;
    z86_pkg::bac_result_t bac_address, bac_result;
    logic predictor_clear, predictor_train, predictor_conditional, predictor_taken, predictor_mispredict;
    logic [1:0] predictor_type;
    logic [31:0] predictor_pc, predictor_target;
    logic [10:0] predictor_ghr, spec_ghr, ghr_restore_val;
    logic return_pin_valid;
    logic [31:0] return_pin_pc;
    logic spec_return_pin_valid;
    logic [31:0] spec_return_pin_pc;
    logic ret_fast_valid;
    logic [31:0] ret_fast_pc;
    logic spec_rsb_push, spec_rsb_pop;
    logic [31:0] spec_rsb_return_pc;
    logic rsb_restore;
    logic [4:0] rsb_restore_used;
    // Shared backend interconnect and physical storage indices. The stage
    // instances below own all state; these signals only connect their ports.

    // Indexed ROB reads: source values, live identities and owner assertions.
    localparam int RP_INTEGER = 0;
    localparam int RP_INTEGER1 = RP_INTEGER + 1;
    localparam int RP_MEMORY = RP_INTEGER1 + 1;
    localparam int RP_WRITEBACK = RP_MEMORY + 1;
    localparam int RP_IO = RP_WRITEBACK + 1;
    localparam int RP_REDIRECT = RP_IO + 1;
    localparam int RP_DISPATCH = RP_REDIRECT + 1;
    localparam int RP_STD = RP_DISPATCH + DISPATCH_PORTS;
    localparam int RP_STA_SLOT = RP_STD + 1;
    localparam int RP_ADDRESS = RP_STA_SLOT + 1;
    localparam int RP_STA_ADDRESS = RP_ADDRESS + 1;
    localparam int RP_STA_WB = RP_STA_ADDRESS + 1;
    localparam int RP_STD_WB = RP_STA_WB + 1;
    localparam int RP_RS = RP_STD_WB + 1;
`ifdef SYNTHESIS
    localparam int RP_WRITEBACK_EXTRA = RP_RS;
`else
    localparam int RP_WRITEBACK_EXTRA = RP_RS + NS;
`endif
    localparam int ROB_READ_PORTS = RP_WRITEBACK_EXTRA + WB_LANES - 1;
    logic [5:0] rob_tail, rob_bias;
    logic [4:0] rob_release_count;
    logic [5:0] rob_used;
    logic rob_release, rob_restart;
    logic restart_eligible, restart_pending_q;
    logic [WB_LANES-1:0] rob_wb_accepted;
    logic rob_sta_wb_accepted, rob_std_wb_accepted;
    logic rob_memory_fault;
    logic [COMPLETE_LANES-1:0] rob_older_load, rob_older_divide;
    z86_pkg::uop_tag_t rob_query_tag[ROB_READ_PORTS];
    rob_owner_t rob_query[ROB_READ_PORTS];
    logic rob_query_macro_match[ROB_READ_PORTS];
    z86_pkg::uop_tag_t rob_oldest_macro_tag;
    retire_t rob_install_metadata[RENAME_LANES];
    z86_pkg::uop_tag_t emitting_tag[RENAME_LANES];
    logic [RENAME_LANES-1:0] template_first, template_last;
    logic [4:0] template_index[RENAME_LANES];
    logic [5:0] template_macro_slot[RENAME_LANES];
    z86_pkg::uop_tag_t template_macro_tag[RENAME_LANES];
    (* max_fanout = 32 *) logic rat_clear;
    logic event_busy, event_flush;
    logic fault_request, assist_request, software_request;
    logic [4:0] assist_length;
    logic event_drained, iret_begin;
    logic checkpoint, ms_checkpoint;
    logic [RETIRE_LANES-1:0] rat_retire, rat_retire_flags, rat_retire_flags_raw;
    uop_tag_t rat_retire_tag[RETIRE_LANES];
    logic [7:0] rrf_hi24_zero, rrf_hi16_zero;
    logic [3:0] rrf_hi8_zero;
    logic [31:0] rrf_working_gpr[8];
    logic [RENAME_LANES-1:0] decode_accept;
    logic backend_stream_clear;
    logic [RENAME_LANES-1:0] template_pending;
    macro_info_t queue_info[RENAME_LANES];
    read_source_t renamed_a[RENAME_LANES], renamed_b[RENAME_LANES];
    logic [RENAME_LANES-1:0] renamed_flags_in_rob, renamed_flags_local;
    uop_tag_t renamed_flags_tag[RENAME_LANES];
    logic [RENAME_LANES-1:0] rat_lane_valid, rat_a_stall, rat_b_stall;
    logic [RENAME_LANES-1:0] rat_a_high8, rat_b_high8, rat_flags_stall, rat_ready_mask;
    logic [1:0]              rat_merge_mode[RENAME_LANES];
    logic [RENAME_LANES-1:0] rat_merge_from_b, rat_merge_b_addr;
    logic [1:0]              rat_load_rrf_merge_mode[RENAME_LANES];
    logic [2:0]              rat_load_rrf_merge_gpr[RENAME_LANES];
    logic [RENAME_LANES-1:0] rat_partial_stall;
    psrc_t rat_a_psrc[RENAME_LANES], rat_b_psrc[RENAME_LANES], rat_flags_psrc[RENAME_LANES];
    logic rename_active_q, recovery_release;
    macro_descriptor_t macro_reservation[RENAME_LANES];
    logic [COMPLETE_LANES-1:0] macro_observation_valid;
    logic serial_active, md_reserved, flags_state_busy;
    uop_tag_t flags_state_tag;
    z86_pkg::uop_tag_t next_tag;
    logic retirement_redirect, retirement_serial_release, retirement_muldiv_release;
    logic retirement_flags_state_release;
    logic streaming_active, micro_result_ready, micro_result_drained;
    uop_tag_t rob_oldest_tag, retirement_release_macro, retirement_publish_end_tag;
    logic [31:0] event_flags;
    logic [3:0] commit_store_id_next, commit_store_id_out;
    logic sb_spill_request, mob_restart_drained;
    uop_tag_t sb_spill_macro;
    z86_pkg::uop_tag_t retirement_release_tag;
    logic [31:0] retirement_redirect_pc;
    logic recovery_active, recovery_accept;
    z86_pkg::uop_tag_t recovery_cutoff;
    logic [31:0] macro_dispatch_nextip, macro_dispatch_predicted, macro_dispatch_branch_target;
    logic branch_bit_dispatch_valid;
    logic [31:0] branch_bit_dispatch_nlip;
    logic [RENAME_LANES-1:0] branch_bit_install_valid;
    logic [31:0] branch_bit_install_nlip[RENAME_LANES];
    logic macro_dispatch_conditional;
    logic macro_dispatch_streaming;
    logic [1:0] macro_dispatch_branch_type;
    logic [4:0] branch_bit_dispatch_rsb_used;
    logic [10:0] branch_bit_dispatch_train_ghr, branch_bit_dispatch_restore_ghr;
    logic [31:0] macro_observation_pc[COMPLETE_LANES];
    uop_tag_t macro_observation_tag[COMPLETE_LANES];
    uop_tag_t complete_wb_tag[COMPLETE_LANES];
    logic [5:0] wb_kind[COMPLETE_LANES];
    logic [31:0] macro_prediction[RENAME_LANES];
    logic [4:0] macro_rsb_used[RENAME_LANES];
    logic [10:0] macro_train_ghr[RENAME_LANES];
    logic [10:0] macro_restore_ghr[RENAME_LANES];
    // US5721855 BAC/JEU and Shen & Lipasti §7.3.3.2: prediction and
    // fall-through are held by issue beside port 1, outside the common payload.
    logic [31:0] branch_nextip_q, branch_nlip_q, branch_prediction_q, branch_static_target_q;
    logic branch_conditional_q;
    logic branch_streaming_q;
    logic [1:0] branch_type_q;
    logic [4:0] branch_rsb_used_q;
    logic [10:0] branch_train_ghr_q, branch_restore_ghr_q;
    uop_tag_t branch_last_tag_q;
    z86_pkg::uop_tag_t macro_dispatch_last_tag;
    writeback_t wb_payload[WB_LANES], wb_rs_payload[WB_LANES];
    logic [WB_SOURCES-1:0] wb_requests, wb_grants;
    logic [WB_LANES-1:0] wb_valid, wb_broadcast;
    logic lb_reserve_ready, sb_reserve_ready;
    uop_tag_t paired_store_tag;
    logic [$clog2(NL + 1)-1:0] lb_used;
    logic [$clog2(NST + 1)-1:0] sb_used;
    logic mob_drained, paired_store_ready;
    logic load_request, io_request;
    writeback_t load_candidate, status_candidate, io_candidate;
    logic status_held_valid, sta_std_held_valid, status_accept, status_ready;
    logic decoder_stream_clear_q;
    logic sta_status_request, sta_wb_valid, std_wb_valid;
    uop_tag_t sta_status_tag, sta_wb_tag, std_wb_tag;
    logic [7:0] sta_status_fault, sta_wb_fault;
    logic [15:0] std_wb_fp_flags;
    logic        std_wb_suppressed;
    rs_entry_t rs_insert_entry[RENAME_LANES];
    logic [RENAME_LANES-1:0] rs_insert_valid, rs_free_valid, allocation_allowed;
    (* keep = "true", max_fanout = 32 *) logic [RENAME_LANES-1:0] rs_insert_valid_id;
    (* keep = "true", max_fanout = 32 *) logic [RENAME_LANES-1:0] rs_insert_valid_rat;
    (* keep = "true", max_fanout = 32 *) logic [RENAME_LANES-1:0] rs_insert_valid_rs;
    (* keep = "true", max_fanout = 32 *) logic [RENAME_LANES-1:0] rs_insert_valid_rob;
    (* keep = "true", max_fanout = 32 *) logic [RENAME_LANES-1:0] rs_insert_valid_mob;
    logic [$clog2(NS)-1:0] rs_insert_index[RENAME_LANES], rs_free_index[RENAME_LANES];
    logic [RENAME_LANES-1:0] source_pending;
    source_names_t rs_insert_sources[RENAME_LANES], source_request[RENAME_LANES];
    source_values_t source_response[RENAME_LANES];
    issue_immediate_t rs_insert_immediate[RENAME_LANES];
    logic issue_drained;
    logic [4:0] macro_close_count[RENAME_LANES];
    logic serial_admitted, load_reserve, store_reserve;
    uop_tag_t load_reserve_tag, store_reserve_tag, store_reserve_macro;
    logic [1:0] load_reserve_rrf_merge_mode, store_reserve_size;
    logic [2:0] load_reserve_rrf_merge_gpr;
    logic [4:0] store_reserve_id;
    uop_tag_t dispatch_tag[DISPATCH_PORTS], dispatch_macro[DISPATCH_PORTS];
    logic [NS-1:0] issue_live, issue_macro_match;
    logic [DISPATCH_PORTS-1:0] dispatch_live;
    logic [31:0] rrf_flags;
    logic system_flags_written;
    logic [RETIRE_LANES-1:0] rrf_write;
    logic rrf_publish;
    logic [5:0] rrf_destination[RETIRE_LANES];
    uop_t emitting_uop[RENAME_LANES];
    logic [31:0] emitting_feedback_token[RENAME_LANES];
    logic integer_execute, integer1_execute, memory_execute, sta_execute, std_execute, std_consume, sta_consume;
    logic [DISPATCH_PORTS-1:0] execution_capture;
    execution_payload_t execution_payload[DISPATCH_PORTS];
    execution_payload_t execution_input[DISPATCH_PORTS];
    logic [DISPATCH_PORTS-1:0] execution_valid, execution_consume, execution_kill;
    writeback_t std_status_candidate;
    logic std_status_request;
    memory_execution_t memory_payload, sta_payload;
    logic memory_valid, memory_payload_valid_raw, memory_consume, address_ready, address_drained, memory_fault;
    logic sta_valid, sta_payload_valid_raw, sta_mob_consume, sta_ready, sta_drained, sta_fault, rob_sta_fault;
    logic mob_memory_consume, mob_status_request, segment_result_valid, segment_drained;
    writeback_t mob_status_candidate, segment_candidate;
    logic segment_prepared, segment_owned, segment_idle_owned;
    logic segment_code_changed, segment_discard, segment_legacy_valid;
    uop_tag_t segment_prepared_tag, segment_prepared_macro, segment_legacy_tag, segment_legacy_macro;
    logic [31:0] segment_cs_base, segment_cs_limit, cs_limit;
    logic [3:0][31:0] cs_base_ifu_rep;
    logic [1:0][31:0] cs_base_p16_ifu_rep;
    logic [15:0] memory_fault_error, sta_fault_error, segment_fault_error, desc_lookup_sel;
    logic [3:0] memory_wp_hits, sta_wp_hits;
    logic [31:0] dr0, dr1, dr2, dr3, dr6_unused, dr7, live_reg37;
    logic debugctl_btf, altdr6_bt_armed, sasz_override_pending, sasz_override_stack32;
    logic hw_db_we, desc_lookup_sel_we, tentative_vm, checkpoint_publish, checkpoint_publish_raw, atomic_store_publish;
    logic sb_commit_range_raw, sb_commit_checkpoint_raw;
    logic [15:0] hw_db_conditions;
    uop_tag_t checkpoint_publish_tag, atomic_store_tag;
    logic [1:0] committed_cpl, active_cpl, cpl_write_value;
    logic code32, stack32, cpl_write_valid;
    control_protocol_t control_protocol;
    logic md_req, md_ready, fp_div_ready, p0_async_accept, md_resp, md_execute_ready, md_drained;
    uop_tag_t md_rtag;
    writeback_t md_candidate;
    logic tag_draining, stream_element_open;
    logic retirement_pending;
    logic retirement_data_pending;
    uop_tag_t checkpoint_tag, checkpoint_macro;
    logic far_branch_valid;
    uop_tag_t far_branch_tag;
    logic [15:0] far_branch_cs;
    logic branch_resolved, branch_redirect;
    z86_pkg::uop_tag_t branch_tag;
    z86_pkg::uop_tag_t redirect_tag;
    z86_pkg::uop_tag_t redirect_last_tag;
    logic [31:0] redirect_target;
    logic [NL-1:0] allocated_loads;
    logic [NST-1:0] allocated_stores;
    writeback_t integer_candidate, integer1_candidate;
    logic integer_supported, integer1_supported;
    rob_owner_t wb_owner[WB_LANES];
    logic [31:0] active_cr0, cr3_val, cr4_val, cr0_write_data;
    logic cr0_write_valid, sync_cs_base_pulse, sync_sasz_pulse, sync_sasz_stack32;
    logic native_event_seed;
    logic paging_enable, ifu_user_mode;
    logic hw_cr2_we, itlb_inv_valid, dtlb_maint_valid, d0_nonspec, d1_nonspec, rob_exec_idle, rob_any_fault;
    uop_tag_t rob_oldest_fault_tag;
    logic replay_request, replay_serialize_q, cs_d_bit;
    (* keep = "true", max_fanout = 16 *) logic code32_ifu, code32_id, code32_rob;
    logic [31:0] hw_cr2_data;
    logic [3:0] itlb_inv_cmd;
    logic [$clog2(NST + 1)-1:0] sb_senior_used;
    logic mob_memory_drained;
    logic [15:0] mob_sta_fault_error;
    logic [31:0] mob_sta_fault_cr2;
    logic pmh_i_req_valid, pmh_i_resp_valid, pmh_i_resp_fault;
    logic [31:0] pmh_i_req_linear;
    logic [15:0] pmh_i_resp_pf_error;
    logic pmh_d0_req_valid, pmh_d0_req_write, pmh_d0_req_dirty, pmh_d0_req_user, pmh_d0_req_nonspec, pmh_d0_req_abort;
    logic pmh_d0_resp_valid, pmh_d0_resp_fault, pmh_d0_spec_defer;
    logic [31:0] pmh_d0_req_linear;
    logic [15:0] pmh_d0_resp_pf_error;
    logic pmh_d1_req_valid, pmh_d1_req_write, pmh_d1_req_dirty, pmh_d1_req_user, pmh_d1_req_nonspec, pmh_d1_req_abort;
    logic pmh_d1_resp_valid, pmh_d1_resp_fault, pmh_d1_spec_defer;
    logic [31:0] pmh_d1_req_linear;
    logic [15:0] pmh_d1_resp_pf_error;
    logic pmh_dtlb_fill_valid, pmh_itlb_fill_valid;
    logic [31:0] pmh_fill_linear;
    logic [19:0] pmh_fill_pfn;
    logic pmh_fill_large, pmh_fill_u, pmh_fill_w, pmh_fill_d, pmh_fill_g, pmh_fill_pcd, pmh_fill_pwt;
    logic pmh_mem_valid, pmh_mem_ready, pmh_mem_write, pmh_mem_bypass, pmh_mem_resp_valid, pmh_busy;
    logic [31:0] pmh_mem_addr, pmh_mem_wdata;
    logic [3:0] pmh_mem_be;
    logic mob_d_valid, mob_d_ready, mob_d_write, mob_d_bypass, mob_d_io, mob_d_wide, mob_d_alloc;
    logic mob_d_vipt_probe_valid;
    logic mob_d_resp_valid, mob_d_resp_ready;
    logic [31:0] mob_d_addr, mob_d_id, cs_base_p16;
    logic [63:0] mob_d_data;
    logic [7:0] mob_d_be;
    logic [1:0] d_hold_owner_q, ifu_nonspec_cnt_q;

    // x87 fRAT/RfRAT, Port-0 FP execution, and committed FP state interconnect.
    psrc_t fp_a_psrc[RENAME_LANES], fp_b_psrc[RENAME_LANES];
    logic [RENAME_LANES-1:0] fp_a_is_stack, fp_b_is_stack, fp_dest_valid;
    logic [RENAME_LANES-1:0] fp_stack_fault, fp_stall, fp_ready_mask, combined_rat_ready_mask, fp_st0_empty;
    logic [2:0] fp_dest_phys[RENAME_LANES], fp_spec_top[RENAME_LANES];
    fp_retire_t fp_retire_out[RENAME_LANES];
    read_source_t effective_renamed_a[RENAME_LANES], effective_renamed_b[RENAME_LANES];
    logic [RENAME_LANES-1:0] effective_flags_in_rob;
    uop_tag_t effective_flags_tag[RENAME_LANES];
    logic [2:0] fp_rfrat[8], fp_retire_rrf_slot[RETIRE_LANES], fp_arch_top;
    logic [7:0] fp_arch_occ, fp_ret_occ;
    fp_retire_t rat_retire_fp[RETIRE_LANES];
    logic [RETIRE_LANES-1:0] rat_retire_fp_dest_valid, rat_retire_suppressed;
    logic [2:0] rat_retire_fp_dest_phys[RETIRE_LANES], rat_retire_fsw_top[RETIRE_LANES];
    logic [3:0] rat_retire_fcc_mask[RETIRE_LANES];
    logic fp_publish_out, fp_discard_out;
    logic fp_dp_ld_we, fp_dp_sta_we;
    uop_tag_t fp_dp_ld_tag, fp_dp_sta_tag;
    logic [31:0] fp_dp_ld_offset, fp_dp_ld_linear, fp_dp_sta_offset, fp_dp_sta_linear;
    logic [15:0] fp_dp_ld_sel, fp_dp_sta_sel;
    logic [15:0] fp_fcw, fp_fsw, fp_ftw, fp_fcs, fp_fds;
    logic [10:0] fp_fop;
    logic [31:0] fp_fip, fp_fdp, fp_fdp_linear, fp_cfg_130, fp_data_base;
    logic fp_dp_invalid;
    logic [15:0] arch_fcw, arch_fsw, arch_ftw, arch_fcs, arch_fds;
    logic [10:0] arch_fop;
    logic [31:0] arch_fip, arch_fdp;
    logic fp_fcw_we, fp_1a3_we, fp_1ca_we, fp_1cb_we, fp_130_we, fp_134_we, seg_fcs_we, seg_fds_we, seg_fp_dbase_we;
    logic [15:0] fp_fcw_wdata, fp_1a3_wdata, seg_fp_sel_data;
    logic [10:0] fp_1ca_wdata;
    logic [31:0] fp_1cb_wdata, fp_130_wdata, fp_134_wdata, seg_fp_dbase_data;

    assign paging_enable = active_cr0[31] && active_cr0[0];
    assign ifu_user_mode = active_cr0[0] && (rrf_flags[17] || committed_cpl == 2'd3);
    assign code32_ifu    = active_cr0[0] && !eflags[17] && cs_d_bit;
    assign code32_id     = active_cr0[0] && !eflags[17] && cs_d_bit;
    assign code32_rob    = active_cr0[0] && !eflags[17] && cs_d_bit;

    // Frontend: in-order fetch and decode.
    // Instruction fetch cluster: IFU 122 (Fig. 4) and its sibling BTB 124 (Fig. 6).
    // "Soft hierarchy" saves ~850 LUTs and 1ns
    (* keep_hierarchy = "soft" *) ifu #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .FETCH_EPOCH_LIMIT(FETCH_EPOCH_LIMIT),
        .HAS_SPLIT_RESTART(1),
        .HAS_PREDECODE(HAS_I_PREDECODE),
        .HAS_CS_BASE_REP(1'b1)
    ) ifu (
        .clk, .reset_n, .init_valid, .init_ip, .cs_base, .cs_base_p16,
        .cs_base_rep(cs_base_ifu_rep), .cs_base_p16_rep(cs_base_p16_ifu_rep),
        .code32(code32_ifu), .a20_enable,
        .paging_enable        (paging_enable),
        .user_mode            (ifu_user_mode),
        .cr4_pge              (cr4_val[7]),
        .itlb_inv_valid       (itlb_inv_valid),
        .itlb_inv_cmd         (itlb_inv_cmd),
        .itlb_fill_valid      (pmh_itlb_fill_valid),
        .itlb_fill_linear     (pmh_fill_linear),
        .itlb_fill_pfn        (pmh_fill_pfn),
        .itlb_fill_large      (pmh_fill_large),
        .itlb_fill_u          (pmh_fill_u),
        .itlb_fill_g          (pmh_fill_g),
        .itlb_fill_pcd        (pmh_fill_pcd),
        .itlb_fill_pwt        (pmh_fill_pwt),
        .pmh_i_req_valid      (pmh_i_req_valid),
        .pmh_i_req_linear     (pmh_i_req_linear),
        .pmh_i_resp_valid     (pmh_i_resp_valid),
        .pmh_i_resp_fault     (pmh_i_resp_fault),
        .pmh_i_resp_pf_error  (pmh_i_resp_pf_error),
        .stop_fetch           (frontend_stop_fetch),
        .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
        .redirect_valid       (frontend_redirect || (reset_n && !init_valid && window_target_sync)),
        .redirect_pc          (frontend_redirect ? frontend_redirect_pc : window_request_pc),
        .restart_pc           (frontend_redirect ? frontend_restart_pc : window_request_pc),
        .jeu_restart_sel      (recovery_accept),
        .jeu_restart_pc       (redirect_target),
        .bac_restart_pc       (decode_prediction_request ? decode_prediction_pc : window_request_pc),
        .retain_blocks        (frontend_redirect ? frontend_retain_blocks : 1'b1),
        .prediction_request   (decode_prediction_request),
        .prediction_pc        (decode_prediction_pc),
        .advance_valid        (window_request_valid),
        .advance_cursor_valid (window_cursor_valid),
        .target_sync          (window_target_sync),
        .advance_pc           (window_request_pc),
        .prefetch_valid       (decode_prefetch_valid),
        .prefetch_pc          (decode_prefetch_pc),
        .hold_sequential      (decode_hold_sequential),
        .hold_target          (decode_hold_target),
        .window_waiting_marks,
        .predictor_clear, .predictor_train, .predictor_conditional, .predictor_taken,
        .predictor_mispredict, .predictor_pc,
        .btb_lookup_next_pc, .btb_lookup_pc, .btb_lookup_result,
        .return_pin_refresh   (!rsb_restore),
        .return_pin_valid, .return_pin_pc,
        .spec_rsb_push, .spec_rsb_pop, .spec_rsb_return_pc,
        .marked_window        (marked_fetch_window),
        .lookup_valid         (i_lookup_valid),
        .lookup_linear        (i_lookup_linear),
        .lookup_id            (i_lookup_id),
        .request_valid        (i_valid),
        .request_ready        (i_ready),
        .request_address      (i_addr),
        .request_id           (i_id),
        .response_valid       (i_resp_valid),
        .response_ready       (i_resp_ready),
        .response_id          (i_resp_id),
        .response_data        (i_data),
        .response_pre         (i_pre)
    );
    (* keep_hierarchy = "soft" *) branch_target_buffer #(
        .LANES     (RENAME_LANES),
        .SET_BITS  (BTB_SET_BITS),
        .GSHARE_EN (GSHARE_EN)
    ) btb (
        .clk, .reset_n, .init_valid,
        .predictor_clear, .predict_enable,
        .lookup_next_pc       (btb_lookup_next_pc),
        .lookup_ghr           (spec_ghr),
        .lookup_pc            (btb_lookup_pc),
        .lookup_result        (btb_lookup_result),
        .predictor_train, .predictor_conditional, .predictor_type, .predictor_taken,
        .predictor_mispredict,
        .predictor_pc, .predictor_ghr, .predictor_target, .return_pin_valid, .return_pin_pc,
        .rat_clear, .rob_bias,
        .install_use_tail     (1'b1),
        .install_tail         (rob_tail),
        .install_valid        (branch_bit_install_valid),
        .install_tag          (emitting_tag),
        .install_nlip         (branch_bit_install_nlip),
        .install_rsb_used     (macro_rsb_used),
        .install_train_ghr    (macro_train_ghr),
        .install_restore_ghr  (macro_restore_ghr),
        .dispatch_tag         (dispatch_tag[SINGLE_ALU ? PORT_P0 : PORT_P1]),
        .dispatch_valid       (branch_bit_dispatch_valid),
        .dispatch_nlip        (branch_bit_dispatch_nlip),
        .dispatch_rsb_used    (branch_bit_dispatch_rsb_used),
        .dispatch_train_ghr   (branch_bit_dispatch_train_ghr),
        .dispatch_restore_ghr (branch_bit_dispatch_restore_ghr),
        .resolve_valid        (branch_resolved),
        .resolve_tag          (branch_tag)
    );
    logic event_inject_valid, event_inject_ready;
    logic [31:0] event_saved_ip;
    logic [4:0] event_length;
    // Decoder 840 <-> MS 128 transactions (stages 15–16).
    logic ms_clear, ms_lookup_valid, ms_lookup_ready, ms_entry_valid;
    logic ms_row_valid, ms_row_ready, ms_accept_supported;
    logic [1:0] ms_accept_loop_command;
    logic [15:0] ms_stop_target, ms_stop_fallthrough;
    z86_uop_alias_pkg::ms_lookup_t ms_lookup;
    z86_uop_alias_pkg::ms_row_t ms_row;
    logic [5:0] pmu_id_events;
    logic [2:0] pmu_mob_events;
    (* keep_hierarchy = "soft" *) id #(
        .DECODE_WIDTH (DECODE_WIDTH),
        .GSHARE_EN    (GSHARE_EN),
        .LOOP_PRED_EN (LOOP_PRED_EN)
    ) decoder (
        .clk,
        .reset_n,
        .clear(init_valid || backend_frontend_redirect),
        .stream_clear(init_valid || smc_flush || faulted || decoder_stream_clear_q || event_ifu_redirect_q || retirement_ifu_redirect_q),
        .assist_freeze(stream_clear),
        .stop_decode(frontend_stop_decode),
        .event_inject_valid,
        .event_inject_ready,
        .event_vector,
        .event_saved_ip,
        .event_length,
        .ms_clear,
        .ms_lookup_valid,
        .ms_lookup_ready,
        .ms_lookup,
        .ms_entry_valid,
        .ms_row_valid,
        .ms_row_ready,
        .ms_row,
        .ms_accept_supported,
        .ms_accept_loop_command,
        .ms_stop_target,
        .ms_stop_fallthrough,
        .fetch_window(marked_fetch_window),
        .fetch_request_valid(window_request_valid),
        .fetch_cursor_valid(window_cursor_valid),
        .fetch_target_sync(window_target_sync),
        .fetch_request_pc(window_request_pc),
        .waiting_for_marks(window_waiting_marks),
        .redirect_valid(decode_prediction_redirect),
        .redirect_pc(decode_prediction_pc),
        .prefetch_valid(decode_prefetch_valid),
        .prefetch_pc(decode_prefetch_pc),
        .hold_sequential(decode_hold_sequential),
        .hold_target(decode_hold_target),
        .queue_clear(init_valid || backend_stream_clear || decoder_stream_clear_q || event_ifu_redirect_q || retirement_ifu_redirect_q),
        .recovery_active,
        .stream_active(decode_stream_active),
        .cs_base,
        .cs_limit,
        .code32(code32_id),
        .stack32,
        .pe_mode(active_cr0[0]),
        .vm86_mode(active_cr0[0] && rrf_flags[17]),
        .sasz_sync_valid(sync_sasz_pulse),
        .sasz_sync_stack32(sync_sasz_stack32),
        .cs_base_sync_valid(sync_cs_base_pulse),
        .cs_base_sync_value(segment_cs_base),
        .prediction_enabled(predict_enable),
        .branch_primary_valid,
        .branch_primary,
        .branch_secondary_valid,
        .branch_secondary,
        .early_loop_taken,
        .bac_busy,
        .bac_address_valid,
        .bac_address_present,
        .bac_address_secondary,
        .bac_address,
        .bac_result_valid,
        .bac_result_present,
        .bac_result_secondary,
        .bac_result,
        .rsb_used(branch_rsb_used),
        .predictor_clear,
        .predictor_train,
        .predictor_conditional,
        .predictor_taken,
        .predictor_mispredict,
        .predictor_pc,
        .predictor_target,
        .rsb_restore,
        .ghr_restore_val,
        .spec_ghr,
        .return_pin_valid(spec_return_pin_valid),
        .return_pin_pc(spec_return_pin_pc),
        .ret_fast_valid,
        .ret_fast_pc,
        .valid(decode_valid),
        .raw_valid(decode_raw_valid),
        .consume(decode_consume),
        .ops(decode_ops),
        .rat_predec(decode_rat_predec),
        .feedback_token(decode_tokens),
        .info(decode_info),
        .first(decode_first),
        .last(decode_last),
        .pmu_id_events
    );

    (* keep_hierarchy = "soft" *) bac #(.USE_FAST_SPEC_RSB(1'b1)) branch_calculator (
        .clk,
        .reset_n,
        .clear                    (init_valid || backend_frontend_redirect),
        .stream_clear             (init_valid || smc_flush || faulted || decoder_stream_clear_q || event_ifu_redirect_q || retirement_ifu_redirect_q),
        .spec_rsb_push,
        .spec_rsb_pop,
        .spec_rsb_return_pc,
        .rsb_restore,
        .rsb_restore_used,
        .primary_valid            (branch_primary_valid),
        .primary                  (branch_primary),
        .secondary_valid          (branch_secondary_valid),
        .secondary                (branch_secondary),
        .early_redirect_suppress  (early_loop_taken),
        .busy                     (bac_busy),
        .address_valid            (bac_address_valid),
        .address_present          (bac_address_present),
        .address_secondary        (bac_address_secondary),
        .address_result           (bac_address),
        .result_valid             (bac_result_valid),
        .result_present           (bac_result_present),
        .result_secondary         (bac_result_secondary),
        .result                   (bac_result),
        .rsb_used                 (branch_rsb_used),
        .return_pin_valid,
        .return_pin_pc,
        .spec_return_pin_valid,
        .spec_return_pin_pc,
        .ret_fast_valid,
        .ret_fast_pc,
        .fetch_redirect_request   (decode_prediction_request),
        .fetch_redirect_valid     (decode_prediction_redirect),
        .fetch_redirect_pc        (decode_prediction_pc)
    );

    // BTB target adoption follows stage-15 acceptance. BAC correction follows
    // its registered stage-16 address calculation. Pending BAC holds younger
    // decode; either handoff preserves older contexts and the branch's MS tail.
    // Backend recovery still clears speculative decode state and wins priority.
    // Use decode_prediction_request directly so late backend redirects do not
    // round-trip through branch_calculator.clear -> fetch_redirect_valid -> IFU.
    assign frontend_redirect = ifu_backend_redirect || (reset_n && !init_valid && decode_prediction_request);
    assign frontend_redirect_pc = ifu_backend_redirect ? ifu_backend_redirect_pc : decode_prediction_pc;
    // Only a JEU recovery or a BAC redirect retains fetch blocks, so the IFU's
    // restart-line arithmetic reads this PC, which skips the late
    // retirement/fault/event priority of frontend_redirect_pc.
    assign frontend_restart_pc = recovery_accept ? redirect_target : decode_prediction_pc;
    assign frontend_retain_blocks = backend_retain_fetch ||
        (reset_n && !init_valid && decode_prediction_request && !ifu_backend_redirect);

    // Frontend control and rename: stages 20–22.
    assign tag_draining = 33'(next_tag) + 33'd18 > 33'(ROB_TAG_LIMIT);
    // Serializing ops stall allocation (serial_active / serial_busy), not IF/ID.
    // Younger macros should keep filling the ID output queue until the serial
    // instruction retires, then issue. Far/event still stop fetch via registered
    // `event_ifu_redirect_q` / `retirement_ifu_redirect_q` (severing Stage-93 ROB -> IFU).
    assign frontend_stop_fetch = halted || faulted || event_busy ||
        (smc_state inside {SMC_FLUSH, SMC_DRAIN}) ||
        control_protocol.task_committed || control_protocol.post_e7_committed ||
        decoder_stream_clear_q || event_ifu_redirect_q || retirement_ifu_redirect_q;
    assign frontend_stop_decode = frontend_stop_fetch;
    assign backend_frontend_redirect = ifu_backend_redirect;
    // The three-wide decoder exit matches RAT/ALLOC. Unconsumed heads stay
    // resident in the ID queue.
    // Stage 21: compute per-cluster `rs_insert_valid` copies from the 3-bit
    // `{rat_lane_valid, combined_rat_ready_mask, allocation_allowed}` inputs so one LUT
    // does not fan out across 646 ID/RAT/RS/ROB/MOB loads.
    // Stage 21: hardware x87 #NM/#MF gating (eliminates per-op X87_CHECK uops).
    // Serial x87/CR0 writers (MOV CR0, CLTS, FLDCW, FLDENV, FRSTOR, FNINIT, FNCLEX)
    // drain ROB in allocator before younger x87 ops emit; unmasked FCW waits on
    // `cur_fcc.in_rob` inside `fp_rat` (`x87_wait_mf`).
    logic [RENAME_LANES-1:0] x87_wait_mf, x87_trap_nm, x87_trap_mf, x87_trap_any;
    logic x87_trap_hold_q;
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : x87_stage21_gate
        assign x87_wait_mf[lane]  = decode_first[lane] && (decode_info[lane].x87_gate == 2'd2) &&
            active_cr0[5] && (fp_fcw[5:0] != 6'h3f);
        assign x87_trap_nm[lane]  = decode_first[lane] && (decode_info[lane].x87_gate != 2'd0) &&
            (active_cr0[2] || active_cr0[3]);
        assign x87_trap_mf[lane]  = decode_first[lane] && (decode_info[lane].x87_gate == 2'd2) &&
            active_cr0[5] && fp_fsw[7] && !x87_trap_nm[lane];
        assign x87_trap_any[lane] = x87_trap_nm[lane] || x87_trap_mf[lane];
    end
    // Stage 21: after injecting a 1-uop #NM/#MF fault on lane 0, freeze IDQ
    // dequeue until ROB retires the fault and flushes any remaining macro uops.
    always_ff @(posedge clk) begin : x87_trap_hold_reg
        if (!reset_n || init_valid || rat_clear || backend_stream_clear)
            x87_trap_hold_q <= 1'b0;
        else if (rs_insert_valid[0] && x87_trap_any[0])
            x87_trap_hold_q <= 1'b1;
    end
    assign fp_ready_mask[0] = (!fp_stall[0] || x87_trap_any[0]) && !x87_trap_hold_q;
    for (genvar lane = 1; lane < RENAME_LANES; lane++) begin : gen_fp_ready_mask
        if (lane == 1) begin : l1
            assign fp_ready_mask[1] = fp_ready_mask[0] && !fp_stall[1] && !x87_trap_any[0] && !x87_trap_any[1];
        end else begin : ln
            assign fp_ready_mask[lane] = fp_ready_mask[lane - 1] && !fp_stall[lane] && !x87_trap_any[lane];
        end
    end
    // US5852726 / Ch.7 Fig. 7.12: FXCH executes purely in fRAT at Stage 21 and
    // unconditional direct U_JMP resolves locally in Stage-15 MS; both complete
    // at ROB allocation without consuming an RS slot or execution port cycle.
    logic [RENAME_LANES-1:0] fxch_zero_exec, rat_eff_ready_mask;
    logic [RENAME_LANES-1:0] rat_eff_a_high8, rat_eff_b_high8, rat_eff_merge_from_b, rat_eff_merge_b_addr;
    logic [1:0]              rat_eff_merge_mode[RENAME_LANES];
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : detect_zero_exec_fxch
        assign fxch_zero_exec[lane] = is_zero_exec_uop(emitting_uop[lane].kind,
                                                       emitting_uop[lane].op);
        assign rat_eff_ready_mask[lane]   = (lane == 0) ? (rat_ready_mask[0] || x87_trap_any[0]) : rat_ready_mask[lane];
        assign rat_eff_a_high8[lane]      = (lane == 0 && x87_trap_any[0]) ? 1'b0  : rat_a_high8[lane];
        assign rat_eff_b_high8[lane]      = (lane == 0 && x87_trap_any[0]) ? 1'b0  : rat_b_high8[lane];
        assign rat_eff_merge_mode[lane]   = (lane == 0 && x87_trap_any[0]) ? 2'd0  : rat_merge_mode[lane];
        assign rat_eff_merge_from_b[lane] = (lane == 0 && x87_trap_any[0]) ? 1'b0  : rat_merge_from_b[lane];
        assign rat_eff_merge_b_addr[lane] = (lane == 0 && x87_trap_any[0]) ? 1'b0  : rat_merge_b_addr[lane];
    end
    assign combined_rat_ready_mask = rat_eff_ready_mask & fp_ready_mask;
    assign rs_insert_valid_id  = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign rs_insert_valid_rat = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign rs_insert_valid_rs  = (rat_lane_valid & combined_rat_ready_mask & allocation_allowed) & ~fxch_zero_exec;
    assign rs_insert_valid_rob = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign rs_insert_valid_mob = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign decode_consume = RENAME_LANES'(rs_insert_valid_id);
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : decode_exit
        assign template_pending[lane] = decode_valid[lane];
        assign emitting_feedback_token[lane] = decode_tokens[lane];
        assign template_first[lane] = decode_first[lane];
        assign decode_fp_predec[lane] = decode_rat_predec[lane].fp_dec;
        assign emitting_int_predec[lane] = decode_rat_predec[lane].int_dec;
        if (lane == 0) begin : lane0_x87_trap
            assign emitting_uop[0] = x87_trap_any[0] ?
                bad_uop(x87_trap_nm[0] ? BAD_X87_NM : BAD_X87_MF) : decode_ops[0];
            assign template_last[0] = x87_trap_any[0] ? 1'b1 : decode_last[0];
            // Stage 21: redirect trapping x87 macro BOM to a 1-uop serial #NM/#MF fault.
            always_comb begin : x87_trap_info0
                queue_info[0] = decode_info[0];
                if (x87_trap_any[0]) begin
                    queue_info[0].count           = 5'd1;
                    queue_info[0].loads           = 5'd0;
                    queue_info[0].stores          = 5'd0;
                    queue_info[0].serial          = 1'b1;
                    queue_info[0].md              = 1'b0;
                    queue_info[0].flags_state     = 1'b0;
                    queue_info[0].streaming       = 1'b0;
                    queue_info[0].buffered_stores = 1'b0;
                    queue_info[0].branch          = 1'b0;
                    queue_info[0].conditional     = 1'b0;
                    queue_info[0].fault_prefix    = 1'b0;
                end
            end
        end else begin : lane_n_normal
            assign emitting_uop[lane] = decode_ops[lane];
            assign template_last[lane] = decode_last[lane];
            assign queue_info[lane] = decode_info[lane];
        end
    end
    // Stage 21 resolves RAT names and atomically allocates ROB/RS/MOB rows.
    (* keep_hierarchy = "soft" *) allocator #(.ROB_TAG_LIMIT(ROB_TAG_LIMIT)) allocator (
        .clk,
        .reset_n,
        .init_valid,
        .rat_clear,
        .single_step,
        .halted,
        .faulted,
        .recovery_active,
        .recovery_accept,
        .recovery_cutoff,
        .retirement_redirect(retirement_redirect || decoder_stream_clear_q || event_ifu_redirect_q || retirement_ifu_redirect_q),
        .retirement_serial_release,
        .commit_store_id_next,
        .commit_store_id_out,
        .retirement_muldiv_release,
        .retirement_flags_state_release,
        .rob_restart,
        .tag_draining,
        .replay_serialize(replay_serialize_q || control_protocol.task_committed || control_protocol.post_e7_committed),
        .replay_exec_idle(rob_exec_idle),
        .stream_element_open,
        .sb_spill_request,
        .sb_spill_macro,
        .rob_used,
        .rob_tail,
        .allocated_loads,
        .allocated_stores,
        .lb_used,
        .sb_used,
        .lb_reserve_ready,
        .sb_reserve_ready,
        .writes_drained,
        .rs_free_valid,
        .rs_free_index,
        .backend_stream_clear,
        .stream_active(decode_stream_active),
        .template_pending,
        .queue_info,
        .stream_clear,
        .recovery_release,
        .rename_active_q,
        .streaming_active,
        .serial_active,
        .md_reserved,
        .flags_state_busy,
        .flags_state_tag,
        .next_tag,
        .emitting_tag,
        .emitting_uop,
        .emitting_feedback_token,
        .template_first,
        .template_last,
        .template_index,
        .template_macro_slot,
        .template_macro_tag,
        .decode_accept,
        .macro_reservation,
        .macro_prediction,
        .macro_rsb_used,
        .macro_train_ghr,
        .macro_restore_ghr,
        .rs_insert_valid,
        .rs_insert_index,
        .rs_insert_entry,
        .rob_install_metadata,
        .allocation_candidate (rat_lane_valid),
        .allocation_allowed,
        .rat_a_high8          (rat_eff_a_high8),
        .rat_b_high8          (rat_eff_b_high8),
        .rat_merge_mode       (rat_eff_merge_mode),
        .rat_merge_from_b     (rat_eff_merge_from_b),
        .rat_merge_b_addr     (rat_eff_merge_b_addr),
        .rat_ready_mask       (combined_rat_ready_mask),
        .renamed_a            (effective_renamed_a),
        .renamed_b            (effective_renamed_b),
        .renamed_flags_tag    (effective_flags_tag),
        .fp_dest_valid        (fp_dest_valid & ~RENAME_LANES'(x87_trap_any[0])),
        .fp_dest_phys,
        .fp_retire_out,
        .fp_spec_top,
        .fp_st0_empty
    );
    // US5574871 Figs. 5 and 11: each branch uop's pDst indexes a BIT row.
    // Store linear NLIP before real-mode IP wrapping, so NLIP-1 still names
    // the last instruction byte when the fall-through offset becomes zero.
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : branch_bit_inputs
        assign branch_bit_install_valid[lane] = rs_insert_valid[lane] &&
            emitting_uop[lane].kind == U_BR && macro_reservation[lane].branch;
        assign branch_bit_install_nlip[lane] = cs_base + macro_reservation[lane].pc +
            32'(macro_reservation[lane].length);
    end
    assign macro_dispatch_nextip = branch_bit_dispatch_valid ?
        ((branch_bit_dispatch_nlip - cs_base) & (code32 ? 32'hffff_ffff : 32'h0000_ffff)) : 32'd0;
`ifndef SYNTHESIS
    // 32: BIT's delayed stage-22 install must precede branch operand capture.
    always_ff @(posedge clk) if (reset_n && execution_capture[SINGLE_ALU ? PORT_P0 : PORT_P1] &&
            execution_input[SINGLE_ALU ? PORT_P0 : PORT_P1].u.kind == U_BR && !macro_dispatch_streaming) begin
        assert (branch_bit_dispatch_valid)
            else $fatal(1, "Branch RS dispatch lacks its pDst-indexed BIT record");
        for (int lane = 0; lane < RENAME_LANES; lane++)
            assert (!(btb.branch_ip_table.pending_valid[lane] &&
                btb.branch_ip_table.pending_tag[lane] == dispatch_tag[SINGLE_ALU ? PORT_P0 : PORT_P1]))
                else $fatal(1, "Branch dispatch precedes its delayed BIT installation");
    end
`endif
    logic [RETIRE_LANES-1:0] rat_retire_dest_valid;
    for (genvar r = 0; r < RETIRE_LANES; r++) begin : gen_rat_retire_dest_valid
        assign rat_retire_dest_valid[r] = (rrf_destination[r] != 6'(NONE));
    end
    // RAT is the stage-21 physical map owner. The allocation stage supplies
    // requests; the map resolves PSrcs and retires tags independently.
    (* keep_hierarchy = "soft" *) rat #(
        .LANES(RENAME_LANES),
        .RETIRE_LANES(RETIRE_LANES),
        .ENABLE_PARTIAL_MERGE(1'b1),
        .PREFIX_RETIRE(1'b1),
        .USE_PREDEC(RENAME_LANES >= 2)
    ) rename_maps (
        .clk,
        .reset_n,
        .clear                    (init_valid || rat_clear),
        .accept                   (rs_insert_valid_rat & ~RENAME_LANES'(x87_trap_any[0])),
        .lane_valid               (decode_raw_valid),

        .emitting_uop             (decode_ops),
        .predec_int               (emitting_int_predec),
        .destination_tag          (emitting_tag),

        .flags_stall              (rat_flags_stall),
        .partial_register_stall   (rat_partial_stall),
        .ready_mask               (rat_ready_mask),
        .source_a_psrc            (rat_a_psrc),
        .source_b_psrc            (rat_b_psrc),
        .source_a_stall           (rat_a_stall),
        .source_b_stall           (rat_b_stall),
        .source_a_high8           (rat_a_high8),
        .source_b_high8           (rat_b_high8),
        .merge_mode               (rat_merge_mode),
        .merge_from_b             (rat_merge_from_b),
        .merge_b_addr             (rat_merge_b_addr),
        .load_rrf_merge_mode      (rat_load_rrf_merge_mode),
        .load_rrf_merge_gpr       (rat_load_rrf_merge_gpr),
        .flags_psrc               (rat_flags_psrc),

        .renamed_a,
        .renamed_b,
        .renamed_flags_in_rob,
        .renamed_flags_local,
        .renamed_flags_tag,
        .retire_valid             (rat_retire),
        .retire_destination_valid (rat_retire_dest_valid),
        .retire_flags             (rat_retire_flags_raw),
        .retire_destination       (rrf_destination),
        .retire_tag               (rat_retire_tag),
        .rrf_hi24_zero,
        .rrf_hi16_zero,
        .rrf_hi8_zero,
        .code32
    );
    // Floating-point stack RAT and retirement RfRAT (Shen & Lipasti Fig. 7.12; US5852726).
    // Feed raw `decode_ops` directly so late `x87_trap_any[0]` (from `decode_info[0]`)
    // stays off the 3-lane fRAT -> RS rename cone; suppress lane-0 fRAT commit on trap.
    (* keep_hierarchy = "soft" *) fp_rat #(
        .LANES(RENAME_LANES),
        .RETIRE_LANES(RETIRE_LANES),
        .USE_PREDEC(RENAME_LANES >= 2)
    ) fp_rename_maps (
        .clk,
        .reset_n,
        .init_valid,
        .clear                (rat_clear),
        .lane_valid           (decode_raw_valid),
        .accept               (rs_insert_valid_rat & ~RENAME_LANES'(x87_trap_any[0])),
        .ready_mask           (combined_rat_ready_mask),
        .emitting_uop         (decode_ops),
        .predec_fp            (decode_fp_predec),
        .destination_tag      (emitting_tag),
        .fp_fcw               (fp_fcw),
        .x87_wait_mf          (x87_wait_mf),
        .fp_a_psrc,
        .fp_b_psrc,
        .fp_a_is_stack,
        .fp_b_is_stack,
        .fp_dest_valid,
        .fp_dest_phys,
        .fp_retire_out,
        .fp_spec_top,
        .fp_st0_empty,
        .fp_stack_fault,
        .fp_stall,
        .retire_valid         (rat_retire),
        .retire_suppressed    (rat_retire_suppressed),
        .retire_tag           (rat_retire_tag),
        .retire_fp            (rat_retire_fp),
        .retire_fp_dest_valid (rat_retire_fp_dest_valid),
        .retire_fp_dest_phys  (rat_retire_fp_dest_phys),
        .retire_fcc_mask      (rat_retire_fcc_mask),
        .retire_fsw_top       (rat_retire_fsw_top),
        .retire_creg_1a3_valid(fp_1a3_we),
        .retire_creg_1a3_data (fp_1a3_wdata),
        .publish              (fp_publish_out),
        .discard              (fp_discard_out),
        .retire_rrf_fp_slot   (fp_retire_rrf_slot),
        .rfrat_out            (fp_rfrat),
        .arch_top_out         (fp_arch_top),
        .arch_occ_out         (fp_arch_occ),
        .ret_occ_out          (fp_ret_occ)
    );
    // Stage 21: accepted RAT names and the parallel ID-queue AIMM input.
    // RS owns their 21L registers; ROB owns the 22H register-file selection.
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : issue_sources
        wire trap_lane0 = (lane == 0) && x87_trap_any[0];
        wire eff_fl_loc = !trap_lane0 && renamed_flags_local[lane];
        assign effective_renamed_a[lane] = (trap_lane0 || (emitting_uop[lane].kind == U_FP && emitting_uop[lane].op == FP_OP_FXCH)) ?
            '{imm: 1'b1, name: '0} :
            (fp_a_is_stack[lane] ? '{imm: 1'b0, name: fp_a_psrc[lane]} : renamed_a[lane]);
        assign effective_renamed_b[lane] = (trap_lane0 || (emitting_uop[lane].kind == U_FP && emitting_uop[lane].op == FP_OP_FXCH)) ?
            '{imm: 1'b1, name: '0} :
            (fp_b_is_stack[lane] ? '{imm: 1'b0, name: fp_b_psrc[lane]} : renamed_b[lane]);
        assign effective_flags_in_rob[lane] = trap_lane0 ? 1'b0 : (eff_fl_loc ?
            (!effective_renamed_a[lane].imm && !effective_renamed_a[lane].name.rrf) :
            renamed_flags_in_rob[lane]);
        assign effective_flags_tag[lane] = trap_lane0 ? uop_tag_t'(0) : (eff_fl_loc ?
            (effective_flags_in_rob[lane] ? uop_tag_t'(effective_renamed_a[lane].name.address) : uop_tag_t'(0)) :
            renamed_flags_tag[lane]);
        assign rs_insert_sources[lane] = '{a:effective_renamed_a[lane], b:effective_renamed_b[lane],
            flags_in_rob:effective_flags_in_rob[lane], flags_local:eff_fl_loc,
            flags_tag:effective_flags_tag[lane]};
        assign rs_insert_immediate[lane] = '{value:emitting_uop[lane].immediate,
            rom:emitting_uop[lane].immediate_rom,
            a_payload:emitting_uop[lane].a.selector == LITERAL_PAYLOAD,
            b_payload:emitting_uop[lane].b.selector == LITERAL_PAYLOAD};
        assign macro_close_count[lane] = template_index[lane] + 5'd1;
    end
    // Stage 21: one reservation port per memory owner. Allocation truncates the
    // prefix before a second load or STD; either lane may own the port.
    always_comb begin : memory_reservations
        load_reserve = 0;
        load_reserve_rrf_merge_mode = 2'd0;
        load_reserve_rrf_merge_gpr  = 3'd0;
        store_reserve = 0;
        load_reserve_tag = 0;
        store_reserve_tag = 0;
        store_reserve_macro = 0;
        store_reserve_size = 0;
        store_reserve_id = 0;
        serial_admitted = 0;
        for (int lane = 0; lane < RENAME_LANES; lane++) begin
            serial_admitted |= decode_accept[lane] && macro_reservation[lane].serial;
            if (rs_insert_valid_mob[lane] && emitting_uop[lane].kind == U_LD) begin
                load_reserve = 1;
                load_reserve_tag = emitting_tag[lane];
                load_reserve_rrf_merge_mode = rat_load_rrf_merge_mode[lane];
                load_reserve_rrf_merge_gpr  = rat_load_rrf_merge_gpr[lane];
            end
            if (rs_insert_valid_mob[lane] && emitting_uop[lane].kind == U_STD) begin
                store_reserve = 1;
                store_reserve_tag = emitting_tag[lane];
                store_reserve_macro = template_macro_tag[lane];
                store_reserve_size = emitting_uop[lane].size;
                // The RS payload carries the rolling 4-bit SB store identity.
                store_reserve_id = rs_insert_entry[lane].u.op;
            end
        end
    end
    logic        load_wake_valid, load_bypass_valid, load_bypass_int_valid;
    uop_tag_t    load_wake_tag, load_bypass_int_tag;
    logic        md_wake_valid;
    uop_tag_t    md_wake_tag;
    writeback_t  load_bypass_payload;
    logic [63:0] load_bypass_int_data;
    logic [5:0]  dispatch_macro_slot_p1, next_dispatch_macro_slot_p1;
    // RS owns stages 21/22 storage and 31/32 scheduling/dispatch.
    (* keep_hierarchy = "soft" *) rs reservation_station (
        .clk (clk),
        .reset_n (reset_n),
        .init_valid (init_valid),
        .rat_clear (rat_clear),
        .faulted (faulted),
        .halted (halted),
        .recovery_active (recovery_active),
        .recovery_cutoff (recovery_cutoff),
        .rs_insert_valid (rs_insert_valid_rs),
        .rs_insert_index (rs_insert_index),
        .rs_insert_entry (rs_insert_entry),
        .rs_insert_sources (rs_insert_sources),
        .rs_insert_immediate (rs_insert_immediate),
        .rs_insert_macro_slot (template_macro_slot),
        .rs_free_valid (rs_free_valid),
        .rs_free_index (rs_free_index),
        .source_request (source_request),
        .source_response (source_response),
        .source_pending (source_pending),
        .wb_valid (rob_wb_accepted),
        .wb_payload (wb_rs_payload),
        .early0_valid ((wb_grants[WB_INTEGER] &&
                        is_integer_early_wake_ok(execution_payload[PORT_P0], 1'b0)) ||
                       (wb_grants[WB_MULDIV] && md_candidate.fault == 8'd0)),
        .early0_payload (wb_grants[WB_MULDIV] ? md_candidate : integer_candidate),
        .early1_valid (!SINGLE_ALU && wb_grants[WB_INTEGER1] &&
                       is_integer_early_wake_ok(execution_payload[PORT_P1], 1'b1)),
        .early1_payload (integer1_candidate),
        .early2_valid (wb_grants[WB_LOAD] && load_candidate.fault == 8'd0),
        .early2_payload (load_candidate),
        .eu_bypass0_valid (execution_valid[PORT_P0] && !execution_kill[PORT_P0] &&
                           is_eu_bypass_producer(execution_payload[PORT_P0].u) &&
                           ((execution_payload[PORT_P0].flags_valid & execution_payload[PORT_P0].u.required_flags) ==
                            execution_payload[PORT_P0].u.required_flags)),
        .eu_bypass0_payload (integer_candidate),
        .eu_bypass1_valid (!SINGLE_ALU && execution_valid[PORT_P1] && !execution_kill[PORT_P1] &&
                           is_eu_bypass_producer(execution_payload[PORT_P1].u) &&
                           !is_port0_only_uop(execution_payload[PORT_P1].u.kind, execution_payload[PORT_P1].u.op) &&
                           execution_payload[PORT_P1].u.size != 2'd3 &&
                           ((execution_payload[PORT_P1].flags_valid & execution_payload[PORT_P1].u.required_flags) ==
                            execution_payload[PORT_P1].u.required_flags)),
        .eu_bypass1_payload (integer1_candidate),
        .load_wake_valid    (load_wake_valid),
        .load_wake_tag      (load_wake_tag),
        .eu_bypass2_valid    (load_bypass_valid),
        .eu_bypass2_payload  (load_bypass_payload),
        .eu_bypass2_int_valid(load_bypass_int_valid),
        .eu_bypass2_int_tag  (load_bypass_int_tag),
        .eu_bypass2_int_data (load_bypass_int_data),
        .md_wake_valid       (md_wake_valid),
        .md_wake_tag         (md_wake_tag),
        .eu_bypass3_valid    (md_resp && md_candidate.fault == 8'd0),
        .eu_bypass3_payload  (md_candidate),
        .flags_state_busy (flags_state_busy),
        .flags_state_tag (flags_state_tag),
        .rob_oldest_tag (rob_oldest_tag),
        .md_ready (md_ready),
        .md_reserved (md_reserved),
        .fp_div_ready (fp_div_ready),
        .paired_store_ready (paired_store_ready),
        .paired_store_tag (paired_store_tag),
        .issue_live (issue_live),
        .issue_macro_match (issue_macro_match),
        .dispatch_tag (dispatch_tag),
        .dispatch_macro_slot_p1 (dispatch_macro_slot_p1),
        .next_dispatch_macro_slot_p1 (next_dispatch_macro_slot_p1),
        .dispatch_macro (dispatch_macro),
        .dispatch_live (dispatch_live),
        .macro_dispatch_nextip (macro_dispatch_nextip),
        .macro_dispatch_predicted (macro_dispatch_predicted),
        .macro_dispatch_conditional (macro_dispatch_conditional),
        .macro_dispatch_streaming (macro_dispatch_streaming),
        .macro_dispatch_branch_type (macro_dispatch_branch_type),
        .branch_bit_dispatch_rsb_used (branch_bit_dispatch_rsb_used),
        .branch_bit_dispatch_train_ghr (branch_bit_dispatch_train_ghr),
        .branch_bit_dispatch_restore_ghr (branch_bit_dispatch_restore_ghr),
        .branch_bit_dispatch_nlip (branch_bit_dispatch_nlip),
        .macro_dispatch_branch_target (macro_dispatch_branch_target),
        .macro_dispatch_last_tag (macro_dispatch_last_tag),
        .branch_type_q (branch_type_q),
        .branch_rsb_used_q (branch_rsb_used_q),
        .branch_train_ghr_q (branch_train_ghr_q),
        .branch_restore_ghr_q (branch_restore_ghr_q),
        .branch_nextip_q (branch_nextip_q),
        .branch_nlip_q (branch_nlip_q),
        .branch_prediction_q (branch_prediction_q),
        .branch_conditional_q (branch_conditional_q),
        .branch_streaming_q (branch_streaming_q),
        .branch_static_target_q (branch_static_target_q),
        .branch_last_tag_q (branch_last_tag_q),
        .execution_valid (execution_valid),
        .execution_kill (execution_kill),
        .execution_payload (execution_payload),
        .execution_consume (execution_consume),
        .address_ready (address_ready),
        .sta_ready (sta_ready),
        .execution_capture (execution_capture),
        .execution_input (execution_input),
        .issue_drained (issue_drained)
    );


    logic [5:0] pmc_inc0, pmc_inc1;
    logic [31:0] perfevtsel0, perfevtsel1;
    // Execution cluster: integer execution unit (US5721855 Fig. 1 IEU 144).
    (* keep_hierarchy = "soft" *) ieu #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .ENABLE_LEGACY_619 (z86_microcode_image_pkg::ENABLE_LEGACY_619)
    ) ieu (
        .clk, .reset_n, .init_valid, .init_vm(init_flags[17]), .rat_clear,
        .segment_discard(segment_discard && !assist_request),
        .execution_payload, .execution_valid, .execution_kill,
        .branch_nextip_q, .branch_nlip_q, .branch_prediction_q, .branch_static_target_q,
        .branch_conditional_q, .branch_streaming_q, .branch_type_q, .branch_rsb_used_q,
        .branch_train_ghr_q, .branch_restore_ghr_q,
        .branch_last_tag_q,
        .cr0(active_cr0), .cr3_out(cr3_val), .cr4_out(cr4_val), .cr0_write_valid, .cr0_write_data,
        .cpl_write_valid, .cpl_write_value,
        .rrf_flags, .system_flags_written, .eflags, .cs_base,
        .segment_cs_base, .segment_cs_limit, .segment_cpl(active_cpl), .control_protocol, .segments, .a20_enable,
        .device_mmio_enable, .device_mmio_base, .device_mmio_mask, .protect_uma, .serial_active,
        .single_step,
        .pmc_inc0, .pmc_inc1, .perfevtsel0, .perfevtsel1,
        .wb_grants, .integer_candidate, .integer_supported,
        .integer1_candidate, .integer1_supported, .md_candidate,
        .md_response_live (1'b1),
        .md_execute_ready, .md_req, .md_ready, .fp_div_ready, .p0_async_accept,
        .md_resp, .md_rtag, .md_drained, .md_wake_valid, .md_wake_tag,
        .recovery_accept, .branch_resolved, .branch_tag, .branch_redirect, .redirect_tag, .redirect_last_tag,
        .redirect_target, .predictor_train, .predictor_conditional, .predictor_type,
        .predictor_taken, .predictor_mispredict, .predictor_pc, .predictor_ghr, .predictor_target,
        .rsb_restore, .rsb_restore_used, .ghr_restore_val,
        .retirement_serial_release, .desc_lookup_sel, .sasz_sync_consume(sync_sasz_pulse),
        .hw_db_we, .hw_db_conditions,
        .hw_cr2_we, .hw_cr2_data,
        .native_event_seed, .native_event_reg37(32'hb000_0004),
        .far_branch_valid, .far_branch_tag, .far_branch_cs,
        .event_flags,
        .dr0_out(dr0), .dr1_out(dr1), .dr2_out(dr2), .dr3_out(dr3), .dr6_out(dr6_unused), .dr7_out(dr7),
        .debugctl_btf, .altdr6_bt_armed, .sasz_override_pending, .sasz_override_stack32,
        .itlb_inv_valid, .itlb_inv_cmd,
        .live_reg37, .tentative_vm,
        .fp_fcw, .fp_fsw, .fp_ftw, .fp_arch_occ(fp_ret_occ), .fp_fop, .fp_fdp_linear, .fp_cfg_130, .fp_dp_invalid,
        .fp_fcw_we, .fp_fcw_wdata, .fp_1a3_we, .fp_1a3_wdata,
        .fp_1ca_we, .fp_1ca_wdata, .fp_1cb_we, .fp_1cb_wdata,
        .fp_130_we, .fp_130_wdata, .fp_134_we, .fp_134_wdata
    );
    // Issue cluster: microcode sequencer (US5721855 Fig. 1 MS 128, Fig. 10).
    // No keep_hierarchy: its registered lane-ROM row feeds decoder 840's alias
    // muxes directly, and a kept boundary here cost about 390 LUTs in
    // synthesis (v12-p4-ms against v12-p4-ms-flat).
    ms ms (
        .clk, .reset_n,
        .clear               (ms_clear),
        .lookup_valid        (ms_lookup_valid),
        .lookup_ready        (ms_lookup_ready),
        .lookup              (ms_lookup),
        .entry_valid         (ms_entry_valid),
        .row_valid           (ms_row_valid),
        .row_ready           (ms_row_ready),
        .row                 (ms_row),
        .accept_supported    (ms_accept_supported),
        .accept_loop_command (ms_accept_loop_command),
        .stop_target         (ms_stop_target),
        .stop_fallthrough    (ms_stop_fallthrough),
        .resolution_clear    (init_valid || rat_clear),
        .squash_valid        (recovery_active), .squash_cutoff(recovery_cutoff),
        .result_valid        (wb_grants[SINGLE_ALU ? WB_INTEGER : WB_INTEGER1] && has_ms_feedback(execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.kind, execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.op)),
        .result_is_loop      (execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.kind == U_SYSTEM && execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.op == SYSTEM_MS_COUNT),
        .result_wait_retire  (1'b0),
        .retire_valid        (ms_checkpoint),
        .retire_tag          (checkpoint_tag),
        .result_ready        (micro_result_ready),
        .result_tag          (execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].tag),
        .result_token        (execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.address.displacement),
        .result_data         ({!(execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].flags[0] ||
                                 (execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.required_flags[3] && execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].flags[3])),
                               SINGLE_ALU ? integer_candidate.data[31:0] : integer1_candidate.data[31:0]}),
        .drained             (micro_result_drained)
    );
    // Memory: address generation and stages 40–43.
    // 33->41: pre-register older-ROB-fault flags alongside AGU payload latches so Stage-41
    // `memory_fault` / `sta_fault` never traverse `payload_reg[tag] -> ROB -> MOB -> AGU` (27 lvls).
    logic     rob_oldest_fault_valid_d, rob_memory_fault_q, rob_sta_fault_q;
    uop_tag_t rob_oldest_fault_tag_d;
    always_ff @(posedge clk) begin : stage33_rob_fault_regs
        if (!reset_n || init_valid || rat_clear || rob_restart) begin
            rob_memory_fault_q <= 1'b0;
            rob_sta_fault_q    <= 1'b0;
        end else begin
            logic p2_in_fault, p2_held_fault, p3_in_fault, p3_held_fault;
            p2_in_fault   = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < execution_input[PORT_P2].tag);
            p2_held_fault = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < memory_payload.tag);
            p3_in_fault   = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < execution_input[PORT_P3].tag);
            p3_held_fault = rob_oldest_fault_valid_d && (rob_oldest_fault_tag_d < sta_payload.tag);
            rob_memory_fault_q <= address_ready ? p2_in_fault : p2_held_fault;
            rob_sta_fault_q    <= SHARED_AGU ? (address_ready ? p2_in_fault : p2_held_fault) :
                                               (sta_ready     ? p3_in_fault : p3_held_fault);
        end
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear) begin
        if (memory_valid)
            assert (rob_memory_fault_q == rob_memory_fault)
                else $fatal(1, "rob_memory_fault_q (%b) diverged from rob_memory_fault (%b)",
                            rob_memory_fault_q, rob_memory_fault);
        if (sta_valid)
            assert (rob_sta_fault_q == rob_sta_fault)
                else $fatal(1, "rob_sta_fault_q (%b) diverged from rob_sta_fault (%b)",
                            rob_sta_fault_q, rob_sta_fault);
    end
`endif
    assign memory_fault = rob_memory_fault_q || memory_payload.fault != 0;
    assign sta_fault = rob_sta_fault_q || sta_payload.fault != 0;
    assign execution_consume[PORT_P2] = 1'b0;
    assign execution_consume[PORT_P3] = 1'b0;
    assign execution_consume[PORT_P4] = std_consume;
    // Execution cluster: address generation unit (US5721855 Fig. 1 AGU 146).
    (* keep_hierarchy = "soft" *) agu #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .WB_CACHEABLE      (WB_CACHEABLE),
        .CACHEABLE_LIMIT   (CACHEABLE_LIMIT)
    ) agu (
        .clk, .reset_n, .init_valid, .init_seg, .rat_clear, .faulted, .halted,
        .tag_restart (rob_restart),
        .recovery_active, .recovery_cutoff,
        .execution_capture, .execution_input, .address_ready, .sta_ready,
        .df(rrf_flags[10]),
        .pe_mode(active_cr0[0]),
        .paging_enable(paging_enable),
        .vm86_mode(active_cr0[0] && tentative_vm),
        .committed_vm86(active_cr0[0] && eflags[17]),
        .live_reg37,
        .cr0_am(active_cr0[18]),
        .cr4_de(cr4_val[3]),
        .dr0, .dr1, .dr2, .dr3, .dr7,
        .sasz_override_pending, .sasz_override_stack32,
        .checkpoint_publish,
        .eflags_ac(rrf_flags[18]),
        .cpl_write_valid, .cpl_write_value,
        .a20_enable, .protect_uma, .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
        .memory_valid, .memory_payload_valid_raw, .address_drained, .memory_consume, .memory_payload, .memory_fault_error, .memory_wp_hits,
        .sta_valid, .sta_payload_valid_raw, .sta_drained, .sta_consume, .sta_payload, .sta_fault_error, .sta_wp_hits,
        .memory_execute, .memory_fault, .segment_discard, .assist_preserve(assist_request && !faulted), .status_accept, .rrf_publish,
        .retirement_release_macro, .segment_legacy_valid, .segment_legacy_tag,
        .segment_legacy_macro, .far_branch_cs,
        .segment_result_valid, .segment_candidate, .segment_fault_error,
        .segment_prepared, .segment_owned,
        .segment_idle_owned, .segment_prepared_tag,
        .segment_prepared_macro, .segment_code_changed, .segment_cs_base, .segment_cs_limit,
        .desc_lookup_sel_out(desc_lookup_sel),
        .fp_fcs, .fp_fds, .fp_data_base, .seg_fcs_we, .seg_fds_we, .seg_fp_dbase_we, .seg_fp_sel_data, .seg_fp_dbase_data,
        .fp_dp_ld_we, .fp_dp_ld_tag, .fp_dp_ld_offset, .fp_dp_ld_linear, .fp_dp_ld_sel,
        .fp_dp_sta_we, .fp_dp_sta_tag, .fp_dp_sta_offset, .fp_dp_sta_linear, .fp_dp_sta_sel,
        .segment_drained,
        .sync_cs_base_pulse, .sync_sasz_pulse, .sync_sasz_stack32,
        .segments, .cs_base, .cs_base_p16, .cs_base_ifu_rep, .cs_base_p16_ifu_rep,
        .cs_limit, .code32, .cs_d_bit, .stack32, .committed_cpl, .active_cpl
    );
    // 32->33: the store-data port carries only STD, and integer early wakeup never fires on a fault.
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid && execution_valid[PORT_P4] && !execution_kill[PORT_P4])
            assert (execution_payload[PORT_P4].u.kind == U_STD)
            else $fatal(1, "Non-STD used the store-data port");
`ifndef SYNTHESIS
        if (reset_n && !init_valid && wb_grants[WB_INTEGER] && rob_query[RP_INTEGER].valid &&
            is_integer_early_wake_ok(execution_payload[PORT_P0], 1'b0))
            assert (integer_candidate.fault == 8'd0)
            else $fatal(1, "early0_valid asserted on faulting P0 integer uop");
        if (reset_n && !init_valid && wb_grants[WB_INTEGER1] && rob_query[RP_INTEGER1].valid &&
            is_integer_early_wake_ok(execution_payload[PORT_P1], 1'b1))
            assert (integer1_candidate.fault == 8'd0)
            else $fatal(1, "early1_valid asserted on faulting P1 integer uop");
        if (reset_n && !init_valid && execution_valid[PORT_P0] && !execution_kill[PORT_P0] &&
            is_eu_bypass_producer(execution_payload[PORT_P0].u) &&
            ((execution_payload[PORT_P0].flags_valid & execution_payload[PORT_P0].u.required_flags) ==
             execution_payload[PORT_P0].u.required_flags))
            assert (integer_candidate.fault == 8'd0)
            else $fatal(1, "eu_bypass0_valid asserted on faulting P0 integer uop");
        if (reset_n && !init_valid && execution_valid[PORT_P1] && !execution_kill[PORT_P1] &&
            is_eu_bypass_producer(execution_payload[PORT_P1].u) &&
            !is_port0_only_uop(execution_payload[PORT_P1].u.kind, execution_payload[PORT_P1].u.op) &&
            execution_payload[PORT_P1].u.size != 2'd3 &&
            ((execution_payload[PORT_P1].flags_valid & execution_payload[PORT_P1].u.required_flags) ==
             execution_payload[PORT_P1].u.required_flags))
            assert (integer1_candidate.fault == 8'd0)
            else $fatal(1, "eu_bypass1_valid asserted on faulting P1 integer uop");
`endif
    end
    assign memory_consume = mob_memory_consume || (segment_result_valid && status_accept);
    assign sta_consume = sta_mob_consume;
    (* keep_hierarchy = "soft" *) mob #(
        .WIDE_DCU          (WIDE_DCU),
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .WB_CACHEABLE      (WB_CACHEABLE),
        .LOW_1MB_UC_MASK   (LOW_1MB_UC_MASK),
        .CACHEABLE_LIMIT   (CACHEABLE_LIMIT)
    ) mob (
        .clk,
        .reset_n,
        .init_valid,
        .rat_clear,
        .rob_restart,
        .a20_enable,
        .protect_uma,
        .paging_enable      (paging_enable),
        .cr0_wp             (active_cr0[16]),
        .cr4_pge            (cr4_val[7]),
        .device_mmio_enable,
        .device_mmio_base,
        .device_mmio_mask,
        .d0_nonspec,
        .d1_nonspec,
        .lb_reserve                (load_reserve),
        .lb_reserve_rrf_merge_mode (load_reserve_rrf_merge_mode),
        .lb_reserve_rrf_merge_gpr  (load_reserve_rrf_merge_gpr),
        .rrf_working_gpr           (rrf_working_gpr),
        .sb_reserve                (store_reserve),
        .emitting_tag       (load_reserve_tag),
        .sb_reserve_tag     (store_reserve_tag),
        .sb_reserve_macro   (store_reserve_macro),
        .sb_reserve_size    (store_reserve_size),
        .sb_reserve_id      (store_reserve_id),
        .lb_reserve_ready,
        .sb_reserve_ready,
        .allocated_loads,
        .allocated_stores,
        .lb_used_out        (lb_used),
        .sb_used,
        .sb_senior_used_out (sb_senior_used),
        .commit_store_id_next,
        .commit_store_id_out,
        .sb_spill_request,
        .sb_spill_macro,
        // 93: EOM publication commits all stores up through the last retiring EOM;
        // a REP element, task/#231 checkpoint or retired STA.LOCK commits up through its bound.
        // Drive bound/macro/range selects from ungated raw predicates (off accept0/inst_bp_fault)
        // so store_queue's 12-row eligibility & prefix evaluate in parallel with breakpoint checks.
        .sb_commit          (rrf_publish || checkpoint || checkpoint_publish || atomic_store_publish),
        .sb_commit_macro    (sb_commit_range_raw ? retirement_release_macro :
                             sb_commit_checkpoint_raw ? checkpoint_macro : rob_oldest_macro_tag),
        .sb_commit_bounded  (!sb_commit_range_raw),
        .sb_commit_bound    (sb_commit_range_raw ? retirement_publish_end_tag :
                             sb_commit_checkpoint_raw ? checkpoint_tag :
                             checkpoint_publish_raw ? checkpoint_publish_tag : atomic_store_tag),
        .sb_commit_range    (sb_commit_range_raw),
        .lb_retire          (rob_release),
        .lb_retire_tag      (retirement_release_tag),
        .lb_retire_uops     (rob_release_count),
        .memory_valid,
        .memory_payload_valid_raw,
        .memory_live        (rob_query[RP_ADDRESS].valid),
        .memory_execute     (memory_execute && (!is_agu_segment_op(memory_payload.kind, memory_payload.op) || memory_fault)),
        .memory_execute_raw (memory_payload_valid_raw && rob_query[RP_ADDRESS].valid && !faulted && !halted &&
                             (!recovery_active || memory_payload.tag <= recovery_cutoff)),
        .memory_fault,
        .memory_payload,
        .memory_fault_error,
        .memory_consume     (mob_memory_consume),
        .sta_valid,
        .sta_payload_valid_raw,
        .sta_live           (SHARED_AGU ? rob_query[RP_ADDRESS].valid : rob_query[RP_STA_ADDRESS].valid),
        .sta_execute,
        .sta_fault,
        .sta_payload,
        .sta_fault_error,
        .sta_consume        (sta_mob_consume),
        .sta_status_request,
        .sta_status_tag,
        .sta_status_fault,
        .sta_fault_error_out(mob_sta_fault_error),
        .sta_fault_cr2_out  (mob_sta_fault_cr2),
        .dtlb_maint_valid_out(dtlb_maint_valid),
        .pmh_d0_req_valid,
        .pmh_d0_req_linear,
        .pmh_d0_req_write,
        .pmh_d0_req_dirty,
        .pmh_d0_req_user,
        .pmh_d0_req_nonspec,
        .pmh_d0_req_abort,
        .pmh_d0_resp_valid(pmh_d0_resp_valid),
        .pmh_d0_resp_fault(pmh_d0_resp_fault),
        .pmh_d0_resp_pf_error(pmh_d0_resp_pf_error),
        .pmh_d0_spec_defer(pmh_d0_spec_defer),
        .pmh_d1_req_valid(pmh_d1_req_valid),
        .pmh_d1_req_linear(pmh_d1_req_linear),
        .pmh_d1_req_write(pmh_d1_req_write),
        .pmh_d1_req_dirty(pmh_d1_req_dirty),
        .pmh_d1_req_user(pmh_d1_req_user),
        .pmh_d1_req_nonspec(pmh_d1_req_nonspec),
        .pmh_d1_req_abort(pmh_d1_req_abort),
        .pmh_d1_resp_valid(pmh_d1_resp_valid),
        .pmh_d1_resp_fault(pmh_d1_resp_fault),
        .pmh_d1_resp_pf_error(pmh_d1_resp_pf_error),
        .pmh_d1_spec_defer(pmh_d1_spec_defer),
        .dtlb_fill_valid    (pmh_dtlb_fill_valid),
        .dtlb_fill_linear   (pmh_fill_linear),
        .dtlb_fill_pfn      (pmh_fill_pfn),
        .dtlb_fill_large    (pmh_fill_large),
        .dtlb_fill_u        (pmh_fill_u),
        .dtlb_fill_w        (pmh_fill_w),
        .dtlb_fill_d        (pmh_fill_d),
        .dtlb_fill_g        (pmh_fill_g),
        .dtlb_fill_pcd      (pmh_fill_pcd),
        .dtlb_fill_pwt      (pmh_fill_pwt),
        .sta_status_grant   (1'b1),
        .std_valid          (execution_valid[PORT_P4]),
        .std_live           (rob_query[RP_STD].valid),
        .std_execute,
        .std_payload        (execution_payload[PORT_P4]),
        .std_consume,
        .std_status_request,
        .std_status_candidate,
        .std_status_grant   (1'b1),
        .oldest_valid       (rob_used != 0),
        .rob_any_fault      (rob_any_fault),
        .rob_oldest_fault_tag (rob_oldest_fault_tag),
        .rob_oldest_macro_tag,
        .serial_active,
        .paired_store_ready,
        .paired_store_tag,
        .load_request,
        .status_request     (mob_status_request),
        .io_request,
        .load_candidate,
        .load_wake_valid,
        .load_wake_tag,
        .load_bypass_valid,
        .load_bypass_payload,
        .load_bypass_int_valid,
        .load_bypass_int_tag,
        .load_bypass_int_data,
        .status_candidate   (mob_status_candidate),
        .io_candidate,
        .load_grant         (wb_grants[WB_LOAD]),
        .status_grant       (status_ready),
        .io_grant           (wb_grants[WB_IO]),
        .io_live            (rob_query[RP_IO].valid),
        .drained            (mob_drained),
        .restart_drained    (mob_restart_drained),
        .memory_drained     (mob_memory_drained),
        .d_valid            (mob_d_valid),
        .d_ready            (mob_d_ready),
        .d_addr             (mob_d_addr),
        .d_id               (mob_d_id),
        .d_data             (mob_d_data),
        .d_be               (mob_d_be),
        .d_write            (mob_d_write),
        .d_bypass           (mob_d_bypass),
        .d_io               (mob_d_io),
        .d_wide             (mob_d_wide),
        .d_alloc            (mob_d_alloc),
        .d_vipt_probe_valid (mob_d_vipt_probe_valid),
        .d_vipt_probe_set,
        .d_req_lb_idx,
        .d_vipt_wake_hint,
        .d_vipt_wake_addr,
        .d_vipt_wake_id,
        .d_hit_wake_valid,
        .d_hit_wake_vipt,
        .d_hit_wake_id,
        .d_hit_wake_idx,
        .d_resp_valid       (mob_d_resp_valid),
        .d_resp_ready       (mob_d_resp_ready),
        .d_resp_id,
        .d_resp_slot_fast,
        .d_resp_slot_rep,
        .d_rdata,
        .smc_enable,
        .fp_fcw,
        .smc_probe_valid,
        .smc_probe_addr,
        .smc_probe_idx,
        .smc_probe_macro,
        .smc_probe_last,
        .smc_resp_valid,
        .smc_resp_hit,
        .smc_resp_idx,
        .smc_resp_macro,
        .smc_resp_last,
        .smc_block_pair,
        .smc_senior_wait,
        .smc_senior_hit,
        .sb_sab,
        .pmu_mob_events
    );

    // 12/93: grant cold ITLB A-bit write permission only once ROB, ID queue, MS, and BAC are idle.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || !pmh_i_req_valid || (rob_used != 6'd0) ||
            decode_valid[0] || decode_stream_active || bac_busy ||
            frontend_redirect || frontend_stop_fetch || event_flush)
            ifu_nonspec_cnt_q <= 2'd0;
        else if (ifu_nonspec_cnt_q != 2'd2)
            ifu_nonspec_cnt_q <= ifu_nonspec_cnt_q + 2'd1;
    end

    // Page Miss Handler: US5721855 Fig. 1 PMH 146; US5680565; US5564111.
    (* keep_hierarchy = "soft" *) pmh page_miss_handler (
        .clk             (clk),
        .reset_n         (reset_n && !init_valid),
        .tlb_invalidate  (dtlb_maint_valid || itlb_inv_valid || !paging_enable),
        .stores_drained  ((sb_senior_used == '0) && !mob_d_write && writes_drained),
        .cr0_wp          (active_cr0[16]),
        .cr3             (cr3_val),
        .cr4_pse         (cr4_val[4]),
        .cr4_pge         (cr4_val[7]),
        .a20_enable      (a20_enable),
        .d0_req_valid    (pmh_d0_req_valid),
        .d0_req_linear   (pmh_d0_req_linear),
        .d0_req_write    (pmh_d0_req_write),
        .d0_req_dirty    (pmh_d0_req_dirty),
        .d0_req_user     (pmh_d0_req_user),
        .d0_req_nonspec  (pmh_d0_req_nonspec),
        .d0_req_abort    (pmh_d0_req_abort),
        .d0_resp_valid   (pmh_d0_resp_valid),
        .d0_resp_fault   (pmh_d0_resp_fault),
        .d0_resp_paddr   (),
        .d0_resp_pf_error(pmh_d0_resp_pf_error),
        .d0_resp_pcd     (),
        .d0_resp_pwt     (),
        .d0_spec_defer   (pmh_d0_spec_defer),
        .d1_req_valid    (pmh_d1_req_valid),
        .d1_req_linear   (pmh_d1_req_linear),
        .d1_req_write    (pmh_d1_req_write),
        .d1_req_dirty    (pmh_d1_req_dirty),
        .d1_req_user     (pmh_d1_req_user),
        .d1_req_nonspec  (pmh_d1_req_nonspec),
        .d1_req_abort    (pmh_d1_req_abort),
        .d1_resp_valid   (pmh_d1_resp_valid),
        .d1_resp_fault   (pmh_d1_resp_fault),
        .d1_resp_paddr   (),
        .d1_resp_pf_error(pmh_d1_resp_pf_error),
        .d1_resp_pcd     (),
        .d1_resp_pwt     (),
        .d1_spec_defer   (pmh_d1_spec_defer),
        .i_req_valid     (pmh_i_req_valid),
        .i_req_linear    (pmh_i_req_linear),
        .i_req_user      (ifu_user_mode),
        .i_req_nonspec   (ifu_nonspec_cnt_q == 2'd2),
        .i_req_abort     (!pmh_i_req_valid || frontend_redirect || frontend_stop_fetch),
        .i_resp_valid    (pmh_i_resp_valid),
        .i_resp_fault    (pmh_i_resp_fault),
        .i_resp_paddr    (),
        .i_resp_pf_error (pmh_i_resp_pf_error),
        .i_resp_pcd      (),
        .i_resp_pwt      (),
        .dtlb_fill_valid (pmh_dtlb_fill_valid),
        .itlb_fill_valid (pmh_itlb_fill_valid),
        .fill_linear     (pmh_fill_linear),
        .fill_pfn        (pmh_fill_pfn),
        .fill_large      (pmh_fill_large),
        .fill_u          (pmh_fill_u),
        .fill_w          (pmh_fill_w),
        .fill_d          (pmh_fill_d),
        .fill_g          (pmh_fill_g),
        .fill_pcd        (pmh_fill_pcd),
        .fill_pwt        (pmh_fill_pwt),
        .mem_valid       (pmh_mem_valid),
        .mem_ready       (pmh_mem_ready),
        .mem_addr        (pmh_mem_addr),
        .mem_wdata       (pmh_mem_wdata),
        .mem_be          (pmh_mem_be),
        .mem_write       (pmh_mem_write),
        .mem_bypass      (pmh_mem_bypass),
        .mem_resp_valid  (pmh_mem_resp_valid),
        .mem_resp_data   (d_rdata[31:0]),
        .busy            (pmh_busy)
    );

    localparam logic [31:0] PMH_DCU_ID = 32'h8000_0000;
    logic use_pmh_d, unused_core_signals;
    assign unused_core_signals = mob_memory_drained;
    assign d_vipt_probe_valid = mob_d_vipt_probe_valid && !use_pmh_d;
    // 42: lock the presented DCU requester across backpressure cycles; otherwise prefer PMH walks.
    always_comb begin : select_dcu_requester
        if (d_hold_owner_q == 2'd1)      use_pmh_d = 1'b1;
        else if (d_hold_owner_q == 2'd2) use_pmh_d = 1'b0;
        else                             use_pmh_d = pmh_mem_valid;

        if (use_pmh_d) begin
            d_valid  = pmh_mem_valid;
            d_addr   = pmh_mem_addr;
            d_id     = PMH_DCU_ID;
            d_data   = {32'd0, pmh_mem_wdata};
            d_be     = {4'd0, pmh_mem_be};
            d_write  = pmh_mem_write;
            d_bypass = pmh_mem_bypass;
            d_io     = 1'b0;
            d_wide   = 1'b0;
            d_alloc  = 1'b0;
        end else begin
            d_valid  = mob_d_valid;
            d_addr   = mob_d_addr;
            d_id     = mob_d_id;
            d_data   = mob_d_data;
            d_be     = mob_d_be;
            d_write  = mob_d_write;
            d_bypass = mob_d_bypass;
            d_io     = mob_d_io;
            d_wide   = mob_d_wide;
            d_alloc  = mob_d_alloc;
        end
    end
    // 42/43: route DCU ready and tagged responses back to PMH or MOB without coupling d_ready -> d_valid.
    always_comb begin : route_dcu_ready_resp
        pmh_mem_ready = use_pmh_d ? d_ready : 1'b0;
        mob_d_ready   = use_pmh_d ? 1'b0 : d_ready;
        if (d_resp_id[31]) begin
            pmh_mem_resp_valid = d_resp_valid;
            mob_d_resp_valid   = 1'b0;
            d_resp_ready       = 1'b1;
        end else begin
            pmh_mem_resp_valid = 1'b0;
            mob_d_resp_valid   = d_resp_valid;
            d_resp_ready       = mob_d_resp_ready;
        end
    end
    // 42: retain active DCU requester ownership while d_valid && !d_ready.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || d_ready)
            d_hold_owner_q <= 2'd0;
        else if (d_hold_owner_q == 2'd0 && d_valid)
            d_hold_owner_q <= use_pmh_d ? 2'd1 : 2'd2;
    end

    // Writeback: arbitration and broadcast, stages 81–83.
    // Source identity was checked before releasing the RS row. The unit's
    // exclusive macro reservation keeps that owner stable in this slot.
    assign integer_execute = execution_valid[PORT_P0] && !execution_kill[PORT_P0] &&
        !(execution_payload[PORT_P0].u.kind inside {U_MUL, U_DIV, U_FP_PIPE});
    assign integer1_execute = !SINGLE_ALU && execution_valid[PORT_P1] && !execution_kill[PORT_P1];
    assign memory_execute = memory_valid && rob_query[RP_ADDRESS].valid && !faulted && !halted &&
        (!recovery_active || memory_payload.tag <= recovery_cutoff);
    assign sta_execute = sta_valid && (SHARED_AGU ? rob_query[RP_ADDRESS].valid : rob_query[RP_STA_ADDRESS].valid) && !faulted && !halted &&
        (!recovery_active || sta_payload.tag <= recovery_cutoff);
    assign std_execute = execution_valid[PORT_P4] && !execution_kill[PORT_P4] && rob_query[RP_STD].valid &&
        !faulted && !halted && (!recovery_active || execution_payload[PORT_P4].tag <= recovery_cutoff);
    for (genvar lane = 0; lane < WB_LANES; lane++) begin : completion_lanes
        localparam int QUERY = lane == 0 ? RP_WRITEBACK : RP_WRITEBACK_EXTRA + lane - 1;
        assign wb_owner[lane] = rob_query[QUERY];
        assign complete_wb_tag[lane] = wb_payload[lane].tag;
    end
    assign complete_wb_tag[WB_LANES] = sta_wb_tag;
    assign complete_wb_tag[WB_LANES + 1] = std_wb_tag;
    assign execution_consume[PORT_P0] = reset_n && !init_valid &&
        (wb_grants[WB_INTEGER] || p0_async_accept);
    assign execution_consume[PORT_P1] = reset_n && !init_valid && wb_grants[WB_INTEGER1];
    // Writeback bus 139 (US5721855 Fig. 1): status hold, arbitration, broadcast.
    (* keep_hierarchy = "soft" *) writeback writeback (
        .clk, .reset_n, .init_valid,
        .mob_status_request, .mob_status_candidate, .segment_result_valid, .segment_candidate,
        .status_accept, .status_ready, .status_candidate, .status_held_valid,
        .md_resp, .md_response_live (1'b1), .md_req, .md_ready, .md_reserved,
        .md_candidate,
        .integer_execute, .integer_payload (execution_payload[PORT_P0]),
        .integer_live (rob_query[RP_INTEGER].valid), .integer_supported, .integer_candidate,
        .integer1_execute, .integer1_payload (execution_payload[PORT_P1]),
        .integer1_live (rob_query[RP_INTEGER1].valid), .integer1_supported, .micro_result_ready,
        .integer1_candidate,
        .load_request, .load_candidate, .io_request, .io_candidate,
        .sta_status_request, .sta_status_tag, .sta_status_fault,
        .std_status_request, .std_status_candidate, .wb_requests, .wb_grants,
        .wb_owner, .sta_owner (rob_query[RP_STA_WB]), .std_owner (rob_query[RP_STD_WB]),
        .wb_valid, .wb_payload, .wb_broadcast, .wb_rs_payload,
        .sta_wb_valid, .sta_wb_tag, .sta_wb_fault,
        .std_wb_valid, .std_wb_tag, .std_wb_fp_flags, .std_wb_suppressed, .sta_std_held_valid,
        .macro_observation_tag, .wb_kind
    );
    (* keep_hierarchy = "soft" *) backend_observation observation (
        .clk,
        .reset_n      (reset_n && !init_valid),
        .recovery_accept,
        .wb_accepted  ({rob_std_wb_accepted, rob_sta_wb_accepted, rob_wb_accepted}),
        .wb_tag       (complete_wb_tag),
        .wb_kind      (wb_kind),
        .macro_valid  (macro_observation_valid),
        .macro_pc     (macro_observation_pc),
        .older_load   (rob_older_load),
        .older_divide (rob_older_divide),
        .cycles,
        .recoveries,
        .complete_valid,
        .complete_tag,
        .complete_kind,
        .complete_pc,
        .overlap_load,
        .overlap_divide
    );
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        assert ($countones(wb_grants) <= WB_LANES && (wb_grants & ~wb_requests) == '0)
        else $fatal(1, "Writeback grants exceed capacity or requesting producers");
        assert (!(mob_status_request && segment_result_valid))
        else $fatal(1, "mob_status_request and segment_result_valid overlapped on same AGU completion");
    end


    // Reorder buffer and macro metadata: in-order ownership across the backend.
    // Each consumer owns one fixed read address; only the ROB owns storage.
    assign rob_query_tag[RP_INTEGER] = execution_payload[PORT_P0].tag;
    assign rob_query_tag[RP_INTEGER1] = execution_payload[PORT_P1].tag;
    assign rob_query_tag[RP_MEMORY] = execution_payload[PORT_P2].tag;
    assign rob_query_tag[RP_STA_SLOT] = execution_payload[PORT_P3].tag;
    assign rob_query_tag[RP_STD] = execution_payload[PORT_P4].tag;
    assign rob_query_tag[RP_ADDRESS] = memory_payload.tag;
    assign rob_query_tag[RP_STA_ADDRESS] = sta_payload.tag;
    assign rob_query_tag[RP_STA_WB] = sta_wb_tag;
    assign rob_query_tag[RP_STD_WB] = std_wb_tag;
    assign rob_query_tag[RP_WRITEBACK] = wb_payload[0].tag;
    for (genvar lane = 1; lane < WB_LANES; lane++) begin : rob_extra_writeback
        assign rob_query_tag[RP_WRITEBACK_EXTRA + lane - 1] = wb_payload[lane].tag;
    end
    assign rob_query_tag[RP_IO] = io_candidate.tag;
    assign rob_query_tag[RP_REDIRECT] = redirect_tag;
    for (genvar port_index = 0; port_index < DISPATCH_PORTS; port_index++) begin : rob_dispatch_queries
        assign rob_query_tag[RP_DISPATCH + port_index] = dispatch_tag[port_index];
    end
`ifndef SYNTHESIS
    for (genvar row = 0; row < NS; row++) begin : rob_rs_queries
        assign rob_query_tag[RP_RS + row] = reservation_station.rs_release_tag[row];
        assign issue_live[row] = rob_query[RP_RS+row].valid;
        assign issue_macro_match[row] = rob_query_macro_match[RP_RS+row];
    end
`else
    assign issue_live = '1;
    assign issue_macro_match = '0;
`endif
    for (genvar port_index = 0; port_index < DISPATCH_PORTS; port_index++) begin
        localparam int EXEC_RP = port_index == PORT_P0 ? RP_INTEGER :
            port_index == PORT_P1 ? RP_INTEGER1 :
            port_index == PORT_P2 ? RP_MEMORY :
            port_index == PORT_P3 ? RP_STA_SLOT : RP_STD;
        assign dispatch_live[port_index] = rob_query[RP_DISPATCH+port_index].valid;
        always_ff @(posedge clk) begin
            if (reset_n && !init_valid && !rat_clear && dispatch_live[port_index])
                assert (dispatch_macro[port_index] == rob_query[RP_DISPATCH+port_index].macrotag)
                else $fatal(1, "LUTRAM dispatch_macro diverged from rob_query macrotag");
            if (reset_n && !init_valid && !rat_clear && execution_valid[port_index] && !execution_kill[port_index])
                assert (rob_query[EXEC_RP].valid && !rob_query[EXEC_RP].done &&
                    rob_query[EXEC_RP].macrotag == execution_payload[port_index].macrotag)
                else $fatal(1, "Execution slot lost its unfinished ROB owner");
        end
    end
    assign restart_eligible = reset_n && !init_valid && tag_draining && rob_used == 0 && !stream_element_open &&
        (!rename_active_q || streaming_active) && (mob_drained || (streaming_active && mob_restart_drained)) &&
        md_drained && !status_held_valid && !sta_std_held_valid && !(|wb_valid) && !(|wb_grants) &&
        !sta_status_request && !std_status_request &&
        !branch_redirect && issue_drained && !retirement_pending &&
        !retirement_data_pending && !(|source_pending) && address_drained &&
        sta_drained &&
        (!far_branch_valid || streaming_active) && (segment_drained || (streaming_active && segment_idle_owned)) &&
        micro_result_drained;
    // 21 identity maintenance: register the all-owner drain before resetting
    // allocation identities/bias. tag_draining already blocks new owners.
    // Late reset/recovery and WB activity still cancel the pulse immediately.
    // A canceled pulse retries after another complete drain observation.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) restart_pending_q <= 0;
        else restart_pending_q <= restart_eligible && !restart_pending_q;
    end
    assign rob_restart = restart_pending_q && reset_n && !init_valid && tag_draining &&
        !rat_clear && !branch_redirect && !sta_std_held_valid && !(|wb_valid) && !(|wb_grants) &&
        (mob_drained || (streaming_active && mob_restart_drained));
`ifndef SYNTHESIS
    // 21: the observed drain must remain safe through the restart edge.
    always_ff @(posedge clk) begin
        if (rob_restart)
            assert (restart_eligible && !(|rs_insert_valid))
                else $fatal(1, "Registered identity restart lost its drained ownership: rob_used=%0d seo=%0d ren=%0d str=%0d mob=%0d/%0d md=%0d sh=%0d ssq=%0d/%0d id=%0d rp=%0d/%0d sp=%b ad=%0d sd=%0d fb=%0d seg=%0d/%0d mr=%0d rs=%b",
                    rob_used, stream_element_open, rename_active_q, streaming_active,
                    mob_drained, mob_restart_drained, md_drained, status_held_valid,
                    sta_status_request, std_status_request, issue_drained,
                    retirement_pending, retirement_data_pending, source_pending,
                    address_drained, sta_drained, far_branch_valid,
                    segment_drained, segment_idle_owned, micro_result_drained, rs_insert_valid);
    end
`endif
    function automatic logic [ROB_READ_PORTS-1:0] build_rob_port_mask();
        logic [ROB_READ_PORTS-1:0] m;
        m = '1;
        // PORT_P2/PORT_P3 have no execute_slot, so RP_MEMORY/RP_STA_SLOT are always dead.
        m[RP_MEMORY]   = 1'b0;
        m[RP_STA_SLOT] = 1'b0;
        if (SINGLE_ALU) begin
            m[RP_INTEGER1]            = 1'b0;
            m[RP_DISPATCH + PORT_P1]  = 1'b0;
        end
        if (SHARED_AGU) begin
            m[RP_STA_ADDRESS]         = 1'b0;
            m[RP_DISPATCH + PORT_P3]  = 1'b0;
        end
        return m;
    endfunction
    localparam logic [ROB_READ_PORTS-1:0] ROB_ACTIVE_PORT_MASK = build_rob_port_mask();
    (* keep_hierarchy = "soft" *) rob #(
        .ROB_READ_PORTS   (ROB_READ_PORTS),
        .RP_DISPATCH      (RP_DISPATCH),
        .RP_REDIRECT      (RP_REDIRECT),
        .PORT_ACTIVE_MASK (ROB_ACTIVE_PORT_MASK)
    ) reorder_buffer (
        // Clock, reset and fixture initialization.
        .clk,
        .reset_n,
        .init_valid,
        .init_ip,
        .init_gpr,
        .init_flags,
        .init_cr0,

        // RAT/ALLOC-facing 21: accepted allocation, macro context and capacity.
        .rob_restart,
        .next_tag,
        .rs_insert_valid  (rs_insert_valid_rob),
        .emitting_tag,
        .template_macro_tag,
        .rob_install_metadata,
        .decode_accept,
        .template_macro_slot,
        .macro_reservation,
        .macro_prediction,
        .macro_close_count,
        .template_last,
        .rob_tail,
        .rob_used,
        .rob_bias,

        // RS-facing 22H: registered PSrc request and speculative/committed values.
        .source_request,
        .source_response,

        // Dispatch/execution-facing 32/83: identity queries and accepted completions.
        .rob_query_tag,
        .rob_query,
        .dispatch_macro_out (dispatch_macro),
        .dispatch_macro_use_slot (1'b1),
        .dispatch_macro_slot_p1 (dispatch_macro_slot_p1),
        .next_dispatch_macro_slot_p1 (next_dispatch_macro_slot_p1),
        .md_owner_macro (uop_tag_t'(0)),
        .rob_query_macro_match,
        .rob_oldest_macro_tag,
        .rob_oldest_tag,
        .wb_broadcast,
        .wb_payload,
        .rob_wb_accepted,
        .sta_wb_valid,
        .sta_wb_tag,
        .sta_wb_fault,
        .rob_sta_wb_accepted,
        .std_wb_valid,
        .std_wb_tag,
        .std_wb_fp_flags,
        .std_wb_suppressed,
        .rob_std_wb_accepted,
        .rob_older_load,
        .rob_older_divide,
        .memory_macro_tag (memory_payload.macrotag),
        .rob_memory_fault,
        .sta_macro_tag (sta_payload.macrotag),
        .rob_sta_fault,
        .rob_oldest_fault_valid_d,
        .rob_oldest_fault_tag_d,
        .macro_dispatch_predicted,
        .macro_dispatch_conditional,
        .macro_dispatch_streaming,
        .macro_dispatch_branch_type,
        .macro_dispatch_branch_target,
        .macro_dispatch_last_tag,

        // Completion observation: instruction identity accompanies accepted WB.
        .macro_observation_tag,
        .macro_observation_valid,
        .macro_observation_pc,

        // RAT/MOB-facing 93: accepted retirement prefix and publication.
        .rob_release,
        .rob_release_count,
        .retirement_release_tag,
        .retirement_release_macro,
        .retirement_publish_end_tag,
        .rrf_publish,
        .rat_retire,
        .rat_retire_flags,
        .rat_retire_flags_raw,
        .rat_retire_tag,
        .rrf_write,
        .rrf_destination,
        .retirement_serial_release,
        .retirement_flags_state_release,
        .retirement_muldiv_release,

        // JEU/recovery-facing: speculative cutoff, precise clear and restart.
        .branch_redirect,
        .redirect_tag,
        .redirect_last_tag,
        .redirect_target,
        .recovery_accept,
        .recovery_active,
        .recovery_cutoff,
        .rat_clear,
        .retirement_redirect,
        .retirement_redirect_pc,
        .predictor_clear,

        // Segment/control-facing 93: prepared state and authorized publication.
        .segment_prepared,
        .segment_owned,
        .segment_prepared_tag,
        .segment_prepared_macro,
        .segment_code_changed,
        .segment_cs_base,
        .cs_base,
        .code32(code32_rob),
        .native_event_delivery (1'b1),
        .control_protocol,
        .checkpoint_publish,
        .checkpoint_publish_raw,
        .checkpoint_publish_tag,
        .atomic_store_publish,
        .atomic_store_tag,
        .sb_commit_range_raw,
        .sb_commit_checkpoint_raw,
        .segment_discard,
        .segment_legacy_valid,
        .segment_legacy_tag,
        .segment_legacy_macro,
        .far_branch_valid,
        .far_branch_tag,
        .cr0_write_valid,
        .cr0_write_data,
        .cr0,
        .active_cr0,
        .rrf_flags,
        .system_flags_written,

        // Debug registers, watchpoints and STA fault error sideband.
        .dr0,
        .dr1,
        .dr2,
        .dr3,
        .dr7,
        .debugctl_btf,
        .altdr6_bt_armed,
        .memory_wp_we      (memory_execute && mob_memory_consume && !memory_fault &&
                            !memory_payload.canceled && mob_status_candidate.fault == 8'd0 &&
                            !is_agu_segment_op(memory_payload.kind, memory_payload.op)),
        .memory_wp_tag     (memory_payload.tag),
        .memory_wp_hits,
        .sta_wp_we         (sta_execute && sta_mob_consume && !sta_fault &&
                            !sta_payload.canceled && sta_status_fault == 8'd0),
        .sta_wp_tag        (sta_payload.tag),
        .sta_wp_hits,
        .sta_err_we        (sta_execute && sta_mob_consume && !sta_payload.canceled &&
                            sta_status_fault != 8'd0 && sta_status_fault != FAULT_REPLAY),
        .sta_err_tag       (sta_payload.tag),
        .sta_err_code      (mob_sta_fault_error),
        .sta_err_cr2       (mob_sta_fault_cr2),
        .d0_nonspec,
        .d1_nonspec,
        .rob_exec_idle,
        .rob_any_fault,
        .rob_oldest_fault_tag,
        .hw_db_we,
        .hw_db_conditions,
        .hw_cr2_we,
        .hw_cr2_data,
        .native_event_seed_out (native_event_seed),

        // MS/event-facing 93: ordered checkpoint, event selection and drain.
        .checkpoint,
        .ms_checkpoint,
        .checkpoint_tag,
        .checkpoint_macro,
        .checkpoint_valid,
        .checkpoint_continue,
        .checkpoint_elements,
        .retirement_pending,
        .retirement_data_pending,
        .diagnostic_events,
        .single_step,
        .event_flags,
        .fault_request,
        .assist_request,
        .assist_length,
        .replay_request,
        .software_request,
        .intr,
        .nmi,
        .iret_begin,
        .event_drained,
        .event_busy,
        .event_flush,
        .event_inject_valid,
        .event_inject_ready,
        .event_vector,
        .event_saved_ip,
        .event_length,
        .event_ack_valid,
        .event_ack_ready,
        .event_ack_response,
        .event_ack_vector,
        .triple_fault_reset,
        .event_delivered,
        .smc_flush,
        .smc_hold,
        .smc_busy,
        .smc_block_pair       (smc_block_pair),
        .smc_force_single     (smc_pending_q),
        .smc_done,
        .smc_at_boundary,

        // Architectural state and retirement trace; private microcode state stays in RRF.
        .committed_ip,
        .gpr,
        .rrf_hi24_zero,
        .rrf_hi16_zero,
        .rrf_hi8_zero,
        .rrf_working_gpr,
        .eflags,
        .halted,
        .faulted,
        .fault_vector,
        .retire_valid,
        .retire_valid1,
        .retire_valid2,
        .retire_pc,
        .retire_next,
        .retire_pc1,
        .retire_next1,
        .retire_pc2,
        .retire_next2,
        .retired,
        .uops_retired,
        .prefix_gpr,
        .prefix_flags,
        .prefix1_gpr,
        .prefix1_flags,

        // x87 fRAT/RfRAT retirement bridge, CRBUS/segment writes, and committed FP state.
        .fp_rfrat,
        .fp_arch_occ        (fp_ret_occ),
        .fp_retire_rrf_slot,
        .arch_cs_selector   (segments[1]),
        .fp_fcw_we,
        .fp_fcw_wdata,
        .fp_1ca_we,
        .fp_1ca_wdata,
        .fp_1cb_we,
        .fp_1cb_wdata,
        .fp_130_we,
        .fp_130_wdata,
        .fp_134_we,
        .fp_134_wdata,
        .seg_fcs_we,
        .seg_fds_we,
        .seg_fp_dbase_we,
        .seg_fp_sel_data,
        .seg_fp_dbase_data,
        .fp_dp_ld_we,
        .fp_dp_ld_tag,
        .fp_dp_ld_offset,
        .fp_dp_ld_linear,
        .fp_dp_ld_sel,
        .fp_dp_sta_we,
        .fp_dp_sta_tag,
        .fp_dp_sta_offset,
        .fp_dp_sta_linear,
        .fp_dp_sta_sel,
        .rat_retire_fp,
        .rat_retire_suppressed,
        .rat_retire_fp_dest_valid,
        .rat_retire_fp_dest_phys,
        .rat_retire_fcc_mask,
        .rat_retire_fsw_top,
        .fp_publish_out,
        .fp_discard_out,
        .fp_fcw,
        .fp_fsw,
        .fp_ftw,
        .fp_fcs,
        .fp_fds,
        .fp_fop,
        .fp_fip,
        .fp_fdp,
        .fp_fdp_linear,
        .fp_cfg_130,
        .fp_data_base,
        .fp_dp_invalid,
        .ferr_n,
        .arch_fcw,
        .arch_fsw,
        .arch_ftw,
        .arch_fip,
        .arch_fcs,
        .arch_fop,
        .arch_fdp,
        .arch_fds
    );


    // An asynchronous event clears speculative rename on its decision edge.
    // Its IF/ID restart is held for the following stage-11 edge, when event
    // state already stops decoding. Retirement-originated redirects use the
    // same boundary; fault/software/replay requests restart directly, and a
    // cold-page OoO replay serializes uops until that single macro retires.
    // 93 -> 11: register all retirement/fault/assist/software/replay IFU redirects
    // onto `event_ifu_redirect_q` / `retirement_ifu_redirect_q` so Stage-93 ROB
    // scan/commit logic never drives IFU, L1I, or ID combinatorially.
    logic event_redirect_now;
    logic [31:0] event_redirect_pc_now;
    assign event_redirect_now = event_flush || fault_request || assist_request ||
                                software_request || replay_request;
    assign event_redirect_pc_now = assist_request ?
        ((committed_ip + 32'(assist_length)) & (code32 ? 32'hffff_ffff : 32'h0000_ffff)) :
        committed_ip;
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            decoder_stream_clear_q <= 1'b0;
            event_ifu_redirect_q <= 0;
            event_ifu_pc_q <= 0;
            retirement_ifu_redirect_q <= 0;
            retirement_ifu_pc_q <= 0;
            replay_serialize_q <= 1'b0;
        end else begin
            decoder_stream_clear_q <= stream_clear;
            event_ifu_redirect_q <= event_redirect_now;
            if (event_redirect_now) event_ifu_pc_q <= event_redirect_pc_now;
            retirement_ifu_redirect_q <= retirement_redirect && !recovery_release;
            if (retirement_redirect && !recovery_release)
                retirement_ifu_pc_q <= retirement_redirect_pc;
            if (replay_request)
                replay_serialize_q <= 1'b1;
            else if (rrf_publish || checkpoint || checkpoint_publish || event_flush || smc_flush ||
                     fault_request || software_request || faulted || halted)
                replay_serialize_q <= 1'b0;
        end
    end

    // 93/43: self-modifying-code clear FSM (US5721855 Fig. 4 snoop 455).
    // Holds retirement at the first architectural boundary after a senior store
    // hits L1I or a recently fetched line, flushes speculative state, drains
    // senior stores through DCU + L1I snoop, and redirects IFU to committed_ip.
    assign smc_flush = (smc_state == SMC_FLUSH);
    assign smc_done  = (smc_state == SMC_REDIRECT);
    assign smc_busy  = smc_pending_q || smc_senior_wait || smc_senior_hit || (smc_state != SMC_IDLE);
    assign smc_hold  = (smc_state != SMC_IDLE) ||
        (smc_at_boundary && (smc_pending_q || smc_senior_wait || smc_senior_hit));
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || halted || faulted) begin
            smc_state     <= SMC_IDLE;
            smc_pending_q <= 1'b0;
        end else begin
            case (smc_state)
                SMC_IDLE: begin
                    if (smc_senior_hit && !smc_at_boundary)
                        smc_pending_q <= 1'b1;
                    if (smc_at_boundary && (smc_pending_q || smc_senior_hit)) begin
                        smc_state     <= SMC_FLUSH;
                        smc_pending_q <= 1'b0;
                    end
                end
                SMC_FLUSH: begin
                    smc_state     <= SMC_DRAIN;
                    smc_pending_q <= 1'b0;
                end
                SMC_DRAIN: begin
                    smc_pending_q <= 1'b0;
                    if (mob_senior_drained && writes_drained && !i_snoop_busy && !pmh_busy)
                        smc_state <= SMC_REDIRECT;
                end
                SMC_REDIRECT: begin
                    smc_state     <= SMC_IDLE;
                    smc_pending_q <= 1'b0;
                end
                default: begin
                    smc_state     <= SMC_IDLE;
                    smc_pending_q <= 1'b0;
                end
            endcase
        end
    end

    // Precise retirement takes priority over a speculative redirect. The
    // backend stream clears on the decision edge; IF/ID clears on the
    // registered stage-11 restart (`event_ifu_redirect_q` / `retirement_ifu_redirect_q`).
    assign ifu_backend_redirect = reset_n && !init_valid &&
        (event_ifu_redirect_q || retirement_ifu_redirect_q || smc_done || recovery_accept);
    assign ifu_backend_redirect_pc = event_ifu_redirect_q ? event_ifu_pc_q :
        retirement_ifu_redirect_q ? retirement_ifu_pc_q :
        smc_done ? committed_ip :
        recovery_accept ? redirect_target : 32'd0;
    // Keep resident I-blocks only for JEU recovery (same CS). Event/far/SMC
    // redirects can change CS.base or instruction bytes; drop retained lines.
    assign backend_retain_fetch = ifu_backend_redirect && recovery_accept &&
        !(event_ifu_redirect_q || retirement_ifu_redirect_q || smc_done);
    assign smc_flush_recent = ifu_backend_redirect && !backend_retain_fetch;
    // Drain every possible old-result holder before identity reuse.
    assign event_drained = rob_used == 0 && mob_drained && !pmh_busy && md_drained && issue_drained &&
        !status_held_valid && !sta_std_held_valid && !(|wb_valid) && !(|wb_grants) && !(|source_pending) && address_drained &&
        sta_drained &&
        segment_drained && micro_result_drained && !retirement_data_pending;
    assign iret_begin = wb_grants[WB_INTEGER] && execution_payload[0].u.kind == U_SYSTEM &&
        (execution_payload[0].u.op == SYSTEM_IRET_BEGIN ||
         (execution_payload[0].u.op == SYSTEM_WRITE_CREG &&
          execution_payload[0].b[8:0] == CREG_1CF &&
          execution_payload[0].a[31:0] == 32'd4));

    assign mob_senior_drained = mob_restart_drained;
    logic [1:0] uops_retired_low_q;
    wire perf_rename_stall = template_pending[0] && rs_insert_valid == '0 &&
                             !rat_clear && !recovery_active && !halted && !faulted;
    // Non-pipelined PMU helper: track previous uops_retired[1:0] for per-cycle retired uop count.
    always_ff @(posedge clk) begin : pmu_uop_step
        if (!reset_n || init_valid) uops_retired_low_q <= 2'd0;
        else uops_retired_low_q <= uops_retired[1:0];
    end
    pmu_events_t pmu_ev;
    // Non-pipelined PMU bundle packing (registered on entry inside perf.sv).
    always_comb begin : pmu_bundle
        pmu_ev = '0;
        pmu_ev.halted                = halted;
        pmu_ev.faulted               = faulted;
        pmu_ev.inst_retired          = 2'(retire_valid) + 2'(retire_valid1) + 2'(retire_valid2);
        pmu_ev.uops_retired_step     = uops_retired[1:0] - uops_retired_low_q;
        pmu_ev.branch_resolved       = branch_resolved;
        pmu_ev.branch_mispredict     = recovery_accept;
        pmu_ev.assist_pulse          = assist_request;
        // Frontend / IDQ_EMPTY 7-bucket priority attribution inputs.
        pmu_ev.id_queue_empty        = !decode_valid[0];
        pmu_ev.fe_recovery_flush     = recovery_active || event_flush || smc_busy ||
                                       tag_draining || frontend_stop_fetch || event_busy;
        pmu_ev.itlb_pmh_wait         = pmh_i_req_valid;
        pmu_ev.ifu_fetch_wait        = window_request_valid && (marked_fetch_window.count == 5'd0);
        pmu_ev.ild_mark_wait         = window_waiting_marks;
        pmu_ev.bac_redirect_wait     = bac_busy || decode_prediction_redirect || frontend_redirect;
        pmu_ev.ms_serial_prefix_wait = decode_stream_active || serial_active ||
                                       pmu_id_events[2] || pmu_id_events[0];
        // 4-1-1 decode & branch frontend activity.
        pmu_ev.decode_advance        = pmu_id_events[5];
        pmu_ev.decode_pair           = pmu_id_events[4];
        pmu_ev.decode_triple         = pmu_id_events[3];
        pmu_ev.take_in_window        = early_loop_taken;
        pmu_ev.idq_full              = pmu_id_events[1];
        pmu_ev.branch_decoded        = branch_primary_valid || branch_secondary_valid;
        pmu_ev.bac_clear             = decode_prediction_redirect;
        // Rename / Alloc / Execution / MOB hazards.
        pmu_ev.alstall_rob           = perf_rename_stall && (rob_used == 6'(NR));
        pmu_ev.alstall_rs            = perf_rename_stall && !rs_free_valid[0];
        pmu_ev.alstall_lb            = perf_rename_stall && !lb_reserve_ready;
        pmu_ev.alstall_sb            = perf_rename_stall && !sb_reserve_ready;
        pmu_ev.rat_partial_stall     = perf_rename_stall && (|(rat_partial_stall & rat_lane_valid));
        pmu_ev.rat_flags_stall       = perf_rename_stall && (|(rat_flags_stall & rat_lane_valid));
        pmu_ev.rat_fp_stall          = perf_rename_stall && (|(fp_stall & rat_lane_valid));
        pmu_ev.port_dispatch         = execution_capture;
        pmu_ev.div_busy              = !md_ready || !fp_div_ready;
        pmu_ev.mob_ld_blocked        = pmu_mob_events[0];
        pmu_ev.mob_sb_drain          = pmu_mob_events[1];
        pmu_ev.mob_misalign          = pmu_mob_events[2];
        // REP string activity.
        pmu_ev.rep_fast_chunk        = checkpoint_valid && checkpoint_elements > 6'd1;
        pmu_ev.rep_scalar_elem       = checkpoint_valid && checkpoint_elements == 6'd1;
        pmu_ev.rep_elements          = checkpoint_valid ? checkpoint_elements : 6'd0;
        // Cache hierarchy activity.
        pmu_ev.icache_hit            = icache_hit_pulse;
        pmu_ev.icache_miss           = icache_miss_pulse;
        pmu_ev.dcache_req            = d_valid && d_ready;
        pmu_ev.dcache_hit            = dcache_hit_pulse;
        pmu_ev.dcache_miss           = dcache_miss_pulse;
        pmu_ev.dcache_wb             = dcache_wb_pulse;
        pmu_ev.dcache_coal           = dcache_coal_pulse;
        pmu_ev.l2_hit                = l2_hit_pulse;
        pmu_ev.l2_miss               = l2_miss_pulse;
    end
    perf pmu (
        .clk,
        .reset_n          (reset_n && !init_valid),
        .perfevtsel0,
        .perfevtsel1,
        .cpl              (active_cr0[0] ? (eflags[17] ? 2'd3 : segments[1][1:0]) : 2'd0),
        .ev               (pmu_ev),
        .pmc_inc0,
        .pmc_inc1,
        .fast_rep_chunks  (perf_fast_rep_chunks),
        .scalar_rep_elems (perf_scalar_rep_elems)
    );

    // Non-pipelined hardware debug shadow: track CR2 updates for read-only debugger inspection.
    logic [31:0] dbg_cr2_q;
    always_ff @(posedge clk) begin : dbg_cr2_shadow
        if (!reset_n || init_valid) begin
            dbg_cr2_q <= 32'd0;
        end else if (hw_cr2_we) begin
            dbg_cr2_q <= hw_cr2_data;
        end else if (wb_grants[WB_INTEGER] &&
                     execution_payload[PORT_P0].u.kind == U_SYSTEM &&
                     execution_payload[PORT_P0].u.op == SYSTEM_WRITE_CREG &&
                     execution_payload[PORT_P0].b[8:0] == CREG_CR2) begin
            dbg_cr2_q <= execution_payload[PORT_P0].a[31:0];
        end
    end

    // Non-pipelined hardware debug mux: read-only indirect architectural and pipeline state
    // (registered externally on always-running aclk in z86_hw_debug so reads work while frozen).
    assign dbg_ms_uip      = ms_row.row_uip;
    assign dbg_fetch_valid = window_request_valid;
    assign dbg_fetch_pc    = window_request_pc;
    always_comb begin : dbg_state_mux
        logic [5:0] dbg_rob_head;
        dbg_rob_head = (rob_tail >= rob_used) ? (rob_tail - rob_used) : (rob_tail + 6'(NR) - rob_used);
        case (dbg_sel)
            5'h00: dbg_data = gpr[0];
            5'h01: dbg_data = gpr[1];
            5'h02: dbg_data = gpr[2];
            5'h03: dbg_data = gpr[3];
            5'h04: dbg_data = gpr[4];
            5'h05: dbg_data = gpr[5];
            5'h06: dbg_data = gpr[6];
            5'h07: dbg_data = gpr[7];
            5'h08: dbg_data = committed_ip;
            5'h09: dbg_data = eflags;
            5'h0a: dbg_data = {segments[1], segments[0]};
            5'h0b: dbg_data = {segments[3], segments[2]};
            5'h0c: dbg_data = {segments[5], segments[4]};
            5'h0d: dbg_data = cs_base;
            5'h0e: dbg_data = active_cr0;
            5'h0f: dbg_data = dbg_cr2_q;
            5'h10: dbg_data = cr3_val;
            5'h11: dbg_data = cr4_val;
            5'h12: dbg_data = {event_vector, fault_vector, 4'd0, triple_fault_reset,
                               event_delivered, event_busy, event_flush, faulted, halted,
                               stack32, code32, paging_enable, active_cr0[0], committed_cpl};
            5'h13: dbg_data = {rob_bias, 2'd0, rob_tail, 2'd0, dbg_rob_head, 2'd0,
                               rob_used, rob_any_fault, rob_exec_idle};
            5'h14: dbg_data = {rob_oldest_macro_tag, rob_oldest_tag};
            5'h15: dbg_data = {rob_oldest_fault_tag_d, 7'd0, rob_oldest_fault_valid_d,
                               retirement_pending, retirement_data_pending, fault_request,
                               assist_request, software_request, replay_request,
                               replay_serialize_q, rob_release};
            5'h16: dbg_data = {ms_row.row_uip, 1'b0, issue_drained, serial_active,
                               streaming_active, md_reserved, md_ready, fp_div_ready,
                               flags_state_busy, tag_draining, recovery_active,
                               decode_stream_active, ms_row_valid, smc_busy,
                               2'(smc_state), rs_free_valid[0]};
            5'h17: dbg_data = {ms_stop_target, 3'd0, frontend_stop_fetch, bac_busy,
                               window_waiting_marks, window_request_valid, decode_valid[0],
                               5'(execution_valid), status_held_valid, sta_std_held_valid,
                               micro_result_drained};
            5'h18: dbg_data = {2'd0, 6'(sb_senior_used), 2'd0, 6'(sb_used), 2'd0, 6'(lb_used),
                               lb_reserve_ready, sb_reserve_ready, mob_drained,
                               mob_restart_drained, pmh_busy, pmh_i_req_valid,
                               pmh_d0_req_valid, pmh_d1_req_valid};
            5'h19: dbg_data = d_addr;
            5'h1a: dbg_data = {i_addr[31:16], 1'b0, d_valid, d_ready, d_write, d_io,
                               d_bypass, d_resp_valid, i_valid, i_ready, i_resp_valid,
                               writes_drained, i_snoop_busy, memory_valid, sta_valid,
                               address_drained, segment_owned};
            5'h1b: dbg_data = window_request_pc;
            5'h1c: dbg_data = cycles;
            5'h1d: dbg_data = retired;
            5'h1e: dbg_data = uops_retired;
            5'h1f: dbg_data = recoveries;
            default: dbg_data = 32'd0;
        endcase
    end

endmodule
