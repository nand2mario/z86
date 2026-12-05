// z86 out-of-order IA-32 CPU core (parameterized ROB/RS/LB/SB sizing:
// default FULL 40-ROB/16-RS/16-LB/12-SB, LITE 24-ROB/12-RS/8-LB/8-SB).
module core
    import z86_pkg::*;
    import z86_fetch_pkg::*;
    import z86_uop_pkg::*;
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
    output icache_fetch_req_t  i_req,
    input  logic               i_ready,
    input  icache_fetch_resp_t i_resp,
    output logic               i_resp_ready,

    // Data requests, responses, and VIPT/fast-store sideband.
    output dcu_req_t           d_req,
    input  logic               d_ready,
    output dcu_sideband_req_t  d_side_req,
    input  dcu_sideband_resp_t d_side_resp,
    input  dcu_resp_t          d_resp,
    output logic               d_resp_ready,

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
    output smc_probe_t            smc_probe,
    input  smc_resp_t             smc_resp = '0,
    output sb_sab_t               sb_sab,
    input  logic                  i_snoop_busy = 1'b0,
    output logic                  cache_maint_valid,
    output logic                  cache_maint_wb,
    input  logic                  cache_maint_busy = 1'b0,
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
    logic [31:0] decode_prefetch_pc, decode_hold_target, decode_hold_call_ret_pc;
    logic [1:0]  decode_hold_target_kind;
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
    logic perf_bac_clear, perf_btb_miss;
    logic decode_prediction_request;
    logic ifu_backend_redirect, frontend_redirect_hold;
    logic [31:0] ifu_backend_redirect_pc;
    logic [1:0] smc_state;
    logic smc_block_pair, smc_senior_wait, smc_senior_hit;
    logic smc_flush, smc_busy, smc_stop_fetch, smc_isb_hit;
    logic [31:0] decode_prediction_pc;
    logic branch_primary_valid, branch_secondary_valid, early_loop_taken;
    logic bac_busy, bac_address_valid, bac_address_secondary, bac_result_valid, bac_result_present, bac_result_secondary;
    logic bac_address_present;
    logic [4:0] branch_rsb_used;
    bac_request_t branch_primary, branch_secondary;
    bac_result_t bac_address, bac_result;
    logic predictor_clear;
    predictor_train_t ieu_predictor, predictor_bus;
    logic [10:0] spec_ghr, ghr_restore_val;
    // 83/93 -> 11/12/15: combine JEU predictor train payload with ROB BTB-clear pulse.
    always_comb begin : bundle_predictor_train
        predictor_bus       = ieu_predictor;
        predictor_bus.clear = predictor_clear;
    end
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
    localparam int RP_WRITEBACK = RP_INTEGER1 + 1;
    localparam int RP_IO = RP_WRITEBACK + 1;
    localparam int RP_REDIRECT = RP_IO + 1;
    localparam int RP_DISPATCH = RP_REDIRECT + 1;
    localparam int RP_STD = RP_DISPATCH + DISPATCH_PORTS;
    localparam int RP_ADDRESS = RP_STD + 1;
    localparam int RP_STA_ADDRESS = RP_ADDRESS + 1;
    localparam int RP_STA_WB = RP_STA_ADDRESS + 1;
    localparam int RP_STD_WB = RP_STA_WB + 1;
    localparam int RP_RS = RP_STD_WB + 1;
`ifdef Z86_HW_PATH
    localparam int RP_WRITEBACK_EXTRA = RP_RS;
`else
    localparam int RP_WRITEBACK_EXTRA = RP_RS + NS;
`endif
    localparam int ROB_READ_PORTS = RP_WRITEBACK_EXTRA + WB_LANES - 1;
    logic [5:0] rob_tail, rob_bias;
    logic [4:0] rob_release_count;
    logic [5:0] rob_used;
    logic rob_release, rob_restart;
    logic [WB_LANES-1:0] rob_wb_accepted;
    logic rob_sta_wb_accepted, rob_std_wb_accepted;
    logic rob_memory_fault;
    logic [COMPLETE_LANES-1:0] rob_older_load, rob_older_divide;
    z86_pkg::uop_tag_t rob_query_tag[ROB_READ_PORTS];
    rob_owner_t rob_query[ROB_READ_PORTS];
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
    read_source_t renamed_a[RENAME_LANES], renamed_b[RENAME_LANES];
    logic [RENAME_LANES-1:0] renamed_flags_in_rob, renamed_flags_local;
    uop_tag_t renamed_flags_tag[RENAME_LANES];
    logic [RENAME_LANES-1:0] rat_lane_valid;
    logic [RENAME_LANES-1:0] rat_a_high8, rat_b_high8, rat_flags_stall, rat_ready_mask;
    logic [1:0]              rat_merge_mode[RENAME_LANES];
    logic [RENAME_LANES-1:0] rat_merge_from_b, rat_merge_b_addr;
    logic [1:0]              rat_load_rrf_merge_mode[RENAME_LANES];
    logic [2:0]              rat_load_rrf_merge_gpr[RENAME_LANES];
    psrc_t rat_a_psrc[RENAME_LANES], rat_b_psrc[RENAME_LANES], rat_flags_psrc[RENAME_LANES];
    logic rename_active_q, recovery_release;
    macro_descriptor_t macro_reservation[RENAME_LANES];
    logic [COMPLETE_LANES-1:0] macro_observation_valid;
    logic serial_active, flags_state_busy;
    uop_tag_t serial_start_tag, flags_state_tag;
    z86_pkg::uop_tag_t next_tag;
    logic retirement_redirect, retirement_serial_release, retirement_muldiv_release;
    logic retirement_flags_state_release;
    logic streaming_active, micro_result_ready, micro_result_drained;
    uop_tag_t rob_oldest_tag, retirement_release_macro, retirement_publish_end_tag;
    logic [3:0] commit_store_id_next, commit_store_id_out, tail_store_id_next, tail_store_id_out;
    logic sb_spill_request, mob_restart_drained;
    uop_tag_t sb_spill_macro;
    z86_pkg::uop_tag_t retirement_release_tag;
    logic [31:0] retirement_redirect_pc;
    logic recovery_active, recovery_accept;
    z86_pkg::uop_tag_t recovery_cutoff;
    // US5729728 speculative microbranch JEClear/ROClear signals.
    logic micro_br_mispred, micro_redirect_valid, micro_rec_active, micro_clear;
    uop_tag_t micro_br_tag, micro_rec_cutoff;
    logic [15:0] micro_br_target, micro_redirect_row;
    logic idq_empty, rs_has_spec_microbr;
    wire  eff_recovery_active = recovery_active || micro_rec_active;
    wire uop_tag_t eff_recovery_cutoff = recovery_active ? recovery_cutoff : micro_rec_cutoff;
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
    logic [NS-1:0] issue_live;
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
    localparam int CORE_BR_PORT = SINGLE_ALU ? PORT_P0 : PORT_P1;
    wire br_slot_spec_microbr = execution_valid[CORE_BR_PORT] && !execution_kill[CORE_BR_PORT] &&
        (execution_payload[CORE_BR_PORT].u.kind == U_MICROBRANCH) &&
        execution_payload[CORE_BR_PORT].u.counted;
    wire spec_microbr_inflight = br_slot_spec_microbr || micro_br_mispred;
    wire spec_microbr_pending  = !idq_empty || rs_has_spec_microbr || spec_microbr_inflight || micro_rec_active;
    writeback_t std_status_candidate;
    logic std_status_request;
    memory_execution_t memory_payload, sta_payload;
    logic memory_valid, memory_payload_valid_raw, memory_consume, address_ready, address_drained, memory_fault;
    logic sta_valid, sta_payload_valid_raw, sta_mob_consume, sta_ready, sta_drained, sta_fault, rob_sta_fault;
    logic mob_memory_consume, mob_status_request, segment_result_valid, segment_drained;
    writeback_t mob_status_candidate, segment_candidate;
    logic segment_prepared, segment_owned, segment_idle_owned, segment_busy;
    logic segment_code_changed, segment_discard;
    uop_tag_t segment_prepared_tag, segment_prepared_macro;
    logic [31:0] segment_cs_base, segment_cs_limit, cs_limit;
    logic [3:0][31:0] cs_base_ifu_rep;
    logic [1:0][31:0] cs_base_p16_ifu_rep;
    logic [15:0] memory_fault_error, sta_fault_error, segment_fault_error, desc_lookup_sel;
    logic [3:0] memory_wp_hits, sta_wp_hits;
    logic [31:0] dr0, dr1, dr2, dr3, dr6_unused, dr7, live_reg37;
    logic debugctl_btf, altdr6_bt_armed, sasz_override_pending, sasz_override_stack32;
    logic hw_db_we, desc_lookup_sel_we, tentative_vm, checkpoint_publish, checkpoint_publish_raw, atomic_store_publish;
    logic sb_commit_range_raw, sb_commit_checkpoint_raw;
    (* max_fanout = 32 *) logic use_pmh_d;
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
    logic branch_resolved, branch_redirect;
    z86_pkg::uop_tag_t branch_tag;
    z86_pkg::uop_tag_t redirect_tag;
    z86_pkg::uop_tag_t redirect_last_tag;
    logic [31:0] redirect_target;
    logic [NL-1:0] allocated_loads;
    logic [NST-1:0] allocated_stores;
    writeback_t integer_candidate, integer_bypass_candidate, integer1_candidate, integer1_bypass_candidate;
    logic integer_supported, integer1_supported;
    rob_owner_t wb_owner[WB_LANES];
    logic [31:0] active_cr0, cr2_val, cr3_val, cr4_val, cr0_write_data;
    logic cr0_write_valid, sync_cs_base_pulse, sync_sasz_pulse, sync_sasz_stack32;
    logic native_event_seed;
    logic paging_enable, ifu_user_mode;
    logic hw_cr2_we, itlb_inv_valid, dtlb_maint_valid, d0_nonspec, d1_nonspec, rob_exec_idle, rob_any_fault;
    uop_tag_t rob_oldest_fault_tag;
    logic replay_request, replay_serialize_q, cs_d_bit;
    (* max_fanout = 24 *) logic code32_ifu, code32_id, code32_rob;
    logic [31:0] hw_cr2_data;
    logic [3:0] itlb_inv_cmd;
    logic [$clog2(NST + 1)-1:0] sb_senior_used;
    logic sb_has_senior;
    logic mob_memory_drained;
    logic [15:0] mob_sta_fault_error;
    logic [31:0] mob_sta_fault_cr2;
    pmh_req_t  pmh_i_req, pmh_d0_req, pmh_d1_req;
    pmh_resp_t pmh_i_resp, pmh_d0_resp, pmh_d1_resp;
    tlb_fill_t pmh_dtlb_fill, pmh_itlb_fill;
    logic pmh_mem_valid, pmh_mem_ready, pmh_mem_write, pmh_mem_bypass, pmh_mem_resp_valid, pmh_busy;
    logic [31:0] pmh_mem_addr, pmh_mem_wdata, cs_base_p16;
    logic [3:0] pmh_mem_be;
    dcu_req_t mob_d_req;
    dcu_resp_t mob_d_resp;
    logic mob_d_ready, mob_d_vipt_probe_valid, mob_d_st_req_valid, mob_d_resp_ready;
    (* max_fanout = 32 *) logic [1:0] d_hold_owner_q;

    // x87 fRAT/RfRAT, Port-0 FP execution, and committed FP state interconnect.
    psrc_t fp_a_psrc[RENAME_LANES], fp_b_psrc[RENAME_LANES];
    logic [RENAME_LANES-1:0] fp_a_is_stack, fp_b_is_stack, fp_dest_valid;
    logic [RENAME_LANES-1:0] fp_stack_fault, fp_stall, combined_rat_ready_mask, fp_st0_empty;
    logic [2:0] fp_dest_phys[RENAME_LANES], fp_spec_top[RENAME_LANES];
    fp_retire_t fp_retire_out[RENAME_LANES];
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
    frontend_restart_t ifu_restart;
    assign ifu_restart = '{
        valid:         frontend_redirect || (reset_n && !init_valid && window_target_sync),
        pc:            frontend_redirect ? frontend_redirect_pc : window_request_pc,
        restart_pc:    frontend_redirect ? frontend_restart_pc  : window_request_pc,
        retain_blocks: frontend_redirect ? frontend_retain_blocks : 1'b1,
        jeu_sel:       recovery_accept,
        jeu_pc:        redirect_target,
        bac_pc:        decode_prediction_request ? decode_prediction_pc : window_request_pc
    };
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
        .itlb_fill            (pmh_itlb_fill),
        .pmh_i_req            (pmh_i_req),
        .pmh_i_resp           (pmh_i_resp),
        .stop_fetch           (frontend_stop_fetch),
        .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
        .restart              (ifu_restart),
        .advance_valid        (window_request_valid),
        .advance_cursor_valid (window_cursor_valid),
        .target_sync          (window_target_sync),
        .advance_pc           (window_request_pc),
        .prefetch_valid       (decode_prefetch_valid),
        .prefetch_pc          (decode_prefetch_pc),
        .hold_sequential      (decode_hold_sequential),
        .hold_target          (decode_hold_target),
        .hold_target_kind     (decode_hold_target_kind),
        .hold_call_ret_pc     (decode_hold_call_ret_pc),
        .window_waiting_marks,
        .predictor            (predictor_bus),
        .btb_lookup_next_pc, .btb_lookup_pc, .btb_lookup_result,
        .return_pin_refresh   (!rsb_restore),
        .return_pin_valid, .return_pin_pc,
        .spec_rsb_push, .spec_rsb_pop, .spec_rsb_return_pc,
        .marked_window        (marked_fetch_window),
        .fetch_req            (i_req),
        .request_ready        (i_ready),
        .fetch_resp           (i_resp),
        .response_ready       (i_resp_ready),
        .smc_probe_valid      (smc_probe.valid),
        .smc_probe_line       (smc_probe.addr[31:4]),
        .smc_isb_hit          (smc_isb_hit)
    );
    // US5721855 Fig. 1 BTB 124 / Fig. 6: BTB cache 610 and Branch IP Table 630.
    (* keep_hierarchy = "soft" *) btb_cache #(
        .SET_BITS  (BTB_SET_BITS),
        .SYNC_READ (1'b1),
        .GSHARE_EN (GSHARE_EN)
    ) btb (
        .clk,
        .reset_n,
        .clear            (predictor_bus.clear),
        .enable           (predict_enable),
        .lookup_next_pc   (btb_lookup_next_pc),
        .lookup_ghr       (spec_ghr),
        .lookup_pc        (btb_lookup_pc),
        .lookup_result    (btb_lookup_result),
        .train            (predictor_bus.train),
        .conditional      (predictor_bus.conditional),
        .train_type       (predictor_bus.train_type),
        .actual_taken     (predictor_bus.taken),
        .actual_mispredict(predictor_bus.mispredict),
        .train_pc         (predictor_bus.pc),
        .train_ghr        (predictor_bus.ghr),
        .actual_target    (predictor_bus.target),
        .rsb_valid        (return_pin_valid),
        .rsb_tos          (return_pin_pc)
    );
    branch_ip_table #(
        .LANES (RENAME_LANES)
    ) branch_ip_table (
        .clk,
        .reset_n           (reset_n && !init_valid),
        .clear             (rat_clear),
        .bias              (rob_bias),
        .install_use_tail  (1'b1),
        .install_tail      (rob_tail),
        .install_valid     (branch_bit_install_valid),
        .install_tag       (emitting_tag),
        .install_nlip      (branch_bit_install_nlip),
        .install_rsb_used  (macro_rsb_used),
        .install_train_ghr (macro_train_ghr),
        .install_restore_ghr(macro_restore_ghr),
        .dispatch_tag      (dispatch_tag[SINGLE_ALU ? PORT_P0 : PORT_P1]),
        .dispatch_valid    (branch_bit_dispatch_valid),
        .dispatch_nlip     (branch_bit_dispatch_nlip),
        .dispatch_rsb_used (branch_bit_dispatch_rsb_used),
        .dispatch_train_ghr(branch_bit_dispatch_train_ghr),
        .dispatch_restore_ghr(branch_bit_dispatch_restore_ghr),
        .resolve_valid     (branch_resolved),
        .resolve_tag       (branch_tag)
    );
    logic event_inject_valid, event_inject_ready;
    logic [31:0] event_saved_ip;
    logic [4:0] event_length;
    // Decoder 840 <-> MS 128 transactions (stages 15–16).
    logic ms_clear, ms_lookup_valid, ms_lookup_ready, ms_lookup_streaming, ms_entry_valid;
    logic ms_row_valid, ms_row_ready, ms_accept_supported;
    logic ms_spec_microbr, ms_spec_pred_taken, ms_enter_eom_hold, ms_eom_hold_release;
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
        .stream_clear(init_valid || smc_flush || faulted || frontend_redirect_hold),
        .micro_redirect_valid,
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
        .ms_lookup_streaming,
        .ms_entry_valid,
        .ms_row_valid,
        .ms_row_ready,
        .ms_row,
        .ms_spec_microbr,
        .ms_spec_pred_taken,
        .ms_enter_eom_hold,
        .ms_eom_hold_release,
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
        .hold_target_kind(decode_hold_target_kind),
        .hold_call_ret_pc(decode_hold_call_ret_pc),
        .queue_clear(init_valid || backend_stream_clear || frontend_redirect_hold),
        .recovery_active,
        .stream_active(decode_stream_active),
        .idq_empty,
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
        .predictor(predictor_bus),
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
        .stream_clear             (init_valid || smc_flush || faulted || frontend_redirect_hold),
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
        .fetch_redirect_pc        (decode_prediction_pc),
        .perf_bac_clear           (perf_bac_clear),
        .perf_btb_miss            (perf_btb_miss)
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
    wire cache_maint_busy_eff = cache_maint_valid || cache_maint_busy;
    assign frontend_stop_fetch = halted || faulted || event_busy ||
        smc_stop_fetch || cache_maint_busy_eff ||
        control_protocol.task_committed || control_protocol.post_e7_committed ||
        frontend_redirect_hold;
    assign frontend_stop_decode = frontend_stop_fetch;
    assign backend_frontend_redirect = ifu_backend_redirect;
    // The three-wide decoder exit matches RAT/ALLOC. Unconsumed heads stay
    // resident in the ID queue.
    // Stage 21: compute per-cluster `rs_insert_valid` copies from the 3-bit
    // `{rat_lane_valid, combined_rat_ready_mask, allocation_allowed}` inputs so one LUT
    // does not fan out across 646 ID/RAT/RS/ROB/MOB loads.
    logic [RENAME_LANES-1:0] x87_wait_mf, fxch_zero_exec;
    logic x87_trap_any0;
    assign rs_insert_valid_id  = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign rs_insert_valid_rat = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign rs_insert_valid_rs  = (rat_lane_valid & combined_rat_ready_mask & allocation_allowed) & ~fxch_zero_exec;
    assign rs_insert_valid_rob = rat_lane_valid & combined_rat_ready_mask & allocation_allowed;
    assign decode_consume = RENAME_LANES'(rs_insert_valid_id);
    for (genvar lane = 0; lane < RENAME_LANES; lane++) begin : decode_exit
        assign template_pending[lane]        = decode_valid[lane];
        assign emitting_feedback_token[lane] = decode_tokens[lane];
        assign template_first[lane]          = decode_first[lane];
        assign decode_fp_predec[lane]        = decode_rat_predec[lane].fp_dec;
        assign emitting_int_predec[lane]     = decode_rat_predec[lane].int_dec;
    end
    wire backend_restart_drained = (mob_drained || (streaming_active && mob_restart_drained)) &&
        md_drained && !status_held_valid && !sta_std_held_valid && !(|wb_valid) && !(|wb_grants) &&
        !sta_status_request && !std_status_request &&
        !branch_redirect && !micro_br_mispred && !micro_rec_active && issue_drained && !retirement_pending &&
        !retirement_data_pending && !(|source_pending) && address_drained &&
        sta_drained &&
        (segment_drained || (streaming_active && segment_idle_owned)) &&
        micro_result_drained;
    wire backend_restart_cancel = rat_clear || branch_redirect || micro_br_mispred || micro_rec_active ||
        sta_std_held_valid ||
        (|wb_valid) || (|wb_grants) || !(mob_drained || (streaming_active && mob_restart_drained));
    // Stage 21 resolves RAT names and atomically allocates ROB/RS/MOB rows.
    (* keep_hierarchy = "soft" *) allocator #(.ROB_TAG_LIMIT(ROB_TAG_LIMIT)) allocator (
        .clk,
        .reset_n,
        .init_valid,
        .rat_clear,
        .micro_clear,
        .single_step,
        .halted,
        .faulted,
        .recovery_active,
        .recovery_accept,
        .recovery_cutoff,
        .micro_rec_active,
        .micro_rec_cutoff,
        .retirement_redirect(retirement_redirect || frontend_redirect_hold),
        .retirement_serial_release,
        .commit_store_id_next,
        .commit_store_id_out,
        .tail_store_id_next,
        .tail_store_id_out,
        .retirement_flags_state_release,
        .tag_draining,
        .replay_serialize(replay_serialize_q || control_protocol.task_committed || control_protocol.post_e7_committed),
        .replay_exec_idle(rob_exec_idle),
        .backend_restart_drained,
        .backend_restart_cancel,
        .rob_restart,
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
        .raw_uop(decode_ops),
        .emitting_feedback_token,
        .raw_info(decode_info),
        .template_first,
        .raw_last(decode_last),
        .active_cr0,
        .fp_fcw,
        .fp_fsw,
        .fp_stall,
        .x87_wait_mf,
        .x87_trap_any0,
        .fxch_zero_exec,
        .combined_rat_ready_mask,
        .emitting_uop,
        .template_last,
        .stream_clear,
        .recovery_release,
        .rename_active_q,
        .streaming_active,
        .serial_active,
        .serial_start_tag,
        .flags_state_busy,
        .flags_state_tag,
        .next_tag,
        .emitting_tag,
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
        .rs_insert_sources,
        .rs_insert_immediate,
        .macro_close_count,
        .rob_install_metadata,
        .load_reserve,
        .load_reserve_tag,
        .load_reserve_rrf_merge_mode,
        .load_reserve_rrf_merge_gpr,
        .store_reserve,
        .store_reserve_tag,
        .store_reserve_macro,
        .store_reserve_size,
        .store_reserve_id,
        .serial_admitted,
        .allocation_candidate (rat_lane_valid),
        .allocation_allowed,
        .rat_a_high8,
        .rat_b_high8,
        .rat_merge_mode,
        .rat_merge_from_b,
        .rat_merge_b_addr,
        .rat_load_rrf_merge_mode,
        .rat_load_rrf_merge_gpr,
        .rat_ready_mask,
        .renamed_a,
        .renamed_b,
        .renamed_flags_in_rob,
        .renamed_flags_local,
        .renamed_flags_tag,
        .fp_a_psrc,
        .fp_b_psrc,
        .fp_a_is_stack,
        .fp_b_is_stack,
        .fp_dest_valid,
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
            assert (!(branch_ip_table.pending_valid[lane] &&
                branch_ip_table.pending_tag[lane] == dispatch_tag[SINGLE_ALU ? PORT_P0 : PORT_P1]))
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
        .USE_PREDEC(RENAME_LANES >= 2)
    ) rename_maps (
        .clk,
        .reset_n,
        .clear                    (init_valid || rat_clear),
        .accept                   (rs_insert_valid_rat & ~RENAME_LANES'(x87_trap_any0)),
        .lane_valid               (decode_raw_valid),

        .emitting_uop             (decode_ops),
        .predec_int               (emitting_int_predec),
        .destination_tag          (emitting_tag),

        .flags_stall              (rat_flags_stall),
        .partial_register_stall   (),
        .ready_mask               (rat_ready_mask),
        .source_a_psrc            (rat_a_psrc),
        .source_b_psrc            (rat_b_psrc),
        .source_a_stall           (),
        .source_b_stall           (),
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
        .accept               (rs_insert_valid_rat & ~RENAME_LANES'(x87_trap_any0)),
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
    logic        load_wake_valid, load_bypass_valid, load_bypass_int_valid;
    uop_tag_t    load_wake_tag, load_bypass_int_tag;
    logic        load_spec_wake_valid, load_spec_bypass_valid;
    uop_tag_t    load_spec_wake_tag, load_spec_bypass_tag;
    logic [31:0] load_spec_bypass_data;
    logic        md_wake_valid;
    uop_tag_t    md_wake_tag;
    writeback_t  load_bypass_payload;
    logic [63:0] load_bypass_int_data;
    logic [5:0]  dispatch_macro_slot_p1, next_dispatch_macro_slot_p1;
    logic        dispatch_br_valid;
    // RS owns stages 21/22 storage and 31/32 scheduling/dispatch.
    (* keep_hierarchy = "soft" *) rs reservation_station (
        .clk (clk),
        .reset_n (reset_n),
        .init_valid (init_valid),
        .rat_clear (rat_clear),
        .faulted (faulted),
        .halted (halted),
        .recovery_active (eff_recovery_active),
        .recovery_cutoff (eff_recovery_cutoff),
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
                           !(execution_payload[PORT_P0].u.kind == U_DOUBLE_SHIFT &&
                             (!execution_payload[PORT_P0].count_packet.valid ||
                              (!execution_payload[PORT_P0].u.flags_local &&
                               execution_payload[PORT_P0].count_packet.size != execution_payload[PORT_P0].u.size))) &&
                           ((execution_payload[PORT_P0].flags_valid & execution_payload[PORT_P0].u.required_flags) ==
                            execution_payload[PORT_P0].u.required_flags)),
        .eu_bypass0_payload (integer_bypass_candidate),
        .eu_bypass1_valid (!SINGLE_ALU && execution_valid[PORT_P1] && !execution_kill[PORT_P1] &&
                           is_eu_bypass_producer(execution_payload[PORT_P1].u) &&
                           !is_port0_only_uop(execution_payload[PORT_P1].u.kind, execution_payload[PORT_P1].u.op) &&
                           execution_payload[PORT_P1].u.size != 2'd3 &&
                           ((execution_payload[PORT_P1].flags_valid & execution_payload[PORT_P1].u.required_flags) ==
                            execution_payload[PORT_P1].u.required_flags)),
        .eu_bypass1_payload (integer1_bypass_candidate),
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
        .load_spec_wake_valid(load_spec_wake_valid && !use_pmh_d),
        .load_spec_wake_tag  (load_spec_wake_tag),
        .eu_bypass4_valid    (load_spec_bypass_valid && !use_pmh_d),
        .eu_bypass4_tag      (load_spec_bypass_tag),
        .eu_bypass4_data     (load_spec_bypass_data),
        .flags_state_busy (flags_state_busy),
        .flags_state_tag (flags_state_tag),
        .pe_mode (active_cr0[0]),
        .serial_active (serial_active),
        .serial_start_tag (serial_start_tag),
        .wb_p0_valid (wb_grants[WB_INTEGER]),
        .wb_p0_tag (integer_candidate.tag),
        .seg_busy (segment_busy),
        .spec_microbr_inflight (spec_microbr_inflight),
        .cache_maint_busy      (cache_maint_busy_eff),
        .has_spec_microbr (rs_has_spec_microbr),
        .rob_oldest_tag (rob_oldest_tag),
        .md_ready (md_ready),
        .md_reserved (1'b0),
        .fp_div_ready (fp_div_ready),
        .paired_store_ready (paired_store_ready),
        .paired_store_tag (paired_store_tag),
        .issue_live (issue_live),
        .dispatch_tag (dispatch_tag),
        .dispatch_macro_slot_p1 (dispatch_macro_slot_p1),
        .next_dispatch_macro_slot_p1 (next_dispatch_macro_slot_p1),
        .dispatch_br_valid (dispatch_br_valid),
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
    logic        mtrr_wr_valid;
    logic [8:0]  mtrr_wr_index;
    logic [31:0] mtrr_wr_data;
    // Execution cluster: integer execution unit (US5721855 Fig. 1 IEU 144).
    (* keep_hierarchy = "soft" *) ieu #(
        .ENABLE_LEGACY_619 (z86_microcode_image_pkg::ENABLE_LEGACY_619)
    ) ieu (
        .clk, .reset_n, .init_valid, .init_vm(init_flags[17]), .rat_clear, .micro_clear,
        .segment_discard(segment_discard && !assist_request),
        .execution_payload, .execution_valid, .execution_kill,
        .branch_nextip_q, .branch_nlip_q, .branch_prediction_q, .branch_static_target_q,
        .branch_conditional_q, .branch_streaming_q, .branch_type_q, .branch_rsb_used_q,
        .branch_train_ghr_q, .branch_restore_ghr_q,
        .branch_last_tag_q,
        .cr0(active_cr0), .cr2_out(cr2_val), .cr3_out(cr3_val), .cr4_out(cr4_val), .cr0_write_valid, .cr0_write_data,
        .cpl_write_valid, .cpl_write_value,
        .rrf_flags, .system_flags_written, .eflags, .cs_base,
        .segment_cs_base, .segment_cs_limit, .segment_cpl(active_cpl), .segments, .control_protocol, .a20_enable,
        .serial_active,
        .single_step,
        .pmc_inc0, .pmc_inc1, .perfevtsel0, .perfevtsel1,
        .wb_grants, .integer_candidate, .integer_bypass_candidate, .integer_supported,
        .integer1_candidate, .integer1_bypass_candidate, .integer1_supported, .md_candidate,
        .md_response_live (1'b1),
        .md_execute_ready, .md_req, .md_ready, .fp_div_ready, .p0_async_accept,
        .md_resp, .md_rtag, .md_drained, .md_wake_valid, .md_wake_tag,
        .recovery_accept, .branch_resolved, .branch_tag, .branch_redirect, .redirect_tag, .redirect_last_tag,
        .redirect_target, .micro_br_mispred, .micro_br_tag, .micro_br_target, .predictor(ieu_predictor),
        .rsb_restore, .rsb_restore_used, .ghr_restore_val, .iret_begin,
        .retirement_serial_release, .desc_lookup_sel, .sasz_sync_consume(sync_sasz_pulse),
        .hw_db_we, .hw_db_conditions,
        .hw_cr2_we, .hw_cr2_data,
        .native_event_seed, .native_event_reg37(32'hb000_0004),
        .dr0_out(dr0), .dr1_out(dr1), .dr2_out(dr2), .dr3_out(dr3), .dr6_out(dr6_unused), .dr7_out(dr7),
        .debugctl_btf, .altdr6_bt_armed, .sasz_override_pending, .sasz_override_stack32,
        .itlb_inv_valid, .itlb_inv_cmd,
        .cache_maint_valid, .cache_maint_wb,
        .mtrr_wr_valid, .mtrr_wr_index, .mtrr_wr_data,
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
        .lookup_streaming    (ms_lookup_streaming),
        .entry_valid         (ms_entry_valid),
        .row_valid           (ms_row_valid),
        .row_ready           (ms_row_ready),
        .row                 (ms_row),
        .row_spec_microbr    (ms_spec_microbr),
        .row_spec_pred_taken (ms_spec_pred_taken),
        .row_enter_eom_hold  (ms_enter_eom_hold),
        .eom_hold_release    (ms_eom_hold_release),
        .accept_supported    (ms_accept_supported),
        .accept_loop_command (ms_accept_loop_command),
        .stop_target         (ms_stop_target),
        .stop_fallthrough    (ms_stop_fallthrough),
        .micro_redirect_valid,
        .micro_redirect_row,
        .spec_microbr_pending,
        .resolution_clear    (init_valid || rat_clear),
        .squash_valid        (eff_recovery_active), .squash_cutoff(eff_recovery_cutoff),
        .result_valid        (wb_grants[SINGLE_ALU ? WB_INTEGER : WB_INTEGER1] &&
                              has_ms_feedback(execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.kind,
                                              execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.op) &&
                              !(execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.kind == U_MICROBRANCH &&
                                execution_payload[SINGLE_ALU ? PORT_P0 : PORT_P1].u.counted)),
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
    logic     rob_oldest_fault_valid_d;
    uop_tag_t rob_oldest_fault_tag_d;
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear) begin
        if (memory_valid)
            assert (memory_fault == (rob_memory_fault || memory_payload.fault != 0))
                else $fatal(1, "agu memory_fault (%b) diverged from rob_memory_fault (%b)",
                            memory_fault, rob_memory_fault);
        if (sta_valid)
            assert (sta_fault == (rob_sta_fault || sta_payload.fault != 0))
                else $fatal(1, "agu sta_fault (%b) diverged from rob_sta_fault (%b)",
                            sta_fault, rob_sta_fault);
    end
`endif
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
        .recovery_active(eff_recovery_active), .recovery_cutoff(eff_recovery_cutoff),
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
        .memory_execute, .rob_oldest_fault_valid_d, .rob_oldest_fault_tag_d, .memory_fault, .sta_fault,
        .segment_discard, .assist_preserve(assist_request && !faulted), .status_accept, .rrf_publish,
        .retirement_release_macro,
        .segment_result_valid, .segment_candidate, .segment_fault_error,
        .segment_prepared, .segment_owned,
        .segment_idle_owned, .segment_busy, .segment_prepared_tag,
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
            !(execution_payload[PORT_P0].u.kind == U_DOUBLE_SHIFT &&
              (!execution_payload[PORT_P0].count_packet.valid ||
               (!execution_payload[PORT_P0].u.flags_local &&
                execution_payload[PORT_P0].count_packet.size != execution_payload[PORT_P0].u.size))) &&
            ((execution_payload[PORT_P0].flags_valid & execution_payload[PORT_P0].u.required_flags) ==
             execution_payload[PORT_P0].u.required_flags)) begin
            assert (integer_candidate.fault == 8'd0)
            else $fatal(1, "eu_bypass0_valid asserted on faulting P0 integer uop");
            assert (integer_bypass_candidate === integer_candidate)
            else $fatal(1, "integer_bypass_candidate diverged from integer_candidate");
        end
        if (reset_n && !init_valid && execution_valid[PORT_P1] && !execution_kill[PORT_P1] &&
            is_eu_bypass_producer(execution_payload[PORT_P1].u) &&
            !is_port0_only_uop(execution_payload[PORT_P1].u.kind, execution_payload[PORT_P1].u.op) &&
            execution_payload[PORT_P1].u.size != 2'd3 &&
            ((execution_payload[PORT_P1].flags_valid & execution_payload[PORT_P1].u.required_flags) ==
             execution_payload[PORT_P1].u.required_flags)) begin
            assert (integer1_candidate.fault == 8'd0)
            else $fatal(1, "eu_bypass1_valid asserted on faulting P1 integer uop");
            assert (integer1_bypass_candidate === integer1_candidate)
            else $fatal(1, "integer1_bypass_candidate diverged from integer1_candidate");
        end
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
        .micro_clear,
        .micro_cutoff       (micro_rec_cutoff),
        .rob_restart,
        .a20_enable,
        .protect_uma,
        .paging_enable      (paging_enable),
        .cr0_cd             (active_cr0[30]),
        .cr0_wp             (active_cr0[16]),
        .cr4_pge            (cr4_val[7]),
        .device_mmio_enable,
        .device_mmio_base,
        .device_mmio_mask,
        .d0_nonspec,
        .d1_nonspec,
        .lb_reserve                (load_reserve),
        .lb_reserve_rrf_merge_mode (load_reserve_rrf_merge_mode),
        .lb_reserve_rrf_merge_data (rrf_working_gpr[load_reserve_rrf_merge_gpr][31:8]),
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
        .sb_has_senior_out  (sb_has_senior),
        .commit_store_id_next,
        .commit_store_id_out,
        .tail_store_id_next,
        .tail_store_id_out,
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
                             (!eff_recovery_active || memory_payload.tag <= eff_recovery_cutoff)),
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
        .pmh_d0_req, .pmh_d0_resp,
        .pmh_d1_req, .pmh_d1_resp,
        .dtlb_fill          (pmh_dtlb_fill),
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
        .load_spec_wake_valid,
        .load_spec_wake_tag,
        .load_spec_bypass_valid,
        .load_spec_bypass_tag,
        .load_spec_bypass_data,
        .status_candidate   (mob_status_candidate),
        .io_candidate,
        .load_grant         (wb_grants[WB_LOAD]),
        .status_grant       (status_ready),
        .io_grant           (wb_grants[WB_IO]),
        .io_live            (rob_query[RP_IO].valid),
        .drained            (mob_drained),
        .restart_drained    (mob_restart_drained),
        .memory_drained     (mob_memory_drained),
        .d_req              (mob_d_req),
        .d_ready            (mob_d_ready),
        .d_vipt_probe_valid (mob_d_vipt_probe_valid),
        .d_vipt_probe_set   (d_side_req.vipt_probe_set),
        .d_vipt_probe_bank  (d_side_req.vipt_probe_bank),
        .d_req_lb_idx       (d_side_req.req_lb_idx),
        .d_vipt_wake_hint   (d_side_req.vipt_wake_hint),
        .d_vipt_wake_addr   (d_side_req.vipt_wake_addr),
        .d_vipt_wake_id     (d_side_req.vipt_wake_id),
        .d_st_req_valid     (mob_d_st_req_valid),
        .d_st_req_ready     (d_side_resp.st_req_ready && !use_pmh_d),
        .d_st_req_addr      (d_side_req.st_req_addr),
        .d_st_req_data      (d_side_req.st_req_data),
        .d_st_req_be        (d_side_req.st_req_be),
        .d_st_req_wide      (d_side_req.st_req_wide),
        .d_st_req_rev_dword (d_side_req.st_req_rev_dword),
        .d_held_valid       (d_side_req.held_valid),
        .d_held_write       (d_side_req.held_write),
        .d_held_addr        (d_side_req.held_addr),
        .d_hit_wake_valid   (d_side_resp.hit_wake_valid),
        .d_hit_wake_vipt    (d_side_resp.hit_wake_vipt),
        .d_hit_wake_id      (d_side_resp.hit_wake_id),
        .d_hit_wake_idx     (d_side_resp.hit_wake_idx),
        .d_vipt_fast_hit    (d_side_resp.vipt_fast_hit && !use_pmh_d),
        .d_vipt_fast_data32 (d_side_resp.vipt_fast_data32),
        .d_resp             (mob_d_resp),
        .d_resp_ready       (mob_d_resp_ready),
        .d_resp_slot_fast   (d_side_resp.resp_slot_fast),
        .d_resp_slot_rep    (d_side_resp.resp_slot_rep),
        .smc_enable,
        .fp_fcw,
        .smc_probe,
        .smc_resp           ('{
            valid:    smc_resp.valid,
            hit:      smc_resp.hit || smc_isb_hit,
            idx:      smc_resp.idx,
            macrotag: smc_resp.macrotag,
            last:     smc_resp.last
        }),
        .smc_block_pair,
        .smc_senior_wait,
        .smc_senior_hit,
        .sb_sab,
        .pmu_mob_events
    );

    // Page Miss Handler: US5721855 Fig. 1 PMH 146; US5680565; US5564111.
    wire pmh_i_pipe_idle = (rob_used == 6'd0) && !decode_valid[0] && !decode_stream_active &&
                           !bac_busy && !frontend_redirect && !frontend_stop_fetch && !event_flush;
    (* keep_hierarchy = "soft" *) pmh page_miss_handler (
        .clk             (clk),
        .reset_n         (reset_n && !init_valid),
        .tlb_invalidate  (dtlb_maint_valid || itlb_inv_valid || !paging_enable),
        .stores_drained  (!sb_has_senior && !(d_side_req.held_valid && d_side_req.held_write) && writes_drained),
        .cr0_wp          (active_cr0[16]),
        .cr3             (cr3_val),
        .cr4_pse         (cr4_val[4]),
        .cr4_pge         (cr4_val[7]),
        .a20_enable      (a20_enable),
        .mtrr_wr_valid   (mtrr_wr_valid),
        .mtrr_wr_index   (mtrr_wr_index),
        .mtrr_wr_data    (mtrr_wr_data),
        .d0_req          (pmh_d0_req),
        .d0_resp         (pmh_d0_resp),
        .d1_req          (pmh_d1_req),
        .d1_resp         (pmh_d1_resp),
        .i_req           (pmh_i_req),
        .i_resp          (pmh_i_resp),
        .i_req_pipe_idle (pmh_i_pipe_idle),
        .dtlb_fill       (pmh_dtlb_fill),
        .itlb_fill       (pmh_itlb_fill),
        .mem_valid       (pmh_mem_valid),
        .mem_ready       (pmh_mem_ready),
        .mem_addr        (pmh_mem_addr),
        .mem_wdata       (pmh_mem_wdata),
        .mem_be          (pmh_mem_be),
        .mem_write       (pmh_mem_write),
        .mem_bypass      (pmh_mem_bypass),
        .mem_resp_valid  (pmh_mem_resp_valid),
        .mem_resp_data   (d_resp.data[31:0]),
        .busy            (pmh_busy)
    );

    localparam logic [31:0] PMH_DCU_ID = 32'h8000_0000;
    logic unused_core_signals;
    assign unused_core_signals = mob_memory_drained;
    assign d_side_req.vipt_probe_valid = mob_d_vipt_probe_valid && !use_pmh_d;
    assign d_side_req.st_req_valid     = mob_d_st_req_valid && !use_pmh_d;
    // 42: lock the presented DCU requester across backpressure cycles; otherwise prefer PMH walks.
    always_comb begin : select_dcu_requester
        if (d_hold_owner_q == 2'd1)      use_pmh_d = 1'b1;
        else if (d_hold_owner_q == 2'd2) use_pmh_d = 1'b0;
        else                             use_pmh_d = pmh_mem_valid;

        if (use_pmh_d) begin
            d_req = '{
                valid:  pmh_mem_valid,
                addr:   pmh_mem_addr,
                id:     PMH_DCU_ID,
                data:   {32'd0, pmh_mem_wdata},
                be:     {4'd0, pmh_mem_be},
                write:  pmh_mem_write,
                bypass: pmh_mem_bypass,
                io:     1'b0,
                wide:   1'b0,
                alloc:  1'b0
            };
        end else begin
            d_req = mob_d_req;
        end
    end
    // 42/43: route DCU ready and tagged responses back to PMH or MOB without coupling d_ready -> d_req.valid.
    always_comb begin : route_dcu_ready_resp
        pmh_mem_ready = use_pmh_d ? d_ready : 1'b0;
        mob_d_ready   = use_pmh_d ? 1'b0 : d_ready;
        mob_d_resp    = d_resp;
        if (d_resp.id[31]) begin
            pmh_mem_resp_valid = d_resp.valid;
            mob_d_resp.valid   = 1'b0;
            d_resp_ready       = 1'b1;
        end else begin
            pmh_mem_resp_valid = 1'b0;
            d_resp_ready       = mob_d_resp_ready;
        end
    end
    // 42: retain active DCU requester ownership while d_req.valid && !d_ready.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid || d_ready)
            d_hold_owner_q <= 2'd0;
        else if (d_hold_owner_q == 2'd0 && d_req.valid)
            d_hold_owner_q <= use_pmh_d ? 2'd1 : 2'd2;
    end

    // Writeback: arbitration and broadcast, stages 81–83.
    // Source identity was checked before releasing the RS row. The unit's
    // exclusive macro reservation keeps that owner stable in this slot.
    assign integer_execute = execution_valid[PORT_P0] && !execution_kill[PORT_P0] &&
        !(execution_payload[PORT_P0].u.kind inside {U_MUL, U_DIV, U_FP_PIPE});
    assign integer1_execute = !SINGLE_ALU && execution_valid[PORT_P1] && !execution_kill[PORT_P1];
    assign memory_execute = memory_valid && rob_query[RP_ADDRESS].valid && !faulted && !halted &&
        (!eff_recovery_active || memory_payload.tag <= eff_recovery_cutoff);
    assign sta_execute = sta_valid && (SHARED_AGU ? rob_query[RP_ADDRESS].valid : rob_query[RP_STA_ADDRESS].valid) && !faulted && !halted &&
        (!eff_recovery_active || sta_payload.tag <= eff_recovery_cutoff);
    assign std_execute = execution_valid[PORT_P4] && !execution_kill[PORT_P4] && rob_query[RP_STD].valid &&
        !faulted && !halted && (!eff_recovery_active || execution_payload[PORT_P4].tag <= eff_recovery_cutoff);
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
        .md_resp, .md_response_live (1'b1), .md_req, .md_ready, .md_reserved (1'b0),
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
`ifndef Z86_HW_PATH
    for (genvar row = 0; row < NS; row++) begin : rob_rs_queries
        assign rob_query_tag[RP_RS + row] = reservation_station.rs_release_tag[row];
        assign issue_live[row] = rob_query[RP_RS+row].valid;
    end
`else
    assign issue_live = '1;
`endif
`ifndef Z86_HW_PATH
    for (genvar port_index = 0; port_index < DISPATCH_PORTS; port_index++) begin : rob_dispatch_checks
        localparam int EXEC_RP = port_index == PORT_P0 ? RP_INTEGER :
            port_index == PORT_P1 ? RP_INTEGER1 : RP_STD;
        assign dispatch_live[port_index] = rob_query[RP_DISPATCH+port_index].valid;
        always_ff @(posedge clk) begin
            if (reset_n && !init_valid && !rat_clear && dispatch_live[port_index])
                assert (dispatch_macro[port_index] == rob_query[RP_DISPATCH+port_index].macrotag)
                else $fatal(1, "LUTRAM dispatch_macro diverged from rob_query macrotag");
            if (port_index != PORT_P2 && port_index != PORT_P3 &&
                reset_n && !init_valid && !rat_clear && execution_valid[port_index] && !execution_kill[port_index])
                assert (rob_query[EXEC_RP].valid && !rob_query[EXEC_RP].done &&
                    rob_query[EXEC_RP].macrotag == execution_payload[port_index].macrotag)
                else $fatal(1, "Execution slot lost its unfinished ROB owner");
        end
    end
`else
    assign dispatch_live = '1;
`endif
    function automatic logic [ROB_READ_PORTS-1:0] build_rob_port_mask();
        logic [ROB_READ_PORTS-1:0] m;
        m = '1;
        if (SINGLE_ALU) begin
            m[RP_INTEGER1]            = 1'b0;
            m[RP_DISPATCH + PORT_P1]  = 1'b0;
        end
        if (SHARED_AGU) begin
            m[RP_STA_ADDRESS]         = 1'b0;
            m[RP_DISPATCH + PORT_P3]  = 1'b0;
        end
`ifdef Z86_HW_PATH
        // Dispatch-stage macrotags come directly from `dispatch_macro_out` (P2/P3)
        // and `dispatch_macro_slot_p1` (branch port); `rob_query[RP_DISPATCH+*]` is sim-only.
        m[RP_DISPATCH +: DISPATCH_PORTS] = '0;
`endif
        return m;
    endfunction
    localparam logic [ROB_READ_PORTS-1:0] ROB_ACTIVE_PORT_MASK = build_rob_port_mask();
`ifdef Z86_HW_PATH
    // AGU ports P2 (load/EA), P3 (STA, when !SHARED_AGU), and the JEU branch port
    // (P0 when SINGLE_ALU, else P1, feeding macro_table.dispatch_tag) consume dispatch
    // macrotag in hardware; STD (P4) matches SB entries strictly via rolling `store_id[3:0]`.
    localparam logic [DISPATCH_PORTS-1:0] ROB_DISPATCH_MACRO_MASK =
        (DISPATCH_PORTS'(1) << (SINGLE_ALU ? PORT_P0 : PORT_P1)) |
        (DISPATCH_PORTS'(1) << PORT_P2) |
        (SHARED_AGU ? '0 : (DISPATCH_PORTS'(1) << PORT_P3));
`else
    localparam logic [DISPATCH_PORTS-1:0] ROB_DISPATCH_MACRO_MASK = '1;
`endif
    // Pack/unpack stage-typed ROB boundary structs.
    rob_alloc_req_t  rob_alloc_req;
    rob_retire_bus_t rob_retire_bus;
    rob_debug_in_t   rob_debug_in;
    rob_debug_out_t  rob_debug_out;
    rob_smc_in_t     rob_smc_in;
    rob_smc_out_t    rob_smc_out;
    rob_fp_in_t      rob_fp_in;
    rob_fp_out_t     rob_fp_out;

    assign rob_alloc_req.restart       = rob_restart;
    assign rob_alloc_req.next_tag      = next_tag;
    assign rob_alloc_req.insert_valid  = rs_insert_valid_rob;
    assign rob_alloc_req.decode_accept = decode_accept;
    assign rob_alloc_req.last          = template_last;
    for (genvar gl = 0; gl < RENAME_LANES; gl++) begin : pack_rob_alloc_req
        assign rob_alloc_req.emitting_tag[gl]      = emitting_tag[gl];
        assign rob_alloc_req.macro_tag[gl]         = template_macro_tag[gl];
        assign rob_alloc_req.metadata[gl]          = rob_install_metadata[gl];
        assign rob_alloc_req.macro_slot[gl]        = template_macro_slot[gl];
        assign rob_alloc_req.macro_reservation[gl] = macro_reservation[gl];
        assign rob_alloc_req.macro_prediction[gl]  = macro_prediction[gl];
        assign rob_alloc_req.macro_close_count[gl] = macro_close_count[gl];
    end

    assign rob_release                    = rob_retire_bus.release_valid;
    assign rob_release_count              = rob_retire_bus.release_count;
    assign retirement_release_tag         = rob_retire_bus.release_tag;
    assign retirement_release_macro       = rob_retire_bus.release_macro;
    assign retirement_publish_end_tag     = rob_retire_bus.publish_end_tag;
    assign rrf_publish                    = rob_retire_bus.rrf_publish;
    assign rat_retire                     = rob_retire_bus.rat_retire;
    assign rat_retire_flags               = rob_retire_bus.rat_retire_flags;
    assign rat_retire_flags_raw           = rob_retire_bus.rat_retire_flags_raw;
    assign rrf_write                      = rob_retire_bus.rrf_write;
    assign retirement_serial_release      = rob_retire_bus.serial_release;
    assign retirement_flags_state_release = rob_retire_bus.flags_state_release;
    assign retirement_muldiv_release      = rob_retire_bus.muldiv_release;
    assign checkpoint_publish             = rob_retire_bus.checkpoint_publish;
    assign checkpoint_publish_raw         = rob_retire_bus.checkpoint_publish_raw;
    assign checkpoint_publish_tag         = rob_retire_bus.checkpoint_publish_tag;
    assign atomic_store_publish           = rob_retire_bus.atomic_store_publish;
    assign atomic_store_tag               = rob_retire_bus.atomic_store_tag;
    assign sb_commit_range_raw            = rob_retire_bus.sb_commit_range_raw;
    assign sb_commit_checkpoint_raw       = rob_retire_bus.sb_commit_checkpoint_raw;
    assign segment_discard                = rob_retire_bus.segment_discard;
    for (genvar gr = 0; gr < RETIRE_LANES; gr++) begin : unpack_rob_retire_bus
        assign rat_retire_tag[gr]  = rob_retire_bus.rat_retire_tag[gr];
        assign rrf_destination[gr] = rob_retire_bus.rrf_destination[gr];
    end

    assign rob_debug_in = '{
        dr0:             dr0,
        dr1:             dr1,
        dr2:             dr2,
        dr3:             dr3,
        dr7:             dr7,
        debugctl_btf:    debugctl_btf,
        altdr6_bt_armed: altdr6_bt_armed,
        memory_wp_we:    memory_execute && mob_memory_consume && !memory_fault &&
                         !memory_payload.canceled && mob_status_candidate.fault == 8'd0 &&
                         !is_agu_segment_op(memory_payload.kind, memory_payload.op),
        memory_wp_hits:  memory_wp_hits,
        sta_wp_we:       sta_execute && sta_mob_consume && !sta_fault &&
                         !sta_payload.canceled && sta_status_fault == 8'd0,
        sta_wp_hits:     sta_wp_hits,
        sta_err_we:      sta_execute && sta_mob_consume && !sta_payload.canceled &&
                         sta_status_fault != 8'd0 && sta_status_fault != FAULT_REPLAY,
        sta_err_tag:     sta_payload.tag,
        sta_err_code:    mob_sta_fault_error,
        sta_err_cr2:     mob_sta_fault_cr2
    };
    assign d0_nonspec           = rob_debug_out.d0_nonspec;
    assign d1_nonspec           = rob_debug_out.d1_nonspec;
    assign rob_exec_idle        = rob_debug_out.exec_idle;
    assign rob_any_fault        = rob_debug_out.any_fault;
    assign rob_oldest_fault_tag = rob_debug_out.oldest_fault_tag;
    assign hw_db_we             = rob_debug_out.hw_db_we;
    assign hw_db_conditions     = rob_debug_out.hw_db_conditions;
    assign hw_cr2_we            = rob_debug_out.hw_cr2_we;
    assign hw_cr2_data          = rob_debug_out.hw_cr2_data;
    assign native_event_seed    = rob_debug_out.native_event_seed;

    assign rob_smc_in = '{
        senior_wait:      smc_senior_wait,
        senior_hit:       smc_senior_hit,
        drain_ready:      mob_senior_drained && writes_drained && !i_snoop_busy && !pmh_busy,
        block_pair:       smc_block_pair,
        stream_clear:     stream_clear,
        recovery_release: recovery_release
    };
    assign smc_flush               = rob_smc_out.flush;
    assign smc_busy                = rob_smc_out.busy;
    assign smc_state               = rob_smc_out.state;
    assign smc_stop_fetch          = rob_smc_out.stop_fetch;
    assign frontend_redirect_hold  = rob_smc_out.frontend_redirect_hold;
    assign replay_serialize_q      = rob_smc_out.replay_serialize_q;
    assign ifu_backend_redirect    = rob_smc_out.ifu_backend_redirect;
    assign ifu_backend_redirect_pc = rob_smc_out.ifu_backend_redirect_pc;
    assign backend_retain_fetch    = rob_smc_out.backend_retain_fetch;
    assign smc_flush_recent        = rob_smc_out.flush_recent;

    for (genvar gf = 0; gf < 8; gf++) begin : pack_rob_fp_rfrat
        assign rob_fp_in.rfrat[gf] = fp_rfrat[gf];
    end
    for (genvar gr = 0; gr < RETIRE_LANES; gr++) begin : pack_rob_fp_ret_slot
        assign rob_fp_in.retire_rrf_slot[gr] = fp_retire_rrf_slot[gr];
        assign rat_retire_fp[gr]             = rob_fp_out.rat_retire_fp[gr];
        assign rat_retire_fp_dest_phys[gr]   = rob_fp_out.rat_retire_fp_dest_phys[gr];
        assign rat_retire_fcc_mask[gr]       = rob_fp_out.rat_retire_fcc_mask[gr];
        assign rat_retire_fsw_top[gr]        = rob_fp_out.rat_retire_fsw_top[gr];
    end
    assign rob_fp_in.arch_occ          = fp_ret_occ;
    assign rob_fp_in.arch_cs_selector  = segments[1];
    assign rob_fp_in.fcw_we            = fp_fcw_we;
    assign rob_fp_in.fcw_wdata         = fp_fcw_wdata;
    assign rob_fp_in.c1ca_we           = fp_1ca_we;
    assign rob_fp_in.c1ca_wdata        = fp_1ca_wdata;
    assign rob_fp_in.c1cb_we           = fp_1cb_we;
    assign rob_fp_in.c1cb_wdata        = fp_1cb_wdata;
    assign rob_fp_in.c130_we           = fp_130_we;
    assign rob_fp_in.c130_wdata        = fp_130_wdata;
    assign rob_fp_in.c134_we           = fp_134_we;
    assign rob_fp_in.c134_wdata        = fp_134_wdata;
    assign rob_fp_in.seg_fcs_we        = seg_fcs_we;
    assign rob_fp_in.seg_fds_we        = seg_fds_we;
    assign rob_fp_in.seg_fp_dbase_we   = seg_fp_dbase_we;
    assign rob_fp_in.seg_fp_sel_data   = seg_fp_sel_data;
    assign rob_fp_in.seg_fp_dbase_data = seg_fp_dbase_data;
    assign rob_fp_in.dp_ld_we          = fp_dp_ld_we;
    assign rob_fp_in.dp_ld_tag         = fp_dp_ld_tag;
    assign rob_fp_in.dp_ld_offset      = fp_dp_ld_offset;
    assign rob_fp_in.dp_ld_linear      = fp_dp_ld_linear;
    assign rob_fp_in.dp_ld_sel         = fp_dp_ld_sel;
    assign rob_fp_in.dp_sta_we         = fp_dp_sta_we;
    assign rob_fp_in.dp_sta_tag        = fp_dp_sta_tag;
    assign rob_fp_in.dp_sta_offset     = fp_dp_sta_offset;
    assign rob_fp_in.dp_sta_linear     = fp_dp_sta_linear;
    assign rob_fp_in.dp_sta_sel        = fp_dp_sta_sel;
    assign rat_retire_suppressed    = rob_fp_out.rat_retire_suppressed;
    assign rat_retire_fp_dest_valid = rob_fp_out.rat_retire_fp_dest_valid;
    assign fp_publish_out           = rob_fp_out.publish_out;
    assign fp_discard_out           = rob_fp_out.discard_out;
    assign fp_fcw                   = rob_fp_out.fcw;
    assign fp_fsw                   = rob_fp_out.fsw;
    assign fp_ftw                   = rob_fp_out.ftw;
    assign fp_fcs                   = rob_fp_out.fcs;
    assign fp_fds                   = rob_fp_out.fds;
    assign fp_fop                   = rob_fp_out.fop;
    assign fp_fip                   = rob_fp_out.fip;
    assign fp_fdp                   = rob_fp_out.fdp;
    assign fp_fdp_linear            = rob_fp_out.fdp_linear;
    assign fp_cfg_130               = rob_fp_out.cfg_130;
    assign fp_data_base             = rob_fp_out.data_base;
    assign fp_dp_invalid            = rob_fp_out.dp_invalid;
    assign ferr_n                   = rob_fp_out.ferr_n;
    assign arch_fcw                 = rob_fp_out.arch_fcw;
    assign arch_fsw                 = rob_fp_out.arch_fsw;
    assign arch_ftw                 = rob_fp_out.arch_ftw;
    assign arch_fip                 = rob_fp_out.arch_fip;
    assign arch_fcs                 = rob_fp_out.arch_fcs;
    assign arch_fop                 = rob_fp_out.arch_fop;
    assign arch_fdp                 = rob_fp_out.arch_fdp;
    assign arch_fds                 = rob_fp_out.arch_fds;

    (* keep_hierarchy = "soft" *) rob #(
        .ROB_READ_PORTS      (ROB_READ_PORTS),
        .RP_DISPATCH         (RP_DISPATCH),
        .RP_REDIRECT         (RP_REDIRECT),
        .PORT_ACTIVE_MASK    (ROB_ACTIVE_PORT_MASK),
        .DISPATCH_MACRO_MASK (ROB_DISPATCH_MACRO_MASK),
        .ENABLE_LEGACY_619   (z86_microcode_image_pkg::ENABLE_LEGACY_619)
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
        .alloc_req (rob_alloc_req),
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
        .dispatch_br_valid (dispatch_br_valid),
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
        .retire_bus (rob_retire_bus),

        // JEU/recovery-facing: speculative cutoff, precise clear and restart.
        .branch_redirect,
        .redirect_tag,
        .redirect_last_tag,
        .redirect_target,
        .micro_br_mispred,
        .micro_br_tag,
        .micro_br_target,
        .recovery_accept,
        .recovery_active,
        .recovery_cutoff,
        .micro_redirect_valid,
        .micro_redirect_row,
        .micro_rec_active,
        .micro_rec_cutoff,
        .micro_clear,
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
        .cr0_write_valid,
        .cr0_write_data,
        .cr0,
        .active_cr0,
        .rrf_flags,
        .system_flags_written,

        // Debug registers, watchpoints and STA fault error sideband.
        .memory_wp_tag (memory_payload.tag),
        .sta_wp_tag    (sta_payload.tag),
        .debug_in      (rob_debug_in),
        .debug_out     (rob_debug_out),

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
        .smc_in  (rob_smc_in),
        .smc_out (rob_smc_out),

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
        .fp_in  (rob_fp_in),
        .fp_out (rob_fp_out)
    );


    // Drain every possible old-result holder before identity reuse.
    assign event_drained = rob_used == 0 && mob_drained && !pmh_busy && md_drained && issue_drained &&
        !status_held_valid && !sta_std_held_valid && !(|wb_valid) && !(|wb_grants) && !(|source_pending) && address_drained &&
        sta_drained &&
        segment_drained && micro_result_drained && !retirement_data_pending;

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
        pmu_ev.itlb_pmh_wait         = pmh_i_req.valid;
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
        pmu_ev.bac_clear             = perf_bac_clear;
        pmu_ev.btb_miss              = perf_btb_miss;
        // Rename / Alloc / Execution / MOB hazards.
        pmu_ev.alstall_rob           = perf_rename_stall && (rob_used == 6'(NR));
        pmu_ev.alstall_rs            = perf_rename_stall && !rs_free_valid[0];
        pmu_ev.alstall_lb            = perf_rename_stall && !lb_reserve_ready;
        pmu_ev.alstall_sb            = perf_rename_stall && !sb_reserve_ready;
        pmu_ev.rat_partial_stall     = perf_rename_stall && (|(rat_lane_valid & ~rat_ready_mask));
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
        pmu_ev.dcache_req            = d_req.valid && d_ready;
        pmu_ev.dcache_hit            = dcache_hit_pulse;
        pmu_ev.dcache_miss           = dcache_miss_pulse;
        pmu_ev.dcache_wb             = dcache_wb_pulse;
        pmu_ev.dcache_coal           = dcache_coal_pulse;
        pmu_ev.l2_hit                = l2_hit_pulse;
        pmu_ev.l2_miss               = l2_miss_pulse;
    end
    // Non-pipelined PMU bundle local 1-cycle staging register (breaks cross-die
    // control/bus cones into perf.sv without altering architectural state).
    pmu_events_t pmu_ev_stage_q;
    logic [1:0]  pmu_cpl_stage_q;
    always_ff @(posedge clk) begin : pmu_stage_ff
        if (!reset_n || init_valid) begin
            pmu_ev_stage_q  <= '0;
            pmu_cpl_stage_q <= 2'd0;
        end else begin
            pmu_ev_stage_q  <= pmu_ev;
            pmu_cpl_stage_q <= active_cr0[0] ? (eflags[17] ? 2'd3 : segments[1][1:0]) : 2'd0;
        end
    end
    perf pmu (
        .clk,
        .reset_n          (reset_n && !init_valid),
        .perfevtsel0,
        .perfevtsel1,
        .cpl              (pmu_cpl_stage_q),
        .ev               (pmu_ev_stage_q),
        .pmc_inc0,
        .pmc_inc1,
        .fast_rep_chunks  (perf_fast_rep_chunks),
        .scalar_rep_elems (perf_scalar_rep_elems)
    );

    // Non-pipelined hardware debug mux: pre-register late combinational IFU/ID/ROB/MOB/DCU
    // probe words locally on `clk` so `dbg_data` stays readable while `clk_cpu` is
    // frozen without exporting multi-unit combinational cones to `z86_hw_debug`.
    logic [31:0] dbg_h13_q, dbg_h15_q, dbg_h16_q, dbg_h17_q, dbg_h18_q, dbg_h19_q, dbg_h1a_q;
    always_ff @(posedge clk) begin : dbg_comb_snap_ff
        if (!reset_n) begin
            dbg_h13_q <= 32'd0;
            dbg_h15_q <= 32'd0;
            dbg_h16_q <= 32'd0;
            dbg_h17_q <= 32'd0;
            dbg_h18_q <= 32'd0;
            dbg_h19_q <= 32'd0;
            dbg_h1a_q <= 32'd0;
        end else begin
            logic [5:0] dbg_rob_head_d;
            dbg_rob_head_d = (rob_tail >= rob_used) ? (rob_tail - rob_used) : (rob_tail + 6'(NR) - rob_used);
            dbg_h13_q <= {rob_bias, 2'd0, rob_tail, 2'd0, dbg_rob_head_d, 2'd0,
                          rob_used, rob_any_fault, rob_exec_idle};
            dbg_h15_q <= {rob_oldest_fault_tag_d, 7'd0, rob_oldest_fault_valid_d,
                          retirement_pending, retirement_data_pending, fault_request,
                          assist_request, software_request, replay_request,
                          replay_serialize_q, rob_release};
            dbg_h16_q <= {ms_row.row_uip, micro_rec_active, issue_drained, serial_active,
                          streaming_active, 1'b0, md_ready, fp_div_ready,
                          flags_state_busy, tag_draining, recovery_active,
                          decode_stream_active, ms_row_valid, smc_busy,
                          2'(smc_state), rs_free_valid[0]};
            dbg_h17_q <= {ms_stop_target, 3'd0, frontend_stop_fetch, bac_busy,
                          window_waiting_marks, window_request_valid, decode_valid[0],
                          5'(execution_valid), status_held_valid, sta_std_held_valid,
                          micro_result_drained};
            dbg_h18_q <= {2'd0, 6'(sb_senior_used), 2'd0, 6'(sb_used), 2'd0, 6'(lb_used),
                          lb_reserve_ready, sb_reserve_ready, mob_drained,
                          mob_restart_drained, pmh_busy, pmh_i_req.valid,
                          pmh_d0_req.valid, pmh_d1_req.valid};
            dbg_h19_q <= d_req.addr;
            dbg_h1a_q <= {i_req.addr[31:16], 1'b0, d_req.valid, d_ready, d_req.write, d_req.io,
                          d_req.bypass, d_resp.valid, i_req.valid, i_ready, i_resp.valid,
                          writes_drained, i_snoop_busy, memory_valid, sta_valid,
                          address_drained, segment_owned};
        end
    end
`ifndef SYNTHESIS
    // Simulation-only deadlock detector (v35 M1 Z86_ASSERTIONS): catch stranded
    // ROB/RS/MS or frontend-stop states immediately instead of spinning until timeout.
    int unsigned sim_stall_clks_q;
    logic [31:0] sim_prev_uops_ret_q;
    always_ff @(posedge clk) begin : sim_deadlock_watchdog
        if (!reset_n || init_valid || halted || faulted ||
            (rob_used == 6'd0 && !frontend_stop_fetch) ||
            (uops_retired != sim_prev_uops_ret_q)) begin
            sim_stall_clks_q    <= 32'd0;
            sim_prev_uops_ret_q <= uops_retired;
        end else begin
            sim_stall_clks_q <= sim_stall_clks_q + 32'd1;
            if (sim_stall_clks_q == 32'd65536) begin
                $fatal(1, "z86 pipeline deadlock (>65536 stalled clocks): cs:eip=%04x:%08x rob_used=%0d oldest=%04x macro=%04x stop=%0b(ev=%0b smc=%0b cm=%0b/%0b tc=%0b e7=%0b rh=%0b) issue_d=%0b exec_v=%05b mrec=%0b/%04x rec=%0b/%04x ser=%0b str=%0b ms=%0b/%04x seg_own=%0b ret_p=%0b ret_dp=%0b mob_d=%0b",
                       segments[1], committed_ip, rob_used, rob_oldest_tag, rob_oldest_macro_tag,
                       frontend_stop_fetch, event_busy, smc_stop_fetch, cache_maint_valid,
                       cache_maint_busy, control_protocol.task_committed,
                       control_protocol.post_e7_committed, frontend_redirect_hold,
                       issue_drained, execution_valid, micro_rec_active, micro_rec_cutoff,
                       recovery_active, recovery_cutoff, serial_active, streaming_active,
                       ms_row_valid, ms_row.row_uip, segment_owned, retirement_pending,
                       retirement_data_pending, mob_drained);
            end
        end
    end
`endif
    assign dbg_ms_uip      = ms_row.row_uip;
    assign dbg_fetch_valid = window_request_valid;
    assign dbg_fetch_pc    = window_request_pc;
    always_comb begin : dbg_state_mux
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
            5'h0f: dbg_data = cr2_val;
            5'h10: dbg_data = cr3_val;
            5'h11: dbg_data = cr4_val;
            5'h12: dbg_data = {event_vector, fault_vector, 4'd0, triple_fault_reset,
                               event_delivered, event_busy, event_flush, faulted, halted,
                               stack32, code32, paging_enable, active_cr0[0], committed_cpl};
            5'h13: dbg_data = dbg_h13_q;
            5'h14: dbg_data = {rob_oldest_macro_tag, rob_oldest_tag};
            5'h15: dbg_data = dbg_h15_q;
            5'h16: dbg_data = dbg_h16_q;
            5'h17: dbg_data = dbg_h17_q;
            5'h18: dbg_data = dbg_h18_q;
            5'h19: dbg_data = dbg_h19_q;
            5'h1a: dbg_data = dbg_h1a_q;
            5'h1b: dbg_data = window_request_pc;
            5'h1c: dbg_data = cycles;
            5'h1d: dbg_data = retired;
            5'h1e: dbg_data = uops_retired;
            5'h1f: dbg_data = recoveries;
            default: dbg_data = 32'd0;
        endcase
    end

endmodule
