// Memory order buffer: US5721855 Fig. 1 MOB 142, with the MIU 140 functions
// of Fig. 25 (and US5751983 Fig. 6). Stages 40–43 (Shen & Lipasti §7.6 /
// Fig. 7.14): LB/SB ownership, forwarding, blocking/retry and external issue.
// z86 groups the MOB/MIU buffer functions behind one narrow interface; AGU
// and the DCU/EBL stand-ins remain separate.
//
// Signal map for Fig. 25 / Fig. 29: load buffer 2510 → load_buffer; store
// address buffer 2520 and store data buffer 2535 → store_queue (STA and STD
// fields of one allocated entry); bypass 2530 → load_forward (store-to-load
// forwarding); store converter 2515 → store_queue's head fragment plus
// std_converter (Port 4 FP/int STD packing); load converter 2525 →
// load_converter (partial-register merge, integer extend, fast bypass, x87 FLD
// unpack) + load_buffer's response merge; DTLB/PMH translation →
// mob_translation (dual-port dtlb + mob_xlate_port). MOB → DCU 148 request
// port → memory_access (stages 41–43 holder). z86-authored owners:
// retry_selection (memory_retry) and io_engine (scalar I/O ordered behind the
// MOB). Fig. 7.14 port 4 deposits STD into the SDB without an AGU; LDA and STA
// remain the address ports. Preserve conservative unknown-store blocking,
// STORE > IO > LOAD arbitration, and independent STA/STD/load/IO completions.
module mob
    import z86_pkg::*;
    import z86_memory_pkg::*;
#(
    parameter bit WIDE_DCU = 1,
    parameter bit ENABLE_DEVICE_MMIO = 0,
    parameter bit WB_CACHEABLE = 1,
    parameter logic [15:0] LOW_1MB_UC_MASK = 16'h0c00,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000
) (
    input  logic                 clk,
    input  logic                 reset_n,
    input  logic                 init_valid,
    input  logic                 rat_clear,
    input  logic                 micro_clear = 1'b0,
    input  uop_tag_t             micro_cutoff = '0,
    input  logic                 rob_restart,
    input  logic                 a20_enable,
    input  logic                 protect_uma,
    input  logic                 paging_enable,
    input  logic                 cr0_cd,
    input  logic                 cr0_wp,
    input  logic                 cr4_pge,
    input  logic                 device_mmio_enable,
    input  logic [31:0]          device_mmio_base,
    input  logic [31:0]          device_mmio_mask,
    input  logic                 d0_nonspec,
    input  logic                 d1_nonspec,
    input  logic                 lb_reserve,
    input  logic [1:0]           lb_reserve_rrf_merge_mode = 2'd0,
    input  logic [23:0]          lb_reserve_rrf_merge_data = 24'd0,
    input  logic                 sb_reserve,
    input  logic                 sb_spill_request,
    input  uop_tag_t             sb_spill_macro,
    input  uop_tag_t             emitting_tag,
    input  uop_tag_t             sb_reserve_tag,
    input  uop_tag_t             sb_reserve_macro,
    input  logic [1:0]           sb_reserve_size,
    input  logic [4:0]           sb_reserve_id,
    output logic                 lb_reserve_ready,
    output logic                 sb_reserve_ready,
    output logic [NL-1:0]        allocated_loads,
    output logic [NST-1:0]       allocated_stores,
    output logic [$clog2(NL + 1)-1:0]  lb_used_out,
    output logic [$clog2(NST + 1)-1:0] sb_used,
    output logic [$clog2(NST + 1)-1:0] sb_senior_used_out,
    output logic                 sb_has_senior_out,
    output logic [3:0]           commit_store_id_next,
    output logic [3:0]           commit_store_id_out,
    output logic [3:0]           tail_store_id_next,
    output logic [3:0]           tail_store_id_out,
    input  logic                 sb_commit,
    input  uop_tag_t             sb_commit_macro,
    input  logic                 sb_commit_bounded,
    input  uop_tag_t             sb_commit_bound,
    input  logic                 sb_commit_range = 1'b0,
    input  logic                 lb_retire,
    input  uop_tag_t             lb_retire_tag,
    input  logic [4:0]           lb_retire_uops,
    input  logic                 memory_valid,
    input  logic                 memory_payload_valid_raw = 1'b0,
    input  logic                 memory_live,
    input  logic                 memory_execute,
    input  logic                 memory_execute_raw,
    input  logic                 memory_fault,
    input  memory_execution_t    memory_payload,
    input  logic [15:0]          memory_fault_error,
    output logic                 memory_consume,
    input  logic                 sta_valid,
    input  logic                 sta_payload_valid_raw,
    input  logic                 sta_live,
    input  logic                 sta_execute,
    input  logic                 sta_fault,
    input  memory_execution_t    sta_payload,
    input  logic [15:0]          sta_fault_error,
    output logic                 sta_consume,
    output logic                 sta_status_request,
    output uop_tag_t             sta_status_tag,
    output logic [7:0]           sta_status_fault,
    output logic [15:0]          sta_fault_error_out,
    output logic [31:0]          sta_fault_cr2_out,
    output logic                 dtlb_maint_valid_out,
    output pmh_req_t             pmh_d0_req,
    input  pmh_resp_t            pmh_d0_resp,
    output pmh_req_t             pmh_d1_req,
    input  pmh_resp_t            pmh_d1_resp,
    input  tlb_fill_t            dtlb_fill,
    input  logic                 sta_status_grant = 1'b1,
    input  logic                 std_valid,
    input  logic                 std_live,
    input  logic                 std_execute,
    input  execution_payload_t   std_payload,
    output logic                 std_consume,
    output logic                 std_status_request,
    output writeback_t           std_status_candidate,
    input  logic                 std_status_grant = 1'b1,
    input  logic                 oldest_valid,
    input  logic                 rob_any_fault = 1'b0,
    input  uop_tag_t             rob_oldest_fault_tag = '0,
    input  uop_tag_t             rob_oldest_macro_tag,
    input  logic                 serial_active,
    output logic                 paired_store_ready,
    output uop_tag_t             paired_store_tag,
    output logic                 load_request,
    output logic                 status_request,
    output logic                 io_request,
    output writeback_t           load_candidate,
    output logic                 load_wake_valid,
    output uop_tag_t             load_wake_tag,
    output logic                 load_bypass_valid,
    output writeback_t           load_bypass_payload,
    output logic                 load_bypass_int_valid,
    output uop_tag_t             load_bypass_int_tag,
    output logic [63:0]          load_bypass_int_data,
    output logic                 load_spec_wake_valid,
    output uop_tag_t             load_spec_wake_tag,
    output logic                 load_spec_bypass_valid,
    output uop_tag_t             load_spec_bypass_tag,
    output logic [31:0]          load_spec_bypass_data,
    output writeback_t           status_candidate,
    output writeback_t           io_candidate,
    input  logic                 load_grant,
    input  logic                 status_grant,
    input  logic                 io_grant,
    input  logic                 io_live,
    output logic                 drained,
    output logic                 restart_drained,
    output logic                 memory_drained,
    output dcu_req_t             d_req,
    input  logic                 d_ready,
    output logic                 d_vipt_probe_valid,
    output logic [6:0]           d_vipt_probe_set,
    output logic                 d_vipt_probe_bank,
    output logic [3:0]           d_req_lb_idx,
    output logic                 d_vipt_wake_hint,
    output logic [31:0]          d_vipt_wake_addr,
    output logic [31:0]          d_vipt_wake_id,
    output logic                 d_st_req_valid,
    output logic [31:0]          d_st_req_addr,
    output logic [63:0]          d_st_req_data,
    output logic [7:0]           d_st_req_be,
    output logic                 d_st_req_wide,
    output logic                 d_st_req_rev_dword,
    output logic                 d_held_valid,
    output logic                 d_held_write,
    output logic [31:0]          d_held_addr,
    input  logic                 d_st_req_ready   = 1'b0,
    input  logic                 d_hit_wake_valid = 1'b0,
    input  logic                 d_hit_wake_vipt  = 1'b0,
    input  logic [31:0]          d_hit_wake_id    = 32'd0,
    input  logic [3:0]           d_hit_wake_idx   = 4'd0,
    input  logic                 d_vipt_fast_hit  = 1'b0,
    input  logic [31:0]          d_vipt_fast_data32 = 32'd0,
    input  dcu_resp_t            d_resp,
    output logic                 d_resp_ready,
    input  logic [3:0]           d_resp_slot_fast,
    input  logic [3:0][3:0]      d_resp_slot_rep = '0,
    // Self-modifying-code snoop (US5721855 Fig. 4 / US5434987): registered STA
    // probe to L1I + recent fetch lines, plus SAB set-conflict check for IFU.
    input  logic                 smc_enable = 1'b0,
    input  logic [15:0]          fp_fcw = 16'h037f,
    output smc_probe_t           smc_probe,
    input  smc_resp_t            smc_resp,
    output logic                 smc_block_pair,
    output logic                 smc_senior_wait,
    output logic                 smc_senior_hit,
    output sb_sab_t              sb_sab,
    output logic [2:0]           pmu_mob_events
);
    localparam int DCU_BYTES = WIDE_DCU ? 8 : 4;
    localparam int SB_ACCEPT_BITS = DCU_BYTES > 4 ? 4 : 3;
    localparam int LB_IDX_BITS = $clog2(NL);
    function automatic logic [LB_IDX_BITS-1:0] mob_lb_add_wrap(
        input logic [LB_IDX_BITS-1:0] base_idx,
        input int unsigned delta
    );
        int unsigned sum;
        sum = int'(base_idx) + delta;
        return LB_IDX_BITS'(sum >= NL ? sum - NL : sum);
    endfunction
    function automatic logic is_low_1mb_uc(input logic [31:0] paddr);
        return (paddr[31:20] == 12'd0) && LOW_1MB_UC_MASK[paddr[19:16]];
    endfunction
    memory_request_t memory_candidate, memory_request, held_request;
    logic held_presented;
    logic memory_candidate_valid, memory_candidate_ready, memory_accepted;
    logic [31:0] memory_outstanding;
    store_entry_t sb_entries[NST];
    logic sb_address_valid, sb_data_valid, sb_address_valid_raw, sb_data_valid_raw;
    logic sb_address_device, sb_address_alloc, sb_address_cache_maint;
    logic [28:0] sb_address_next_qword;
    logic dtlb_maint_valid, dtlb_maint_all;
    logic [31:0] dtlb_maint_linear;
    logic sb_output_complete;
    uop_tag_t sb_output_macro;
    z86_pkg::uop_tag_t sb_address_macro, sb_data_macro;
    logic [31:0] sb_address_value;
    logic [63:0] sb_data_value;
    logic sb_accept, sb_discard, sb_fragment_valid, sb_fragment_discard, sb_fragment_device;
    logic sb_fragment_wide, sb_fragment_alloc;
    logic [$clog2(NST + 1)-1:0] sb_senior_used;
    logic [$clog2(NST)-1:0] sb_head, sb_issue_index;
    z86_pkg::uop_tag_t sb_fragment_tag;
    logic [31:0] sb_fragment_address;
    logic [DCU_BYTES*8-1:0] sb_fragment_data;
    logic [DCU_BYTES-1:0] sb_fragment_be;
    int completion_lb;
    logic forwarding_blocked;
    logic [NST-1:0] forward_store_valid, forward_address_ready, forward_data_ready, forward_store_fence;
    z86_pkg::uop_tag_t forward_store_tag[NST];
    logic [31:0] forward_store_address[NST];
    logic [63:0] forward_store_data[NST];
    logic [1:0] forward_store_size[NST];
    logic [28:0] forward_store_next_qword[NST];
    load_dispatch_t selected_load, load_candidates[NL];
    logic direct_valid, direct_ready;
    logic [7:0] direct_required_bytes;
    logic [3:0] direct_size_bytes;
    memory_request_t direct_request;
    logic lb_response_complete;
    logic [$clog2(NL)-1:0] lb_response_index, lb_publish_index;
    writeback_t lb_response_candidate;
    uop_tag_t lb_publish_tag;
    logic [NL-1:0] load_eligible;
    logic load_selected_valid, load_selected_live, load_selected_consume;
    logic [$clog2(NL)-1:0] load_selected_index;
    logic [NL-1:0] dispatch_eligible;
    logic dispatch_valid;
    logic [$clog2(NL)-1:0] dispatch_index;
    logic fragment_needed, load_fragment_wide;
    logic [31:0] load_fragment_address;
    logic [DCU_BYTES-1:0] load_fragment_be;
    load_entry_t lb_entries[NL];
    logic lb_address_valid, lb_forward_valid, lb_publish_valid;
    logic [$clog2(NL)-1:0] lb_forward_index;
    uop_tag_t lb_forward_tag;
    z86_pkg::uop_tag_t lb_reserve_tags[NL], lb_address_tag;
    logic [31:0] lb_address_value;
    logic [28:0] lb_address_next_qword;
    logic [1:0] lb_address_size;
    logic lb_address_device;
    logic [$clog2(NL + 1)-1:0] lb_used;
    logic [$clog2(NL)-1:0] lb_head;
    // Stage 41 -> 42 1-entry registered direct bypass for arriving non-device loads
    // (both paged and unpaged): decouples AGU/DTLB from forwarding & d_valid, pairs
    // with Stage-41 VIPT pre-read on FULL for 3c L1D hits, and speeds up LITE paged loads (-1c).
    typedef struct packed {
        logic                  valid;
        logic                  fast_alu_ok;
        logic [$clog2(NL)-1:0] index;
        uop_tag_t              tag;
        logic [31:0]           address;
        logic [28:0]           next_qword;
        logic [1:0]            size;
    } arrival_direct_t;
    arrival_direct_t arrival_direct_q;
    logic arriving_no_rrf_merge, arriving_fast_alu_ok;
    logic [NL-1:0] arriving_slot_match;
    logic [$clog2(NL)-1:0] arriving_slot_index;
    logic arrival_direct_live, fwd_select_arrival, arrival_fwd_active;
    logic io_launch, io_launch_ready, io_fragment_valid, io_drained;
    logic [31:0] io_launch_data;
    memory_request_t io_fragment;
    logic [7:0] sb_forwarded_have;
    logic [63:0] sb_forwarded_data;
    logic [$clog2(NST)-1:0] sb_store_index;
    logic        smc_probe_valid_q, smc_probe_last_q, smc_probe2_valid_q;
    logic [31:0] smc_probe_addr_q, smc_probe2_addr_q;
    logic [$clog2(NST)-1:0] smc_probe_idx_q, smc_probe2_idx_q;
    uop_tag_t    smc_probe_macro_q, smc_probe2_macro_q;
    assign smc_probe = '{
        valid:    smc_probe_valid_q,
        addr:     smc_probe_addr_q,
        idx:      smc_probe_idx_q,
        macrotag: smc_probe_macro_q,
        last:     smc_probe_last_q
    };

    logic d_valid;
    logic memory_candidate_ready_no_direct, skid_presented;
    memory_access #(.ENABLE_SKID(1'b1)) memory_access (
        .clk,
        .reset_n        (reset_n && !init_valid),
        .candidate_valid(memory_candidate_valid),
        .candidate_ready(memory_candidate_ready),
        .candidate_ready_no_direct(memory_candidate_ready_no_direct),
        .candidate      (memory_candidate),
        .direct_valid,
        .direct_ready,
        .direct_request,
        .held_presented (held_presented),
        .held_presented_request(held_request),
        .skid_presented (skid_presented),
        .request_valid  (d_valid),
        .request_ready  (d_ready),
        .request        (memory_request),
        .accepted       (memory_accepted),
        .response_valid (d_resp.valid),
        .response_ready (d_resp_ready),
        .outstanding    (memory_outstanding),
        .drained        (memory_drained)
    );
    logic held_memory_drained;
    assign held_memory_drained = !held_presented && memory_outstanding == 32'd0;
    // Tag senior stores with [31:30]=2'b01 + SB idx in [19:16], and loads with
    // [31:29]=3'b001 + 4b slot_gen in [23:20] + LB idx in [19:16] (IO uses [31:16]=0, PMH uses [31]=1).
    logic [NL-1:0][3:0] lb_slot_gen;
    assign d_req = '{
        valid:  d_valid,
        addr:   memory_request.address,
        id:     (memory_request.owner == MEMORY_STORE) ?
                {2'b01, 6'd0, memory_request.slot_gen, 4'(memory_request.index), memory_request.tag} :
                (memory_request.owner == MEMORY_LOAD) ?
                {2'b00, 1'b1, 5'd0, memory_request.slot_gen, 4'(memory_request.index), memory_request.tag} :
                32'(memory_request.tag),
        data:   memory_request.data,
        be:     memory_request.be,
        write:  memory_request.write,
        bypass: memory_request.bypass,
        io:     memory_request.io,
        wide:   memory_request.wide,
        alloc:  memory_request.alloc_line
    };
    // Senior stores are non-speculative once captured into memory_access's registered
    // holder, so store_queue advances its issue cursor on holder capture (1 store/clk).
    // With `memory_access #(.ENABLE_SKID(1))`, `candidate_ready === candidate_ready_no_direct`,
    // allowing non-conflicting Stage-42 `direct_valid` loads to preempt senior stores
    // while simultaneously capturing the store into `held_request`/`skid_request_q`
    // (decoupling both `sb_accept` and `sb_discard` from the 20-level STLF cone).
    logic sb_sta_rot_busy, sb_has_senior, sb_any_cm_senior, sb_any_cm_spec, sb_fragment_rev_dword;
    logic sb_fast_pipe_ready, sb_fast_accept;
    assign d_held_valid       = held_presented;
    assign d_held_write       = held_request.write;
    assign d_held_addr        = held_request.address;
    assign d_st_req_valid     = L1D_VIPT_FAST_HIT_EN && reset_n && !init_valid &&
                                sb_fragment_valid && !sb_fragment_discard &&
                                !sb_fragment_device && !sb_fragment_alloc && sb_fast_pipe_ready &&
                                !io_fragment_valid && !skid_presented &&
                                !(held_presented && held_request.owner == MEMORY_STORE) &&
                                l2_cacheable(sb_fragment_address, CACHEABLE_LIMIT);
    assign d_st_req_addr      = sb_fragment_address;
    assign d_st_req_data      = 64'(sb_fragment_data);
    assign d_st_req_be        = 8'(sb_fragment_be);
    assign d_st_req_wide      = sb_fragment_wide;
    assign d_st_req_rev_dword = sb_fragment_rev_dword;
    assign sb_fast_accept     = d_st_req_valid && d_st_req_ready;
    assign sb_accept = reset_n && !init_valid && memory_candidate_ready_no_direct &&
                       sb_fragment_valid && !sb_fragment_discard && !sb_fast_accept;
    uop_tag_t sb_oldest_cm_tag;
    logic [31:0] sb_head_data;
    logic [7:0][$clog2(NST)-1:0] sb_fwd_bank_idx;
    logic [7:0][7:0]             sb_fwd_bank_byte;
    store_queue #(
        .STORES            (NST),
        .DATA_BYTES        (DCU_BYTES),
        .CACHEABLE_LIMIT   (CACHEABLE_LIMIT),
        .PIPELINE_STORES   (!SHARED_AGU),
        .USE_RAW_DATA_VALID(1'b1),
        .SINGLE_ROTATOR    (STORE_SINGLE_ROTATOR),
        .COALESCE_QWORD    (DCU_BYTES == 8 && !SHARED_AGU),
        .USE_DATA_RAM      (NST > 4),
        .SAME_CYCLE_PIPE_RESP(1'b0),
        .NARROW_TAG_COMPARE(1'b1)
    ) store_queue (
        .clk,
        .reset_n             (reset_n && !init_valid),
        .clear               (rat_clear),
        .micro_clear         (micro_clear),
        .micro_cutoff        (micro_cutoff),
        .restart_identity    (rob_restart),
        .a20_enable,
        .protect_uma,
        .cr0_cd,
        .reserve_valid       (sb_reserve),
        .reserve_ready       (sb_reserve_ready),
        .reserve_tag         (sb_reserve_tag),
        .reserve_macro       (sb_reserve_macro),
        .reserve_size        (sb_reserve_size),
        .reserve_id          (sb_reserve_id),
        .address_valid       (sb_address_valid),
        .data_valid          (sb_data_valid),
        .address_valid_raw   (sb_address_valid_raw),
        .data_valid_raw      (sb_data_valid_raw),
        .data_canceled       (std_status_candidate.suppressed),
        .address_tag         (sta_payload.tag),
        .address_macro       (sb_address_macro),
        .data_macro          (sb_data_macro),
        .address_id          ({1'b0, sta_payload.sb_idx}),
        .data_id             ({1'b0, std_payload.u.sb_idx}),
        .address_size        (sta_payload.size),
        .address_fence       (sta_payload.op[4]),
        .address_cache_maint (sb_address_cache_maint),
        .address_canceled    (sta_payload.canceled),
        .address_alloc       (sb_address_alloc),
        .address_value       (sb_address_value),
        .address_next_qword  (sb_address_next_qword),
        .address_device      (sb_address_device),
        .data_value          (sb_data_value),
        .commit_valid        (sb_commit),
        .commit_macro        (sb_commit_macro),
        .commit_bounded      (sb_commit_bounded),
        .commit_bound        (sb_commit_bound),
        .commit_range        (sb_commit_range),
        .retire_valid        (lb_retire),
        .retire_tag          (lb_retire_tag),
        .retire_uops         (lb_retire_uops),
        .spill_request       (sb_spill_request),
        .spill_macro         (sb_spill_macro),
        .memory_drained      (held_memory_drained),
        .accept_valid        (sb_accept),
        .fast_accept         (sb_fast_accept),
        .accept_tag          (sb_fragment_tag),
        .accept_bytes        (SB_ACCEPT_BITS'($countones(sb_fragment_be))),
        .response_valid      (d_resp.valid),
        .response_tag        ({d_resp.id[31:20], d_resp_slot_rep[3], d_resp.id[15:0]}),
        .discard             (sb_discard),
        .output_complete     (sb_output_complete),
        .output_macro        (sb_output_macro),
        .entries             (sb_entries),
        .used                (sb_used),
        .senior_count        (sb_senior_used),
        .has_senior          (sb_has_senior),
        .any_cm_senior       (sb_any_cm_senior),
        .any_cm_spec         (sb_any_cm_spec),
        .oldest_cm_tag       (sb_oldest_cm_tag),
        .head                (sb_head),
        .issue_index         (sb_issue_index),
        .fast_pipe_ready     (sb_fast_pipe_ready),
        .head_data_out       (sb_head_data),
        .fwd_bank_idx        (sb_fwd_bank_idx),
        .fwd_bank_byte       (sb_fwd_bank_byte),
        .commit_store_id_next(commit_store_id_next),
        .commit_store_id_out (commit_store_id_out),
        .tail_store_id_next  (tail_store_id_next),
        .tail_store_id_out   (tail_store_id_out),
        .fragment_valid      (sb_fragment_valid),
        .fragment_discard    (sb_fragment_discard),
        .fragment_device     (sb_fragment_device),
        .fragment_wide       (sb_fragment_wide),
        .fragment_alloc      (sb_fragment_alloc),
        .fragment_rev_dword  (sb_fragment_rev_dword),
        .fragment_tag        (sb_fragment_tag),
        .fragment_address    (sb_fragment_address),
        .fragment_data       (sb_fragment_data),
        .fragment_be         (sb_fragment_be),
        .dtlb_maint_valid    (dtlb_maint_valid),
        .dtlb_maint_all      (dtlb_maint_all),
        .dtlb_maint_linear   (dtlb_maint_linear),
        .smc_enable          (smc_enable),
        .smc_resp_valid      (smc_resp.valid),
        .smc_resp_hit        (smc_resp.hit),
        .smc_resp_idx        (smc_resp.idx),
        .smc_resp_macro      (smc_resp.macrotag),
        .smc_resp_last       (smc_resp.last),
        .smc_block_pair      (smc_block_pair),
        .smc_senior_wait     (smc_senior_wait),
        .smc_senior_hit      (smc_senior_hit),
        .sb_sab              (sb_sab),
        .sta_rot_busy        (sb_sta_rot_busy)
    );
    assign sb_senior_used_out   = sb_senior_used;
    assign sb_has_senior_out    = sb_has_senior;
    assign dtlb_maint_valid_out = dtlb_maint_valid;
    logic [NL-1:0] lb_wait_complete_out;
    logic [63:0] lb_comp_read_data;
    wire [2:0] lb_address_fp_mode =
        (memory_payload.op == LD_FP_REAL32)  ? 3'd1 :
        (memory_payload.op == LD_FP_REAL64)  ? 3'd2 :
        (memory_payload.op == LD_FP_SINT16)  ? 3'd3 :
        (memory_payload.op == LD_FP_SEXPT16) ? 3'd4 :
        (memory_payload.op == LD_FP_RAW32)   ? 3'd5 :
        (memory_payload.op == LD_FP_RAW64)   ? 3'd6 :
        (memory_payload.op == LD_FP_MANT64)  ? 3'd7 : 3'd0;
    load_buffer #(
        .LOADS            (NL),
        .DATA_BYTES       (DCU_BYTES),
        .CACHEABLE_LIMIT  (CACHEABLE_LIMIT),
        .USE_DATA_RAM     (NL > 4),
        .USE_SLOT_GEN     (1'b1)
    ) load_buffer (
        .clk,
        .reset_n         (reset_n && !init_valid),
        .clear           (rat_clear),
        .a20_enable,
        .reserve_valid   (lb_reserve),
        .reserve_count   (($clog2(NL + 1))'(1)),
        .reserve_tags    (lb_reserve_tags),
        .reserve_ready   (lb_reserve_ready),
        .address_valid   (lb_address_valid),
        .address_tag     (lb_address_tag),
        .address_macrotag(memory_payload.macrotag),
        .address_value   (lb_address_value),
        .address_next_qword    (lb_address_next_qword),
        .address_has_next_qword(1'b1),
        .address_size    (lb_address_size),
        .address_device  (lb_address_device),
        .address_sign_extend(memory_payload.op inside {LD_SX8, LD_SX16, LD_FP_SINT16}),
        .address_fp_mode (lb_address_fp_mode),
        .address_canceled(memory_payload.canceled),
        .address_set_cf  (memory_payload.op == MEM_ATOMIC && memory_payload.size == 2'd3),
        .address_counted (memory_payload.counted),
        .address_data    (memory_payload.data),
        .forward_valid   (lb_forward_valid),
        .forward_index   (lb_forward_index),
        .forward_tag     (lb_forward_tag),
        .forward_data    (sb_forwarded_data),
        .forward_have    (sb_forwarded_have),
        .accept_valid    (d_ready && (held_presented ? (held_request.owner == MEMORY_LOAD) : direct_valid)),
        .accept_index    ($clog2(NL)'(memory_request.index)),
        .accept_tag      (memory_request.tag),
        .accept_address  (memory_request.address),
        .accept_wide     (memory_request.wide),
        .response_valid      (d_resp.valid),
        .response_tag        (d_resp.id),
        .response_slot_fast  (d_resp_slot_fast[$clog2(NL)-1:0]),
        .response_slot_rep   ({d_resp_slot_rep[2][$clog2(NL)-1:0],
                               d_resp_slot_rep[1][$clog2(NL)-1:0],
                               d_resp_slot_rep[0][$clog2(NL)-1:0]}),
        .response_data       (d_resp.data[DCU_BYTES*8-1:0]),
        .response_complete(lb_response_complete),
        .response_index  (lb_response_index),
        .response_candidate(lb_response_candidate),
        .publish_valid   (lb_publish_valid),
        .publish_index   (lb_publish_index),
        .publish_tag     (lb_publish_tag),
        .retire_valid    (lb_retire),
        .retire_tag      (lb_retire_tag),
        .retire_uops     (lb_retire_uops),
        .comp_read_idx   (completion_lb >= 0 ? ($clog2(NL))'(completion_lb) : '0),
        .comp_read_data  (lb_comp_read_data),
        .entries         (lb_entries),
        .wait_complete_out(lb_wait_complete_out),
        .slot_gen_out    (lb_slot_gen),
        .used            (lb_used),
        .head            (lb_head)
    );
    for (genvar row = 0; row < NL; row++) begin : load_select_inputs
        // Stage 41: locate LB_RESERVED slot for an arriving load strictly from registered FFs.
        assign arriving_slot_match[row] = lb_entries[row].phase == LB_RESERVED &&
            lb_entries[row].tag == memory_payload.tag;
        // Stage 40 retry candidates: registered LB rows only (have==0 guaranteed for unchecked rows).
        assign load_candidates[row] = '{
                tag: lb_entries[row].tag,
                address: lb_entries[row].address,
                next_qword: lb_entries[row].next_qword,
                size: lb_entries[row].size,
                device: lb_entries[row].device,
                forward_checked: lb_entries[row].forward_checked
            };
    end
    // C7 §7.6.2 / US5751983 Fig. 6: share one store-to-load forwarding checker
    // between Stage-42 registered arrivals (`arrival_direct_q`) and retry loads.
    // Give transient `arrival_direct_q` priority over a blocked retry load so
    // independent loads fly past a blocked STLF load out-of-order, yielding to
    // retry every other cycle.
    logic retry_holds_forward, fwd_select_retry;
    logic [1:0] retry_wait_q;
    logic       retry_yield;
    always_ff @(posedge clk) begin : retry_fwd_yield_cnt
        if (!reset_n || init_valid || rat_clear || !retry_holds_forward || !arrival_direct_q.valid || retry_yield)
            retry_wait_q <= 2'd0;
        else
            retry_wait_q <= retry_wait_q + 2'd1;
    end
    assign retry_yield = (retry_wait_q == 2'd1);
    assign lb_used_out = lb_used;
    assign retry_holds_forward = load_selected_valid && !selected_load.forward_checked;
    assign arrival_direct_live = arrival_direct_q.valid &&
        lb_entries[arrival_direct_q.index].phase == LB_READY &&
        lb_entries[arrival_direct_q.index].tag == arrival_direct_q.tag &&
        !lb_entries[arrival_direct_q.index].forward_checked;
    // Stage 42: 2:1 FF-to-FF forwarding mux (`arrival_direct_q` vs `selected_load`).
    assign fwd_select_arrival = arrival_direct_q.valid && !(retry_holds_forward && retry_yield);
    assign fwd_select_retry   = retry_holds_forward && !fwd_select_arrival;
    assign arrival_fwd_active = fwd_select_arrival && arrival_direct_live;

    // Stage 41: encode LB_RESERVED slot index for arriving loads purely from registered FFs.
    always_comb begin : encode_arriving_slot
        arriving_slot_index = '0;
        for (int row = 0; row < NL; row++)
            if (arriving_slot_match[row]) arriving_slot_index |= ($clog2(NL))'(row);
    end
    xlate_res_t p0_res, p1_res;
    // Stage 41 VIPT speculative L1D set pre-read hint (US5721855 Fig. 29: parallel DTLB + L1D).
    // Works for both paged and unpaged arrivals (`address[11:5]` is A20-invariant) and is
    // mutually exclusive with Stage-42 `d_valid` via `!held_presented && !arrival_direct_q.valid`.
    assign d_vipt_probe_valid = memory_payload_valid_raw && !memory_payload.canceled &&
                                !held_presented && !arrival_direct_q.valid;
    assign d_vipt_probe_set   = memory_payload.address[11:5];
    assign d_vipt_probe_bank  = memory_payload.address[3];
    assign d_req_lb_idx       = 4'(memory_request.index);
    // Stage 42 VIPT 1-cycle-early load-hit wakeup hint (pure registered FFs, off forwarding/rat_clear).
    assign d_vipt_wake_hint   = fwd_select_arrival &&
        (({1'b0, arrival_direct_q.address[2:0]} + (4'd1 << arrival_direct_q.size)) <= 4'd8);
    assign d_vipt_wake_addr   = a20(arrival_direct_q.address, a20_enable);
    assign d_vipt_wake_id     = {2'b00, 1'b1, 5'd0, lb_slot_gen[arrival_direct_q.index], 4'(arrival_direct_q.index), arrival_direct_q.tag};
    assign load_wake_valid    = reset_n && !init_valid && d_hit_wake_valid &&
        (d_hit_wake_vipt ? 1'b1 :
         (d_hit_wake_id[31:29] == 3'b001 &&
          lb_wait_complete_out[d_hit_wake_idx[LB_IDX_BITS-1:0]] &&
          lb_slot_gen[d_hit_wake_idx[LB_IDX_BITS-1:0]] == d_hit_wake_id[23:20]));
    assign load_wake_tag      = d_hit_wake_id[15:0];

    // Stage 41 -> 31H: speculative 3-cycle load->ALU wakeup (US5721855 Fig. 29 / Stage 41):
    // wake HAS_SLOT=1 Port-0/1 consumers strictly from registered `memory_payload` +
    // 1-shot `load_spec_wake_sent_q` (completely off `d0_nonspec` / `p0_res.ready` / `rat_clear`,
    // severing the 40-level `head_identity -> d0_nonspec -> load_spec_wake_valid -> rs_scheduler`
    // cascade). Stage 42 validates `arrival_direct_q.fast_alu_ok && d_vipt_fast_hit` with zero
    // STLF overlap, or deasserts `load_spec_bypass_valid` on miss/replay/STLF to cancel cleanly.
    logic lb_address_valid_raw, arriving_fast_alu_ok_raw, load_spec_wake_sent_q;
    logic [6:0] load_spec_wake_tag_q;
    wire load_spec_wake_already_sent = load_spec_wake_sent_q &&
        (memory_payload.tag[6:0] == load_spec_wake_tag_q);
    assign arriving_fast_alu_ok_raw = L1D_VIPT_FAST_HIT_EN && lb_address_valid_raw &&
        !p0_res.resolved_dev && !p0_res.dtlb_pcd && !memory_payload.canceled && (|arriving_slot_match) &&
        d_vipt_probe_valid && (lb_address_size == 2'd2) && (lb_address_value[1:0] == 2'b00) &&
        l2_cacheable(lb_address_value, CACHEABLE_LIMIT) &&
        (memory_payload.merge_mode == 2'd0) && arriving_no_rrf_merge &&
        (lb_address_fp_mode == FP_LD_NONE) && !memory_payload.counted &&
        !(memory_payload.op == MEM_ATOMIC && memory_payload.size == 2'd3);
    assign arriving_fast_alu_ok   = arriving_fast_alu_ok_raw && lb_address_valid;
    // 41: fire speculative load->ALU wakeup once per arriving aligned 32-bit integer load
    // (tag[6:0] compare avoids pulling `memory_consume` onto `load_spec_wake_sent_q/R`).
    always_ff @(posedge clk) begin : load_spec_wake_once
        if (!reset_n || init_valid || rat_clear || !memory_payload_valid_raw) begin
            load_spec_wake_sent_q <= 1'b0;
            load_spec_wake_tag_q  <= 7'd0;
        end else if (load_spec_wake_valid) begin
            load_spec_wake_sent_q <= 1'b1;
            load_spec_wake_tag_q  <= memory_payload.tag[6:0];
        end
    end
    assign load_spec_wake_valid   = reset_n && !init_valid && L1D_VIPT_FAST_HIT_EN &&
        d_vipt_probe_valid && !load_spec_wake_already_sent &&
        (memory_payload.kind == U_LD) && (memory_payload.fault == FAULT_NONE) &&
        (lb_address_size == 2'd2) && (memory_payload.address[1:0] == 2'b00) &&
        (memory_payload.merge_mode == 2'd0) && !memory_payload.counted &&
        (lb_address_fp_mode == FP_LD_NONE) &&
        !(memory_payload.op == MEM_ATOMIC && memory_payload.size == 2'd3);
    assign load_spec_wake_tag     = lb_address_tag;
    // 41/42: memory_access #(.ENABLE_SKID(1)) lets direct_valid preempt senior stores
    // into held_request/skid_request_q without gating on sb_fragment_valid or d_st_req_ready,
    // preserving 3-cycle load->ALU bypass alongside banked fast stores with zero feedback loop.
    // Use `fwd_no_match` (`!unknown_address && !(|bank_any_match)`) directly off `address_match`
    // to bypass the youngest-store priority encoder and byte-lane rotation on the RS bypass path.
    logic fwd_no_match;
    assign load_spec_bypass_valid = L1D_VIPT_FAST_HIT_EN && arrival_direct_q.valid &&
        arrival_direct_q.fast_alu_ok && arrival_fwd_active && fwd_no_match &&
        !held_presented && d_vipt_fast_hit;
    assign load_spec_bypass_tag   = arrival_direct_q.tag;
    assign load_spec_bypass_data  = d_vipt_fast_data32;

    // Stage 41 -> 42: register non-device arriving load (paged or unpaged) for next-cycle direct bypass.
    always_ff @(posedge clk) begin : arrival_direct_reg
        if (!reset_n || init_valid || rat_clear) begin
            arrival_direct_q <= '0;
        end else if (lb_address_valid && !p0_res.resolved_dev && !memory_payload.canceled &&
                     (|arriving_slot_match)) begin
            arrival_direct_q.valid       <= 1'b1;
            arrival_direct_q.fast_alu_ok <= arriving_fast_alu_ok;
            arrival_direct_q.index       <= arriving_slot_index;
            arrival_direct_q.tag         <= lb_address_tag;
            arrival_direct_q.address     <= lb_address_value;
            arrival_direct_q.next_qword  <= lb_address_next_qword;
            arrival_direct_q.size        <= lb_address_size;
        end else begin
            arrival_direct_q.valid       <= 1'b0;
            arrival_direct_q.fast_alu_ok <= 1'b0;
        end
    end
    logic [28:0]      shared_store_qword0[NST];
    logic [28:0]      shared_store_qword1[NST];
    logic [7:0][7:0]  shared_store_bank_byte[NST];
    logic [7:0]       shared_store_bank_valid[NST];
    store_forward_align #(
        .STORES         (NST)
    ) store_bank_aligner (
        .a20_enable,
        .store_address    (forward_store_address),
        .store_next_qword (forward_store_next_qword),
        .store_data       (forward_store_data),
        .store_size       (forward_store_size),
        .store_qword0     (shared_store_qword0),
        .store_qword1     (shared_store_qword1),
        .store_bank_byte  (shared_store_bank_byte),
        .store_bank_valid (shared_store_bank_valid)
    );
    uop_tag_t    fwd_in_tag;
    logic [31:0] fwd_in_address;
    logic [28:0] fwd_in_next_qword;
    logic [1:0]  fwd_in_size;
    // Stage 42: 2:1 registered mux for shared store-to-load forwarding checker (`arrival_direct_q` vs retry).
    always_comb begin : shared_forward_mux
        if (fwd_select_arrival) begin
            fwd_in_tag        = arrival_direct_q.tag;
            fwd_in_address    = arrival_direct_q.address;
            fwd_in_next_qword = arrival_direct_q.next_qword;
            fwd_in_size       = arrival_direct_q.size;
        end else begin
            fwd_in_tag        = selected_load.tag;
            fwd_in_address    = selected_load.address;
            fwd_in_next_qword = selected_load.next_qword;
            fwd_in_size       = selected_load.size;
        end
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        assert (!(fwd_select_arrival && fwd_select_retry))
            else $fatal(1, "Shared forwarding selected both arrival direct and retry");
    end
`endif
    // Stage 42: build direct single-DWORD/QWORD load request from registered `arrival_direct_q`.
    always_comb begin : direct_load_request
        logic [31:0] direct_phys;
        logic        direct_use_wide;
        direct_required_bytes = size_to_byte_mask(arrival_direct_q.size);
        direct_size_bytes     = 4'd1 << arrival_direct_q.size;
        direct_phys = a20(arrival_direct_q.address, a20_enable);
        direct_use_wide = WIDE_DCU && !cr0_cd && l2_cacheable(direct_phys, CACHEABLE_LIMIT);
        direct_request = '0;
        direct_request.tag = arrival_direct_q.tag;
        direct_request.address = direct_use_wide ?
            {direct_phys[31:3], 3'b000} : {direct_phys[31:2], 2'b00};
        direct_request.owner = MEMORY_LOAD;
        direct_request.wide = direct_use_wide;
        direct_request.index = arrival_direct_q.index;
        direct_request.slot_gen = lb_slot_gen[arrival_direct_q.index];
        direct_request.be = direct_use_wide ?
            (direct_required_bytes << arrival_direct_q.address[2:0]) :
            {4'd0, direct_required_bytes[3:0] << arrival_direct_q.address[1:0]};
        direct_valid = arrival_fwd_active && !forwarding_blocked &&
            (direct_use_wide ?
                ({1'b0, arrival_direct_q.address[2:0]} + direct_size_bytes <= 4'd8) :
                ({2'b00, arrival_direct_q.address[1:0]} + direct_size_bytes <= 4'd4)) &&
            ((sb_forwarded_have & direct_required_bytes) != direct_required_bytes) &&
            io_drained;
    end
    memory_retry retry_selection (
        .clk,
        .reset_n,
        .clear         (init_valid || rat_clear),
        .eligible      (load_eligible),
        .head          (lb_head),
        .candidates    (load_candidates),
        .valid         (load_selected_valid),
        .index         (load_selected_index),
        .payload       (selected_load),
        .consume       (load_selected_consume)
    );
    assign load_selected_live = load_selected_valid && lb_entries[load_selected_index].phase != LB_FREE &&
        lb_entries[load_selected_index].tag == selected_load.tag && lb_entries[load_selected_index].phase == LB_READY;
    for (genvar row = 0; row < NST; row++) begin : store_forward_inputs
        assign forward_store_valid[row] = sb_entries[row].valid && !sb_entries[row].canceled;
        assign forward_address_ready[row] = sb_entries[row].ar;
        assign forward_data_ready[row] = sb_entries[row].dr;
        assign forward_store_fence[row] = sb_entries[row].fence;
        assign forward_store_tag[row] = sb_entries[row].tag;
        assign forward_store_address[row] = sb_entries[row].address;
        assign forward_store_data[row] = sb_entries[row].data;
        assign forward_store_size[row] = sb_entries[row].size;
        assign forward_store_next_qword[row] = sb_entries[row].next_qword;
    end
    load_forward_prealigned #(
        .STORES            (NST),
        .EXTERNAL_BANK_DATA(NST > 4)
    ) load_forwarding (
        .a20_enable,
        .protect_uma,
        .load_tag           (fwd_in_tag),
        .load_address       (fwd_in_address),
        .load_next_qword    (fwd_in_next_qword),
        .load_has_next_qword(1'b1),
        .load_size          (fwd_in_size),
        .store_valid        (forward_store_valid),
        .address_ready      (forward_address_ready),
        .data_ready         (forward_data_ready),
        .store_fence        (forward_store_fence),
        .store_tag          (forward_store_tag),
        .store_address      (forward_store_address),
        .store_next_qword   (forward_store_next_qword),
        .store_head         (sb_head),
        .store_qword0       (shared_store_qword0),
        .store_qword1       (shared_store_qword1),
        .store_bank_byte    (shared_store_bank_byte),
        .store_bank_valid   (shared_store_bank_valid),
        .ext_bank_byte      (sb_fwd_bank_byte),
        .fwd_bank_idx       (sb_fwd_bank_idx),
        .blocked            (forwarding_blocked),
        .no_match           (fwd_no_match),
        .forwarded_have     (sb_forwarded_have),
        .forwarded_data     (sb_forwarded_data)
    );
    load_fragment #(
        .DATA_BYTES     (DCU_BYTES),
        .CACHEABLE_LIMIT(CACHEABLE_LIMIT)
    ) fragment_builder (
        .a20_enable,
        .address         (lb_entries[dispatch_index].address),
        .next_qword      (lb_entries[dispatch_index].next_qword),
        .has_next_qword  (1'b1),
        .size            (lb_entries[dispatch_index].size),
        .have            (lb_entries[dispatch_index].have),
        .wide_enable     (WIDE_DCU && !cr0_cd && !lb_entries[dispatch_index].device),
        .use_precomputed_cacheable(1'b1),
        .q0_cacheable    (lb_entries[dispatch_index].q0_cacheable),
        .q1_cacheable    (lb_entries[dispatch_index].q1_cacheable),
        .needed          (fragment_needed),
        .fragment_wide   (load_fragment_wide),
        .fragment_address(load_fragment_address),
        .byte_enable     (load_fragment_be)
    );
    function automatic logic older_store(input uop_tag_t tag, input store_entry_t stores[NST]);
        logic yes;
        yes = 0;
        for (int i = 0; i < NST; i++) if (stores[i].valid && !stores[i].canceled && stores[i].tag < tag) yes = 1;
        return yes;
    endfunction
    // Stage 21L/40: track relative insertion age between LB rows and SB rows in
    // 1-bit FFs (`0` CARRY8s) instead of `16 x 12` 16-bit tag comparators.
    // A newly reserved LB row starts in `LB_RESERVED`, so `lb_older_sb_q` and
    // `sb_was_live_q` are registered at least one clock before `LB_READY`.
    logic [NL-1:0]  lb_was_live_q, new_lb_row;
    logic [NST-1:0] sb_was_live_q, new_sb_row;
    logic [NST-1:0] lb_older_sb_q[NL];
    for (genvar j = 0; j < NL; j++) begin : detect_new_lb
        assign new_lb_row[j] = (lb_entries[j].phase != LB_FREE) && !lb_was_live_q[j];
    end
    for (genvar k = 0; k < NST; k++) begin : detect_new_sb
        assign new_sb_row[k] = sb_entries[k].valid && !sb_was_live_q[k];
    end
    // 21L install / 41–42 eligibility: maintain pairwise LB-older-than-SB age bits.
    always_ff @(posedge clk) begin : lb_sb_age_matrix
        if (!reset_n || init_valid || rat_clear) begin
            lb_was_live_q <= '0;
            sb_was_live_q <= '0;
            for (int j = 0; j < NL; j++) lb_older_sb_q[j] <= '0;
        end else begin
            for (int j = 0; j < NL; j++)
                lb_was_live_q[j] <= (lb_entries[j].phase != LB_FREE);
            for (int k = 0; k < NST; k++)
                sb_was_live_q[k] <= sb_entries[k].valid;
            for (int j = 0; j < NL; j++) begin
                for (int k = 0; k < NST; k++) begin
                    if (new_lb_row[j] && new_sb_row[k]) begin
                        // Same-cycle 21L reservations have consecutive tags within 0..2.
                        lb_older_sb_q[j][k] <= 3'(lb_entries[j].tag[2:0] - sb_entries[k].tag[2:0]) inside {3'd1, 3'd2};
                    end else if (new_lb_row[j]) begin
                        lb_older_sb_q[j][k] <= sb_entries[k].valid;
                    end else if (new_sb_row[k]) begin
                        lb_older_sb_q[j][k] <= 1'b0;
                    end
                end
            end
        end
    end
`ifndef SYNTHESIS
    // Simulation check: 1-bit LB/SB age matrix matches full 16-bit tag order
    // for every `LB_READY` load row.
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear) begin
        for (int j = 0; j < NL; j++) begin
            if (lb_entries[j].phase == LB_READY) begin
                for (int k = 0; k < NST; k++) begin
                    if (sb_entries[k].valid) begin
                        assert ((sb_was_live_q[k] && lb_older_sb_q[j][k]) ==
                                (sb_entries[k].tag < lb_entries[j].tag))
                            else $fatal(1, "LB/SB registered age matrix diverged from tag order");
                    end
                end
            end
        end
    end
`endif
    // Stage 81/82: select completed resident LB entry for writeback.
    always_comb begin : load_completion_selection
        completion_lb = -1;
        // Addressed LB entries retain their ROB owners until common retirement
        // or clear. The shared WB output still checks the live full identity.
        for (int j = NL - 1; j >= 0; j--) begin
            if (lb_entries[j].phase == LB_COMPLETE) completion_lb = j;
        end
    end
    // Stage 40: pre-register ROB-head match for rare MMIO/device loads (NL FFs) so
    // cross-die `rob_oldest_macro_tag` never feeds `dispatch_eligible -> dispatch_selection -> held_request`.
    // Also suppress device loads ONLY when a strictly older uop (`fault_tag < lb_entries[j].tag`)
    // has already faulted in ROB or MOB status/STA WB: preventing speculative device MMIO reads
    // behind a faulting older CHECK_WRITE without deadlocking an older ROB-head device load
    // behind a younger speculative fault/replay/assist.
    logic [NL-1:0] lb_is_oldest_q;
    logic          status_fault_inflight_q;
    uop_tag_t      status_fault_tag_q;
    always_ff @(posedge clk) begin : reg_lb_is_oldest
        if (!reset_n || init_valid || rat_clear) begin
            lb_is_oldest_q          <= '0;
            status_fault_inflight_q <= 1'b0;
            status_fault_tag_q      <= '0;
        end else begin
            logic     next_sf_valid, any_new_mob_fault;
            uop_tag_t next_sf_tag;
            any_new_mob_fault = (status_request && status_candidate.fault != 8'd0) ||
                                (sta_status_request && sta_status_fault != 8'd0);
            next_sf_valid = status_fault_inflight_q;
            next_sf_tag   = status_fault_tag_q;
            if (status_request && status_candidate.fault != 8'd0) begin
                if (!next_sf_valid || status_candidate.tag < next_sf_tag) begin
                    next_sf_valid = 1'b1;
                    next_sf_tag   = status_candidate.tag;
                end
            end
            if (sta_status_request && sta_status_fault != 8'd0) begin
                if (!next_sf_valid || sta_status_tag < next_sf_tag) begin
                    next_sf_valid = 1'b1;
                    next_sf_tag   = sta_status_tag;
                end
            end
            status_fault_inflight_q <= next_sf_valid;
            status_fault_tag_q      <= next_sf_tag;
            // Compare strictly against registered `status_fault_tag_q` (keeping Stage-41
            // AGU/DTLB fault tags off the 16x16b comparator bank); on the rare fault edge
            // itself (`any_new_mob_fault`), hold off device loads for 1 cycle while latching.
            for (int j = 0; j < NL; j++) begin
                logic older_rob_fault, older_mob_fault;
                older_rob_fault = rob_any_fault && (rob_oldest_fault_tag < lb_entries[j].tag);
                older_mob_fault = status_fault_inflight_q && (status_fault_tag_q < lb_entries[j].tag);
                lb_is_oldest_q[j] <= oldest_valid && !any_new_mob_fault && !older_rob_fault && !older_mob_fault &&
                                     (lb_entries[j].phase == LB_READY) &&
                                     (rob_oldest_macro_tag == lb_entries[j].macrotag);
            end
        end
    end
    // Stage 40: ownership is split by check status: an unchecked LB_READY row
    // enters memory_retry's forwarding path, while an already forward_checked row
    // only needs an age-ordered turn at the external port.
    always_comb begin : load_eligibility
        logic [NST-1:0] sb_block_vec, sb_live_vec;
        logic load_blocked, has_older_store;
        for (int k = 0; k < NST; k++) begin
            sb_block_vec[k] = sb_entries[k].valid && sb_was_live_q[k] &&
                !(sb_entries[k].ar && sb_entries[k].canceled) &&
                (!sb_entries[k].ar || sb_entries[k].fence);
            sb_live_vec[k] = sb_entries[k].valid && sb_was_live_q[k] && !sb_entries[k].canceled;
        end
        load_blocked = 0;
        has_older_store = 0;
        load_eligible = '0;
        dispatch_eligible = '0;
        for (int j = 0; j < NL; j++)
        // Exclude the row already presented on the bus. Read the registered
        // holder, not `memory_request`: that muxes in this clock's direct
        // arrival bypass, which would pull the AGU result -- and behind it
        // the ROB query that released it -- into eligibility, the age pick,
        // the fragment address and the byte-enable chain, all before this
        // edge. An arriving row is LB_RESERVED and can never be the LB_READY
        // row excluded here, so the registered holder decides the same thing.
        if (lb_entries[j].phase == LB_READY &&
            !(arrival_direct_q.valid && arrival_direct_q.index == ($clog2(NL))'(j)) &&
            !(held_presented && held_request.owner == MEMORY_LOAD &&
              held_request.index == ($clog2(NL))'(j))) begin
            load_blocked    = |(lb_older_sb_q[j] & sb_block_vec);
            has_older_store = |(lb_older_sb_q[j] & sb_live_vec);
            if (!load_blocked && (!lb_entries[j].device ||
                                  (lb_is_oldest_q[j] && !has_older_store && io_drained))) begin
                if (lb_entries[j].forward_checked) dispatch_eligible[j] = 1;
                else load_eligible[j] = 1;
            end
        end
    end

    // Stage 40/41: fast rotated LSB isolate over forward-checked resident loads
    // from lb_head (supporting both power-of-2 and non-power-of-2 NL).
    always_comb begin : dispatch_selection
        logic [2*NL-1:0] doubled;
        logic [NL-1:0]   rotated, lsb_rot;
        logic [LB_IDX_BITS-1:0] rel_idx;
        doubled = {dispatch_eligible, dispatch_eligible};
        rotated = NL'(doubled >> lb_head);
        lsb_rot = rotated & (~rotated + NL'(1));
        dispatch_valid = |dispatch_eligible;
        rel_idx = '0;
        for (int off = 0; off < NL; off++)
            if (lsb_rot[off]) rel_idx |= LB_IDX_BITS'(off);
        dispatch_index = mob_lb_add_wrap(lb_head, int'(rel_idx));
    end
`ifndef SYNTHESIS
    // 40/41 simulation check: positional LB head order matches tag age order,
    // and precomputed per-QWORD cacheable bits match l2_cacheable(first_address).
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear && dispatch_valid) begin
        for (int other = 0; other < NL; other++)
            if (dispatch_eligible[other] && other != int'(dispatch_index))
                assert (lb_entries[other].tag > lb_entries[dispatch_index].tag)
                    else $fatal(1, "LB dispatch position order disagrees with load tag order");
        if (fragment_needed)
            assert (fragment_builder.eff_cacheable == l2_cacheable(fragment_builder.first_address, CACHEABLE_LIMIT))
                else $fatal(1, "Precomputed LB QWORD cacheable flag disagreed with l2_cacheable");
    end
`endif
    io_engine io_engine (
        .clk,
        .reset_n(reset_n && !init_valid),
        .launch(io_launch),
        .launch_ready(io_launch_ready),
        .operation(memory_payload),
        .launch_data(io_launch_data),
        .accepted(held_presented && d_ready && held_request.owner == MEMORY_IO),
        .response_valid(d_resp.valid),
        .response_tag(d_resp.id),
        .response_data(d_resp.data[31:0]),
        .request_valid(io_fragment_valid),
        .request(io_fragment),
        .completion_valid(io_request),
        .candidate(io_candidate),
        .completion_live(io_live),
        .grant(io_grant),
        .paired_complete(sb_output_complete),
        .paired_macro(sb_output_macro),
        .drained(io_drained)
    );
    store_entry_t sb_head_entry;
    // 41/42: select SB head entry safely across non-power-of-2 NST (including four-state time 0).
    always_comb begin : select_sb_head
        sb_head_entry = '0;
        for (int s = 0; s < NST; s++)
            if (sb_head == ($clog2(NST))'(s)) sb_head_entry = sb_entries[s];
    end
    // Keep `direct_valid` (and upstream `rat_clear -> agu/valid -> lb_address_valid`)
    // out of RS dispatch's `paired_store_ready` and top-level drain/idle checks;
    // `!memory_valid` uses the registered AGU holder directly and guarantees `!direct_valid`.
    assign paired_store_ready = sb_used != 0 && !sb_has_senior &&
        sb_head_entry.valid && !sb_head_entry.senior &&
        sb_head_entry.dr && !sb_head_entry.ar &&
        held_memory_drained && !arrival_direct_q.valid;
    assign paired_store_tag = sb_head_entry.tag;
    assign drained = sb_used == 0 && held_memory_drained && !memory_valid && !arrival_direct_q.valid && io_drained && !load_selected_valid;
    assign restart_drained = !sb_has_senior && held_memory_drained && !memory_valid && !arrival_direct_q.valid && io_drained && !load_selected_valid;
`ifndef SYNTHESIS
    // Simulation check: store/IO accept and fence-pop conditions are independent of `direct_valid`.
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        assert (sb_accept == (memory_candidate_valid && memory_candidate_ready && memory_candidate.owner == MEMORY_STORE))
            else $fatal(1, "Store accept shortcut diverged from memory_candidate capture");
        if (sb_head_entry.valid && sb_head_entry.fence && !sb_head_entry.canceled &&
            sb_head_entry.ar && sb_head_entry.dr &&
            (sb_head_entry.senior || (sb_head_entry.std_retired && sb_head_entry.sta_retired)))
            assert (!direct_valid)
                else $fatal(1, "Direct load bypass active past older retired/senior MOB fence");
    end
`endif
    for (genvar entry = 0; entry < NL; entry++) begin : load_ownership
        assign allocated_loads[entry] = lb_entries[entry].phase != LB_FREE;
        assign lb_reserve_tags[entry] = entry == 0 ? emitting_tag : uop_tag_t'(0);
    end
    for (genvar entry = 0; entry < NST; entry++) begin : store_ownership
        assign allocated_stores[entry] = sb_entries[entry].valid;
    end
    // 21L / 41 / 82 / 83: US5721855 Fig. 25 Load Converter (2525) — partial-load merge,
    // integer extend, fast DCU-response bypass, and x87 86-bit FLD unpacking.
    logic [$clog2(NL)-1:0] lb_tail_idx;
    assign lb_tail_idx = mob_lb_add_wrap(lb_head, int'(lb_used));
    load_converter #(
        .LOADS(NL)
    ) u_load_converter (
        .clk,
        .reset_n,
        .init_valid,
        .rat_clear,
        .lb_reserve,
        .lb_reserve_ready,
        .lb_tail_idx,
        .lb_reserve_rrf_merge_mode,
        .lb_reserve_rrf_merge_data,
        .lb_address_valid,
        .arriving_slot_hit  (|arriving_slot_match),
        .arriving_slot_index,
        .arrival_merge_mode (memory_payload.merge_mode),
        .arrival_merge_data (memory_payload.data[31:0]),
        .lb_entries,
        .lb_response_complete,
        .lb_response_index,
        .lb_response_candidate,
        .completion_lb,
        .lb_comp_read_data,
        .d_resp_id          (d_resp.id),
        .fp_fcw,
        .load_request,
        .load_candidate,
        .lb_publish_index,
        .lb_publish_tag,
        .load_bypass_valid,
        .load_bypass_payload,
        .load_bypass_int_valid,
        .load_bypass_int_tag,
        .load_bypass_int_data,
        .arriving_no_rrf_merge
    );
    // -------------------------------------------------------------------------
    // Stage 41/42: Dual-port DTLB lookup, split-page sequencing (E146), and PMH miss/fault handoff
    // -------------------------------------------------------------------------
    // 41: raw (no rat_clear) non-segment memory execute qualifier for read-only DTLB,
    // status_request, and AGU memory_consume (RS/ROB/AGU/LB all clear synchronously on rat_clear;
    // side-effecting io_launch and pmh_req_valid stay strictly gated by memory_execute / !rat_clear).
    wire memory_execute_raw_mob = memory_execute_raw &&
        (!is_agu_segment_op(memory_payload.kind, memory_payload.op) || memory_fault);

    mob_translation #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .LOW_1MB_UC_MASK   (LOW_1MB_UC_MASK)
    ) u_translation (
        .clk, .reset_n, .init_valid, .rat_clear,
        .a20_enable, .protect_uma, .paging_enable, .cr0_wp, .cr4_pge,
        .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
        .d0_nonspec, .d1_nonspec,
        .dtlb_maint_valid, .dtlb_maint_all, .dtlb_maint_linear,
        .sb_any_cm_senior, .sb_any_cm_spec, .sb_oldest_cm_tag,
        .sb_entries,
        .memory_valid, .memory_execute, .memory_execute_raw_mob, .memory_fault,
        .memory_payload, .memory_consume,
        .sta_valid, .sta_payload_valid_raw, .sta_execute, .sta_fault,
        .sta_payload, .sta_consume,
        .pmh_d0_req, .pmh_d0_resp,
        .pmh_d1_req, .pmh_d1_resp,
        .dtlb_fill,
        .p0_res, .p1_res
    );

    // 41/83: format CHECK/fault status writeback onto WB_MEMORY; STA (P3)
    // completes through its dedicated status-only ROB port (US5721855 Fig. 17b).
    always_comb begin : status_completion
        logic p0_fault_any;
        p0_fault_any = memory_fault || p0_res.has_pf || p0_res.has_replay || p0_res.attr_bad;

        sta_status_request  = sta_execute && p1_res.ready && !smc_probe2_valid_q;
        sta_status_tag      = sta_payload.tag;
        sta_status_fault    = sta_fault ? sta_payload.fault :
            p1_res.has_pf ? FAULT_PF : p1_res.has_replay ? FAULT_REPLAY : p1_res.attr_bad ? FAULT_UNSUPPORTED : FAULT_NONE;
        sta_fault_error_out = sta_fault ? sta_fault_error : (p1_res.has_pf ? p1_res.pf_err : 16'd0);
        sta_fault_cr2_out   = p1_res.has_pf ? p1_res.pf_cr2 : 32'd0;

        status_request = memory_execute_raw_mob && p0_res.ready &&
            (p0_fault_any || memory_payload.kind inside {U_STA, U_CHECK_ADDR});
        status_candidate = '0;
        status_candidate.tag = memory_payload.tag;
        if (memory_payload.kind == U_CHECK_ADDR &&
            memory_payload.op == CHECK_WB_PROBE &&
            (memory_fault || p0_res.has_pf)) begin
            // Fast-string CHECK_MEM_WB probe: divert any limit/#PF fault to the
            // scalar REP loop (FAULT_ASSIST) so loads/stores fault in exact IA-32
            // order with W=1 on store #PF and element-accurate ESI/EDI/ECX state.
            status_candidate.fault = FAULT_ASSIST;
        end else if (memory_fault) begin
            status_candidate.fault = memory_payload.fault;
            status_candidate.data  = {48'd0, memory_fault_error};
        end else if (p0_res.has_pf) begin
            status_candidate.fault = FAULT_PF;
            status_candidate.data  = {p0_res.pf_cr2, 16'd0, p0_res.pf_err};
        end else if (p0_res.has_replay) begin
            status_candidate.fault = FAULT_REPLAY;
        end else if (p0_res.attr_bad) begin
            status_candidate.fault = FAULT_UNSUPPORTED;
        end else if (memory_payload.kind == U_CHECK_ADDR &&
                     memory_payload.op == CHECK_WB_PROBE &&
                     memory_payload.needs_translation &&
                     (!WB_CACHEABLE || cr0_cd || !l2_cacheable(p0_res.resolved_addr, CACHEABLE_LIMIT) ||
                      p0_res.resolved_dev || p0_res.dtlb_pcd || p0_res.dtlb_pwt ||
                      (protect_uma && is_uma_rom(p0_res.resolved_addr)))) begin
            // 619 E269: paged CHECK_MEM_WB diverts to 2C5D scalar assist on PCD/PWT/MMIO/non-WB pages.
            status_candidate.fault = FAULT_ASSIST;
        end else if (memory_payload.kind == U_CHECK_ADDR) begin
            status_candidate.data   = {32'd0, memory_payload.address};
            status_candidate.device = p0_res.resolved_dev;
        end
    end
    // Stage 41a/41b (Port 4): integer passthrough and 2-stage IEEE-754 FP Store Data Converter.
    logic        std_ready_now, std_ready_raw;
    logic [63:0] std_packed_data;
    std_converter u_std_converter (
        .clk,
        .reset_n,
        .init_valid,
        .rat_clear,
        .std_valid,
        .std_execute,
        .std_payload,
        .std_consume,
        .sb_sta_rot_busy,
        .fp_fcw,
        .std_ready_now,
        .std_ready_raw,
        .std_packed_data,
        .std_status_request,
        .std_status_candidate
    );
    // Stage 41/42: 1-cycle registered AGU pause (`lb_retry_capture_q`) when an older
    // `LB_READY` retry load (`dispatch_valid`) is genuinely starved behind >=3 consecutive
    // `arrival_direct_q` loads: transient 1-2 load bursts in normal code drain naturally on
    // the next idle AGU beat with zero AGU stalls, while sustained 1/clk load streams
    // (`mem_ld_*_tp`, `mem_add_rm_tp`) drain older retry loads with zero VIPT cascade.
    logic [1:0] retry_capt_wait_q;
    logic       lb_retry_capture_q;
    always_ff @(posedge clk) begin : lb_retry_capture_ff
        if (!reset_n || init_valid || rat_clear) begin
            retry_capt_wait_q  <= 2'd0;
            lb_retry_capture_q <= 1'b0;
        end else begin
            logic retry_starved_now;
            retry_starved_now = dispatch_valid && fragment_needed &&
                !held_presented && !sb_fragment_valid && !io_fragment_valid && arrival_direct_q.valid;
            if (lb_retry_capture_q || !retry_starved_now)
                retry_capt_wait_q <= 2'd0;
            else if (retry_capt_wait_q != 2'd3)
                retry_capt_wait_q <= retry_capt_wait_q + 2'd1;
            lb_retry_capture_q <= !lb_retry_capture_q && retry_starved_now && (retry_capt_wait_q == 2'd1);
        end
    end
    assign lb_address_valid_raw = reset_n && !init_valid && memory_execute_raw && p0_res.ready && !lb_retry_capture_q &&
        !memory_fault && !p0_res.has_pf && !p0_res.has_replay && !p0_res.attr_bad && memory_payload.kind == U_LD;
    assign lb_address_valid = lb_address_valid_raw && memory_execute;
    assign lb_address_tag = memory_payload.tag;
    assign lb_address_value = p0_res.resolved_addr;
    assign lb_address_next_qword = p0_res.resolved_next_qword;
    assign lb_address_size = memory_payload.size;
    assign lb_address_device = p0_res.resolved_dev;
    // 41/42: coordinate SB/IO/STD handoffs and store-buffer matching.
    always_comb begin : memory_handoffs
        int store_index;
        logic io_blocked;
        store_index = -1;
        for (int x = NST - 1; x >= 0; x--) begin
            if (sb_entries[x].valid && !sb_entries[x].senior &&
                sb_entries[x].store_id[3:0] == sta_payload.sb_idx) store_index = x;
        end
        sb_store_index = store_index >= 0 ? ($clog2(NST))'(store_index) : '0;
        // `direct_valid` requires `memory_payload.kind == U_LD`, so it is identically
        // zero whenever `memory_payload.kind == U_IO`; keep `arrival_forwarding` out
        // of the `memory_consume -> address_ready -> RS token_index` cone.
        io_blocked = (memory_payload.op inside {IO_WRITE_PAIRED, IO_READ_PAIRED}) ?
            !(paired_store_ready && paired_store_tag + uop_tag_t'(1) == memory_payload.tag &&
              sb_head_entry.macrotag == memory_payload.macrotag) :
            older_store(memory_payload.tag, sb_entries);
        io_launch = 0;
        io_launch_data = memory_payload.op == IO_WRITE_PAIRED ?
            sb_head_data : memory_payload.data[31:0];
        memory_consume = memory_payload_valid_raw && !memory_live;
        sta_consume = sta_valid && !sta_live;
        sb_data_valid = 0;
        sb_address_valid = 0;
        sb_data_valid_raw = reset_n && !init_valid && std_ready_raw && std_status_grant;
        sb_address_valid_raw = reset_n && !init_valid && sta_payload_valid_raw && p1_res.ready_raw &&
            sta_status_grant && !smc_probe2_valid_q &&
            (sta_payload.fault == 0) && !p1_res.has_pf && !p1_res.has_replay && !p1_res.attr_bad &&
            (sta_payload.kind == U_STA);
        sb_address_alloc = sta_payload.alloc_line && !cr0_cd && !p1_res.resolved_dev &&
            !(sta_payload.needs_translation && p1_res.dtlb_pwt);
        sb_address_cache_maint = sta_payload.cache_maint;
        sb_data_macro = std_payload.macrotag;
        sb_address_macro = sta_payload.macrotag;
        sb_data_value = std_packed_data;
        sb_address_value = p1_res.resolved_addr;
        sb_address_next_qword = p1_res.resolved_next_qword;
        sb_address_device = p1_res.resolved_dev;
        std_consume = std_valid && !std_live;
        if (reset_n && !init_valid && std_ready_now && std_status_grant) begin
            std_consume = 1;
            sb_data_valid = 1;
        end
        if (reset_n && !init_valid && sta_execute && p1_res.ready && sta_status_grant && !smc_probe2_valid_q) begin
            sta_consume = 1;
            if (!sta_fault && !p1_res.has_pf && !p1_res.has_replay && !p1_res.attr_bad)
                sb_address_valid = sta_payload.kind == U_STA;
        end
        if (reset_n && !init_valid && memory_execute_raw_mob && p0_res.ready) begin
            if (status_request && status_grant) begin
                memory_consume = 1;
            end else if (!memory_fault && !p0_res.has_pf && !p0_res.has_replay && !p0_res.attr_bad) begin
                if (memory_payload.kind == U_LD) begin
                    if (!lb_retry_capture_q) memory_consume = 1;
                end else if (memory_payload.kind == U_IO && !io_blocked && io_launch_ready) begin
                    io_launch = memory_execute;
                    memory_consume = 1;
                end
            end
        end
    end
    // 41/42: register STA physical line(s) for out-of-band L1I SMC tag probing
    // (US5721855 Fig. 4 snoop 455); split 16B-crossing stores launch their second
    // line on the next clock.
    always_ff @(posedge clk) begin : smc_probe_regs
        if (!reset_n || init_valid) begin
            smc_probe_valid_q  <= 1'b0;
            smc_probe_addr_q   <= 32'd0;
            smc_probe_idx_q    <= '0;
            smc_probe_macro_q  <= '0;
            smc_probe_last_q   <= 1'b0;
            smc_probe2_valid_q <= 1'b0;
            smc_probe2_addr_q  <= 32'd0;
            smc_probe2_idx_q   <= '0;
            smc_probe2_macro_q <= '0;
        end else if (smc_probe2_valid_q) begin
            smc_probe_valid_q  <= 1'b1;
            smc_probe_addr_q   <= smc_probe2_addr_q;
            smc_probe_idx_q    <= smc_probe2_idx_q;
            smc_probe_macro_q  <= smc_probe2_macro_q;
            smc_probe_last_q   <= 1'b1;
            smc_probe2_valid_q <= 1'b0;
        end else if (smc_enable && sb_address_valid && !sta_payload.op[4] && !sta_payload.canceled) begin
            logic [4:0] sta_end_byte;
            logic       sta_crosses_16b;
            sta_end_byte       = {1'b0, sb_address_value[3:0]} + (5'd1 << sta_payload.size);
            sta_crosses_16b    = sta_end_byte > 5'd16;
            smc_probe_valid_q  <= 1'b1;
            smc_probe_addr_q   <= a20(sb_address_value, a20_enable);
            smc_probe_idx_q    <= sb_store_index;
            smc_probe_macro_q  <= sb_address_macro;
            smc_probe_last_q   <= !sta_crosses_16b;
            if (sta_crosses_16b) begin
                smc_probe2_valid_q <= 1'b1;
                smc_probe2_addr_q  <= a20({sb_address_next_qword, 3'b0}, a20_enable);
                smc_probe2_idx_q   <= sb_store_index;
                smc_probe2_macro_q <= sb_address_macro;
            end
        end else begin
            smc_probe_valid_q  <= 1'b0;
        end
    end

`ifndef SYNTHESIS
    // Simulation-only SB and scalar I/O ownership checks.
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        logic store_owner_found_sim, std_store_found_sim;
        store_owner_found_sim = 1'b0;
        std_store_found_sim   = 1'b0;
        for (int x = 0; x < NST; x++) begin
            if (sb_entries[x].valid && !sb_entries[x].senior &&
                (Z86_HW_PATH_EN || sb_entries[x].macrotag == sta_payload.macrotag) &&
                sb_entries[x].store_id[3:0] == sta_payload.sb_idx)
                store_owner_found_sim = 1'b1;
            if (sb_entries[x].valid && !sb_entries[x].senior &&
                (Z86_HW_PATH_EN || sb_entries[x].macrotag == std_payload.macrotag) &&
                sb_entries[x].store_id[3:0] == std_payload.u.sb_idx)
                std_store_found_sim = 1'b1;
        end
        if (io_launch)
            assert (serial_active && rob_oldest_macro_tag == memory_payload.macrotag)
            else $fatal(1, "Scalar IO lacks nonspeculative permission");
        if (sb_address_valid)
            assert (store_owner_found_sim) else $fatal(1, "Missing reserved SB");
        if (sb_data_valid)
            assert (std_store_found_sim) else $fatal(1, "Missing reserved SB");
    end
`endif
    // Stage 41/42: forwarding is local work independent of transport arbitration.
    // Form the 131-bit `memory_candidate` mux unconditionally from registered SB/IO/LB
    // payloads so `memory_candidate_ready` (`fo=3`) never fans out across 131 data bits.
    always_comb begin : request_arbitration
        logic candidate_want;
        lb_publish_valid = load_grant;
        lb_forward_valid = 0;
        lb_forward_index = fwd_select_arrival ? arrival_direct_q.index : load_selected_index;
        lb_forward_tag   = fwd_select_arrival ? arrival_direct_q.tag   : selected_load.tag;
        load_selected_consume = load_selected_valid && !load_selected_live;
        memory_candidate = '0;
        memory_candidate_valid = 0;
        candidate_want = 1'b0;
        sb_discard = 0;
        if (sb_fragment_valid && !sb_fast_accept) begin
            memory_candidate.address = sb_fragment_address;
            memory_candidate.tag = sb_fragment_tag;
            memory_candidate.owner = MEMORY_STORE;
            memory_candidate.index = ($clog2(NL))'(sb_issue_index);
            memory_candidate.data = 64'(sb_fragment_data);
            memory_candidate.be = 8'(sb_fragment_be);
            memory_candidate.write = 1;
            memory_candidate.bypass = sb_fragment_device;
            memory_candidate.wide = sb_fragment_wide;
            memory_candidate.alloc_line = sb_fragment_alloc;
            memory_candidate.slot_gen = {3'd0, sb_fragment_rev_dword};
            candidate_want = !sb_fragment_discard;
        end else if (io_fragment_valid && !held_presented) begin
            memory_candidate = io_fragment;
            candidate_want = 1'b1;
        end else if (dispatch_valid && fragment_needed && !sb_fragment_valid &&
                     (held_presented || !direct_valid || lb_retry_capture_q)) begin
            // dispatch_eligible already excludes a row with a live
            // d_valid request outstanding for it (load_eligibility).
            memory_candidate.address = load_fragment_address;
            memory_candidate.be = 8'(load_fragment_be);
            memory_candidate.tag = lb_entries[dispatch_index].tag;
            memory_candidate.owner = MEMORY_LOAD;
            memory_candidate.index = ($clog2(NL))'(dispatch_index);
            memory_candidate.slot_gen = lb_slot_gen[dispatch_index];
            memory_candidate.bypass = lb_entries[dispatch_index].device;
            memory_candidate.wide = load_fragment_wide;
            candidate_want = 1'b1;
        end
        if (reset_n && !init_valid) begin
            if (arrival_fwd_active) begin
                lb_forward_valid = !forwarding_blocked;
            end else if (fwd_select_retry && load_selected_live && !selected_load.forward_checked) begin
                lb_forward_valid = !forwarding_blocked;
                load_selected_consume = 1'b1;
            end
            if (memory_candidate_ready_no_direct && sb_fragment_valid && sb_fragment_discard)
                sb_discard = 1'b1;
            else if (memory_candidate_ready)
                memory_candidate_valid = candidate_want;
        end
    end

    // Non-pipelined PMU event taps (registered on entry inside perf.sv):
    // [0]=LD_BLOCKS (load blocked on store forwarding), [1]=SB_DRAINS, [2]=MISALIGN_MEM_REF.
    assign pmu_mob_events = {
        (lb_address_valid && (({1'b0, memory_payload.address[2:0]} + p0_res.extent) > 4'd8)) ||
            (sb_address_valid && (({1'b0, sta_payload.address[2:0]} + p1_res.extent) > 4'd8)),
        (sb_senior_used_out != '0) && !io_drained,
        (arrival_fwd_active && forwarding_blocked) ||
            (load_selected_live && !selected_load.forward_checked && forwarding_blocked)
    };
endmodule
