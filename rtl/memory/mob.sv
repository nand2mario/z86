// Memory order buffer: US5721855 Fig. 1 MOB 142, with the MIU 140 functions
// of Fig. 25 (and US5751983 Fig. 6). Stages 40–43 (Shen & Lipasti §7.6 /
// Fig. 7.14): LB/SB ownership, forwarding, blocking/retry and external issue.
// z86 groups the MOB/MIU buffer functions behind one narrow interface; AGU
// and the DCU/EBL stand-ins remain separate.
//
// Signal map for Fig. 25: load buffer 2510 → load_buffer; store address
// buffer 2520 and store data buffer 2535 → store_queue (STA and STD fields of
// one allocated entry); bypass 2530 → load_forward (store-to-load
// forwarding); store converter 2515 → store_queue's head fragment (DWORD data
// and byte enables for the DCU); load converter 2525 → load_buffer's response
// merge with load_fragment's request. The MIU is not a separate owner. MOB →
// DCU 148 request port → memory_access (stages 41–43 holder). z86-authored
// owners: retry_selection (memory_retry) and io_engine (scalar I/O ordered
// behind the MOB). Fig. 7.14 port 4 deposits STD into the SDB without an AGU; LDA and
// STA remain the address ports. Preserve conservative unknown-store blocking,
// STORE > IO > LOAD arbitration, and independent STA/STD/load/IO completions.
module mob
    import z86_pkg::*;
    import z86_memory_pkg::*;
    import z86_fp_pkg::*;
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
    input  logic                 rob_restart,
    input  logic                 a20_enable,
    input  logic                 protect_uma,
    input  logic                 paging_enable,
    input  logic                 cr0_wp,
    input  logic                 cr4_pge,
    input  logic                 device_mmio_enable,
    input  logic [31:0]          device_mmio_base,
    input  logic [31:0]          device_mmio_mask,
    input  logic                 d0_nonspec,
    input  logic                 d1_nonspec,
    input  logic                 lb_reserve,
    input  logic [1:0]           lb_reserve_rrf_merge_mode = 2'd0,
    input  logic [2:0]           lb_reserve_rrf_merge_gpr = 3'd0,
    input  logic [31:0]          rrf_working_gpr[8] = '{default: 32'd0},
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
    output logic [3:0]           commit_store_id_next,
    output logic [3:0]           commit_store_id_out,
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
    output logic                 pmh_d0_req_valid,
    output logic [31:0]          pmh_d0_req_linear,
    output logic                 pmh_d0_req_write,
    output logic                 pmh_d0_req_dirty,
    output logic                 pmh_d0_req_user,
    output logic                 pmh_d0_req_nonspec,
    output logic                 pmh_d0_req_abort,
    input  logic                 pmh_d0_resp_valid,
    input  logic                 pmh_d0_resp_fault,
    input  logic [15:0]          pmh_d0_resp_pf_error,
    input  logic                 pmh_d0_spec_defer = 1'b0,
    output logic                 pmh_d1_req_valid,
    output logic [31:0]          pmh_d1_req_linear,
    output logic                 pmh_d1_req_write,
    output logic                 pmh_d1_req_dirty,
    output logic                 pmh_d1_req_user,
    output logic                 pmh_d1_req_nonspec,
    output logic                 pmh_d1_req_abort,
    input  logic                 pmh_d1_resp_valid,
    input  logic                 pmh_d1_resp_fault,
    input  logic [15:0]          pmh_d1_resp_pf_error,
    input  logic                 pmh_d1_spec_defer = 1'b0,
    input  logic                 dtlb_fill_valid,
    input  logic [31:0]          dtlb_fill_linear,
    input  logic [19:0]          dtlb_fill_pfn,
    input  logic                 dtlb_fill_large,
    input  logic                 dtlb_fill_u,
    input  logic                 dtlb_fill_w,
    input  logic                 dtlb_fill_d,
    input  logic                 dtlb_fill_g,
    input  logic                 dtlb_fill_pcd,
    input  logic                 dtlb_fill_pwt,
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
    output writeback_t           status_candidate,
    output writeback_t           io_candidate,
    input  logic                 load_grant,
    input  logic                 status_grant,
    input  logic                 io_grant,
    input  logic                 io_live,
    output logic                 drained,
    output logic                 restart_drained,
    output logic                 memory_drained,
    output logic                 d_valid,
    input  logic                 d_ready,
    output logic [31:0]          d_addr,
    output logic [31:0]          d_id,
    output logic [63:0]          d_data,
    output logic [7:0]           d_be,
    output logic                 d_write,
    output logic                 d_bypass,
    output logic                 d_io,
    output logic                 d_wide,
    output logic                 d_alloc,
    output logic                 d_vipt_probe_valid,
    output logic [6:0]           d_vipt_probe_set,
    output logic [3:0]           d_req_lb_idx,
    output logic                 d_vipt_wake_hint,
    output logic [31:0]          d_vipt_wake_addr,
    output logic [31:0]          d_vipt_wake_id,
    input  logic                 d_hit_wake_valid = 1'b0,
    input  logic                 d_hit_wake_vipt  = 1'b0,
    input  logic [31:0]          d_hit_wake_id    = 32'd0,
    input  logic [3:0]           d_hit_wake_idx   = 4'd0,
    input  logic                 d_resp_valid,
    output logic                 d_resp_ready,
    input  logic                 d_resp_id_unused = 1'b0,
    input  logic [31:0]          d_resp_id,
    input  logic [3:0]           d_resp_slot_fast,
    input  logic [3:0][3:0]      d_resp_slot_rep = '0,
    input  logic [63:0]          d_rdata,
    // Self-modifying-code snoop (US5721855 Fig. 4 / US5434987): registered STA
    // probe to L1I + recent fetch lines, plus SAB set-conflict check for IFU.
    input  logic                 smc_enable = 1'b0,
    input  logic [15:0]          fp_fcw = 16'h037f,
    output logic                 smc_probe_valid,
    output logic [31:0]          smc_probe_addr,
    output logic [$clog2(NST)-1:0] smc_probe_idx,
    output uop_tag_t             smc_probe_macro,
    output logic                 smc_probe_last,
    input  logic                 smc_resp_valid = 1'b0,
    input  logic                 smc_resp_hit = 1'b0,
    input  logic [$clog2(NST)-1:0] smc_resp_idx = '0,
    input  uop_tag_t             smc_resp_macro = '0,
    input  logic                 smc_resp_last = 1'b0,
    output logic                 smc_block_pair,
    output logic                 smc_senior_wait,
    output logic                 smc_senior_hit,
    output sb_sab_t              sb_sab,
    output logic [2:0]           pmu_mob_events
);
    // Named x87 memory-load unpack modes carried in LB entries (`comp_fp_mode`).
    typedef enum logic [2:0] {
        FP_LD_NONE    = 3'd0,
        FP_LD_REAL32  = 3'd1,
        FP_LD_REAL64  = 3'd2,
        FP_LD_SINT16  = 3'd3,
        FP_LD_SEXPT16 = 3'd4,
        FP_LD_RAW32   = 3'd5,
        FP_LD_RAW64   = 3'd6,
        FP_LD_MANT64  = 3'd7
    } fp_ld_mode_e;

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
    logic unused_mob_inputs;
    assign unused_mob_inputs = d_resp_id_unused;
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
    logic [7:0] forwarded_have;
    logic [63:0] forwarded_data;
    logic [NST-1:0] forward_store_valid, forward_address_ready, forward_data_ready, forward_store_fence;
    z86_pkg::uop_tag_t forward_store_tag[NST];
    logic [31:0] forward_store_address[NST];
    logic [63:0] forward_store_data[NST];
    logic [1:0] forward_store_size[NST];
    logic [28:0] forward_store_next_qword[NST];
    logic [NST-1:0] forward_store_newer[NST];
    load_dispatch_t selected_load, load_candidates[NL], forwarding_load;
    logic direct_probe, direct_valid, direct_ready, direct_take;
    logic [7:0] direct_required_bytes;
    logic [3:0] direct_size_bytes;
    memory_request_t direct_request;
    logic lb_response_complete;
    logic [$clog2(NL)-1:0] lb_response_index, lb_publish_index;
    writeback_t lb_response_candidate;
    uop_tag_t lb_publish_tag;
    logic [NL-1:0] load_eligible, load_arriving;
    logic load_selected_valid, load_selected_live, load_selected_consume;
    logic load_selected_forward;
    logic [7:0] load_required_bytes;
    logic [$clog2(NL)-1:0] load_selected_index;
    // Same-cycle arrival check (independent of whatever memory_retry is
    // mid-retry on) plus an unregistered age-ordered pick over every already-
    // checked resident load. Chapter 7 §7.6.2 inlines the SAB check with the
    // load's own single AGU dispatch; P6 never arbitrates a shared checker
    // because it only ever has one load address per cycle to begin with.
    // These two additions let more than one load be "in the memory pipe"
    // at once instead of funneling every load through one held register.
    logic arrival_blocked, arrival_checked;
    logic [7:0] arrival_forwarded_have;
    logic [63:0] arrival_forwarded_data;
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
    // Stage 41 -> 42 1-entry registered direct bypass for DTLB-hit paged loads:
    // decouples DTLB from forwarding & d_valid while cutting paged load-to-use 10 -> 7 cycles.
    typedef struct packed {
        logic                  valid;
        logic [$clog2(NL)-1:0] index;
        uop_tag_t              tag;
        logic [31:0]           address;
        logic [28:0]           next_qword;
        logic [1:0]            size;
    } paged_direct_t;
    paged_direct_t paged_direct_q;
    logic [NL-1:0] arriving_slot_match;
    logic [$clog2(NL)-1:0] arriving_slot_index;
    logic paged_direct_live, fwd_select_paged, paged_fwd_active;
    logic io_launch, io_launch_ready, io_fragment_valid, io_drained, store_owner_found, std_store_found;
    logic [31:0] io_launch_data;
    memory_request_t io_fragment;
    logic [7:0] sb_forwarded_have;
    logic [63:0] sb_forwarded_data;
    logic [$clog2(NST)-1:0] sb_store_index;
    logic        smc_probe_valid_q, smc_probe_last_q, smc_probe2_valid_q;
    logic [31:0] smc_probe_addr_q, smc_probe2_addr_q;
    logic [$clog2(NST)-1:0] smc_probe_idx_q, smc_probe2_idx_q;
    uop_tag_t    smc_probe_macro_q, smc_probe2_macro_q;
    assign smc_probe_valid = smc_probe_valid_q;
    assign smc_probe_addr  = smc_probe_addr_q;
    assign smc_probe_idx   = smc_probe_idx_q;
    assign smc_probe_macro = smc_probe_macro_q;
    assign smc_probe_last  = smc_probe_last_q;

    assign forwarded_have = sb_forwarded_have;
    assign forwarded_data = sb_forwarded_data;

    logic memory_candidate_ready_no_direct;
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
        .request_valid  (d_valid),
        .request_ready  (d_ready),
        .request        (memory_request),
        .accepted       (memory_accepted),
        .response_valid (d_resp_valid),
        .response_ready (d_resp_ready),
        .outstanding    (memory_outstanding),
        .drained        (memory_drained)
    );
    logic held_memory_drained;
    assign held_memory_drained = !held_presented && memory_outstanding == 32'd0;
    assign d_addr = memory_request.address;
    // Tag senior stores with [31:30]=2'b01 + SB idx in [19:16], and loads with
    // [31:29]=3'b001 + LB idx in [19:16] (IO uses [31:16]=0, PMH uses [31]=1).
    assign d_id = (memory_request.owner == MEMORY_STORE) ?
        {2'b01, 10'd0, 4'(memory_request.index), memory_request.tag} :
        (memory_request.owner == MEMORY_LOAD) ?
        {2'b00, 1'b1, 9'd0, 4'(memory_request.index), memory_request.tag} :
        32'(memory_request.tag);
    assign d_data = memory_request.data;
    assign d_be = memory_request.be;
    assign d_write = memory_request.write;
    assign d_bypass = memory_request.bypass;
    assign d_io = memory_request.io;
    assign d_wide = memory_request.wide;
    assign d_alloc = memory_request.alloc_line;
    // Senior stores are non-speculative once captured into memory_access's registered
    // holder, so store_queue advances its issue cursor on holder capture (1 store/clk).
    // Because `direct_valid` already requires `!sb_fragment_valid`, `candidate_ready_no_direct`
    // is bit-for-bit identical whenever `sb_fragment_valid == 1` while severing `load_forwarding`
    // (`paged_direct_q -> sb_forwarded_have -> d_valid`) from `sb_accept` (Cone #5).
    assign sb_accept = reset_n && !init_valid && memory_candidate_ready_no_direct &&
                       sb_fragment_valid && !sb_fragment_discard;
    logic sb_sta_rot_busy;
    store_queue #(
        .STORES            (NST),
        .DATA_BYTES        (DCU_BYTES),
        .CACHEABLE_LIMIT   (CACHEABLE_LIMIT),
        .PIPELINE_STORES   (!SHARED_AGU),
        .USE_RAW_DATA_VALID(1'b1),
        .SINGLE_ROTATOR    (STORE_SINGLE_ROTATOR)
    ) store_queue (
        .clk,
        .reset_n             (reset_n && !init_valid),
        .clear               (rat_clear),
        .restart_identity    (rob_restart),
        .a20_enable,
        .protect_uma,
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
        .address_id          (sta_payload.op),
        .data_id             (std_payload.u.op),
        .address_size        (sta_payload.size),
        .address_fence       (sta_payload.op[4]),
        .address_cache_maint (sb_address_cache_maint),
        .address_canceled    (sta_payload.canceled),
        .address_alloc       (sb_address_alloc),
        .address_value       (sb_address_value),
        .address_next_qword  (sb_address_next_qword),
        .address_has_next_qword(1'b1),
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
        .accept_tag          (sb_fragment_tag),
        .accept_bytes        (SB_ACCEPT_BITS'($countones(sb_fragment_be))),
        .response_valid      (d_resp_valid),
        .response_tag        ({d_resp_id[31:20], d_resp_slot_rep[3], d_resp_id[15:0]}),
        .discard             (sb_discard),
        .output_complete     (sb_output_complete),
        .output_macro        (sb_output_macro),
        .entries             (sb_entries),
        .used                (sb_used),
        .senior_count        (sb_senior_used),
        .head                (sb_head),
        .issue_index         (sb_issue_index),
        .commit_store_id_next(commit_store_id_next),
        .commit_store_id_out (commit_store_id_out),
        .fragment_valid      (sb_fragment_valid),
        .fragment_discard    (sb_fragment_discard),
        .fragment_device     (sb_fragment_device),
        .fragment_wide       (sb_fragment_wide),
        .fragment_alloc      (sb_fragment_alloc),
        .fragment_tag        (sb_fragment_tag),
        .fragment_address    (sb_fragment_address),
        .fragment_data       (sb_fragment_data),
        .fragment_be         (sb_fragment_be),
        .dtlb_maint_valid    (dtlb_maint_valid),
        .dtlb_maint_all      (dtlb_maint_all),
        .dtlb_maint_linear   (dtlb_maint_linear),
        .smc_enable          (smc_enable),
        .smc_resp_valid      (smc_resp_valid),
        .smc_resp_hit        (smc_resp_hit),
        .smc_resp_idx        (smc_resp_idx),
        .smc_resp_macro      (smc_resp_macro),
        .smc_resp_last       (smc_resp_last),
        .smc_block_pair      (smc_block_pair),
        .smc_senior_wait     (smc_senior_wait),
        .smc_senior_hit      (smc_senior_hit),
        .sb_sab              (sb_sab),
        .sta_rot_busy        (sb_sta_rot_busy)
    );
    assign sb_senior_used_out   = sb_senior_used;
    assign dtlb_maint_valid_out = dtlb_maint_valid;
    logic [NL-1:0] lb_wait_complete_out;
    logic [$clog2(NL)-1:0] retry_next_index;
    logic [63:0] lb_comp_read_data, lb_retry_read_data;
    load_buffer #(
        .LOADS            (NL),
        .DATA_BYTES       (DCU_BYTES),
        .ZERO_LATENCY_RESP(0),
        .CACHEABLE_LIMIT  (CACHEABLE_LIMIT),
        .USE_INDEXED_RESP (1'b1),
        .USE_DATA_RAM     (NL > 4),
        .OMIT_RETRY_DATA  (OMIT_RETRY_DATA)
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
        .direct_address_value(memory_payload.address),
        .address_next_qword    (lb_address_next_qword),
        .address_has_next_qword(1'b1),
        .address_size    (lb_address_size),
        .address_device  (lb_address_device),
        .address_sign_extend(memory_payload.op inside {LD_SX8, LD_SX16, LD_FP_SINT16}),
        .address_fp_mode (memory_payload.op == LD_FP_REAL32  ? 3'd1 :
                          memory_payload.op == LD_FP_REAL64  ? 3'd2 :
                          memory_payload.op == LD_FP_SINT16  ? 3'd3 :
                          memory_payload.op == LD_FP_SEXPT16 ? 3'd4 :
                          memory_payload.op == LD_FP_RAW32   ? 3'd5 :
                          memory_payload.op == LD_FP_RAW64   ? 3'd6 :
                          memory_payload.op == LD_FP_MANT64  ? 3'd7 : 3'd0),
        .address_canceled(memory_payload.canceled),
        .address_set_cf  (memory_payload.op == MEM_ATOMIC && memory_payload.size == 2'd3),
        .address_counted (memory_payload.counted),
        .address_checked (arrival_checked),
        .address_data    ((memory_payload.canceled && !memory_payload.counted) ? memory_payload.data : arrival_forwarded_data),
        .address_have    (arrival_forwarded_have),
        .forward_valid   (lb_forward_valid),
        .forward_index   (lb_forward_index),
        .forward_tag     (lb_forward_tag),
        .forward_data    (forwarded_data),
        .forward_have    (forwarded_have),
        .forward_checked (!forwarding_blocked),
        .accept_valid    (d_ready && (held_presented ? (held_request.owner == MEMORY_LOAD) : direct_valid)),
        .accept_index    ($clog2(NL)'(memory_request.index)),
        .accept_tag      (memory_request.tag),
        .accept_address  (memory_request.address),
        .accept_wide     (memory_request.wide),
        .response_valid      (d_resp_valid),
        .response_tag        (d_resp_id),
        .response_slot_fast  (d_resp_slot_fast[$clog2(NL)-1:0]),
        .response_slot_rep   ({d_resp_slot_rep[2][$clog2(NL)-1:0],
                               d_resp_slot_rep[1][$clog2(NL)-1:0],
                               d_resp_slot_rep[0][$clog2(NL)-1:0]}),
        .response_data       (d_rdata[DCU_BYTES*8-1:0]),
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
        .retry_read_idx  (retry_next_index),
        .comp_read_data  (lb_comp_read_data),
        .retry_read_data (lb_retry_read_data),
        .entries         (lb_entries),
        .wait_complete_out(lb_wait_complete_out),
        .used            (lb_used),
        .head            (lb_head)
    );
    for (genvar row = 0; row < NL; row++) begin : load_select_inputs
        // Chapter 7 §7.6.2 / US5751983 Fig. 6: a new unpaged load may enter
        // dispatch while its address is written into the LB. Paged loads capture
        // their DTLB physical address into LB_READY in Stage 41 and forward/issue
        // in Stage 42 so DTLB sits strictly off the arrival-forwarding and d_valid cones.
        // Stage 41: locate LB_RESERVED slot for an arriving load strictly from registered FFs
        // (independent of DTLB, lb_address_valid, and Stage-93 rat_clear) so `memory_request.index`
        // into `load_buffer/shared_accept_match` stays completely off the rat_clear/DTLB cone.
        assign arriving_slot_match[row] = lb_entries[row].phase == LB_RESERVED &&
            lb_entries[row].tag == memory_payload.tag;
        assign load_arriving[row] = lb_address_valid && !memory_payload.needs_translation &&
            !memory_payload.device && !is_low_1mb_uc(memory_payload.address) &&
            !memory_payload.canceled && arriving_slot_match[row];
        // 40 retry candidates: registered LB rows only. The arrival above has
        // its own direct path and checker; the retry selector reads candidates
        // only for load_eligible rows, which are LB_READY, never the
        // LB_RESERVED row an arrival names. Muxing the AGU result in here was
        // dead for the selector yet carried lb_address_valid -- and behind it
        // the live ROB macro-fault scan -- into the age pick and the retry
        // holder's capture enable.
        assign load_candidates[row] = '{
                tag: lb_entries[row].tag,
                address: lb_entries[row].address,
                next_qword: lb_entries[row].next_qword,
                data: 64'd0,
                have: lb_entries[row].have,
                size: lb_entries[row].size,
                device: lb_entries[row].device,
                forward_checked: lb_entries[row].forward_checked
            };
    end
`ifndef SYNTHESIS
    // Simulation check: the invariant that makes the arrival branch dead for
    // retry selection. A row cannot be offered for retry while it arrives.
    always_ff @(posedge clk)
        if (reset_n)
            assert ((load_eligible & load_arriving) == '0)
                else $fatal(1, "Arriving load row offered to retry selection");
`endif
    // C7 §7.6.2 / US5751983 Fig. 6: share one store-to-load forwarding checker
    // between Stage-42 registered paged arrivals (`paged_direct_q`), retry loads,
    // and Stage-41 unpaged arrivals. Give transient VIPT `paged_direct_q` priority
    // over a blocked retry load so independent paged loads fly past a blocked STLF
    // load out-of-order, yielding to retry at least once every 4 clocks.
    logic retry_holds_forward, retry_needs_forward, fwd_select_retry, fwd_select_arrival, fwd_use_arrival;
    logic [1:0] retry_wait_q;
    logic       retry_yield;
    always_ff @(posedge clk) begin : retry_fwd_yield_cnt
        if (!reset_n || init_valid || rat_clear || !retry_holds_forward || !paged_direct_q.valid || retry_yield)
            retry_wait_q <= 2'd0;
        else
            retry_wait_q <= retry_wait_q + 2'd1;
    end
    assign retry_yield = (retry_wait_q == 2'd1);
    assign lb_used_out = lb_used;
    // Stage 41: compute unpaged direct-probe readiness without referencing `lb_address_valid`
    // (which carries Stage-41 DTLB `p0_ready`/`p0_has_pf`/`p0_attr_bad`, all trivially constant
    // when `!memory_payload.needs_translation`) or Stage-93 `rat_clear` (a speculative cacheable
    // read probe is side-effect-free and its response is cleanly dropped on `rat_clear`), keeping
    // both DTLB and `rat_clear` strictly off `direct_valid -> dcu / store_queue`.
    (* keep = "true" *) logic direct_probe_keep;
    assign direct_probe_keep = reset_n && !init_valid && memory_execute_raw &&
        !memory_fault && memory_payload.kind == U_LD &&
        !memory_payload.needs_translation && !memory_payload.device &&
        !is_low_1mb_uc(memory_payload.address) &&
        !memory_payload.canceled;
    assign direct_probe = direct_probe_keep;
    assign retry_holds_forward = load_selected_valid && !selected_load.forward_checked;
    assign retry_needs_forward = load_selected_live && !selected_load.forward_checked;
    assign paged_direct_live = paged_direct_q.valid &&
        lb_entries[paged_direct_q.index].phase == LB_READY &&
        lb_entries[paged_direct_q.index].tag == paged_direct_q.tag &&
        !lb_entries[paged_direct_q.index].forward_checked;
    // Stage 41/42: drive the shared forwarding input mux strictly from registered FFs
    // (`paged_direct_q.valid` unless `retry_holds_forward && retry_yield` > `retry_holds_forward` > arrival).
    // Split physical 4-LUT replicas across address/size, next_qword/tag, data/have, and direct_load_request
    // so a single LUT does not fan out to 235 loads across MOB, store_queue, and load_buffer.
    (* dont_touch = "true" *) logic fwd_sel_paged_addr, fwd_sel_arr_addr;
    (* dont_touch = "true" *) logic fwd_sel_paged_nqw,  fwd_sel_arr_nqw;
    (* dont_touch = "true" *) logic fwd_sel_paged_data, fwd_sel_arr_data;
    (* dont_touch = "true" *) logic fwd_sel_paged_dir;
    assign fwd_select_paged   = L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid && !(retry_holds_forward && retry_yield);
    assign fwd_select_retry   = retry_holds_forward && !fwd_select_paged;
    assign fwd_select_arrival = !fwd_select_paged && !fwd_select_retry;
    assign fwd_sel_paged_addr = L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid && !(retry_holds_forward && retry_yield);
    assign fwd_sel_arr_addr   = !(L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid) && !retry_holds_forward;
    assign fwd_sel_paged_nqw  = L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid && !(retry_holds_forward && retry_yield);
    assign fwd_sel_arr_nqw    = !(L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid) && !retry_holds_forward;
    assign fwd_sel_paged_data = L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid && !(retry_holds_forward && retry_yield);
    assign fwd_sel_arr_data   = !(L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid) && !retry_holds_forward;
    assign fwd_sel_paged_dir  = L1D_VIPT_FAST_HIT_EN && paged_direct_q.valid && !(retry_holds_forward && retry_yield);
    assign paged_fwd_active   = fwd_select_paged && paged_direct_live;
    assign fwd_use_arrival = direct_probe && (|arriving_slot_match) && fwd_select_arrival;
    assign arrival_blocked = !fwd_use_arrival || forwarding_blocked;
    assign arrival_forwarded_have = fwd_use_arrival ? sb_forwarded_have : 8'd0;
    assign arrival_forwarded_data = fwd_use_arrival ? sb_forwarded_data : 64'd0;
    assign arrival_checked = fwd_use_arrival && !forwarding_blocked;
    assign forwarding_load = selected_load;
    assign direct_take = direct_valid && direct_ready;

    // Stage 41: encode LB_RESERVED slot index for arriving loads purely from registered FFs.
    always_comb begin : encode_arriving_slot
        arriving_slot_index = '0;
        for (int row = 0; row < NL; row++)
            if (arriving_slot_match[row]) arriving_slot_index |= ($clog2(NL))'(row);
    end
    logic p0_resolved_dev;
    // Stage 41 VIPT speculative L1D set pre-read hint (US5721855 Fig. 29: parallel DTLB + L1D).
    // Driven purely from registered Stage-41/42 FFs (`!held_presented && !paged_direct_q.valid`
    // guarantees mutual exclusion with Stage-42 `d_valid`, keeping `retry_selection/load_forwarding`
    // off L1D BRAM `read_set` address pins).
    assign d_vipt_probe_valid = memory_payload_valid_raw && memory_payload.needs_translation &&
                                !memory_payload.canceled && !held_presented && !paged_direct_q.valid;
    assign d_vipt_probe_set   = memory_payload.address[11:5];
    assign d_req_lb_idx       = 4'(memory_request.index);
    // Stage 42 VIPT 1-cycle-early load-hit wakeup hint (pure registered FFs, off store-forwarding
    // and Stage-93 `rat_clear` cones; RS clears all rows/tokens directly on `rat_clear`).
    assign d_vipt_wake_hint   = fwd_select_paged &&
        (({1'b0, paged_direct_q.address[2:0]} + (4'd1 << paged_direct_q.size)) <= 4'd8);
    assign d_vipt_wake_addr   = paged_direct_q.address;
    assign d_vipt_wake_id     = {2'b00, 1'b1, 9'd0, 4'(paged_direct_q.index), paged_direct_q.tag};
    assign load_wake_valid    = reset_n && !init_valid && d_hit_wake_valid &&
        (d_hit_wake_vipt ? 1'b1 :
         (d_hit_wake_id[31:29] == 3'b001 &&
          lb_wait_complete_out[d_hit_wake_idx[LB_IDX_BITS-1:0]] &&
          lb_entries[d_hit_wake_idx[LB_IDX_BITS-1:0]].tag == d_hit_wake_id[15:0]));
    assign load_wake_tag      = d_hit_wake_id[15:0];

    // Stage 41 -> 42: register DTLB-hit non-device paged load for next-cycle direct bypass.
    always_ff @(posedge clk) begin : paged_direct_reg
        if (!L1D_VIPT_FAST_HIT_EN || !reset_n || init_valid || rat_clear) begin
            paged_direct_q <= '0;
        end else if (lb_address_valid && memory_payload.needs_translation &&
                     !p0_resolved_dev && !memory_payload.canceled && (|arriving_slot_match)) begin
            paged_direct_q.valid      <= 1'b1;
            paged_direct_q.index      <= arriving_slot_index;
            paged_direct_q.tag        <= lb_address_tag;
            paged_direct_q.address    <= lb_address_value;
            paged_direct_q.next_qword <= lb_address_next_qword;
            paged_direct_q.size       <= lb_address_size;
        end else begin
            paged_direct_q.valid <= 1'b0;
        end
    end
    logic [28:0]      shared_store_qword0[NST];
    logic [28:0]      shared_store_qword1[NST];
    logic [7:0][7:0]  shared_store_bank_byte[NST];
    logic [7:0]       shared_store_bank_valid[NST];
    store_forward_align #(
        .STORES         (NST),
        .PREALIGNED_DATA(1'b1)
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
    logic [63:0] fwd_in_data;
    logic [1:0]  fwd_in_size;
    logic [7:0]  fwd_in_have;
    // Stage 41/42: arbitrate the shared store-to-load forwarding checker (retry > paged_direct > unpaged arrival).
    always_comb begin : shared_forward_mux
        if (fwd_sel_arr_addr) begin
            fwd_in_address = memory_payload.address;
            fwd_in_size    = memory_payload.size;
        end else if (fwd_sel_paged_addr) begin
            fwd_in_address = paged_direct_q.address;
            fwd_in_size    = paged_direct_q.size;
        end else begin
            fwd_in_address = forwarding_load.address;
            fwd_in_size    = forwarding_load.size;
        end
        if (fwd_sel_arr_nqw) begin
            fwd_in_tag        = memory_payload.tag;
            fwd_in_next_qword = memory_payload.next_qword;
        end else if (fwd_sel_paged_nqw) begin
            fwd_in_tag        = paged_direct_q.tag;
            fwd_in_next_qword = paged_direct_q.next_qword;
        end else begin
            fwd_in_tag        = forwarding_load.tag;
            fwd_in_next_qword = forwarding_load.next_qword;
        end
        if (fwd_sel_arr_data || fwd_sel_paged_data || OMIT_RETRY_DATA) begin
            fwd_in_data = 64'd0;
            fwd_in_have = 8'd0;
        end else begin
            fwd_in_data = forwarding_load.data;
            fwd_in_have = forwarding_load.have;
        end
    end
`ifndef SYNTHESIS
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        assert (!fwd_use_arrival || fwd_select_arrival)
            else $fatal(1, "Shared forwarding arrival output used without arrival input selected");
        assert (!(retry_needs_forward && fwd_select_arrival))
            else $fatal(1, "Shared forwarding selected unpaged arrival while retry required forwarding");
        assert (!(fwd_select_paged && fwd_select_retry))
            else $fatal(1, "Shared forwarding selected both paged direct and retry");
    end
`endif
    // Stage 41/42: build direct single-DWORD/QWORD load request for unpaged or registered paged arrivals.
    always_comb begin : direct_load_request
        logic [31:0] direct_addr_raw, direct_phys;
        logic [1:0]  direct_sz;
        logic [7:0]  direct_have;
        logic        direct_use_wide, direct_src_ok;
        uop_tag_t    direct_tag_sel;
        logic [$clog2(NL)-1:0] direct_idx_sel;
        direct_idx_sel = '0;
        if (fwd_sel_paged_dir) begin
            direct_addr_raw = paged_direct_q.address;
            direct_sz       = paged_direct_q.size;
            direct_tag_sel  = paged_direct_q.tag;
            direct_idx_sel  = paged_direct_q.index;
            direct_src_ok   = paged_fwd_active && !forwarding_blocked;
            direct_have     = sb_forwarded_have;
        end else begin
            direct_addr_raw = memory_payload.address;
            direct_sz       = lb_address_size;
            direct_tag_sel  = lb_address_tag;
            direct_idx_sel  = arriving_slot_index;
            direct_src_ok   = direct_probe && (|arriving_slot_match) && !arrival_blocked;
            direct_have     = arrival_forwarded_have;
        end
        case (direct_sz)
            0: begin
                direct_required_bytes = 8'h01;
                direct_size_bytes = 4'd1;
            end
            1: begin
                direct_required_bytes = 8'h03;
                direct_size_bytes = 4'd2;
            end
            2: begin
                direct_required_bytes = 8'h0f;
                direct_size_bytes = 4'd4;
            end
            default: begin
                direct_required_bytes = 8'hff;
                direct_size_bytes = 4'd8;
            end
        endcase
        direct_phys = a20(direct_addr_raw, a20_enable);
        direct_use_wide = WIDE_DCU && l2_cacheable(direct_phys, CACHEABLE_LIMIT);
        direct_request = '0;
        direct_request.tag = direct_tag_sel;
        direct_request.address = direct_use_wide ?
            {direct_phys[31:3], 3'b000} : {direct_phys[31:2], 2'b00};
        direct_request.owner = MEMORY_LOAD;
        direct_request.wide = direct_use_wide;
        direct_request.index = direct_idx_sel;
        direct_request.be = direct_use_wide ?
            (direct_required_bytes << direct_addr_raw[2:0]) :
            {4'd0, direct_required_bytes[3:0] << direct_addr_raw[1:0]};
        direct_valid = direct_src_ok &&
            (direct_use_wide ?
                ({1'b0, direct_addr_raw[2:0]} + direct_size_bytes <= 4'd8) :
                ({2'b00, direct_addr_raw[1:0]} + direct_size_bytes <= 4'd4)) &&
            ((direct_have & direct_required_bytes) != direct_required_bytes) &&
            !sb_fragment_valid && io_drained;
    end
    memory_retry #(.USE_DATA_OVERRIDE(!OMIT_RETRY_DATA), .OMIT_DATA(OMIT_RETRY_DATA)) retry_selection (
        .clk,
        .reset_n,
        .clear         (init_valid || rat_clear),
        .eligible      (load_eligible),
        .head          (lb_head),
        .candidates    (load_candidates),
        .next_index_out(retry_next_index),
        .next_data_override(lb_retry_read_data),
        .valid         (load_selected_valid),
        .index         (load_selected_index),
        .payload       (selected_load),
        .consume       (load_selected_consume),
        .forward_valid (load_selected_forward),
        .forward_data  (forwarded_data),
        .forward_have  (forwarded_have)
    );
    assign load_selected_live = load_selected_valid && lb_entries[load_selected_index].phase != LB_FREE &&
        lb_entries[load_selected_index].tag == selected_load.tag && lb_entries[load_selected_index].phase == LB_READY;
    assign load_required_bytes = selected_load.size == 0 ? 8'h01 :
        selected_load.size == 1 ? 8'h03 :
        selected_load.size == 2 ? 8'h0f : 8'hff;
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
        assign forward_store_newer[row] = '0;
    end
    load_forward_prealigned #(
        .STORES      (NST),
        .USE_HEAD_AGE(1'b1)
    ) load_forwarding (
        .a20_enable,
        .protect_uma,
        .load_tag           (fwd_in_tag),
        .load_address       (fwd_in_address),
        .load_next_qword    (fwd_in_next_qword),
        .load_has_next_qword(1'b1),
        .load_data          (fwd_in_data),
        .load_size          (fwd_in_size),
        .load_have          (fwd_in_have),
        .store_valid        (forward_store_valid),
        .address_ready      (forward_address_ready),
        .data_ready         (forward_data_ready),
        .store_fence        (forward_store_fence),
        .store_tag          (forward_store_tag),
        .store_address      (forward_store_address),
        .store_next_qword   (forward_store_next_qword),
        .store_newer        (forward_store_newer),
        .store_head         (sb_head),
        .store_qword0       (shared_store_qword0),
        .store_qword1       (shared_store_qword1),
        .store_bank_byte    (shared_store_bank_byte),
        .store_bank_valid   (shared_store_bank_valid),
        .blocked            (forwarding_blocked),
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
        .wide_enable     (WIDE_DCU && !lb_entries[dispatch_index].device),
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
            logic     next_sf_valid;
            uop_tag_t next_sf_tag;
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
            for (int j = 0; j < NL; j++) begin
                logic older_rob_fault, older_mob_fault;
                older_rob_fault = rob_any_fault && (rob_oldest_fault_tag < lb_entries[j].tag);
                older_mob_fault = next_sf_valid && (next_sf_tag < lb_entries[j].tag);
                lb_is_oldest_q[j] <= oldest_valid && !older_rob_fault && !older_mob_fault &&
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
            !(paged_direct_q.valid && paged_direct_q.index == ($clog2(NL))'(j)) &&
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
        .response_valid(d_resp_valid),
        .response_tag(d_resp_id),
        .response_data(d_rdata[31:0]),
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
    assign paired_store_ready = sb_used != 0 && sb_senior_used == 0 &&
        sb_head_entry.valid && !sb_head_entry.senior &&
        sb_head_entry.dr && !sb_head_entry.ar &&
        held_memory_drained && !paged_direct_q.valid;
    assign paired_store_tag = sb_head_entry.tag;
    assign drained = sb_used == 0 && held_memory_drained && !memory_valid && !paged_direct_q.valid && io_drained && !load_selected_valid;
    assign restart_drained = sb_senior_used == 0 && held_memory_drained && !memory_valid && !paged_direct_q.valid && io_drained && !load_selected_valid;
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
    // 21L / 41: sidecar upper-bit merge metadata per LB slot for partial loads:
    //   - `lb_rrf_merge_*`: upper bytes match committed RRF `values_q[r]` (zero dependency).
    //   - `lb_inflight_merge_*`: old 32-bit dest forwarded via AGU (`memory_payload.data[31:0]`).
    logic [1:0]  lb_rrf_merge_mode_q[NL];
    logic [2:0]  lb_rrf_merge_gpr_q[NL];
    logic [1:0]  lb_inflight_merge_mode_q[NL];
    (* ram_style = "distributed" *) logic [31:0] lb_inflight_merge_data_mem[NL];
    logic [$clog2(NL)-1:0] lb_tail_idx, lb_arriving_idx;
    logic                  lb_arriving_hit;
    assign lb_tail_idx = mob_lb_add_wrap(lb_head, int'(lb_used));
    // 41: encode arriving LB_RESERVED slot index for in-flight partial-load merge capture.
    always_comb begin : lb_arriving_slot_enc
        lb_arriving_idx = '0;
        lb_arriving_hit = 1'b0;
        for (int i = 0; i < NL; i++) begin
            if (arriving_slot_match[i]) begin
                lb_arriving_idx = ($clog2(NL))'(i);
                lb_arriving_hit = 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin : lb_rrf_merge_capture
        if (!reset_n || init_valid || rat_clear) begin
            for (int i = 0; i < NL; i++) begin
                lb_rrf_merge_mode_q[i]      <= 2'd0;
                lb_rrf_merge_gpr_q[i]       <= 3'd0;
                lb_inflight_merge_mode_q[i] <= 2'd0;
            end
        end else begin
            if (lb_reserve && lb_reserve_ready) begin
`ifndef SYNTHESIS
                assert (lb_entries[lb_tail_idx].phase == LB_FREE)
                    else $fatal(1, "MOB lb_tail_idx=%0d pointed to non-free LB row", lb_tail_idx);
`endif
                lb_rrf_merge_mode_q[lb_tail_idx]      <= lb_reserve_rrf_merge_mode;
                lb_rrf_merge_gpr_q[lb_tail_idx]       <= lb_reserve_rrf_merge_gpr;
                lb_inflight_merge_mode_q[lb_tail_idx] <= 2'd0;
            end
            if (lb_address_valid && lb_arriving_hit) begin
                lb_inflight_merge_mode_q[lb_arriving_idx] <= memory_payload.merge_mode;
                if (memory_payload.merge_mode != 2'd0)
                    lb_inflight_merge_data_mem[lb_arriving_idx] <= memory_payload.data[31:0];
            end
        end
    end

    // 82/83: select completed load data, sign/zero-extend, and unpack FLD.REAL32/64 onto 86-bit WB.
    // Give transient `lb_response_complete` priority over resident `completion_lb` so
    // Cycle-2 `load_wake` consumers always see exact Cycle-3 data on `load_bypass_payload`.
    always_comb begin : completions
        logic [2:0] comp_fp_mode;
        fp_result_t fp_ld_r;
        load_request = lb_response_complete || completion_lb >= 0;
        load_candidate = lb_response_complete ? lb_response_candidate : writeback_t'('0);
        // Keep `load_candidate.tag` directly on registered `d_resp_id` when
        // `lb_response_complete` wins so RS early wakeup bypasses the 16-way LB tag CAM.
        load_candidate.tag = lb_response_candidate.tag;
        lb_publish_index = lb_response_index;
        lb_publish_tag = lb_response_candidate.tag;
        comp_fp_mode = lb_response_complete ? lb_entries[lb_response_index].fp_mode : 3'd0;
        fp_ld_r = '0;
        if (!lb_response_complete && completion_lb >= 0) begin
            load_candidate = writeback_t'('0);
            load_candidate.tag = lb_entries[completion_lb].tag;
            lb_publish_index = $clog2(NL)'(completion_lb);
            lb_publish_tag = lb_entries[completion_lb].tag;
            comp_fp_mode = lb_entries[completion_lb].fp_mode;
            case (lb_entries[completion_lb].size)
                0: load_candidate.data = {32'd0, {24{lb_entries[completion_lb].sign_extend && lb_comp_read_data[7]}}, lb_comp_read_data[7:0]};
                1: load_candidate.data = {32'd0, {16{lb_entries[completion_lb].sign_extend && lb_comp_read_data[15]}}, lb_comp_read_data[15:0]};
                2: load_candidate.data = {32'd0, lb_comp_read_data[31:0]};
                default: load_candidate.data = lb_comp_read_data;
            endcase
            if (lb_entries[completion_lb].clear_flags)
                load_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
            else if (lb_entries[completion_lb].cancel_cf)
                load_candidate.local_flags = '{value: 6'h01, valid: 6'h01};
            else if (lb_entries[completion_lb].size == 2'd3)
                load_candidate.local_flags = '{value: 6'h00, valid: 6'h01};
        end
        begin
            // Snapshot raw un-merged load data before integer partial-register RRF merge
            // so `fp_unpack_real32/64` stays strictly off the `rrf_working_gpr` cone.
            logic [63:0] raw_load_data;
            raw_load_data = load_candidate.data;
            if (load_request && load_candidate.fault == 8'd0 && comp_fp_mode == FP_LD_NONE) begin
                if (lb_inflight_merge_mode_q[lb_publish_index] != 2'd0) begin
                    logic [31:0] old_d;
                    old_d = lb_inflight_merge_data_mem[lb_publish_index];
                    case (lb_inflight_merge_mode_q[lb_publish_index])
                        2'd1: load_candidate.data[31:0] = {old_d[31:8], raw_load_data[7:0]};
                        2'd2: load_candidate.data[31:0] = {old_d[31:16], raw_load_data[7:0], old_d[7:0]};
                        2'd3: load_candidate.data[31:0] = {old_d[31:16], raw_load_data[15:0]};
                        default: ;
                    endcase
                end else begin
                    case (lb_rrf_merge_mode_q[lb_publish_index])
                        2'd1: load_candidate.data[31:8]  = rrf_working_gpr[lb_rrf_merge_gpr_q[lb_publish_index]][31:8];
                        2'd2: load_candidate.data[31:16] = rrf_working_gpr[lb_rrf_merge_gpr_q[lb_publish_index]][31:16];
                        default: ;
                    endcase
                end
            end
            // Fast 32-bit integer bypass directly from indexed `lb_response_candidate`
            // (pure FF `d_resp_id[19:16]`), completely off `lb_response_complete`,
            // `completion_lb`, `lb_publish_index`, and `fp_unpack_real32/64`.
            begin
                logic [LB_IDX_BITS-1:0] b_idx;
                logic [31:0] b_val, b_old;
                b_idx = d_resp_id[16 +: LB_IDX_BITS];
                b_val = lb_response_candidate.data[31:0];
                if (lb_inflight_merge_mode_q[b_idx] != 2'd0) begin
                    b_old = lb_inflight_merge_data_mem[b_idx];
                    case (lb_inflight_merge_mode_q[b_idx])
                        2'd1: b_val = {b_old[31:8], b_val[7:0]};
                        2'd2: b_val = {b_old[31:16], b_val[7:0], b_old[7:0]};
                        2'd3: b_val = {b_old[31:16], b_val[15:0]};
                        default: ;
                    endcase
                end else begin
                    case (lb_rrf_merge_mode_q[b_idx])
                        2'd1: b_val[31:8]  = rrf_working_gpr[lb_rrf_merge_gpr_q[b_idx]][31:8];
                        2'd2: b_val[31:16] = rrf_working_gpr[lb_rrf_merge_gpr_q[b_idx]][31:16];
                        default: ;
                    endcase
                end
                load_bypass_int_data = {32'd0, b_val};
            end
            if (load_request && comp_fp_mode != FP_LD_NONE) begin
                case (comp_fp_mode)
                    FP_LD_REAL32, FP_LD_REAL64: begin // FLD.REAL32 / FLD.REAL64 -> shared 86-bit unpacker
                        fp_ld_r = fp_unpack_real(raw_load_data, comp_fp_mode == FP_LD_REAL64, fp_fcw);
                        load_candidate.data        = fp_ld_r.data;
                        load_candidate.fp_hi       = fp_ld_r.fp_hi;
                        load_candidate.suppressed  = fp_ld_r.suppress;
                        load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                        load_candidate.flags[6:0]  = fp_ld_r.exc;
                        load_candidate.flags[15]   = |fp_ld_r.exc;
                    end
                    FP_LD_SINT16: begin // FLD.SINT16 -> sign-extended 32b integer in temp FP packet
                        load_candidate.data        = {32'd0, {16{raw_load_data[15]}}, raw_load_data[15:0]};
                        load_candidate.fp_hi       = '0;
                        load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                    end
                    FP_LD_SEXPT16: begin // FLD.SEXPT16 -> raw 16-bit sign/exp15 fragment (WUMERGE.SIGNEXP17 input)
                        load_candidate.data        = {48'd0, raw_load_data[15:0]};
                        load_candidate.fp_hi       = '0;
                        load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                    end
                    FP_LD_RAW32: begin // FLD.RAW32 -> 32-bit raw integer/FP view (fp_integer.c:102)
                        logic [31:0] r32;
                        r32 = raw_load_data[31:0];
                        load_candidate.data        = {32'd0, r32};
                        load_candidate.fp_hi       = '{sign: r32[31], exp17: {r32[30], 9'd0, r32[29:23]}, dtype: 4'd0};
                        load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                    end
                    FP_LD_RAW64: begin // FLD.RAW64 -> 64-bit raw integer/BCD view (E210, fp_integer.c:105-111)
                        logic [63:0] r64;
                        r64 = raw_load_data;
                        load_candidate.data        = r64;
                        load_candidate.fp_hi       = '{sign: r64[31], exp17: {r64[30], 9'd0, r64[29:23]}, dtype: {2'b00, r64[22:21]}};
                        load_candidate.local_flags = '{value: 6'd0, valid: 6'h3f};
                    end
                    FP_LD_MANT64: begin // FLD.MANT64 -> raw 64-bit significand fragment (WUMERGE.SIGNEXP17 input)
                        load_candidate.data        = raw_load_data;
                        load_candidate.fp_hi       = '0;
                    end
                    default: ;
                endcase
            end
        end
        load_bypass_valid     = load_request && load_candidate.fault == 8'd0;
        load_bypass_payload   = load_candidate;
        // Fast indexed DCU-response integer bypass is strictly valid only when
        // `lb_response_complete` wins (never when a store-forwarded load completes
        // via `completion_lb`, which carries its data on `load_candidate` instead).
        load_bypass_int_valid = lb_response_complete &&
            (lb_entries[d_resp_id[16 +: LB_IDX_BITS]].fp_mode == FP_LD_NONE);
        load_bypass_int_tag   = d_resp_id[15:0];
    end
`ifndef SYNTHESIS
    // 82/83 simulation check: fast indexed AGU load bypass strictly matches load_candidate.
    always_ff @(posedge clk) if (reset_n && !init_valid && load_bypass_int_valid) begin
        assert (load_bypass_valid && load_bypass_int_tag == load_candidate.tag &&
                load_bypass_int_data[31:0] == load_candidate.data[31:0])
            else $fatal(1, "MOB load_bypass_int (%h/%h) diverged from load_candidate (%h/%h)",
                        load_bypass_int_tag, load_bypass_int_data[31:0],
                        load_candidate.tag, load_candidate.data[31:0]);
    end
`endif
    // -------------------------------------------------------------------------
    // Stage 41/42: Dual-port DTLB lookup, split-page sequencing (E146), and PMH miss/fault handoff
    // -------------------------------------------------------------------------
    logic [1:0]  dtlb_resp_hit, dtlb_resp_miss, dtlb_resp_fault, dtlb_resp_pcd, dtlb_resp_pwt;
    logic [1:0]  dtlb_req_valid;
    logic [31:0] dtlb_resp_paddr[2], dtlb_req_linear[2];
    logic [15:0] dtlb_resp_pf_error[2];

    logic        p0_older_cache_maint, p0_is_write, p0_is_dirty, p0_check_mmio_disallow;
    logic        p0_has_pf, p0_has_replay, p0_attr_bad, p0_ready, p0_ready_raw;
    logic [3:0]  p0_extent;
    logic [31:0] p0_resolved_addr, p0_pf_cr2;
    logic [28:0] p0_resolved_next_qword;
    logic [15:0] p0_pf_err;

    logic        p1_older_cache_maint;
    logic        p1_has_pf, p1_has_replay, p1_attr_bad, p1_ready, p1_ready_raw, p1_resolved_dev;
    logic [3:0]  p1_extent;
    logic [31:0] p1_resolved_addr, p1_pf_cr2;
    logic [28:0] p1_resolved_next_qword;
    logic [15:0] p1_pf_err;

    wire shared_is_sta = SHARED_AGU && (memory_payload.kind == U_STA);

    // 41: compute per-port cache-maint serialization (parallel vector reduction,
    // avoiding a 12-LUT serial priority chain) and extent/write-role controls.
    always_comb begin : dtlb_port_controls
        logic [NST-1:0] p0_cm_vec, p1_cm_vec;
        logic           cm_live;
        p0_cm_vec = '0;
        p1_cm_vec = '0;
        for (int k = 0; k < NST; k++) begin
            cm_live = sb_entries[k].valid && !sb_entries[k].canceled && sb_entries[k].ar && sb_entries[k].cache_maint;
            p0_cm_vec[k] = cm_live && (sb_entries[k].senior || sb_entries[k].sta_tag < memory_payload.tag);
            if (!SHARED_AGU)
                p1_cm_vec[k] = cm_live && (sb_entries[k].senior || sb_entries[k].sta_tag < sta_payload.tag);
        end
        p0_older_cache_maint = |p0_cm_vec;
        p1_older_cache_maint = |p1_cm_vec;
        p0_extent = (memory_payload.kind == U_CHECK_ADDR) ?
            ((memory_payload.op inside {CHECK_CS_OFFSET, CHECK_WB_PROBE}) ? 4'd1 :
             (memory_payload.op inside {5'd4, 5'd6}) ? memory_payload.op[3:0] : (4'd1 << memory_payload.size)) :
            (4'd1 << memory_payload.size);
        p0_is_write = shared_is_sta ||
            (memory_payload.kind == U_LD && (memory_payload.op inside {LD_RMW, MEM_ATOMIC})) ||
            (memory_payload.kind == U_CHECK_ADDR && memory_payload.op == CHECK_WRITE_PROBE);
        p0_is_dirty = shared_is_sta || (memory_payload.kind == U_LD && memory_payload.op == MEM_ATOMIC);
        p0_check_mmio_disallow = ((memory_payload.kind == U_CHECK_ADDR) && (memory_payload.op != CHECK_WB_PROBE)) ||
            (memory_payload.kind == U_LD && (memory_payload.op inside {LD_RMW, LD_RAM_ONLY, MEM_ATOMIC}));
        p1_extent = 4'd1 << sta_payload.size;
    end

    dtlb #(
        .PORTS(SHARED_AGU ? 1 : 2)
    ) dtlb (
        .clk,
        .reset_n       (reset_n && !init_valid),
        .flush_all     (init_valid),
        .paging_enable,
        .cr0_wp,
        .cr4_pge,
        .a20_enable,
        .inv_all_valid (dtlb_maint_valid && dtlb_maint_all),
        .inv_page_valid(dtlb_maint_valid && !dtlb_maint_all),
        .inv_linear    (dtlb_maint_linear),
        .fill_valid    (dtlb_fill_valid),
        .fill_linear   (dtlb_fill_linear),
        .fill_pfn      (dtlb_fill_pfn),
        .fill_large    (dtlb_fill_large),
        .fill_u        (dtlb_fill_u),
        .fill_w        (dtlb_fill_w),
        .fill_d        (dtlb_fill_d),
        .fill_g        (dtlb_fill_g),
        .fill_pcd      (dtlb_fill_pcd),
        .fill_pwt      (dtlb_fill_pwt),
        .req_valid     (dtlb_req_valid),
        .req_linear    (dtlb_req_linear),
        .req_write     ({1'b1, p0_is_write}),
        .req_dirty     ({1'b1, p0_is_dirty}),
        .req_user      ({sta_payload.user_mode, memory_payload.user_mode}),
        .resp_hit      (dtlb_resp_hit),
        .resp_miss     (dtlb_resp_miss),
        .resp_fault    (dtlb_resp_fault),
        .resp_paddr    (dtlb_resp_paddr),
        .resp_pf_error (dtlb_resp_pf_error),
        .resp_pcd      (dtlb_resp_pcd),
        .resp_pwt      (dtlb_resp_pwt),
        .resp_dirty    ()
    );

    // 41: raw (no rat_clear) non-segment memory execute qualifier for read-only DTLB,
    // status_request, and AGU memory_consume (RS/ROB/AGU/LB all clear synchronously on rat_clear;
    // side-effecting io_launch and pmh_req_valid stay strictly gated by memory_execute / !rat_clear).
    wire memory_execute_raw_mob = memory_execute_raw &&
        (!is_agu_segment_op(memory_payload.kind, memory_payload.op) || memory_fault);

    mob_xlate_port #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .LOW_1MB_UC_MASK   (LOW_1MB_UC_MASK),
        .IS_STA_PORT       (1'b0)
    ) u_xlate_p0 (
        .clk, .reset_n, .init_valid, .rat_clear, .dtlb_maint_valid,
        .protect_uma, .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
        .execute_valid       (shared_is_sta ? sta_execute                    : memory_execute),
        .execute_valid_raw   (shared_is_sta ? sta_payload_valid_raw          : memory_execute_raw_mob),
        .exec_fault          (shared_is_sta ? sta_fault                      : memory_fault),
        .exec_fault_raw      (memory_payload.fault != 0),
        .canceled            (memory_payload.canceled),
        .needs_translation   (memory_payload.needs_translation),
        .older_cache_maint   (p0_older_cache_maint),
        .consume             (shared_is_sta ? (sta_consume || !sta_valid)    : (memory_consume || !memory_valid)),
        .req_tag             (memory_payload.tag),
        .req_address         (memory_payload.address),
        .req_next_qword      (memory_payload.next_qword),
        .req_device          (memory_payload.device),
        .req_user_mode       (memory_payload.user_mode),
        .req_extent          (p0_extent),
        .req_is_write        (p0_is_write),
        .req_is_dirty        (p0_is_dirty),
        .check_mmio_disallow (p0_check_mmio_disallow),
        .nonspec             (shared_is_sta ? d1_nonspec                     : d0_nonspec),
        .dtlb_req_valid      (dtlb_req_valid[0]),
        .dtlb_req_linear     (dtlb_req_linear[0]),
        .dtlb_resp_hit       (dtlb_resp_hit[0]),
        .dtlb_resp_miss      (dtlb_resp_miss[0]),
        .dtlb_resp_fault     (dtlb_resp_fault[0]),
        .dtlb_resp_paddr     (dtlb_resp_paddr[0]),
        .dtlb_resp_pf_error  (dtlb_resp_pf_error[0]),
        .dtlb_resp_pcd       (dtlb_resp_pcd[0]),
        .pmh_req_valid       (pmh_d0_req_valid),
        .pmh_req_linear      (pmh_d0_req_linear),
        .pmh_req_write       (pmh_d0_req_write),
        .pmh_req_dirty       (pmh_d0_req_dirty),
        .pmh_req_user        (pmh_d0_req_user),
        .pmh_req_nonspec     (pmh_d0_req_nonspec),
        .pmh_req_abort       (pmh_d0_req_abort),
        .pmh_resp_valid      (pmh_d0_resp_valid),
        .pmh_resp_fault      (pmh_d0_resp_fault),
        .pmh_resp_pf_error   (pmh_d0_resp_pf_error),
        .pmh_spec_defer      (pmh_d0_spec_defer),
        .ready               (p0_ready),
        .ready_raw           (p0_ready_raw),
        .has_pf              (p0_has_pf),
        .has_replay          (p0_has_replay),
        .attr_bad            (p0_attr_bad),
        .pf_err              (p0_pf_err),
        .pf_cr2              (p0_pf_cr2),
        .resolved_addr       (p0_resolved_addr),
        .resolved_next_qword (p0_resolved_next_qword),
        .resolved_dev        (p0_resolved_dev)
    );

    if (!SHARED_AGU) begin : gen_xlate_p1
        mob_xlate_port #(
            .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
            .LOW_1MB_UC_MASK   (LOW_1MB_UC_MASK),
            .IS_STA_PORT       (1'b1)
        ) u_xlate_p1 (
            .clk, .reset_n, .init_valid, .rat_clear, .dtlb_maint_valid,
            .protect_uma, .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
            .execute_valid       (sta_execute),
            .execute_valid_raw   (sta_payload_valid_raw),
            .exec_fault          (sta_fault),
            .exec_fault_raw      (sta_payload.fault != 0),
            .canceled            (sta_payload.canceled),
            .needs_translation   (sta_payload.needs_translation),
            .older_cache_maint   (p1_older_cache_maint),
            .consume             (sta_consume || !sta_valid),
            .req_tag             (sta_payload.tag),
            .req_address         (sta_payload.address),
            .req_next_qword      (sta_payload.next_qword),
            .req_device          (sta_payload.device),
            .req_user_mode       (sta_payload.user_mode),
            .req_extent          (p1_extent),
            .req_is_write        (1'b1),
            .req_is_dirty        (1'b1),
            .check_mmio_disallow (1'b0),
            .nonspec             (d1_nonspec),
            .dtlb_req_valid      (dtlb_req_valid[1]),
            .dtlb_req_linear     (dtlb_req_linear[1]),
            .dtlb_resp_hit       (dtlb_resp_hit[1]),
            .dtlb_resp_miss      (dtlb_resp_miss[1]),
            .dtlb_resp_fault     (dtlb_resp_fault[1]),
            .dtlb_resp_paddr     (dtlb_resp_paddr[1]),
            .dtlb_resp_pf_error  (dtlb_resp_pf_error[1]),
            .dtlb_resp_pcd       (dtlb_resp_pcd[1]),
            .pmh_req_valid       (pmh_d1_req_valid),
            .pmh_req_linear      (pmh_d1_req_linear),
            .pmh_req_write       (pmh_d1_req_write),
            .pmh_req_dirty       (pmh_d1_req_dirty),
            .pmh_req_user        (pmh_d1_req_user),
            .pmh_req_nonspec     (pmh_d1_req_nonspec),
            .pmh_req_abort       (pmh_d1_req_abort),
            .pmh_resp_valid      (pmh_d1_resp_valid),
            .pmh_resp_fault      (pmh_d1_resp_fault),
            .pmh_resp_pf_error   (pmh_d1_resp_pf_error),
            .pmh_spec_defer      (pmh_d1_spec_defer),
            .ready               (p1_ready),
            .ready_raw           (p1_ready_raw),
            .has_pf              (p1_has_pf),
            .has_replay          (p1_has_replay),
            .attr_bad            (p1_attr_bad),
            .pf_err              (p1_pf_err),
            .pf_cr2              (p1_pf_cr2),
            .resolved_addr       (p1_resolved_addr),
            .resolved_next_qword (p1_resolved_next_qword),
            .resolved_dev        (p1_resolved_dev)
        );
    end else begin : gen_shared_xlate_p1
        logic unused_shared_agu_p1;
        assign unused_shared_agu_p1 = ^{
            p1_older_cache_maint,
            dtlb_resp_hit[1], dtlb_resp_miss[1], dtlb_resp_fault[1],
            dtlb_resp_paddr[1], dtlb_resp_pf_error[1], dtlb_resp_pcd[1], dtlb_resp_pwt[1],
            pmh_d1_resp_valid, pmh_d1_resp_fault, pmh_d1_resp_pf_error, pmh_d1_spec_defer
        };
        assign dtlb_req_valid[1]      = 1'b0;
        assign dtlb_req_linear[1]     = 32'd0;
        assign pmh_d1_req_valid       = 1'b0;
        assign pmh_d1_req_linear      = 32'd0;
        assign pmh_d1_req_write       = 1'b0;
        assign pmh_d1_req_dirty       = 1'b0;
        assign pmh_d1_req_user        = 1'b0;
        assign pmh_d1_req_nonspec     = 1'b0;
        assign pmh_d1_req_abort       = 1'b1;
        assign p1_ready               = p0_ready;
        assign p1_ready_raw           = p0_ready_raw;
        assign p1_has_pf              = p0_has_pf;
        assign p1_has_replay          = p0_has_replay;
        assign p1_attr_bad            = p0_attr_bad;
        assign p1_pf_err              = p0_pf_err;
        assign p1_pf_cr2              = p0_pf_cr2;
        assign p1_resolved_addr       = p0_resolved_addr;
        assign p1_resolved_next_qword = p0_resolved_next_qword;
        assign p1_resolved_dev        = p0_resolved_dev;
    end

    // 41/83: format CHECK/fault status writeback onto WB_MEMORY; STA (P3)
    // completes through its dedicated status-only ROB port (US5721855 Fig. 17b).
    always_comb begin : status_completion
        logic p0_fault_any;
        p0_fault_any = memory_fault || p0_has_pf || p0_has_replay || p0_attr_bad;

        sta_status_request  = sta_execute && p1_ready && !smc_probe2_valid_q;
        sta_status_tag      = sta_payload.tag;
        sta_status_fault    = sta_fault ? sta_payload.fault :
            p1_has_pf ? FAULT_PF : p1_has_replay ? FAULT_REPLAY : p1_attr_bad ? FAULT_UNSUPPORTED : FAULT_NONE;
        sta_fault_error_out = sta_fault ? sta_fault_error : (p1_has_pf ? p1_pf_err : 16'd0);
        sta_fault_cr2_out   = p1_has_pf ? p1_pf_cr2 : 32'd0;

        status_request = memory_execute_raw_mob && p0_ready &&
            (p0_fault_any || memory_payload.kind inside {U_STA, U_CHECK_ADDR});
        status_candidate = '0;
        status_candidate.tag = memory_payload.tag;
        if (memory_payload.kind == U_CHECK_ADDR &&
            memory_payload.op == CHECK_WB_PROBE &&
            (memory_fault || p0_has_pf)) begin
            // Fast-string CHECK_MEM_WB probe: divert any limit/#PF fault to the
            // scalar REP loop (FAULT_ASSIST) so loads/stores fault in exact IA-32
            // order with W=1 on store #PF and element-accurate ESI/EDI/ECX state.
            status_candidate.fault = FAULT_ASSIST;
        end else if (memory_fault) begin
            status_candidate.fault = memory_payload.fault;
            status_candidate.data  = {48'd0, memory_fault_error};
        end else if (p0_has_pf) begin
            status_candidate.fault = FAULT_PF;
            status_candidate.data  = {p0_pf_cr2, 16'd0, p0_pf_err};
        end else if (p0_has_replay) begin
            status_candidate.fault = FAULT_REPLAY;
        end else if (p0_attr_bad) begin
            status_candidate.fault = FAULT_UNSUPPORTED;
        end else if (memory_payload.kind == U_CHECK_ADDR &&
                     memory_payload.op == CHECK_WB_PROBE &&
                     memory_payload.needs_translation &&
                     (!WB_CACHEABLE || !l2_cacheable(p0_resolved_addr, CACHEABLE_LIMIT) ||
                      p0_resolved_dev || dtlb_resp_pcd[0] || dtlb_resp_pwt[0] ||
                      (protect_uma && p0_resolved_addr[31:18] == 14'h0003))) begin
            // 619 E269: paged CHECK_MEM_WB diverts to 2C5D scalar assist on PCD/PWT/MMIO/non-WB pages.
            status_candidate.fault = FAULT_ASSIST;
        end else if (memory_payload.kind == U_CHECK_ADDR) begin
            status_candidate.data   = {32'd0, memory_payload.address};
            status_candidate.device = p0_resolved_dev;
        end
    end
    // Fig. 7.14 port 4 / §7.6.3: STD writes the SDB directly. Integer and raw non-rounding
    // FSTDs complete in 0 cycles; rounding IEEE binary32/64 stores (`FP_STD_REAL32/64[_RAW]`)
    // split across one registered pipeline stage (`fp_std_pipe_q`) sharing a single `fp_round_sig`
    // to break the 38-level RS P4 -> fp_pack_real_store -> store_queue timing cone.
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
    logic         std_is_fp_real, std_is_fp_real_raw, std_fp_pipe_hit, std_ready_now, std_ready_raw;
    logic [63:0]  std_packed_data;

    assign std_is_fp_real_raw = std_valid && std_payload.u.op[4] &&
        (std_payload.u.mask[2:0] inside {FP_STD_REAL32, FP_STD_REAL64, FP_STD_REAL32_RAW, FP_STD_REAL64_RAW});
    assign std_is_fp_real  = std_execute && std_payload.u.op[4] &&
        (std_payload.u.mask[2:0] inside {FP_STD_REAL32, FP_STD_REAL64, FP_STD_REAL32_RAW, FP_STD_REAL64_RAW});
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
        is_raw = std_payload.u.mask[2:0] inside {FP_STD_REAL32_RAW, FP_STD_REAL64_RAW};
        is_f64 = std_payload.u.mask[2:0] inside {FP_STD_REAL64, FP_STD_REAL64_RAW};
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
        if (!reset_n || init_valid || rat_clear) begin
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
            case (std_payload.u.mask[2:0])
                FP_STD_REAL32, FP_STD_REAL64: begin // 6B3 FSTD.REAL32 / 433 FSTD.REAL64 (Stage 41b)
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
                FP_STD_REAL32_RAW, FP_STD_REAL64_RAW: begin // 6B2 / 432 raw IEEE store (Stage 41b)
                    std_packed_data = fp_std_pipe_q.is_f64 ?
                        {fp_std_pipe_q.sign, e11, q64[62:11]} :
                        {32'd0, fp_std_pipe_q.sign, e8, q64[62:40]};
                end
                FP_STD_DSZ: begin // 533 / 633 / 733 raw integer / FPROM.04F low 16/32/64 bits
                    std_packed_data = std_payload.a;
                end
                FP_STD_SEXPT16: begin // 5B3 FSTD.SEXPT16 -> {sign, exp15}
                    std_packed_data = {48'd0, fp_pack_sexpt16(std_payload.a_fp)};
                end
                FP_STD_MANT64: begin // 7B3 FSTD.MANT64 -> M68[66:3] (ext80 mantissa & FCVT.FIX int)
                    std_packed_data = {std_payload.a_fp.dtype[2:0], std_payload.a[63:3]};
                end
                default: std_packed_data = std_payload.a;
            endcase
        end
    end
    assign lb_address_valid = reset_n && !init_valid && memory_execute && p0_ready &&
        !memory_fault && !p0_has_pf && !p0_has_replay && !p0_attr_bad && memory_payload.kind == U_LD;
    assign lb_address_tag = memory_payload.tag;
    assign lb_address_value = p0_resolved_addr;
    assign lb_address_next_qword = p0_resolved_next_qword;
    assign lb_address_size = memory_payload.size;
    assign lb_address_device = p0_resolved_dev;
    // 41/42: coordinate SB/IO/STD handoffs and store-buffer matching.
    always_comb begin : memory_handoffs
        int store_index;
        logic io_blocked;
        store_index = -1;
        for (int x = NST - 1; x >= 0; x--) begin
            if (sb_entries[x].valid && !sb_entries[x].senior &&
                sb_entries[x].macrotag == sta_payload.macrotag &&
                sb_entries[x].store_id[3:0] == sta_payload.op[3:0]) store_index = x;
        end
        store_owner_found = store_index >= 0;
        sb_store_index = store_index >= 0 ? ($clog2(NST))'(store_index) : '0;
        std_store_found = 0;
        for (int x = 0; x < NST; x++)
            if (sb_entries[x].valid && !sb_entries[x].senior &&
                sb_entries[x].macrotag == std_payload.macrotag &&
                sb_entries[x].store_id[3:0] == std_payload.u.op[3:0]) std_store_found = 1;
        // `direct_valid` requires `memory_payload.kind == U_LD`, so it is identically
        // zero whenever `memory_payload.kind == U_IO`; keep `arrival_forwarding` out
        // of the `memory_consume -> address_ready -> RS token_index` cone.
        io_blocked = (memory_payload.op inside {IO_WRITE_PAIRED, IO_READ_PAIRED}) ?
            !(paired_store_ready && paired_store_tag + uop_tag_t'(1) == memory_payload.tag &&
              sb_head_entry.macrotag == memory_payload.macrotag) :
            older_store(memory_payload.tag, sb_entries);
        io_launch = 0;
        io_launch_data = memory_payload.op == IO_WRITE_PAIRED ?
            sb_head_entry.data[31:0] : memory_payload.data[31:0];
        memory_consume = memory_payload_valid_raw && !memory_live;
        sta_consume = sta_valid && !sta_live;
        sb_data_valid = 0;
        sb_address_valid = 0;
        sb_data_valid_raw = reset_n && !init_valid && std_ready_raw && std_status_grant;
        sb_address_valid_raw = reset_n && !init_valid && sta_payload_valid_raw && p1_ready_raw &&
            sta_status_grant && !smc_probe2_valid_q &&
            (sta_payload.fault == 0) && !p1_has_pf && !p1_has_replay && !p1_attr_bad &&
            (sta_payload.kind == U_STA);
        sb_address_alloc = sta_payload.alloc_line && !p1_resolved_dev &&
            !(sta_payload.needs_translation && (SHARED_AGU ? dtlb_resp_pwt[0] : dtlb_resp_pwt[1]));
        sb_address_cache_maint = sta_payload.cache_maint;
        sb_data_macro = std_payload.macrotag;
        sb_address_macro = sta_payload.macrotag;
        sb_data_value = std_packed_data;
        sb_address_value = p1_resolved_addr;
        sb_address_next_qword = p1_resolved_next_qword;
        sb_address_device = p1_resolved_dev;
        std_consume = std_valid && !std_live;
        if (reset_n && !init_valid && std_ready_now && std_status_grant) begin
            std_consume = 1;
            sb_data_valid = 1;
        end
        if (reset_n && !init_valid && sta_execute && p1_ready && sta_status_grant && !smc_probe2_valid_q) begin
            sta_consume = 1;
            if (!sta_fault && !p1_has_pf && !p1_has_replay && !p1_attr_bad)
                sb_address_valid = sta_payload.kind == U_STA;
        end
        if (reset_n && !init_valid && memory_execute_raw_mob && p0_ready) begin
            if (status_request && status_grant) begin
                memory_consume = 1;
            end else if (!memory_fault && !p0_has_pf && !p0_has_replay && !p0_attr_bad) begin
                if (memory_payload.kind == U_LD) begin
                    memory_consume = 1;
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

    // Simulation-only SB and scalar I/O ownership checks.
    always_ff @(posedge clk) if (reset_n && !init_valid) begin
        if (io_launch)
            assert (serial_active && rob_oldest_macro_tag == memory_payload.macrotag)
            else $fatal(1, "Scalar IO lacks nonspeculative permission");
        if (sb_address_valid)
            assert (store_owner_found) else $fatal(1, "Missing reserved SB");
        if (sb_data_valid)
            assert (std_store_found) else $fatal(1, "Missing reserved SB");
    end
    // Stage 41/42: forwarding is local work independent of transport arbitration.
    // Form the 131-bit `memory_candidate` mux unconditionally from registered SB/IO/LB
    // payloads so `memory_candidate_ready` (`fo=3`) never fans out across 131 data bits.
    always_comb begin : request_arbitration
        logic candidate_want;
        lb_publish_valid = load_grant;
        lb_forward_valid = 0;
        lb_forward_index = fwd_select_paged ? paged_direct_q.index : load_selected_index;
        lb_forward_tag   = fwd_select_paged ? paged_direct_q.tag   : selected_load.tag;
        load_selected_forward = 0;
        load_selected_consume = load_selected_valid && !load_selected_live;
        memory_candidate = '0;
        memory_candidate_valid = 0;
        candidate_want = 1'b0;
        sb_discard = 0;
        if (sb_fragment_valid) begin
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
            candidate_want = !sb_fragment_discard;
        end else if (io_fragment_valid && !held_presented) begin
            memory_candidate = io_fragment;
            candidate_want = 1'b1;
        end else if (dispatch_valid && fragment_needed) begin
            // dispatch_eligible already excludes a row with a live
            // d_valid request outstanding for it (load_eligibility).
            memory_candidate.address = load_fragment_address;
            memory_candidate.be = 8'(load_fragment_be);
            memory_candidate.tag = lb_entries[dispatch_index].tag;
            memory_candidate.owner = MEMORY_LOAD;
            memory_candidate.index = ($clog2(NL))'(dispatch_index);
            memory_candidate.bypass = lb_entries[dispatch_index].device;
            memory_candidate.wide = load_fragment_wide;
            candidate_want = 1'b1;
        end
        if (reset_n && !init_valid) begin
            if (paged_fwd_active) begin
                lb_forward_valid = 1;
            end else if (fwd_select_retry && load_selected_live && !selected_load.forward_checked) begin
                lb_forward_valid = 1;
                load_selected_forward = !forwarding_blocked &&
                    (forwarded_have & load_required_bytes) != load_required_bytes;
                load_selected_consume = !load_selected_forward;
            end
            if (memory_candidate_ready) begin
                if (sb_fragment_valid && sb_fragment_discard)
                    sb_discard = 1'b1;
                else
                    memory_candidate_valid = candidate_want;
            end
        end
    end

    // Non-pipelined PMU event taps (registered on entry inside perf.sv):
    // [0]=LD_BLOCKS (load blocked on store forwarding), [1]=SB_DRAINS, [2]=MISALIGN_MEM_REF.
    assign pmu_mob_events = {
        (lb_address_valid && (({1'b0, memory_payload.address[2:0]} + p0_extent) > 4'd8)) ||
            (sb_address_valid && (({1'b0, sta_payload.address[2:0]} + p1_extent) > 4'd8)),
        (sb_senior_used_out != '0) && !io_drained,
        (fwd_use_arrival && forwarding_blocked) ||
            (paged_fwd_active && forwarding_blocked) ||
            (load_selected_live && !selected_load.forward_checked && forwarding_blocked)
    };
endmodule
