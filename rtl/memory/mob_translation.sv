// MOB DTLB & Split-Page Translation Cluster: US5721855 Fig. 1 / Fig. 29 DTLB
// and dual-port PMH miss/fault handoff. Wraps `dtlb` plus Port-0 (load/check)
// and Port-1 (STA) `mob_xlate_port` instances (collapsing to 1 port when
// `SHARED_AGU = 1`).
module mob_translation
    import z86_pkg::*;
    import z86_memory_pkg::*;
#(
    parameter bit          ENABLE_DEVICE_MMIO = 0,
    parameter logic [15:0] LOW_1MB_UC_MASK    = 16'h0c00
) (
    input  logic              clk,
    input  logic              reset_n,
    input  logic              init_valid,
    input  logic              rat_clear,
    input  logic              a20_enable,
    input  logic              protect_uma,
    input  logic              paging_enable,
    input  logic              cr0_wp,
    input  logic              cr4_pge,
    input  logic              device_mmio_enable,
    input  logic [31:0]       device_mmio_base,
    input  logic [31:0]       device_mmio_mask,
    input  logic              d0_nonspec,
    input  logic              d1_nonspec,
    input  logic              dtlb_maint_valid,
    input  logic              dtlb_maint_all,
    input  logic [31:0]       dtlb_maint_linear,
    input  logic              sb_any_cm_senior,
    input  logic              sb_any_cm_spec,
    input  uop_tag_t          sb_oldest_cm_tag,
    input  store_entry_t      sb_entries[NST],
    // Port 0 (load / check / shared STA) inputs
    input  logic              memory_valid,
    input  logic              memory_execute,
    input  logic              memory_execute_raw_mob,
    input  logic              memory_fault,
    input  memory_execution_t memory_payload,
    input  logic              memory_consume,
    // Port 1 (STA) inputs
    input  logic              sta_valid,
    input  logic              sta_payload_valid_raw,
    input  logic              sta_execute,
    input  logic              sta_fault,
    input  memory_execution_t sta_payload,
    input  logic              sta_consume,
    // PMH port 0 / port 1 & DTLB refill channels
    output pmh_req_t          pmh_d0_req,
    input  pmh_resp_t         pmh_d0_resp,
    output pmh_req_t          pmh_d1_req,
    input  pmh_resp_t         pmh_d1_resp,
    input  tlb_fill_t         dtlb_fill,
    // Resolved Port 0 & Port 1 outputs
    output xlate_res_t        p0_res,
    output xlate_res_t        p1_res
);
    logic [1:0]  dtlb_resp_hit, dtlb_resp_miss, dtlb_resp_pcd, dtlb_resp_pwt;
    logic [1:0]  dtlb_req_valid;
    logic [31:0] dtlb_resp_paddr[2], dtlb_req_linear[2];

    logic        p0_older_cache_maint, p0_is_write, p0_is_dirty, p0_check_mmio_disallow;
    logic        p1_older_cache_maint;
    logic [3:0]  p0_extent, p1_extent;
    xlate_res_t  p0_port_res, p1_port_res;
    wire         shared_is_sta = SHARED_AGU && (memory_payload.kind == U_STA);

    // Stage 41: compute per-port cache-maint serialization from registered SB summary
    // (2x 16-bit comparators instead of 24x) and extent/write-role controls.
    always_comb begin : dtlb_port_controls
        p0_older_cache_maint = sb_any_cm_senior || (sb_any_cm_spec && (sb_oldest_cm_tag < memory_payload.tag));
        p1_older_cache_maint = !SHARED_AGU &&
            (sb_any_cm_senior || (sb_any_cm_spec && (sb_oldest_cm_tag < sta_payload.tag)));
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
        .fill_valid    (dtlb_fill.valid),
        .fill_linear   (dtlb_fill.linear),
        .fill_pfn      (dtlb_fill.pfn),
        .fill_large    (dtlb_fill.large_page),
        .fill_u        (dtlb_fill.u),
        .fill_w        (dtlb_fill.w),
        .fill_d        (dtlb_fill.d),
        .fill_g        (dtlb_fill.g),
        .fill_pcd      (dtlb_fill.pcd),
        .fill_pwt      (dtlb_fill.pwt),
        .req_valid     (dtlb_req_valid),
        .req_linear    (dtlb_req_linear),
        .req_write     ({1'b1, p0_is_write}),
        .req_dirty     ({1'b1, p0_is_dirty}),
        .req_user      ({sta_payload.user_mode, memory_payload.user_mode}),
        .resp_hit      (dtlb_resp_hit),
        .resp_miss     (dtlb_resp_miss),
        .resp_paddr    (dtlb_resp_paddr),
        .resp_pcd      (dtlb_resp_pcd),
        .resp_pwt      (dtlb_resp_pwt)
    );

    mob_xlate_port #(
        .ENABLE_DEVICE_MMIO(ENABLE_DEVICE_MMIO),
        .LOW_1MB_UC_MASK   (LOW_1MB_UC_MASK),
        .IS_STA_PORT       (1'b0)
    ) u_xlate_p0 (
        .clk, .reset_n, .init_valid, .rat_clear, .dtlb_maint_valid,
        .protect_uma, .device_mmio_enable, .device_mmio_base, .device_mmio_mask,
        .execute_valid       (shared_is_sta ? sta_execute                 : memory_execute),
        .execute_valid_raw   (shared_is_sta ? sta_payload_valid_raw       : memory_execute_raw_mob),
        .exec_fault          (shared_is_sta ? sta_fault                   : memory_fault),
        .exec_fault_raw      (memory_payload.fault != 0),
        .canceled            (memory_payload.canceled),
        .needs_translation   (memory_payload.needs_translation),
        .older_cache_maint   (p0_older_cache_maint),
        .consume             (shared_is_sta ? (sta_consume || !sta_valid) : (memory_consume || !memory_valid)),
        .req_tag             (memory_payload.tag),
        .req_address         (memory_payload.address),
        .req_next_qword      (memory_payload.next_qword),
        .req_device          (memory_payload.device),
        .req_user_mode       (memory_payload.user_mode),
        .req_extent          (p0_extent),
        .req_is_write        (p0_is_write),
        .req_is_dirty        (p0_is_dirty),
        .check_mmio_disallow (p0_check_mmio_disallow),
        .nonspec             (shared_is_sta ? d1_nonspec                  : d0_nonspec),
        .dtlb_req_valid      (dtlb_req_valid[0]),
        .dtlb_req_linear     (dtlb_req_linear[0]),
        .dtlb_resp_hit       (dtlb_resp_hit[0]),
        .dtlb_resp_miss      (dtlb_resp_miss[0]),
        .dtlb_resp_paddr     (dtlb_resp_paddr[0]),
        .dtlb_resp_pcd       (dtlb_resp_pcd[0]),
        .pmh_req             (pmh_d0_req),
        .pmh_resp            (pmh_d0_resp),
        .res                 (p0_port_res)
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
            .dtlb_resp_paddr     (dtlb_resp_paddr[1]),
            .dtlb_resp_pcd       (dtlb_resp_pcd[1]),
            .pmh_req             (pmh_d1_req),
            .pmh_resp            (pmh_d1_resp),
            .res                 (p1_port_res)
        );
    end else begin : gen_shared_xlate_p1
        logic unused_shared_agu_p1;
        assign unused_shared_agu_p1 = ^{
            p1_older_cache_maint, p1_extent,
            dtlb_resp_hit[1], dtlb_resp_miss[1],
            dtlb_resp_paddr[1], dtlb_resp_pcd[1], dtlb_resp_pwt[1],
            pmh_d1_resp
        };
        assign dtlb_req_valid[1]  = 1'b0;
        assign dtlb_req_linear[1] = 32'd0;
        assign pmh_d1_req         = '{cancel: 1'b1, default: '0};
        assign p1_port_res        = p0_port_res;
    end

    // Stage 41: attach DTLB PCD/PWT bits to resolved translation bundles.
    always_comb begin : pack_xlate_res
        p0_res          = p0_port_res;
        p0_res.dtlb_pcd = dtlb_resp_pcd[0];
        p0_res.dtlb_pwt = dtlb_resp_pwt[0];
        p1_res          = p1_port_res;
        p1_res.extent   = p1_extent;
        p1_res.dtlb_pcd = SHARED_AGU ? dtlb_resp_pcd[0] : dtlb_resp_pcd[1];
        p1_res.dtlb_pwt = SHARED_AGU ? dtlb_resp_pwt[0] : dtlb_resp_pwt[1];
    end
`ifndef SYNTHESIS
    // Stage 41 simulation check: registered SB cache-maint summary matches full 12-row scan.
    always_ff @(posedge clk) if (reset_n && !init_valid && !rat_clear) begin
        logic [NST-1:0] ref_p0_cm, ref_p1_cm;
        ref_p0_cm = '0;
        ref_p1_cm = '0;
        for (int k = 0; k < NST; k++) begin
            logic cm_live;
            cm_live = sb_entries[k].valid && !sb_entries[k].canceled && sb_entries[k].ar && sb_entries[k].cache_maint;
            ref_p0_cm[k] = cm_live && (sb_entries[k].senior || sb_entries[k].sta_tag < memory_payload.tag);
            if (!SHARED_AGU)
                ref_p1_cm[k] = cm_live && (sb_entries[k].senior || sb_entries[k].sta_tag < sta_payload.tag);
        end
        assert (p0_older_cache_maint == (|ref_p0_cm))
            else $fatal(1, "mob_translation p0_older_cache_maint summary diverged");
        if (!SHARED_AGU)
            assert (p1_older_cache_maint == (|ref_p1_cm))
                else $fatal(1, "mob_translation p1_older_cache_maint summary diverged");
    end
`endif
endmodule
