// Data Translation Lookaside Buffer: US5721855 Fig. 1 (MOB 142 / DCU 148) and
// Fig. 29 (DTLB 2910 alongside VIPT DCU tag lookup); US5564111 Figs. 2–5;
// Shen & Lipasti §7.6.2 / Fig. 7.18; PPro Developer's Manual Vol. 3 §§3.6–3.7, 11.9.
//
// Thin permission/A20 wrapper over shared `tlb_array #(.PORTS(PORTS))`.
// IA-32 Vol. 3A §4.10.4.3 / P6: cached permission or dirty mismatch forces a PMH
// re-walk so OS PTE upgrades without INVLPG refill in place.
module dtlb
    import z86_pkg::*;
#(
    parameter int PORTS = 2
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        flush_all,

    // Live paging controls.
    input  logic        paging_enable,
    input  logic        cr0_wp,
    input  logic        cr4_pge,
    input  logic        a20_enable,

    // Maintenance requests (E132 DTLB_INVALIDATE_ALL / E144 DTLB_INVALIDATE_PAGE).
    input  logic        inv_all_valid,
    input  logic        inv_page_valid,
    input  logic [31:0] inv_linear,

    // PMH refill port.
    input  logic        fill_valid,
    input  logic [31:0] fill_linear,
    input  logic [19:0] fill_pfn,
    input  logic        fill_large,
    input  logic        fill_u,
    input  logic        fill_w,
    input  logic        fill_d,
    input  logic        fill_g,
    input  logic        fill_pcd,
    input  logic        fill_pwt,

    // Dual Stage-41/42 lookup ports (0: load/check/primary, 1: STA/split-second).
    input  logic [1:0]  req_valid,
    input  logic [31:0] req_linear[2],
    input  logic [1:0]  req_write,
    input  logic [1:0]  req_dirty,
    input  logic [1:0]  req_user,

    output logic [1:0]  resp_hit,
    output logic [1:0]  resp_miss,
    output logic [31:0] resp_paddr[2],
    output logic [1:0]  resp_pcd,
    output logic [1:0]  resp_pwt
);
    logic [31:0]      arr_linear[PORTS];
    logic [PORTS-1:0] arr_found, arr_u, arr_w, arr_d, arr_pcd, arr_pwt;
    logic [19:0]      arr_pfn[PORTS];

    for (genvar p = 0; p < PORTS; p++) begin : map_in
        assign arr_linear[p] = req_linear[p];
    end
    if (PORTS < 2) begin : gen_unused_port1
        logic unused_port1;
        assign unused_port1 = ^{req_valid[1], req_linear[1], req_write[1], req_dirty[1], req_user[1]};
    end

    tlb_array #(
        .PORTS        (PORTS),
        .USE_INV_PAGE (1'b1)
    ) u_array (
        .clk,
        .reset_n,
        .flush_all,
        .cr4_pge,
        .inv_all_valid,
        .inv_page_valid,
        .inv_linear,
        .inv_idx3_valid (1'b0),
        .inv_idx3       (3'd0),
        .fill_valid,
        .fill_linear,
        .fill_pfn,
        .fill_large,
        .fill_u,
        .fill_w,
        .fill_d,
        .fill_g,
        .fill_pcd,
        .fill_pwt,
        .req_linear     (arr_linear),
        .resp_found     (arr_found),
        .resp_pfn       (arr_pfn),
        .resp_u         (arr_u),
        .resp_w         (arr_w),
        .resp_d         (arr_d),
        .resp_pcd       (arr_pcd),
        .resp_pwt       (arr_pwt)
    );

    // 41/42: apply U/S, R/W + CR0.WP, Dirty checks and A20 masking per active port.
    always_comb begin : check_dtlb_perms
        resp_hit   = '0;
        resp_miss  = '0;
        resp_paddr = '{default: 32'd0};
        resp_pcd   = '0;
        resp_pwt   = '0;
        for (int p = 0; p < PORTS; p++) begin
            logic perm_fail, dirty_miss;
            perm_fail  = (req_user[p] && !arr_u[p]) ||
                         (req_write[p] && !arr_w[p] && (req_user[p] || cr0_wp));
            dirty_miss = req_write[p] && req_dirty[p] && !arr_d[p];

            resp_paddr[p] = paging_enable ? a20({arr_pfn[p], req_linear[p][11:0]}, a20_enable) :
                                            a20(req_linear[p], a20_enable);
            resp_pcd[p]   = paging_enable ? arr_pcd[p] : 1'b0;
            resp_pwt[p]   = paging_enable ? arr_pwt[p] : 1'b0;

            if (req_valid[p]) begin
                if (!paging_enable || (arr_found[p] && !perm_fail && !dirty_miss))
                    resp_hit[p] = 1'b1;
                else
                    resp_miss[p] = 1'b1;
            end
        end
    end
endmodule
