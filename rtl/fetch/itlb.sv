// Instruction Translation Lookaside Buffer: US5721855 Fig. 4 ITLB 445;
// US5564111; Shen & Lipasti §7.3.1 / Figs. 7.4, 7.6; E132, E141, E144, E145.
//
// Thin Stage-12 permission/maintenance wrapper over shared `tlb_array #(.PORTS(1))`.
// IA-32 Vol. 3A §4.10.4.3 / P6: cached U=0 mismatch forces PMH re-walk.
module itlb
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,
    input  logic        flush_all = 1'b0,

    // Live paging controls.
    input  logic        paging_enable = 1'b0,
    input  logic        user_mode = 1'b0,
    input  logic        cr4_pge = 1'b0,

    // Native CREG.154 + SIGEVENT(#204) maintenance port.
    input  logic        inv_valid = 1'b0,
    input  logic [3:0]  inv_cmd = 4'd0,

    // PMH refill port.
    input  logic        fill_valid = 1'b0,
    input  logic [31:0] fill_linear = 32'd0,
    input  logic [19:0] fill_pfn = 20'd0,
    input  logic        fill_large = 1'b0,
    input  logic        fill_u = 1'b0,
    input  logic        fill_g = 1'b0,
    input  logic        fill_pcd = 1'b0,
    input  logic        fill_pwt = 1'b0,

    // Stage-12 lookup port.
    input  logic [31:0] linear,
    output logic [31:0] physical,
    output logic        hit,
    output logic        miss,
    output logic        pcd,
    output logic        pwt
);
    logic [31:0] arr_linear[1];
    logic [0:0]  arr_found, arr_u, arr_w_unused, arr_d_unused, arr_pcd, arr_pwt;
    logic [19:0] arr_pfn[1];
    assign arr_linear[0] = linear;

    tlb_array #(
        .PORTS        (1),
        .USE_INV_PAGE (1'b0),
        .HAS_WD       (1'b0)
    ) u_array (
        .clk,
        .reset_n,
        .flush_all,
        .cr4_pge,
        .inv_all_valid  (inv_valid && (inv_cmd == 4'd8)),
        .inv_page_valid (1'b0),
        .inv_linear     (32'd0),
        .inv_idx3_valid (inv_valid && !inv_cmd[3]),
        .inv_idx3       (inv_cmd[2:0]),
        .fill_valid,
        .fill_linear,
        .fill_pfn,
        .fill_large,
        .fill_u,
        .fill_w         (1'b0),
        .fill_d         (1'b0),
        .fill_g,
        .fill_pcd,
        .fill_pwt,
        .req_linear     (arr_linear),
        .resp_found     (arr_found),
        .resp_pfn       (arr_pfn),
        .resp_u         (arr_u),
        .resp_w         (arr_w_unused),
        .resp_d         (arr_d_unused),
        .resp_pcd       (arr_pcd),
        .resp_pwt       (arr_pwt)
    );

    // 12: apply U/S permission check and select translated PFN/PCD/PWT when paging is enabled.
    always_comb begin : check_itlb_perms
        logic perm_fail;
        perm_fail = user_mode && !arr_u[0];
        physical  = paging_enable ? {arr_pfn[0], linear[11:0]} : linear;
        hit       = !paging_enable || (arr_found[0] && !perm_fail);
        miss      = !hit;
        pcd       = paging_enable ? arr_pcd[0] : 1'b0;
        pwt       = paging_enable ? arr_pwt[0] : 1'b0;
    end
endmodule
