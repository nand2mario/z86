// Data Translation Lookaside Buffer: US5721855 Fig. 1 (MOB 142 / DCU 148) and
// Fig. 29 (DTLB 2910 alongside VIPT DCU tag lookup); US5564111 Figs. 2–5
// (non-blocking TLB and precise page-fault tagging); Shen & Lipasti §7.6.2 /
// Fig. 7.18; Pentium Pro Family Developer's Manual Vol. 3 §§3.6–3.7, 11.9.
//
// Organization:
// - 64-entry, 4-way set-associative 4 KiB bank (16 sets indexed by linear[15:12],
//   16-bit tag linear[31:16] in distributed LUTRAM, valid/global bits in FFs).
// - 8-entry, fully associative 4 MiB PSE bank (10-bit tag linear[31:22] in FFs).
// - Dual combinational lookup ports serving Stage 41/42 load/check/store-address
//   translation and two-page split checks without serializing non-paged paths.
// - E132/E144 maintenance semantics: full flush (`inv_all_valid`) preserves
//   global (`G=1`) entries iff live `cr4_pge` is set; single-page `INVLPG`
//   (`inv_page_valid`) invalidates matching 4 KiB and 4 MiB entries regardless
//   of `G`. Fills update matching resident entries in place before victim pick.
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
    output logic [1:0]  resp_fault,
    output logic [31:0] resp_paddr[2],
    output logic [15:0] resp_pf_error[2],
    output logic [1:0]  resp_pcd,
    output logic [1:0]  resp_pwt,
    output logic [1:0]  resp_dirty
);
    localparam int SETS_4K  = 16;
    localparam int WAYS_4K  = TLB_WAYS;
    localparam int SLOTS_4M = TLB_4M_SLOTS;
    localparam int WAY_BITS = (WAYS_4K > 1) ? $clog2(WAYS_4K) : 1;
    localparam int PSE_BITS = (SLOTS_4M > 1) ? $clog2(SLOTS_4M) : 1;

    typedef struct packed {
        logic [15:0] tag;
        logic [19:0] pfn;
        logic        u;
        logic        w;
        logic        d;
        logic        pcd;
        logic        pwt;
    } dtlb_4k_payload_t;

    typedef struct packed {
        logic        valid;
        logic        g;
        logic [9:0]  vpn;
        logic [9:0]  pfn22;
        logic        u;
        logic        w;
        logic        d;
        logic        pcd;
        logic        pwt;
    } dtlb_4m_entry_t;

    localparam int PAYLOAD_4K_BITS = $bits(dtlb_4k_payload_t);

    logic [SETS_4K-1:0]  valid_4k_q[WAYS_4K];
    logic [SETS_4K-1:0]  global_4k_q[WAYS_4K];
    logic [WAY_BITS-1:0] rr_4k_q[SETS_4K];

    // 4 MiB PSE fully associative array.
    dtlb_4m_entry_t      pse_q[SLOTS_4M];
    logic [PSE_BITS-1:0] rr_4m_q;

    // Maintenance/fill shared set read for in-place update and INVLPG tag compare.
    logic [3:0]          maint_set;
    dtlb_4k_payload_t    maint_way[WAYS_4K];
    dtlb_4k_payload_t    port_way[2][WAYS_4K];

    assign maint_set = fill_valid ? fill_linear[15:12] : inv_linear[15:12];

    // Non-pipelined TLBfill/maintenance control: select 4K/4M target way (in-place match first,
    // then invalid slot, else round-robin victim) and compute INVLPG way matches.
    logic [WAYS_4K-1:0]  fill_4k_match, inv_4k_match;
    logic [WAY_BITS-1:0] fill_4k_way;
    logic                fill_4k_inplace;
    logic [SLOTS_4M-1:0] fill_4m_match, inv_4m_match;
    logic [PSE_BITS-1:0] fill_4m_slot;
    logic                fill_4m_inplace;

    if (PORTS < 2) begin : gen_unused_port1
        logic unused_port1;
        assign unused_port1 = ^{req_valid[1], req_linear[1], req_write[1], req_dirty[1], req_user[1]};
    end

    // 41/42: per-way distributed LUTRAM payload banks (WAYS_4K = 2 or 4).
    for (genvar w = 0; w < WAYS_4K; w++) begin : gen_way_ram
        (* ram_style = "distributed" *) logic [PAYLOAD_4K_BITS-1:0] ram [0:SETS_4K-1];
        assign maint_way[w]   = dtlb_4k_payload_t'(ram[maint_set]);
        assign port_way[0][w] = dtlb_4k_payload_t'(ram[req_linear[0][15:12]]);
        if (PORTS >= 2) begin : gen_port1_rd
            assign port_way[1][w] = dtlb_4k_payload_t'(ram[req_linear[1][15:12]]);
        end else begin : gen_no_port1_rd
            assign port_way[1][w] = '0;
        end
        // Non-pipelined state update: synchronous LUTRAM payload write on 4 KiB PMH fill.
        always_ff @(posedge clk) begin : write_way_ram
            if (fill_valid && !fill_large && fill_4k_way == WAY_BITS'(w)) begin
                dtlb_4k_payload_t wr_entry;
                wr_entry.tag = fill_linear[31:16];
                wr_entry.pfn = fill_pfn;
                wr_entry.u   = fill_u;
                wr_entry.w   = fill_w;
                wr_entry.d   = fill_d;
                wr_entry.pcd = fill_pcd;
                wr_entry.pwt = fill_pwt;
                ram[fill_linear[15:12]] <= wr_entry;
            end
        end
    end

    always_comb begin
        logic found_inv_4k, found_inv_4m;
        fill_4k_match = '0;
        inv_4k_match = '0;
        for (int w = 0; w < WAYS_4K; w++) begin
            if (valid_4k_q[w][fill_linear[15:12]] && maint_way[w].tag == fill_linear[31:16])
                fill_4k_match[w] = 1'b1;
            if (valid_4k_q[w][inv_linear[15:12]] && maint_way[w].tag == inv_linear[31:16])
                inv_4k_match[w] = 1'b1;
        end
        fill_4k_inplace = |fill_4k_match;
        fill_4k_way = rr_4k_q[fill_linear[15:12]];
        found_inv_4k = 1'b0;
        if (fill_4k_inplace) begin
            for (int w = 0; w < WAYS_4K; w++)
                if (fill_4k_match[w]) fill_4k_way = WAY_BITS'(w);
        end else begin
            for (int w = 0; w < WAYS_4K; w++) begin
                if (!found_inv_4k && !valid_4k_q[w][fill_linear[15:12]]) begin
                    fill_4k_way = WAY_BITS'(w);
                    found_inv_4k = 1'b1;
                end
            end
        end

        fill_4m_match = '0;
        inv_4m_match = '0;
        for (int s = 0; s < SLOTS_4M; s++) begin
            if (pse_q[s].valid && pse_q[s].vpn == fill_linear[31:22])
                fill_4m_match[s] = 1'b1;
            if (pse_q[s].valid && pse_q[s].vpn == inv_linear[31:22])
                inv_4m_match[s] = 1'b1;
        end
        fill_4m_inplace = |fill_4m_match;
        fill_4m_slot = rr_4m_q;
        found_inv_4m = 1'b0;
        if (fill_4m_inplace) begin
            for (int s = 0; s < SLOTS_4M; s++)
                if (fill_4m_match[s]) fill_4m_slot = PSE_BITS'(s);
        end else begin
            for (int s = 0; s < SLOTS_4M; s++) begin
                if (!found_inv_4m && !pse_q[s].valid) begin
                    fill_4m_slot = PSE_BITS'(s);
                    found_inv_4m = 1'b1;
                end
            end
        end
    end

    // Non-pipelined state update: valid/global FF arrays, 4 MiB PSE slots and replacement pointers.
    always_ff @(posedge clk) begin
        if (!reset_n || flush_all) begin
            for (int w = 0; w < WAYS_4K; w++) begin
                valid_4k_q[w]  <= '0;
                global_4k_q[w] <= '0;
            end
            for (int s = 0; s < SETS_4K; s++)
                rr_4k_q[s] <= '0;
            for (int s = 0; s < SLOTS_4M; s++)
                pse_q[s] <= '0;
            rr_4m_q <= '0;
        end else if (inv_all_valid) begin
            for (int w = 0; w < WAYS_4K; w++) begin
                if (cr4_pge)
                    valid_4k_q[w] <= valid_4k_q[w] & global_4k_q[w];
                else
                    valid_4k_q[w] <= '0;
            end
            for (int s = 0; s < SLOTS_4M; s++) begin
                if (!(cr4_pge && pse_q[s].g))
                    pse_q[s].valid <= 1'b0;
            end
        end else if (inv_page_valid) begin
            for (int w = 0; w < WAYS_4K; w++) begin
                if (inv_4k_match[w])
                    valid_4k_q[w][inv_linear[15:12]] <= 1'b0;
            end
            for (int s = 0; s < SLOTS_4M; s++) begin
                if (inv_4m_match[s])
                    pse_q[s].valid <= 1'b0;
            end
        end else if (fill_valid) begin
            if (fill_large) begin
                pse_q[fill_4m_slot].valid <= 1'b1;
                pse_q[fill_4m_slot].g     <= fill_g;
                pse_q[fill_4m_slot].vpn   <= fill_linear[31:22];
                pse_q[fill_4m_slot].pfn22 <= fill_pfn[19:10];
                pse_q[fill_4m_slot].u     <= fill_u;
                pse_q[fill_4m_slot].w     <= fill_w;
                pse_q[fill_4m_slot].d     <= fill_d;
                pse_q[fill_4m_slot].pcd   <= fill_pcd;
                pse_q[fill_4m_slot].pwt   <= fill_pwt;
                if (!fill_4m_inplace)
                    rr_4m_q <= fill_4m_slot + PSE_BITS'(1);
            end else begin
                valid_4k_q[fill_4k_way][fill_linear[15:12]]  <= 1'b1;
                global_4k_q[fill_4k_way][fill_linear[15:12]] <= fill_g;
                if (!fill_4k_inplace)
                    rr_4k_q[fill_linear[15:12]] <= fill_4k_way + WAY_BITS'(1);
            end
        end
    end

    // 41/42: parallel per-way/per-slot tag compare + U/S/W/WP/dirty check and flat OR
    // payload select (in-place fill guarantees unique ways within 4K and within 4M banks).
    always_comb begin
        resp_hit      = '0;
        resp_miss     = '0;
        resp_fault    = '0;
        resp_paddr    = '{default: 32'd0};
        resp_pf_error = '{default: 16'd0};
        resp_pcd      = '0;
        resp_pwt      = '0;
        resp_dirty    = '0;
        for (int p = 0; p < PORTS; p++) begin
            logic                hit_4k, hit_4m, entry_found, perm_fail, dirty_miss;
            logic [WAYS_4K-1:0]  w_hit, w_perm_fail, w_dirty_miss;
            logic [SLOTS_4M-1:0] s_hit, s_perm_fail, s_dirty_miss;
            logic [19:0]         pfn_4k, pfn_4m, entry_pfn;
            logic                d_4k, pcd_4k, pwt_4k;
            logic                d_4m, pcd_4m, pwt_4m;
            logic                entry_d, entry_pcd, entry_pwt;
            logic [3:0]          rset;

            rset   = req_linear[p][15:12];
            pfn_4k = 20'd0;
            d_4k   = 1'b0;
            pcd_4k = 1'b0;
            pwt_4k = 1'b0;
            for (int w = 0; w < WAYS_4K; w++) begin
                w_hit[w]        = valid_4k_q[w][rset] && (port_way[p][w].tag == req_linear[p][31:16]);
                w_perm_fail[w]  = (req_user[p] && !port_way[p][w].u) ||
                                  (req_write[p] && !port_way[p][w].w && (req_user[p] || cr0_wp));
                w_dirty_miss[w] = req_write[p] && req_dirty[p] && !port_way[p][w].d;
                if (w_hit[w]) begin
                    pfn_4k |= port_way[p][w].pfn;
                    d_4k   |= port_way[p][w].d;
                    pcd_4k |= port_way[p][w].pcd;
                    pwt_4k |= port_way[p][w].pwt;
                end
            end
            hit_4k = |w_hit;

            pfn_4m = 20'd0;
            d_4m   = 1'b0;
            pcd_4m = 1'b0;
            pwt_4m = 1'b0;
            for (int s = 0; s < SLOTS_4M; s++) begin
                s_hit[s]        = pse_q[s].valid && (pse_q[s].vpn == req_linear[p][31:22]);
                s_perm_fail[s]  = (req_user[p] && !pse_q[s].u) ||
                                  (req_write[p] && !pse_q[s].w && (req_user[p] || cr0_wp));
                s_dirty_miss[s] = req_write[p] && req_dirty[p] && !pse_q[s].d;
                if (s_hit[s]) begin
                    pfn_4m |= {pse_q[s].pfn22, req_linear[p][21:12]};
                    d_4m   |= pse_q[s].d;
                    pcd_4m |= pse_q[s].pcd;
                    pwt_4m |= pse_q[s].pwt;
                end
            end
            hit_4m = |s_hit;

            entry_found = hit_4k || hit_4m;
            entry_pfn   = hit_4m ? pfn_4m : hit_4k ? pfn_4k : req_linear[p][31:12];
            entry_d     = hit_4m ? d_4m   : hit_4k ? d_4k   : 1'b1;
            entry_pcd   = hit_4m ? pcd_4m : hit_4k ? pcd_4k : 1'b0;
            entry_pwt   = hit_4m ? pwt_4m : hit_4k ? pwt_4k : 1'b0;
            perm_fail   = hit_4m ? |(s_hit & s_perm_fail)  : |(w_hit & w_perm_fail);
            dirty_miss  = hit_4m ? |(s_hit & s_dirty_miss) : |(w_hit & w_dirty_miss);

            // Decouple physical address data path from `req_valid` / permission / dirty checks so
            // Stage-41 `arrival_forwarding` starts directly from registered AGU linear addresses.
            resp_hit[p]      = 1'b0;
            resp_miss[p]     = 1'b0;
            resp_fault[p]    = 1'b0;
            resp_paddr[p]    = paging_enable ? a20({entry_pfn, req_linear[p][11:0]}, a20_enable) :
                                               a20(req_linear[p], a20_enable);
            resp_pf_error[p] = 16'd0;
            resp_pcd[p]      = paging_enable ? entry_pcd : 1'b0;
            resp_pwt[p]      = paging_enable ? entry_pwt : 1'b0;
            resp_dirty[p]    = 1'b1;

            if (req_valid[p]) begin
                if (!paging_enable) begin
                    resp_hit[p] = 1'b1;
                end else if (entry_found) begin
                    resp_dirty[p] = entry_d;
                    if (perm_fail || dirty_miss) begin
                        // IA-32 Vol. 3A §4.10.4.3 / P6: re-walk via PMH on cached permission
                        // mismatch (W=0 on write or U=0 on user) so OS PTE upgrades without
                        // INVLPG (e.g. Linux ptep_set_access_flags / COW reuse) refill in place,
                        // while genuine protection violations fault in PMH without A/D writes.
                        resp_miss[p] = 1'b1;
                    end else begin
                        resp_hit[p] = 1'b1;
                    end
                end else begin
                    resp_miss[p]  = 1'b1;
                    resp_dirty[p] = 1'b0;
                end
            end
        end
    end
endmodule
