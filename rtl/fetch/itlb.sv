// Instruction Translation Lookaside Buffer: US5721855 Fig. 4 ITLB 445;
// US5564111 (non-blocking TLB and precise fault tagging); Shen & Lipasti
// §7.3.1 / Figs. 7.4, 7.6; Pentium Pro Family Developer's Manual Vol. 3
// §§3.6–3.7, 11.9; E132, E141, E144, E145.
//
// Organization:
// - 32-entry, 4-way set-associative 4 KiB bank (8 sets indexed by linear[14:12],
//   matching native 619 CREG.154[2:0] index-class invalidation in E144).
// - 4-entry, fully associative 4 MiB PSE bank (10-bit tag linear[31:22]).
// - Combinational Stage-12 translation for ISB/VIPT L1I tag comparison.
// - Maintenance protocol (`inv_valid` pulsed by SIGEVENT #204 after CREG.154):
//   `inv_cmd == 4'd8` (`ITLB_INVALIDATE_ALL`) clears all entries except `G=1`
//   when live `cr4_pge` is set; `inv_cmd inside {0..7}` (`ITLB_INVALIDATE_INDEX`)
//   clears all ways in set `inv_cmd[2:0]` and non-PGE-protected 4 MiB slots.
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
    output logic        fault,
    output logic [15:0] pf_error,
    output logic [2:0]  memtype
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
        logic        pcd;
        logic        pwt;
    } itlb_4k_payload_t;

    typedef struct packed {
        logic       valid;
        logic       g;
        logic [9:0] vpn;
        logic [9:0] pfn22;
        logic       u;
        logic       pcd;
        logic       pwt;
    } itlb_4m_entry_t;

    localparam int PAYLOAD_4K_BITS = $bits(itlb_4k_payload_t);

    logic [SETS_4K-1:0]  valid_4k_q[WAYS_4K];
    logic [SETS_4K-1:0]  global_4k_q[WAYS_4K];
    logic [WAY_BITS-1:0] rr_4k_q[SETS_4K];

    itlb_4m_entry_t      pse_q[SLOTS_4M];
    logic [PSE_BITS-1:0] rr_4m_q;

    itlb_4k_payload_t    lookup_way[WAYS_4K];
    itlb_4k_payload_t    fill_way_rd[WAYS_4K];

    // Non-pipelined refill way selection: in-place match first, then invalid way, else round-robin.
    logic [WAYS_4K-1:0]  fill_4k_match;
    logic [WAY_BITS-1:0] fill_4k_way;
    logic                fill_4k_inplace;
    logic [SLOTS_4M-1:0] fill_4m_match;
    logic [PSE_BITS-1:0] fill_4m_slot;
    logic                fill_4m_inplace;

    // 12: per-way distributed LUTRAM payload banks (WAYS_4K = 2 or 4), keeping separate
    // Stage-12 lookup (`linear[15:12]`) and rare PMH refill (`fill_linear[15:12]`) read ports
    // so `store_queue -> dtlb_maint -> itlb_fill_valid` never enters the Stage-12 ITLB->ISB cone.
    for (genvar w = 0; w < WAYS_4K; w++) begin : gen_way_ram
        (* ram_style = "distributed" *) logic [PAYLOAD_4K_BITS-1:0] ram [0:SETS_4K-1];
        assign lookup_way[w]  = itlb_4k_payload_t'(ram[linear[15:12]]);
        assign fill_way_rd[w] = itlb_4k_payload_t'(ram[fill_linear[15:12]]);
        // Non-pipelined state update: synchronous LUTRAM payload write on 4 KiB PMH fill.
        always_ff @(posedge clk) begin : write_way_ram
            if (fill_valid && !fill_large && fill_4k_way == WAY_BITS'(w)) begin
                itlb_4k_payload_t wr_entry;
                wr_entry.tag = fill_linear[31:16];
                wr_entry.pfn = fill_pfn;
                wr_entry.u   = fill_u;
                wr_entry.pcd = fill_pcd;
                wr_entry.pwt = fill_pwt;
                ram[fill_linear[15:12]] <= wr_entry;
            end
        end
    end

    always_comb begin
        logic found_inv_4k, found_inv_4m;
        fill_4k_match = '0;
        for (int w = 0; w < WAYS_4K; w++) begin
            if (valid_4k_q[w][fill_linear[15:12]] && fill_way_rd[w].tag == fill_linear[31:16])
                fill_4k_match[w] = 1'b1;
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
        for (int s = 0; s < SLOTS_4M; s++) begin
            if (pse_q[s].valid && pse_q[s].vpn == fill_linear[31:22])
                fill_4m_match[s] = 1'b1;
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

    // Non-pipelined state update: valid/global FF arrays, 4 MiB PSE slots and maintenance.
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
        end else if (inv_valid) begin
            if (inv_cmd == 4'd8) begin
                // E132 ITLB_INVALIDATE_ALL: preserve G=1 entries iff live CR4.PGE is set.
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
            end else if (!inv_cmd[3]) begin
                // E144 ITLB_INVALIDATE_INDEX (0..7): purge both 4-bit sets sharing the 3-bit
                // linear[14:12] class ({0, inv_cmd[2:0]} and {1, inv_cmd[2:0]}) plus 4 MiB PSE slots.
                for (int w = 0; w < WAYS_4K; w++) begin
                    if (!(cr4_pge && global_4k_q[w][{1'b0, inv_cmd[2:0]}]))
                        valid_4k_q[w][{1'b0, inv_cmd[2:0]}] <= 1'b0;
                    if (!(cr4_pge && global_4k_q[w][{1'b1, inv_cmd[2:0]}]))
                        valid_4k_q[w][{1'b1, inv_cmd[2:0]}] <= 1'b0;
                end
                for (int s = 0; s < SLOTS_4M; s++) begin
                    if (!(cr4_pge && pse_q[s].g))
                        pse_q[s].valid <= 1'b0;
                end
            end
        end else if (fill_valid) begin
            if (fill_large) begin
                pse_q[fill_4m_slot].valid <= 1'b1;
                pse_q[fill_4m_slot].g     <= fill_g;
                pse_q[fill_4m_slot].vpn   <= fill_linear[31:22];
                pse_q[fill_4m_slot].pfn22 <= fill_pfn[19:10];
                pse_q[fill_4m_slot].u     <= fill_u;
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

    // 12: parallel per-way/per-slot tag compare + U/S check and flat OR payload select.
    always_comb begin
        logic                hit_4k, hit_4m, entry_found, perm_fail;
        logic [WAYS_4K-1:0]  w_hit, w_perm_fail;
        logic [SLOTS_4M-1:0] s_hit, s_perm_fail;
        logic [19:0]         pfn_4k, pfn_4m, entry_pfn;
        logic                pcd_4k, pwt_4k, pcd_4m, pwt_4m, entry_pcd, entry_pwt;
        logic [3:0]          rset;

        rset   = linear[15:12];
        pfn_4k = 20'd0;
        pcd_4k = 1'b0;
        pwt_4k = 1'b0;
        for (int w = 0; w < WAYS_4K; w++) begin
            w_hit[w]       = valid_4k_q[w][rset] && (lookup_way[w].tag == linear[31:16]);
            w_perm_fail[w] = user_mode && !lookup_way[w].u;
            if (w_hit[w]) begin
                pfn_4k |= lookup_way[w].pfn;
                pcd_4k |= lookup_way[w].pcd;
                pwt_4k |= lookup_way[w].pwt;
            end
        end
        hit_4k = |w_hit;

        pfn_4m = 20'd0;
        pcd_4m = 1'b0;
        pwt_4m = 1'b0;
        for (int s = 0; s < SLOTS_4M; s++) begin
            s_hit[s]       = pse_q[s].valid && (pse_q[s].vpn == linear[31:22]);
            s_perm_fail[s] = user_mode && !pse_q[s].u;
            if (s_hit[s]) begin
                pfn_4m |= {pse_q[s].pfn22, linear[21:12]};
                pcd_4m |= pse_q[s].pcd;
                pwt_4m |= pse_q[s].pwt;
            end
        end
        hit_4m = |s_hit;

        entry_found = hit_4k || hit_4m;
        entry_pfn   = hit_4m ? pfn_4m : hit_4k ? pfn_4k : linear[31:12];
        entry_pcd   = hit_4m ? pcd_4m : hit_4k ? pcd_4k : 1'b0;
        entry_pwt   = hit_4m ? pwt_4m : hit_4k ? pwt_4k : 1'b0;
        perm_fail   = hit_4m ? |(s_hit & s_perm_fail) : |(w_hit & w_perm_fail);

        physical = paging_enable ? {entry_pfn, linear[11:0]} : linear;
        hit      = 1'b0;
        miss     = 1'b0;
        fault    = 1'b0;
        pf_error = 16'd0;
        memtype  = 3'd0;

        if (!paging_enable) begin
            hit = 1'b1;
        end else if (entry_found) begin
            memtype = {1'b0, entry_pcd, entry_pwt};
            if (perm_fail) begin
                // IA-32 Vol. 3A §4.10.4.3 / P6: re-walk via PMH on cached U=0 mismatch
                // so OS U:0->1 permission upgrades without INVLPG refill in place.
                miss = 1'b1;
            end else begin
                hit = 1'b1;
            end
        end else begin
            miss = 1'b1;
        end
    end
endmodule
