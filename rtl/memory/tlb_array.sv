// Unified Set-Associative 4 KiB + Fully-Associative 4 MiB PSE TLB Storage:
// Shared primitive backing both ITLB (US5721855 Fig. 4 block 445) and DTLB
// (US5721855 Fig. 29 block 2910); US5564111 Figs. 2–5; Shen & Lipasti §7.3.1, §7.6.2.
//
// Organization:
// - 16-set, `TLB_WAYS`-way 4 KiB bank in distributed LUTRAM (tag + PFN + U/W/D/PCD/PWT)
//   with FF valid/global bitmaps and per-set round-robin replacement pointers.
// - `TLB_4M_SLOTS`-entry fully associative 4 MiB PSE bank in FFs with round-robin victim.
// - Maintenance: `inv_all_valid` (E132, honors CR4.PGE), `inv_page_valid` (E144 DTLB
//   INVLPG, ignores G), and `inv_idx3_valid` (E144 ITLB CREG.154 3-bit set-class purge).
// - In-place refill updates existing matching entries before selecting an invalid or RR victim.
module tlb_array
    import z86_pkg::*;
#(
    parameter int PORTS        = 1,
    parameter bit USE_INV_PAGE = 1'b1,
    parameter bit HAS_WD       = 1'b1
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        flush_all,
    input  logic        cr4_pge,

    // Maintenance controls.
    input  logic        inv_all_valid,
    input  logic        inv_page_valid,
    input  logic [31:0] inv_linear,
    input  logic        inv_idx3_valid,
    input  logic [2:0]  inv_idx3,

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

    // Combinational lookup ports (`PORTS = 1` for ITLB/single-AGU DTLB, `2` for dual-AGU DTLB).
    input  logic [31:0] req_linear[PORTS],
    output logic [PORTS-1:0] resp_found,
    output logic [19:0]      resp_pfn[PORTS],
    output logic [PORTS-1:0] resp_u,
    output logic [PORTS-1:0] resp_w,
    output logic [PORTS-1:0] resp_d,
    output logic [PORTS-1:0] resp_pcd,
    output logic [PORTS-1:0] resp_pwt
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
    } tlb_4k_payload_t;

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
    } tlb_4m_entry_t;

    localparam int PAYLOAD_4K_BITS = $bits(tlb_4k_payload_t);

    logic [SETS_4K-1:0]  valid_4k_q[WAYS_4K];
    logic [SETS_4K-1:0]  global_4k_q[WAYS_4K];
    logic [WAY_BITS-1:0] rr_4k_q[SETS_4K];

    tlb_4m_entry_t       pse_q[SLOTS_4M];
    logic [PSE_BITS-1:0] rr_4m_q;

    logic [3:0]          maint_set;
    tlb_4k_payload_t     maint_way[WAYS_4K];
    tlb_4k_payload_t     port_way[PORTS][WAYS_4K];

    assign maint_set = (USE_INV_PAGE && !fill_valid) ? inv_linear[15:12] : fill_linear[15:12];

    logic [WAYS_4K-1:0]  fill_4k_match, inv_4k_match;
    logic [WAY_BITS-1:0] fill_4k_way;
    logic                fill_4k_inplace;
    logic [SLOTS_4M-1:0] fill_4m_match, inv_4m_match;
    logic [PSE_BITS-1:0] fill_4m_slot;
    logic                fill_4m_inplace;

    // 12 / 41: per-way distributed LUTRAM 4 KiB payload banks.
    for (genvar w = 0; w < WAYS_4K; w++) begin : gen_way_ram
        (* ram_style = "distributed" *) logic [PAYLOAD_4K_BITS-1:0] ram [0:SETS_4K-1];
        assign maint_way[w] = tlb_4k_payload_t'(ram[maint_set]);
        for (genvar p = 0; p < PORTS; p++) begin : gen_port_rd
            assign port_way[p][w] = tlb_4k_payload_t'(ram[req_linear[p][15:12]]);
        end
        // Non-pipelined state update: synchronous LUTRAM payload write on 4 KiB PMH fill.
        always_ff @(posedge clk) begin : write_way_ram
            if (fill_valid && !fill_large && fill_4k_way == WAY_BITS'(w)) begin
                tlb_4k_payload_t wr_entry;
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

    // Non-pipelined fill/maintenance control: in-place match, invalid slot, or RR victim.
    always_comb begin : maint_and_victim_select
        logic found_inv_4k, found_inv_4m;
        fill_4k_match = '0;
        inv_4k_match  = '0;
        for (int w = 0; w < WAYS_4K; w++) begin
            if (valid_4k_q[w][fill_linear[15:12]] && maint_way[w].tag == fill_linear[31:16])
                fill_4k_match[w] = 1'b1;
            if (USE_INV_PAGE && valid_4k_q[w][inv_linear[15:12]] && maint_way[w].tag == inv_linear[31:16])
                inv_4k_match[w] = 1'b1;
        end
        fill_4k_inplace = |fill_4k_match;
        fill_4k_way     = rr_4k_q[fill_linear[15:12]];
        found_inv_4k    = 1'b0;
        if (fill_4k_inplace) begin
            for (int w = 0; w < WAYS_4K; w++)
                if (fill_4k_match[w]) fill_4k_way = WAY_BITS'(w);
        end else begin
            for (int w = 0; w < WAYS_4K; w++) begin
                if (!found_inv_4k && !valid_4k_q[w][fill_linear[15:12]]) begin
                    fill_4k_way  = WAY_BITS'(w);
                    found_inv_4k = 1'b1;
                end
            end
        end

        fill_4m_match = '0;
        inv_4m_match  = '0;
        for (int s = 0; s < SLOTS_4M; s++) begin
            if (pse_q[s].valid && pse_q[s].vpn == fill_linear[31:22])
                fill_4m_match[s] = 1'b1;
            if (USE_INV_PAGE && pse_q[s].valid && pse_q[s].vpn == inv_linear[31:22])
                inv_4m_match[s] = 1'b1;
        end
        fill_4m_inplace = |fill_4m_match;
        fill_4m_slot    = rr_4m_q;
        found_inv_4m    = 1'b0;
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

    // Non-pipelined state update: valid/global FF arrays, 4 MiB PSE slots, and RR pointers.
    always_ff @(posedge clk) begin : update_tlb_state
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
            for (int w = 0; w < WAYS_4K; w++)
                valid_4k_q[w] <= cr4_pge ? (valid_4k_q[w] & global_4k_q[w]) : '0;
            for (int s = 0; s < SLOTS_4M; s++)
                if (!(cr4_pge && pse_q[s].g)) pse_q[s].valid <= 1'b0;
        end else if (USE_INV_PAGE && inv_page_valid) begin
            for (int w = 0; w < WAYS_4K; w++)
                if (inv_4k_match[w]) valid_4k_q[w][inv_linear[15:12]] <= 1'b0;
            for (int s = 0; s < SLOTS_4M; s++)
                if (inv_4m_match[s]) pse_q[s].valid <= 1'b0;
        end else if (inv_idx3_valid) begin
            for (int w = 0; w < WAYS_4K; w++) begin
                if (!(cr4_pge && global_4k_q[w][{1'b0, inv_idx3}]))
                    valid_4k_q[w][{1'b0, inv_idx3}] <= 1'b0;
                if (!(cr4_pge && global_4k_q[w][{1'b1, inv_idx3}]))
                    valid_4k_q[w][{1'b1, inv_idx3}] <= 1'b0;
            end
            for (int s = 0; s < SLOTS_4M; s++)
                if (!(cr4_pge && pse_q[s].g)) pse_q[s].valid <= 1'b0;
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

    // 12 / 41: parallel per-way/per-slot tag compare and flat OR payload select.
    always_comb begin : lookup_ports
        for (int p = 0; p < PORTS; p++) begin
            logic [WAYS_4K-1:0]  w_hit;
            logic [SLOTS_4M-1:0] s_hit;
            logic                hit_4k, hit_4m;
            logic [19:0]         pfn_4k, pfn_4m;
            logic                u_4k, w_4k, d_4k, pcd_4k, pwt_4k;
            logic                u_4m, w_4m, d_4m, pcd_4m, pwt_4m;
            logic [3:0]          rset;

            rset   = req_linear[p][15:12];
            pfn_4k = 20'd0;
            {u_4k, w_4k, d_4k, pcd_4k, pwt_4k} = 5'd0;
            for (int w = 0; w < WAYS_4K; w++) begin
                w_hit[w] = valid_4k_q[w][rset] && (port_way[p][w].tag == req_linear[p][31:16]);
                if (w_hit[w]) begin
                    pfn_4k |= port_way[p][w].pfn;
                    u_4k   |= port_way[p][w].u;
                    w_4k   |= port_way[p][w].w;
                    d_4k   |= port_way[p][w].d;
                    pcd_4k |= port_way[p][w].pcd;
                    pwt_4k |= port_way[p][w].pwt;
                end
            end
            hit_4k = |w_hit;

            pfn_4m = 20'd0;
            {u_4m, w_4m, d_4m, pcd_4m, pwt_4m} = 5'd0;
            for (int s = 0; s < SLOTS_4M; s++) begin
                s_hit[s] = pse_q[s].valid && (pse_q[s].vpn == req_linear[p][31:22]);
                if (s_hit[s]) begin
                    pfn_4m |= {pse_q[s].pfn22, req_linear[p][21:12]};
                    u_4m   |= pse_q[s].u;
                    w_4m   |= pse_q[s].w;
                    d_4m   |= pse_q[s].d;
                    pcd_4m |= pse_q[s].pcd;
                    pwt_4m |= pse_q[s].pwt;
                end
            end
            hit_4m = |s_hit;

            resp_found[p] = hit_4k || hit_4m;
            resp_pfn[p]   = hit_4m ? pfn_4m : hit_4k ? pfn_4k : req_linear[p][31:12];
            resp_u[p]     = hit_4m ? u_4m   : u_4k;
            resp_w[p]     = HAS_WD ? (hit_4m ? w_4m : w_4k) : 1'b0;
            resp_d[p]     = HAS_WD ? (hit_4m ? d_4m : d_4k) : 1'b0;
            resp_pcd[p]   = hit_4m ? pcd_4m : hit_4k ? pcd_4k : 1'b0;
            resp_pwt[p]   = hit_4m ? pwt_4m : hit_4k ? pwt_4k : 1'b0;
        end
    end
endmodule
