// Page Miss Handler: US5721855 Fig. 1 PMH 146; US5680565 (speculative page
// table walks and A/D bit handling); US5564111 (non-blocking TLB miss handling
// and precise page-fault tagging); Shen & Lipasti §7.6.2; Pentium Pro Family
// Developer's Manual Vol. 3 §§3.6–3.7, Interrupt 14 (#PF); E141, E146, E274.
//
// Arbitrates DTLB Port 0, DTLB Port 1 and ITLB translation misses over a
// coherent 32-bit DCU port (reading dirty PTEs resident in write-back L1D).
// Clean walks (PDE.A == 1 and PTE.A == 1, plus D == 1 on writes) refill TLBs
// speculatively; walks requiring PDE.A or PTE.A/D updates wait for
// non-speculative permission (`req_nonspec && stores_drained`) before mutating
// memory, and cold/warm #PF faults never write A/D bits (E141 / E274).
module pmh
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,
    input  logic        tlb_invalidate,
    input  logic        stores_drained,

    // Live control-register paging profile.
    input  logic        cr0_wp,
    input  logic [31:0] cr3,
    input  logic        cr4_pse,
    input  logic        cr4_pge,
    input  logic        a20_enable,

    // Client 0: DTLB port 0 (load / check / primary split page).
    input  logic        d0_req_valid,
    input  logic [31:0] d0_req_linear,
    input  logic        d0_req_write,
    input  logic        d0_req_dirty,
    input  logic        d0_req_user,
    input  logic        d0_req_nonspec,
    input  logic        d0_req_abort,
    output logic        d0_resp_valid,
    output logic        d0_resp_fault,
    output logic [31:0] d0_resp_paddr,
    output logic [15:0] d0_resp_pf_error,
    output logic        d0_resp_pcd,
    output logic        d0_resp_pwt,
    output logic        d0_spec_defer,

    // Client 1: DTLB port 1 (STA / secondary split page).
    input  logic        d1_req_valid,
    input  logic [31:0] d1_req_linear,
    input  logic        d1_req_write,
    input  logic        d1_req_dirty,
    input  logic        d1_req_user,
    input  logic        d1_req_nonspec,
    input  logic        d1_req_abort,
    output logic        d1_resp_valid,
    output logic        d1_resp_fault,
    output logic [31:0] d1_resp_paddr,
    output logic [15:0] d1_resp_pf_error,
    output logic        d1_resp_pcd,
    output logic        d1_resp_pwt,
    output logic        d1_spec_defer,

    // Client 2: ITLB (instruction fetch).
    input  logic        i_req_valid,
    input  logic [31:0] i_req_linear,
    input  logic        i_req_user,
    input  logic        i_req_nonspec,
    input  logic        i_req_abort,
    output logic        i_resp_valid,
    output logic        i_resp_fault,
    output logic [31:0] i_resp_paddr,
    output logic [15:0] i_resp_pf_error,
    output logic        i_resp_pcd,
    output logic        i_resp_pwt,

    // Refill buses to DTLB and ITLB.
    output logic        dtlb_fill_valid,
    output logic        itlb_fill_valid,
    output logic [31:0] fill_linear,
    output logic [19:0] fill_pfn,
    output logic        fill_large,
    output logic        fill_u,
    output logic        fill_w,
    output logic        fill_d,
    output logic        fill_g,
    output logic        fill_pcd,
    output logic        fill_pwt,

    // Coherent 32-bit DCU access port (subordinate only to senior stores).
    output logic        mem_valid,
    input  logic        mem_ready,
    output logic [31:0] mem_addr,
    output logic [31:0] mem_wdata,
    output logic [3:0]  mem_be,
    output logic        mem_write,
    output logic        mem_bypass,
    input  logic        mem_resp_valid,
    input  logic [31:0] mem_resp_data,

    output logic        busy
);
    typedef enum logic [3:0] {
        PMH_IDLE,
        PMH_L2_READ,
        PMH_L2_REG,
        PMH_L2_CHECK,
        PMH_READ_PDE,
        PMH_WAIT_PDE,
        PMH_READ_PTE,
        PMH_WAIT_PTE,
        PMH_WRITE_PDE,
        PMH_WAIT_WRITE_PDE,
        PMH_WRITE_PTE,
        PMH_WAIT_WRITE_PTE,
        PMH_FILL,
        PMH_FAULT
    } pmh_state_t;

    // Epoch-tagged 1024-entry direct-mapped BRAM L2 TLB (4 KiB pages, indexed
    // by linear[21:12], 40 bits/entry = 2 RAMB36E2s). Advancing l2_epoch_q
    // invalidates all 1024 entries in 1 cycle with zero valid FFs;
    // only every 15th invalidation triggers a 1024-cycle background scrub.
    typedef struct packed {
        logic [3:0]  epoch;
        logic [9:0]  tag;
        logic [19:0] pfn;
        logic        u;
        logic        w;
        logic        d;
        logic        g;
        logic        pcd;
        logic        pwt;
    } l2tlb_entry_t;

    (* ram_style = "block" *) logic [$bits(l2tlb_entry_t)-1:0] l2tlb_mem [1024];
    logic [$bits(l2tlb_entry_t)-1:0] l2_rdata_raw_q, l2_rdata_reg_q;
    l2tlb_entry_t l2_rdata_q;
    assign l2_rdata_q = l2tlb_entry_t'(l2_rdata_reg_q);
    logic [3:0]   l2_epoch_q;
    logic         l2_scrub_q, l2_any_written_q, l2_from_walk_q;
    logic [9:0]   l2_scrub_idx_q;
    logic [9:0]   l2_raddr;
    logic         l2_we;
    logic [9:0]   l2_waddr;
    l2tlb_entry_t l2_wdata;

    localparam logic [1:0] CLIENT_D0 = 2'd0;
    localparam logic [1:0] CLIENT_D1 = 2'd1;
    localparam logic [1:0] CLIENT_I  = 2'd2;

    pmh_state_t  state_q;
    logic [1:0]  client_q;
    (* max_fanout = 48 *) logic [31:0] linear_q;
    logic        write_q;
    logic        dirty_q;
    logic        user_q;
    logic        aborted_q;

    logic [31:0] pde_addr_q, pte_addr_q;
    logic [31:0] pde_q, pde_wdata_q, pte_wdata_q;
    logic        pde_pcd_q, pte_pcd_q;
    logic        need_pte_write_q;

    logic [19:0] pfn_q;
    logic        large_q, u_q, w_q, d_q, g_q, pcd_q, pwt_q;
    logic [15:0] pf_err_q;
    logic [2:0]  spec_defer_q;
    logic [19:0] spec_defer_vpn_q[3];
    logic        mem_held_q;

    logic        active_nonspec, active_abort;
    logic        d0_elig, d1_elig, i_elig;
    logic [31:0] resolved_paddr;

    assign busy = (state_q != PMH_IDLE);
    assign d0_spec_defer = spec_defer_q[0] && (d0_req_linear[31:12] == spec_defer_vpn_q[0]);
    assign d1_spec_defer = spec_defer_q[1] && (d1_req_linear[31:12] == spec_defer_vpn_q[1]);
    assign d0_elig = d0_req_valid && !d0_req_abort &&
        !(d0_spec_defer && !(d0_req_nonspec && stores_drained));
    assign d1_elig = d1_req_valid && !d1_req_abort &&
        !(d1_spec_defer && !(d1_req_nonspec && stores_drained));
    assign i_elig  = i_req_valid && !i_req_abort &&
        !(spec_defer_q[2] && (i_req_linear[31:12] == spec_defer_vpn_q[2]) && !(i_req_nonspec && stores_drained));
    assign resolved_paddr = a20(
        large_q ? {pfn_q[19:10], linear_q[21:0]} : {pfn_q, linear_q[11:0]},
        a20_enable
    );

    // Non-pipelined PMH L2 TLB BRAM read/write port steering (pure FF `linear_q` read address).
    always_comb begin : l2tlb_port_ctrl
        l2_raddr = linear_q[21:12];
        l2_we    = reset_n && (l2_scrub_q ||
                   (state_q == PMH_FILL && l2_from_walk_q && !large_q && !aborted_q && !tlb_invalidate));
        l2_waddr = l2_scrub_q ? l2_scrub_idx_q : linear_q[21:12];
        l2_wdata = l2_scrub_q ? '0 : l2tlb_entry_t'{
            epoch: l2_epoch_q,
            tag:   linear_q[31:22],
            pfn:   pfn_q,
            u:     u_q,
            w:     w_q,
            d:     d_q,
            g:     g_q,
            pcd:   pcd_q,
            pwt:   pwt_q
        };
    end
    // Non-pipelined PMH L2 TLB 2-stage synchronous BRAM read (`DOA_REG = 1` absorbed in RAMB36E2).
    always_ff @(posedge clk) begin : l2tlb_bram_rw
        if (l2_we)
            l2tlb_mem[l2_waddr] <= l2_wdata;
        l2_rdata_raw_q <= l2tlb_mem[l2_raddr];
        l2_rdata_reg_q <= l2_rdata_raw_q;
    end

    // Non-pipelined PMH control: mux active client's non-speculative & abort signals.
    always_comb begin
        case (client_q)
            CLIENT_D0: begin
                active_nonspec = d0_req_nonspec;
                active_abort   = d0_req_abort;
            end
            CLIENT_D1: begin
                active_nonspec = d1_req_nonspec;
                active_abort   = d1_req_abort;
            end
            default: begin
                active_nonspec = i_req_nonspec;
                active_abort   = i_req_abort;
            end
        endcase
    end

    // Non-pipelined PMH output formatting: DCU request, TLB refills and client completions.
    always_comb begin
        mem_valid  = 1'b0;
        mem_addr   = pde_addr_q;
        mem_wdata  = 32'd0;
        mem_be     = 4'b1111;
        mem_write  = 1'b0;
        mem_bypass = 1'b0;

        case (state_q)
            PMH_READ_PDE: begin
                // Wait for older committed stores so software PTE updates in SB reach L1D first;
                // once presented, keep mem_valid stable under backpressure until accepted.
                // `aborted_q` latches any same-cycle abort/invalidate for `PMH_WAIT_PDE` to drop.
                mem_valid  = mem_held_q || (!aborted_q && stores_drained);
                mem_addr   = pde_addr_q;
                mem_bypass = pde_pcd_q;
            end
            PMH_READ_PTE: begin
                mem_valid  = mem_held_q || (!aborted_q && stores_drained);
                mem_addr   = pte_addr_q;
                mem_bypass = pte_pcd_q;
            end
            PMH_WRITE_PDE: begin
                // `PMH_WRITE_PDE` is entered only after `active_nonspec && !active_abort && !tlb_invalidate`.
                mem_valid  = mem_held_q || (!aborted_q && stores_drained);
                mem_addr   = pde_addr_q;
                mem_wdata  = pde_wdata_q;
                mem_write  = 1'b1;
                mem_bypass = pde_pcd_q;
            end
            PMH_WRITE_PTE: begin
                mem_valid  = mem_held_q || (!aborted_q && stores_drained);
                mem_addr   = pte_addr_q;
                mem_wdata  = pte_wdata_q;
                mem_write  = 1'b1;
                mem_bypass = pte_pcd_q;
            end
            default: ;
        endcase

        // Keep TLB fills and per-client responses off the cross-client `active_abort` mux
        // (`fetch_redirect_valid -> i_req_abort` must never factor into `d0_resp_valid`).
        // In-flight aborts already set `aborted_q`; each client qualifies its own response
        // locally (`p0_xlate_active` / `p1_xlate_active` / `state_q.held && !redirect_valid`),
        // and page/attribute tag matching prevents stale fault aliasing across back-to-back ops.
        dtlb_fill_valid = (state_q == PMH_FILL) && !aborted_q && !tlb_invalidate && (client_q != CLIENT_I);
        itlb_fill_valid = (state_q == PMH_FILL) && !aborted_q && !tlb_invalidate && (client_q == CLIENT_I);
        fill_linear     = linear_q;
        fill_pfn        = pfn_q;
        fill_large      = large_q;
        fill_u          = u_q;
        fill_w          = w_q;
        fill_d          = d_q;
        fill_g          = g_q;
        fill_pcd        = pcd_q;
        fill_pwt        = pwt_q;

        d0_resp_valid    = (state_q inside {PMH_FILL, PMH_FAULT}) && !aborted_q && (client_q == CLIENT_D0) &&
            (linear_q[31:12] == d0_req_linear[31:12]) && (write_q == d0_req_write) && (user_q == d0_req_user);
        d0_resp_fault    = (state_q == PMH_FAULT);
        d0_resp_paddr    = resolved_paddr;
        d0_resp_pf_error = (state_q == PMH_FAULT) ? pf_err_q : 16'd0;
        d0_resp_pcd      = pcd_q;
        d0_resp_pwt      = pwt_q;

        d1_resp_valid    = (state_q inside {PMH_FILL, PMH_FAULT}) && !aborted_q && (client_q == CLIENT_D1) &&
            (linear_q[31:12] == d1_req_linear[31:12]) && (write_q == d1_req_write) && (user_q == d1_req_user);
        d1_resp_fault    = (state_q == PMH_FAULT);
        d1_resp_paddr    = resolved_paddr;
        d1_resp_pf_error = (state_q == PMH_FAULT) ? pf_err_q : 16'd0;
        d1_resp_pcd      = pcd_q;
        d1_resp_pwt      = pwt_q;

        i_resp_valid     = (state_q inside {PMH_FILL, PMH_FAULT}) && !aborted_q && (client_q == CLIENT_I) &&
            (linear_q[31:12] == i_req_linear[31:12]) && (user_q == i_req_user);
        i_resp_fault     = (state_q == PMH_FAULT);
        i_resp_paddr     = resolved_paddr;
        i_resp_pf_error  = (state_q == PMH_FAULT) ? pf_err_q : 16'd0;
        i_resp_pcd       = pcd_q;
        i_resp_pwt       = pwt_q;
    end

    // Non-pipelined PMH state machine: two-level 4 KiB / single-level 4 MiB PSE walk,
    // permission & reserved-bit checks, and gated A/D bit writeback.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            state_q          <= PMH_IDLE;
            client_q         <= CLIENT_D0;
            linear_q         <= 32'd0;
            write_q          <= 1'b0;
            dirty_q          <= 1'b0;
            user_q           <= 1'b0;
            aborted_q        <= 1'b0;
            pde_addr_q       <= 32'd0;
            pte_addr_q       <= 32'd0;
            pde_q            <= 32'd0;
            pde_wdata_q      <= 32'd0;
            pte_wdata_q      <= 32'd0;
            pde_pcd_q        <= 1'b0;
            pte_pcd_q        <= 1'b0;
            need_pte_write_q <= 1'b0;
            pfn_q            <= 20'd0;
            large_q          <= 1'b0;
            u_q              <= 1'b0;
            w_q              <= 1'b0;
            d_q              <= 1'b0;
            g_q              <= 1'b0;
            pcd_q            <= 1'b0;
            pwt_q            <= 1'b0;
            pf_err_q         <= 16'd0;
            spec_defer_q     <= 3'b000;
            spec_defer_vpn_q <= '{default: 20'd0};
            mem_held_q       <= 1'b0;
            l2_epoch_q       <= 4'd1;
            l2_scrub_q       <= 1'b1;
            l2_scrub_idx_q   <= 10'd0;
            l2_any_written_q <= 1'b0;
            l2_from_walk_q   <= 1'b0;
        end else begin
            if (mem_valid && mem_ready) mem_held_q <= 1'b0;
            else if (mem_valid)         mem_held_q <= 1'b1;
            if (l2_scrub_q) begin
                if (l2_scrub_idx_q == 10'd1023)
                    l2_scrub_q <= 1'b0;
                else
                    l2_scrub_idx_q <= l2_scrub_idx_q + 10'd1;
            end
            if (tlb_invalidate) begin
                spec_defer_q <= 3'b000;
                if (l2_any_written_q && !l2_scrub_q) begin
                    l2_any_written_q <= 1'b0;
                    if (l2_epoch_q == 4'd15) begin
                        l2_epoch_q     <= 4'd1;
                        l2_scrub_q     <= 1'b1;
                        l2_scrub_idx_q <= 10'd0;
                    end else begin
                        l2_epoch_q <= l2_epoch_q + 4'd1;
                    end
                end
            end else begin
                if (state_q == PMH_FILL && l2_from_walk_q && !large_q && !aborted_q && !l2_scrub_q)
                    l2_any_written_q <= 1'b1;
                if (d0_req_abort || !d0_req_valid || (d0_req_linear[31:12] != spec_defer_vpn_q[0]) || (d0_req_nonspec && stores_drained))
                    spec_defer_q[0] <= 1'b0;
                if (d1_req_abort || !d1_req_valid || (d1_req_linear[31:12] != spec_defer_vpn_q[1]) || (d1_req_nonspec && stores_drained))
                    spec_defer_q[1] <= 1'b0;
                if (i_req_abort || !i_req_valid || (i_req_linear[31:12] != spec_defer_vpn_q[2]) || (i_req_nonspec && stores_drained))
                    spec_defer_q[2] <= 1'b0;
            end
            if (state_q != PMH_IDLE && (active_abort || tlb_invalidate))
                aborted_q <= 1'b1;

            case (state_q)
                PMH_IDLE: begin
                    aborted_q      <= 1'b0;
                    l2_from_walk_q <= 1'b1;
                    if (!tlb_invalidate) begin
                        // Prioritize non-speculative clients over speculative prefetches/walks so an
                        // older ROB instruction never waits behind a younger walk.
                        if (d0_elig && (d0_req_nonspec || !(d1_elig && d1_req_nonspec) && !(i_elig && i_req_nonspec))) begin
                            client_q   <= CLIENT_D0;
                            linear_q   <= d0_req_linear;
                            write_q    <= d0_req_write;
                            dirty_q    <= d0_req_write && d0_req_dirty;
                            user_q     <= d0_req_user;
                            pde_addr_q <= a20({cr3[31:12], d0_req_linear[31:22], 2'b00}, a20_enable);
                            pde_pcd_q  <= cr3[4];
                            state_q    <= (!l2_scrub_q && l2_any_written_q) ? PMH_L2_READ : PMH_READ_PDE;
                        end else if (d1_elig && (d1_req_nonspec || !(i_elig && i_req_nonspec))) begin
                            client_q   <= CLIENT_D1;
                            linear_q   <= d1_req_linear;
                            write_q    <= d1_req_write;
                            dirty_q    <= d1_req_write && d1_req_dirty;
                            user_q     <= d1_req_user;
                            pde_addr_q <= a20({cr3[31:12], d1_req_linear[31:22], 2'b00}, a20_enable);
                            pde_pcd_q  <= cr3[4];
                            state_q    <= (!l2_scrub_q && l2_any_written_q) ? PMH_L2_READ : PMH_READ_PDE;
                        end else if (i_elig) begin
                            client_q   <= CLIENT_I;
                            linear_q   <= i_req_linear;
                            write_q    <= 1'b0;
                            dirty_q    <= 1'b0;
                            user_q     <= i_req_user;
                            pde_addr_q <= a20({cr3[31:12], i_req_linear[31:22], 2'b00}, a20_enable);
                            pde_pcd_q  <= cr3[4];
                            state_q    <= (!l2_scrub_q && l2_any_written_q) ? PMH_L2_READ : PMH_READ_PDE;
                        end
                    end
                end

                PMH_L2_READ: begin
                    if (aborted_q || active_abort || tlb_invalidate)
                        state_q <= PMH_IDLE;
                    else
                        state_q <= PMH_L2_REG;
                end

                PMH_L2_REG: begin
                    if (aborted_q || active_abort || tlb_invalidate)
                        state_q <= PMH_IDLE;
                    else
                        state_q <= PMH_L2_CHECK;
                end

                PMH_L2_CHECK: begin
                    logic l2_hit, l2_perm_ok, l2_dirty_ok;
                    l2_hit      = !l2_scrub_q && (l2_rdata_q.epoch == l2_epoch_q) &&
                                  (l2_rdata_q.tag == linear_q[31:22]);
                    l2_perm_ok  = (!user_q || l2_rdata_q.u) &&
                                  (!write_q || l2_rdata_q.w || (!user_q && !cr0_wp));
                    l2_dirty_ok = (!dirty_q || l2_rdata_q.d);
                    if (aborted_q || active_abort || tlb_invalidate) begin
                        state_q <= PMH_IDLE;
                    end else if (l2_hit && l2_perm_ok && l2_dirty_ok) begin
                        large_q        <= 1'b0;
                        pfn_q          <= l2_rdata_q.pfn;
                        u_q            <= l2_rdata_q.u;
                        w_q            <= l2_rdata_q.w;
                        d_q            <= l2_rdata_q.d;
                        g_q            <= cr4_pge & l2_rdata_q.g;
                        pcd_q          <= l2_rdata_q.pcd;
                        pwt_q          <= l2_rdata_q.pwt;
                        l2_from_walk_q <= 1'b0;
                        state_q        <= PMH_FILL;
                    end else begin
                        state_q <= PMH_READ_PDE;
                    end
                end

                PMH_READ_PDE: begin
                    if (mem_valid && mem_ready) begin
                        state_q <= PMH_WAIT_PDE;
                    end else if (!mem_valid && (aborted_q || active_abort || tlb_invalidate)) begin
                        state_q <= PMH_IDLE;
                    end
                end

                PMH_WAIT_PDE: begin
                    if (mem_resp_valid) begin
                        logic [31:0] pde_v;
                        logic        pde_u, pde_w, perm_fail, need_upd;
                        pde_v = mem_resp_data;
                        pde_u = pde_v[2];
                        pde_w = pde_v[1];
                        if (aborted_q || active_abort || tlb_invalidate) begin
                            state_q <= PMH_IDLE;
                        end else if (!pde_v[0]) begin
                            pf_err_q <= {12'd0, 1'b0, user_q, write_q, 1'b0};
                            state_q  <= PMH_FAULT;
                        end else if (cr4_pse && pde_v[7]) begin
                            // 4 MiB PSE page: PDE[21:12] are reserved on Pentium Pro (0x003FF000).
                            perm_fail = (user_q && !pde_u) || (write_q && !pde_w && (user_q || cr0_wp));
                            need_upd  = !pde_v[5] || (dirty_q && !pde_v[6]);
                            if (pde_v[21:12] != 10'd0) begin
                                pf_err_q <= {12'd0, 1'b1, user_q, write_q, 1'b1};
                                state_q  <= PMH_FAULT;
                            end else if (perm_fail) begin
                                pf_err_q <= {12'd0, 1'b0, user_q, write_q, 1'b1};
                                state_q  <= PMH_FAULT;
                            end else begin
                                large_q          <= 1'b1;
                                pfn_q            <= {pde_v[31:22], 10'd0};
                                u_q              <= pde_u;
                                w_q              <= pde_w;
                                d_q              <= pde_v[6] | dirty_q;
                                g_q              <= cr4_pge & pde_v[8];
                                pcd_q            <= pde_v[4];
                                pwt_q            <= pde_v[3];
                                pde_wdata_q      <= pde_v | 32'h0000_0020 | (dirty_q ? 32'h0000_0040 : 32'd0);
                                need_pte_write_q <= 1'b0;
                                if (need_upd && !(active_nonspec && stores_drained)) begin
                                    // US5680565: release shared PMH on speculative A/D miss; retry once non-speculative.
                                    spec_defer_q[client_q]     <= 1'b1;
                                    spec_defer_vpn_q[client_q] <= linear_q[31:12];
                                    state_q                    <= PMH_IDLE;
                                end else begin
                                    state_q <= need_upd ? PMH_WRITE_PDE : PMH_FILL;
                                end
                            end
                        end else begin
                            pde_q      <= pde_v;
                            pte_addr_q <= a20({pde_v[31:12], linear_q[21:12], 2'b00}, a20_enable);
                            pte_pcd_q  <= pde_v[4];
                            state_q    <= PMH_READ_PTE;
                        end
                    end
                end

                PMH_READ_PTE: begin
                    if (mem_valid && mem_ready) begin
                        state_q <= PMH_WAIT_PTE;
                    end else if (!mem_valid && (aborted_q || active_abort || tlb_invalidate)) begin
                        state_q <= PMH_IDLE;
                    end
                end

                PMH_WAIT_PTE: begin
                    if (mem_resp_valid) begin
                        logic [31:0] pte_v;
                        logic        eff_u, eff_w, perm_fail, need_pde_w, need_pte_w, same_entry;
                        pte_v      = mem_resp_data;
                        eff_u      = pde_q[2] & pte_v[2];
                        eff_w      = pde_q[1] & pte_v[1];
                        perm_fail  = (user_q && !eff_u) || (write_q && !eff_w && (user_q || cr0_wp));
                        same_entry = (pde_addr_q == pte_addr_q);
                        need_pde_w = !pde_q[5] && !same_entry;
                        need_pte_w = !pte_v[5] || (dirty_q && !pte_v[6]) || (!pde_q[5] && same_entry);
                        if (aborted_q || active_abort || tlb_invalidate) begin
                            state_q <= PMH_IDLE;
                        end else if (!pte_v[0]) begin
                            pf_err_q <= {12'd0, 1'b0, user_q, write_q, 1'b0};
                            state_q  <= PMH_FAULT;
                        end else if (perm_fail) begin
                            pf_err_q <= {12'd0, 1'b0, user_q, write_q, 1'b1};
                            state_q  <= PMH_FAULT;
                        end else begin
                            large_q          <= 1'b0;
                            pfn_q            <= pte_v[31:12];
                            u_q              <= eff_u;
                            w_q              <= eff_w;
                            d_q              <= pte_v[6] | dirty_q;
                            g_q              <= cr4_pge & pte_v[8];
                            pcd_q            <= pte_v[4];
                            pwt_q            <= pte_v[3];
                            pde_wdata_q      <= pde_q | 32'h0000_0020;
                            pte_wdata_q      <= pte_v | 32'h0000_0020 | (dirty_q ? 32'h0000_0040 : 32'd0);
                            need_pte_write_q <= need_pte_w;
                            if ((need_pde_w || need_pte_w) && !(active_nonspec && stores_drained)) begin
                                // US5680565: release shared PMH on speculative A/D miss; retry once non-speculative.
                                spec_defer_q[client_q]     <= 1'b1;
                                spec_defer_vpn_q[client_q] <= linear_q[31:12];
                                state_q                    <= PMH_IDLE;
                            end else if (need_pde_w) begin
                                state_q <= PMH_WRITE_PDE;
                            end else if (need_pte_w) begin
                                state_q <= PMH_WRITE_PTE;
                            end else begin
                                state_q <= PMH_FILL;
                            end
                        end
                    end
                end

                PMH_WRITE_PDE: begin
                    if (mem_valid && mem_ready) begin
                        state_q <= PMH_WAIT_WRITE_PDE;
                    end else if (!mem_valid && (aborted_q || active_abort || tlb_invalidate)) begin
                        state_q <= PMH_IDLE;
                    end
                end

                PMH_WAIT_WRITE_PDE: begin
                    if (mem_resp_valid) begin
                        if (aborted_q || active_abort || tlb_invalidate)
                            state_q <= PMH_IDLE;
                        else
                            state_q <= need_pte_write_q ? PMH_WRITE_PTE : PMH_FILL;
                    end
                end

                PMH_WRITE_PTE: begin
                    if (mem_valid && mem_ready) begin
                        state_q <= PMH_WAIT_WRITE_PTE;
                    end else if (!mem_valid && (aborted_q || active_abort || tlb_invalidate)) begin
                        state_q <= PMH_IDLE;
                    end
                end

                PMH_WAIT_WRITE_PTE: begin
                    if (mem_resp_valid) begin
                        state_q <= (aborted_q || active_abort || tlb_invalidate) ? PMH_IDLE : PMH_FILL;
                    end
                end

                PMH_FILL,
                PMH_FAULT: begin
                    state_q <= PMH_IDLE;
                end

                default: state_q <= PMH_IDLE;
            endcase
        end
    end
endmodule
