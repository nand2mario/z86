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

    // Live control-register paging profile and MTRR write snoop (US5561814).
    input  logic        cr0_wp,
    input  logic [31:0] cr3,
    input  logic        cr4_pse,
    input  logic        cr4_pge,
    input  logic        a20_enable,
    input  logic        mtrr_wr_valid,
    input  logic [8:0]  mtrr_wr_index,
    input  logic [31:0] mtrr_wr_data,

    // Client 0/1/2 PMH miss request & response channels (DTLB0, DTLB1, ITLB).
    input  pmh_req_t    d0_req,
    output pmh_resp_t   d0_resp,
    input  pmh_req_t    d1_req,
    output pmh_resp_t   d1_resp,
    input  pmh_req_t    i_req,
    output pmh_resp_t   i_resp,
    // Pipe-idle hint for cold ITLB A-bit updates (2-cycle debounce inside PMH).
    input  logic        i_req_pipe_idle = 1'b0,

    // Refill buses to DTLB and ITLB.
    output tlb_fill_t   dtlb_fill,
    output tlb_fill_t   itlb_fill,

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
        PMH_MTRR,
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

    // MTRR physical memory-type evaluation state (US5561814; IA-32 Vol. 3A §11.11).
    // Evaluated strictly in the dedicated multi-cycle PMH_MTRR state (0 Stage-41/42 cost).
    // Reset default E=0 falls back to z86's platform l2_cacheable() / PTE PCD+PWT attributes;
    // when software sets IA32_MTRR_DEF_TYPE.E=1, fixed (<1 MiB when FE=1), 8 variable MTRRs
    // (UC > WC > WT > WP > WB overlap precedence), and default type combine with PTE PCD/PWT
    // per IA-32 Vol. 3A Table 11-7 (and 4 MiB PSE pages crossing MTRR boundaries split to 4 KiB).
    logic        mtrr_en_q, mtrr_fe_q;
    logic [2:0]  mtrr_def_type_q;
    logic [7:0]  mtrr_var_valid_q;
    logic [23:0] mtrr_var_base_q [8];
    logic [23:0] mtrr_var_mask_q [8];
    logic [2:0]  mtrr_var_type_q [8];
    (* ram_style = "distributed" *) logic [11:0] mtrr_fix_ram [32];
    logic [31:0] mtrr_fix_valid_q;
    logic        mtrr_fix_we;
    logic [4:0]  mtrr_fix_waddr, mtrr_fix_raddr;
    logic [11:0] mtrr_fix_wdata, mtrr_fix_rdata;
    logic [1:0]  mtrr_fix_rsel;
    logic [19:0] mtrr_pfn_eff;
    logic [2:0]  mtrr_eval_type;
    logic        mtrr_pcd_eff, mtrr_pwt_eff, mtrr_splits_4m;
    wire         pmh_tlb_inv = tlb_invalidate || mtrr_wr_valid;

    // Non-pipelined MTRR write decode and PMH_MTRR memory-type evaluation (US5561814).
    always_comb begin : mtrr_ctrl_and_eval
        logic [2:0] fix_t;
        logic       any_var_hit, any_uc, any_wc, any_wt, any_wp, is_uc, is_wt;
        mtrr_fix_we    = 1'b0;
        mtrr_fix_waddr = 5'd0;
        mtrr_fix_wdata = {mtrr_wr_data[26:24], mtrr_wr_data[18:16], mtrr_wr_data[10:8], mtrr_wr_data[2:0]};
        if (mtrr_wr_valid) begin
            if (mtrr_wr_index == CREG_MTRR_FIX64K_LOW || mtrr_wr_index == CREG_MTRR_FIX64K_HIGH) begin
                mtrr_fix_we    = 1'b1;
                mtrr_fix_waddr = {4'b0000, mtrr_wr_index[0]};
            end else if (mtrr_wr_index >= CREG_MTRR_FIX16K_FIRST && mtrr_wr_index <= CREG_MTRR_FIX16K_LAST) begin
                mtrr_fix_we    = 1'b1;
                mtrr_fix_waddr = {3'b001, mtrr_wr_index[1:0]};
            end else if (mtrr_wr_index >= CREG_MTRR_FIX4K_FIRST && mtrr_wr_index <= CREG_MTRR_FIX4K_LAST) begin
                mtrr_fix_we    = 1'b1;
                mtrr_fix_waddr = {1'b1, mtrr_wr_index[3:0]};
            end
        end

        mtrr_pfn_eff = large_q ? {pfn_q[19:10], linear_q[21:12]} : pfn_q;
        if (!mtrr_pfn_eff[7]) begin
            mtrr_fix_raddr = {4'b0000, mtrr_pfn_eff[6]};
            mtrr_fix_rsel  = mtrr_pfn_eff[5:4];
        end else if (!mtrr_pfn_eff[6]) begin
            mtrr_fix_raddr = {3'b001, mtrr_pfn_eff[5:4]};
            mtrr_fix_rsel  = mtrr_pfn_eff[3:2];
        end else begin
            mtrr_fix_raddr = {1'b1, mtrr_pfn_eff[5:2]};
            mtrr_fix_rsel  = mtrr_pfn_eff[1:0];
        end
        mtrr_fix_rdata = mtrr_fix_ram[mtrr_fix_raddr];
        fix_t          = mtrr_fix_valid_q[mtrr_fix_raddr] ? mtrr_fix_rdata[mtrr_fix_rsel*3 +: 3] : 3'd0;

        any_var_hit    = 1'b0;
        any_uc         = 1'b0;
        any_wc         = 1'b0;
        any_wt         = 1'b0;
        any_wp         = 1'b0;
        mtrr_splits_4m = mtrr_en_q && mtrr_fe_q && (pfn_q[19:10] == 10'd0);
        for (int i = 0; i < 8; i++) begin
            logic hit_i, overlap_4m_i;
            hit_i = mtrr_var_valid_q[i] &&
                (({4'd0, mtrr_pfn_eff} & mtrr_var_mask_q[i]) == (mtrr_var_base_q[i] & mtrr_var_mask_q[i]));
            if (hit_i) begin
                any_var_hit = 1'b1;
                if (mtrr_var_type_q[i] == 3'd0) any_uc = 1'b1;
                if (mtrr_var_type_q[i] == 3'd1) any_wc = 1'b1;
                if (mtrr_var_type_q[i] == 3'd4) any_wt = 1'b1;
                if (mtrr_var_type_q[i] == 3'd5) any_wp = 1'b1;
            end
            overlap_4m_i = mtrr_var_valid_q[i] && (mtrr_var_mask_q[i][9:0] != 10'd0) &&
                (({4'd0, pfn_q[19:10]} & mtrr_var_mask_q[i][23:10]) ==
                 (mtrr_var_base_q[i][23:10] & mtrr_var_mask_q[i][23:10]));
            if (mtrr_en_q && overlap_4m_i)
                mtrr_splits_4m = 1'b1;
        end

        if (mtrr_fe_q && (mtrr_pfn_eff[19:8] == 12'd0))
            mtrr_eval_type = fix_t;
        else if (any_var_hit)
            mtrr_eval_type = any_uc ? 3'd0 : any_wc ? 3'd1 : any_wt ? 3'd4 : any_wp ? 3'd5 : 3'd6;
        else
            mtrr_eval_type = mtrr_def_type_q;

        is_uc        = mtrr_en_q && (mtrr_eval_type == 3'd0 || mtrr_eval_type == 3'd1);
        is_wt        = mtrr_en_q && (mtrr_eval_type == 3'd4 || mtrr_eval_type == 3'd5);
        mtrr_pcd_eff = pcd_q || is_uc;
        mtrr_pwt_eff = !mtrr_pcd_eff && (pwt_q || is_wt);
    end

    // Non-pipelined MTRR fixed-range LUTRAM write (resetless 32x12b distributed RAM).
    always_ff @(posedge clk) begin : mtrr_fix_ram_wr
        if (mtrr_fix_we)
            mtrr_fix_ram[mtrr_fix_waddr] <= mtrr_fix_wdata;
    end

    // Non-pipelined MTRR configuration registers updated via CRBUS write snoop.
    always_ff @(posedge clk) begin : mtrr_state_regs
        if (!reset_n) begin
            mtrr_en_q        <= 1'b0;
            mtrr_fe_q        <= 1'b0;
            mtrr_def_type_q  <= 3'd0;
            mtrr_var_valid_q <= 8'd0;
            mtrr_fix_valid_q <= 32'd0;
            for (int i = 0; i < 8; i++) begin
                mtrr_var_base_q[i] <= 24'd0;
                mtrr_var_mask_q[i] <= 24'd0;
                mtrr_var_type_q[i] <= 3'd0;
            end
        end else if (mtrr_wr_valid) begin
            if (mtrr_fix_we)
                mtrr_fix_valid_q[mtrr_fix_waddr] <= 1'b1;
            if (mtrr_wr_index == CREG_MTRR_DEFTYPE_LOW) begin
                mtrr_en_q       <= mtrr_wr_data[11];
                mtrr_fe_q       <= mtrr_wr_data[10];
                mtrr_def_type_q <= mtrr_wr_data[2:0];
            end else if (mtrr_wr_index <= CREG_MTRR_PHYS_LAST) begin
                logic [2:0] idx;
                idx = mtrr_wr_index[4:2];
                case (mtrr_wr_index[1:0])
                    2'd0: begin
                        mtrr_var_base_q[idx][19:0] <= mtrr_wr_data[31:12];
                        mtrr_var_type_q[idx]       <= mtrr_wr_data[2:0];
                    end
                    2'd1: mtrr_var_base_q[idx][23:20] <= mtrr_wr_data[3:0];
                    2'd2: begin
                        mtrr_var_mask_q[idx][19:0] <= mtrr_wr_data[31:12];
                        mtrr_var_valid_q[idx]      <= mtrr_wr_data[11];
                    end
                    2'd3: mtrr_var_mask_q[idx][23:20] <= mtrr_wr_data[3:0];
                endcase
            end
        end
    end

    logic        active_nonspec, active_abort;
    logic        d0_elig, d1_elig, i_elig, d0_spec_defer, d1_spec_defer;
    logic [1:0]  ifu_nonspec_cnt_q;
    wire         i_nonspec_eff = i_req.nonspec || (ifu_nonspec_cnt_q == 2'd2);

    // 12/93: grant cold ITLB A-bit write permission only after 2 idle pipeline cycles.
    always_ff @(posedge clk) begin : itlb_nonspec_debounce
        if (!reset_n || !i_req.valid || !i_req_pipe_idle)
            ifu_nonspec_cnt_q <= 2'd0;
        else if (ifu_nonspec_cnt_q != 2'd2)
            ifu_nonspec_cnt_q <= ifu_nonspec_cnt_q + 2'd1;
    end

    assign busy = (state_q != PMH_IDLE);
    assign d0_spec_defer = spec_defer_q[0] && (d0_req.linear[31:12] == spec_defer_vpn_q[0]);
    assign d1_spec_defer = spec_defer_q[1] && (d1_req.linear[31:12] == spec_defer_vpn_q[1]);
    assign d0_elig = d0_req.valid && !d0_req.cancel &&
        !(d0_spec_defer && !(d0_req.nonspec && stores_drained));
    assign d1_elig = d1_req.valid && !d1_req.cancel &&
        !(d1_spec_defer && !(d1_req.nonspec && stores_drained));
    assign i_elig  = i_req.valid && !i_req.cancel &&
        !(spec_defer_q[2] && (i_req.linear[31:12] == spec_defer_vpn_q[2]) && !(i_nonspec_eff && stores_drained));

    // Non-pipelined PMH L2 TLB BRAM read/write port steering (pure FF `linear_q` read address).
    always_comb begin : l2tlb_port_ctrl
        l2_raddr = linear_q[21:12];
        l2_we    = reset_n && (l2_scrub_q ||
                   (state_q == PMH_FILL && l2_from_walk_q && !large_q && !aborted_q && !pmh_tlb_inv));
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
                active_nonspec = d0_req.nonspec;
                active_abort   = d0_req.cancel;
            end
            CLIENT_D1: begin
                active_nonspec = d1_req.nonspec;
                active_abort   = d1_req.cancel;
            end
            default: begin
                active_nonspec = i_nonspec_eff;
                active_abort   = i_req.cancel;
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
        dtlb_fill = '{
            valid:      (state_q == PMH_FILL) && !aborted_q && !pmh_tlb_inv && (client_q != CLIENT_I),
            linear:     linear_q,
            pfn:        pfn_q,
            large_page: large_q,
            u:          u_q,
            w:          w_q,
            d:          d_q,
            g:          g_q,
            pcd:        pcd_q,
            pwt:        pwt_q
        };
        itlb_fill       = dtlb_fill;
        itlb_fill.valid = (state_q == PMH_FILL) && !aborted_q && !pmh_tlb_inv && (client_q == CLIENT_I);

        d0_resp = '{
            valid:      (state_q inside {PMH_FILL, PMH_FAULT}) && !aborted_q && (client_q == CLIENT_D0) &&
                        (linear_q[31:12] == d0_req.linear[31:12]) && (write_q == d0_req.write) && (user_q == d0_req.user),
            fault:      (state_q == PMH_FAULT),
            pf_error:   (state_q == PMH_FAULT) ? pf_err_q : 16'd0,
            spec_defer: d0_spec_defer
        };
        d1_resp = '{
            valid:      (state_q inside {PMH_FILL, PMH_FAULT}) && !aborted_q && (client_q == CLIENT_D1) &&
                        (linear_q[31:12] == d1_req.linear[31:12]) && (write_q == d1_req.write) && (user_q == d1_req.user),
            fault:      (state_q == PMH_FAULT),
            pf_error:   (state_q == PMH_FAULT) ? pf_err_q : 16'd0,
            spec_defer: d1_spec_defer
        };
        i_resp = '{
            valid:      (state_q inside {PMH_FILL, PMH_FAULT}) && !aborted_q && (client_q == CLIENT_I) &&
                        (linear_q[31:12] == i_req.linear[31:12]) && (user_q == i_req.user),
            fault:      (state_q == PMH_FAULT),
            pf_error:   (state_q == PMH_FAULT) ? pf_err_q : 16'd0,
            spec_defer: 1'b0
        };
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
            if (pmh_tlb_inv) begin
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
                if (d0_req.cancel || !d0_req.valid || (d0_req.linear[31:12] != spec_defer_vpn_q[0]) || (d0_req.nonspec && stores_drained))
                    spec_defer_q[0] <= 1'b0;
                if (d1_req.cancel || !d1_req.valid || (d1_req.linear[31:12] != spec_defer_vpn_q[1]) || (d1_req.nonspec && stores_drained))
                    spec_defer_q[1] <= 1'b0;
                if (i_req.cancel || !i_req.valid || (i_req.linear[31:12] != spec_defer_vpn_q[2]) || (i_nonspec_eff && stores_drained))
                    spec_defer_q[2] <= 1'b0;
            end
            if (state_q != PMH_IDLE && (active_abort || pmh_tlb_inv))
                aborted_q <= 1'b1;

            case (state_q)
                PMH_IDLE: begin
                    aborted_q      <= 1'b0;
                    l2_from_walk_q <= 1'b1;
                    if (!pmh_tlb_inv) begin
                        // Prioritize non-speculative clients over speculative prefetches/walks so an
                        // older ROB instruction never waits behind a younger walk.
                        if (d0_elig && (d0_req.nonspec || !(d1_elig && d1_req.nonspec) && !(i_elig && i_nonspec_eff))) begin
                            client_q   <= CLIENT_D0;
                            linear_q   <= d0_req.linear;
                            write_q    <= d0_req.write;
                            dirty_q    <= d0_req.write && d0_req.dirty;
                            user_q     <= d0_req.user;
                            pde_addr_q <= a20({cr3[31:12], d0_req.linear[31:22], 2'b00}, a20_enable);
                            pde_pcd_q  <= cr3[4];
                            state_q    <= (!l2_scrub_q && l2_any_written_q) ? PMH_L2_READ : PMH_READ_PDE;
                        end else if (d1_elig && (d1_req.nonspec || !(i_elig && i_nonspec_eff))) begin
                            client_q   <= CLIENT_D1;
                            linear_q   <= d1_req.linear;
                            write_q    <= d1_req.write;
                            dirty_q    <= d1_req.write && d1_req.dirty;
                            user_q     <= d1_req.user;
                            pde_addr_q <= a20({cr3[31:12], d1_req.linear[31:22], 2'b00}, a20_enable);
                            pde_pcd_q  <= cr3[4];
                            state_q    <= (!l2_scrub_q && l2_any_written_q) ? PMH_L2_READ : PMH_READ_PDE;
                        end else if (i_elig) begin
                            client_q   <= CLIENT_I;
                            linear_q   <= i_req.linear;
                            write_q    <= 1'b0;
                            dirty_q    <= 1'b0;
                            user_q     <= i_req.user;
                            pde_addr_q <= a20({cr3[31:12], i_req.linear[31:22], 2'b00}, a20_enable);
                            pde_pcd_q  <= cr3[4];
                            state_q    <= (!l2_scrub_q && l2_any_written_q) ? PMH_L2_READ : PMH_READ_PDE;
                        end
                    end
                end

                PMH_L2_READ: begin
                    if (aborted_q || active_abort || pmh_tlb_inv)
                        state_q <= PMH_IDLE;
                    else
                        state_q <= PMH_L2_REG;
                end

                PMH_L2_REG: begin
                    if (aborted_q || active_abort || pmh_tlb_inv)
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
                    if (aborted_q || active_abort || pmh_tlb_inv) begin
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
                    end else if (!mem_valid && (aborted_q || active_abort || pmh_tlb_inv)) begin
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
                        if (aborted_q || active_abort || pmh_tlb_inv) begin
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
                                if (need_upd && !active_nonspec) begin
                                    // US5680565: release shared PMH on speculative A/D miss; retry once non-speculative.
                                    spec_defer_q[client_q]     <= 1'b1;
                                    spec_defer_vpn_q[client_q] <= linear_q[31:12];
                                    state_q                    <= PMH_IDLE;
                                end else begin
                                    state_q <= need_upd ? PMH_WRITE_PDE : PMH_MTRR;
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
                    end else if (!mem_valid && (aborted_q || active_abort || pmh_tlb_inv)) begin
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
                        if (aborted_q || active_abort || pmh_tlb_inv) begin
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
                            if ((need_pde_w || need_pte_w) && !active_nonspec) begin
                                // US5680565: release shared PMH on speculative A/D miss; retry once non-speculative.
                                spec_defer_q[client_q]     <= 1'b1;
                                spec_defer_vpn_q[client_q] <= linear_q[31:12];
                                state_q                    <= PMH_IDLE;
                            end else if (need_pde_w) begin
                                state_q <= PMH_WRITE_PDE;
                            end else if (need_pte_w) begin
                                state_q <= PMH_WRITE_PTE;
                            end else begin
                                state_q <= PMH_MTRR;
                            end
                        end
                    end
                end

                PMH_WRITE_PDE: begin
                    if (mem_valid && mem_ready) begin
                        state_q <= PMH_WAIT_WRITE_PDE;
                    end else if (!mem_valid && (aborted_q || active_abort || pmh_tlb_inv)) begin
                        state_q <= PMH_IDLE;
                    end
                end

                PMH_WAIT_WRITE_PDE: begin
                    if (mem_resp_valid) begin
                        if (aborted_q || active_abort || pmh_tlb_inv)
                            state_q <= PMH_IDLE;
                        else
                            state_q <= need_pte_write_q ? PMH_WRITE_PTE : PMH_MTRR;
                    end
                end

                PMH_WRITE_PTE: begin
                    if (mem_valid && mem_ready) begin
                        state_q <= PMH_WAIT_WRITE_PTE;
                    end else if (!mem_valid && (aborted_q || active_abort || pmh_tlb_inv)) begin
                        state_q <= PMH_IDLE;
                    end
                end

                PMH_WAIT_WRITE_PTE: begin
                    if (mem_resp_valid) begin
                        state_q <= (aborted_q || active_abort || pmh_tlb_inv) ? PMH_IDLE : PMH_MTRR;
                    end
                end

                PMH_MTRR: begin
                    if (aborted_q || active_abort || pmh_tlb_inv) begin
                        state_q <= PMH_IDLE;
                    end else begin
                        pcd_q <= mtrr_pcd_eff;
                        pwt_q <= mtrr_pwt_eff;
                        if (large_q && mtrr_splits_4m) begin
                            large_q <= 1'b0;
                            pfn_q   <= mtrr_pfn_eff;
                        end
                        state_q <= PMH_FILL;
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
