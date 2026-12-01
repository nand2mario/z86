// Architectural & Microarchitectural Performance Monitoring Unit (v19 M4; v24 M1 overhaul).
// Implements P6-family PERFEVTSEL0/1 (MSRs 186h/187h) -> 40-bit PMC0/1 (MSRs C1h/C2h)
// event selection, unit masks, privilege qualification (USR/OS), edge detect (E),
// threshold comparison (INV/CMASK), and master enable (PERFEVTSEL0[22]), plus
// mutually-exclusive 7-bucket IDQ_EMPTY decomposition (event 87h umask[6:0]) and
// P6-comparable frontend/decode/MOB/cache events.
// Inputs are registered at entry so event observation adds zero combinational load
// to frontend, allocator, RS, MOB, cache, or retirement critical paths.
// References: Intel Architecture SW Developer's Manual Vol. 3B §18.2 (P6 Family
// Performance Monitoring); Shen & Lipasti Ch. 7; Bhandarkar & Ding HPCA 1997.
module perf
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,

    // CRBUS configuration from control_registers.sv.
    input  logic [31:0] perfevtsel0,
    input  logic [31:0] perfevtsel1,
    input  logic [1:0]  cpl,

    // Sampled pipeline & memory hierarchy event bundle.
    input  pmu_events_t ev,

    // Registered increments to 40-bit PMC0/PMC1 in control_registers.sv.
    output logic [5:0]  pmc_inc0,
    output logic [5:0]  pmc_inc1,

    // Cumulative 32-bit REP counters exposed to simulation profiling.
    output logic [31:0] fast_rep_chunks,
    output logic [31:0] scalar_rep_elems
);
    // Registered event sample decouples cross-cluster wires from PMC decode.
    logic [1:0]  cpl_q;
    pmu_events_t ev_q;
    logic        unhalted_q;
    logic        prev_cond_q[2];

    // Non-pipelined PMU input sample & REP summary counters.
    always_ff @(posedge clk) begin : pmu_sample
        if (!reset_n) begin
            cpl_q            <= 2'd0;
            ev_q             <= '0;
            unhalted_q       <= 1'b0;
            fast_rep_chunks  <= 32'd0;
            scalar_rep_elems <= 32'd0;
        end else begin
            cpl_q      <= cpl;
            ev_q       <= ev;
            unhalted_q <= !ev.halted && !ev.faulted;
            if (ev.rep_fast_chunk)
                fast_rep_chunks <= fast_rep_chunks + 32'd1;
            if (ev.rep_scalar_elem)
                scalar_rep_elems <= scalar_rep_elems + 32'd1;
        end
    end

    // Mutually-exclusive 7-bucket priority attribution of IDQ_EMPTY (!decode_valid[0]).
    // By construction, sum(idq_bucket[6:0]) == (ev_q.id_queue_empty && unhalted_q).
    //   bit 0 (01h): recovery / flush / SMC / tag-drain / event / stop-fetch bubble
    //   bit 1 (02h): ITLB miss / PMH walk
    //   bit 2 (04h): true L1I/L2 IFU fetch wait (ISB empty while fetch requested)
    //   bit 3 (08h): true ILD marking stall (resident bytes awaiting Stage-13 marks)
    //   bit 4 (10h): BAC / branch-redirect bubble
    //   bit 5 (20h): MSROM / serial / multi-prefix stall
    //   bit 6 (40h): other / Stage-15->16 pipeline transit bubble
    logic [6:0] idq_bucket;
    logic       idq_empty_live;
    // Non-pipelined PMU attribution: classify registered IDQ_EMPTY cause.
    always_comb begin : idq_empty_classify
        idq_empty_live = ev_q.id_queue_empty && unhalted_q;
        idq_bucket     = 7'd0;
        if (idq_empty_live) begin
            if      (ev_q.fe_recovery_flush)     idq_bucket[0] = 1'b1;
            else if (ev_q.itlb_pmh_wait)         idq_bucket[1] = 1'b1;
            else if (ev_q.ifu_fetch_wait)        idq_bucket[2] = 1'b1;
            else if (ev_q.ild_mark_wait)         idq_bucket[3] = 1'b1;
            else if (ev_q.bac_redirect_wait)     idq_bucket[4] = 1'b1;
            else if (ev_q.ms_serial_prefix_wait) idq_bucket[5] = 1'b1;
            else                                 idq_bucket[6] = 1'b1;
        end
    end

    // Decode one P6 PERFEVTSEL register against the sampled event bundle.
    function automatic logic [5:0] raw_event_count(
        input logic [7:0] ev_sel,
        input logic [7:0] umask
    );
        logic [4:0] port_mask;
        logic [3:0] al_vec, al_mask;
        logic [2:0] rat_vec, rat_mask;
        logic [1:0] dec_insts;
        raw_event_count = 6'd0;
        port_mask = (umask[4:0] == 5'd0) ? 5'b1_1111 : umask[4:0];
        al_vec    = {ev_q.alstall_sb, ev_q.alstall_lb, ev_q.alstall_rs, ev_q.alstall_rob};
        al_mask   = (umask[3:0] == 4'd0) ? 4'b1111 : umask[3:0];
        rat_vec   = {ev_q.rat_fp_stall, ev_q.rat_flags_stall, ev_q.rat_partial_stall};
        rat_mask  = (umask[2:0] == 3'd0) ? 3'b111 : umask[2:0];
        dec_insts = ev_q.decode_advance ?
            (ev_q.decode_triple ? 2'd3 : (ev_q.decode_pair ? 2'd2 : 2'd1)) : 2'd0;
        case (ev_sel)
            PMU_LD_BLOCKS:        raw_event_count = {5'd0, ev_q.mob_ld_blocked && unhalted_q};
            PMU_SB_DRAINS:        raw_event_count = {5'd0, ev_q.mob_sb_drain && unhalted_q};
            PMU_MISALIGN_MEM_REF: raw_event_count = {5'd0, ev_q.mob_misalign && unhalted_q};
            PMU_CYCLES_DIV_BUSY:  raw_event_count = {5'd0, ev_q.div_busy && unhalted_q};
            PMU_L2_LINES_IN:      raw_event_count = {5'd0, ev_q.l2_miss};
            PMU_L2_IFETCH:        raw_event_count = {4'd0, 2'(ev_q.l2_hit) + 2'(ev_q.l2_miss)};
            PMU_DATA_MEM_REFS:    raw_event_count = {5'd0, ev_q.dcache_req};
            PMU_DCU_LINES_IN:     raw_event_count = {5'd0, ev_q.dcache_miss};
            PMU_DCU_M_LINES_IN:   raw_event_count = {5'd0, umask[0] ? ev_q.dcache_coal : (ev_q.dcache_miss || ev_q.dcache_coal)};
            PMU_DCU_M_LINES_OUT:  raw_event_count = {5'd0, ev_q.dcache_wb};
            PMU_DCU_HITS:         raw_event_count = {5'd0, ev_q.dcache_hit};
            PMU_CPU_CLK_UNHALTED: raw_event_count = {5'd0, unhalted_q};
            PMU_IFU_IFETCH:       raw_event_count = {4'd0, 2'(ev_q.icache_hit) + 2'(ev_q.icache_miss)};
            PMU_IFU_IFETCH_MISS:  raw_event_count = {5'd0, ev_q.icache_miss};
            PMU_ITLB_MISS:        raw_event_count = {5'd0, ev_q.itlb_pmh_wait && unhalted_q};
            PMU_IFU_MEM_STALL:    raw_event_count = {5'd0, ev_q.ifu_fetch_wait && unhalted_q};
            PMU_ILD_STALL: begin
                if (umask[6:0] == 7'd0)
                    raw_event_count = {5'd0, idq_empty_live};
                else
                    raw_event_count = {5'd0, |(idq_bucket & umask[6:0])};
            end
            PMU_UOPS_DISPATCHED:      raw_event_count = 6'($countones(ev_q.port_dispatch & port_mask));
            PMU_RESOURCE_STALLS:      raw_event_count = {5'd0, |(al_vec & al_mask)};
            PMU_INST_RETIRED:         raw_event_count = {4'd0, ev_q.inst_retired};
            PMU_UOPS_RETIRED:         raw_event_count = {4'd0, ev_q.uops_retired_step};
            PMU_BR_INST_RETIRED:      raw_event_count = {5'd0, ev_q.branch_resolved};
            PMU_BR_MISS_PRED_RETIRED: raw_event_count = {5'd0, ev_q.branch_mispredict};
            PMU_ASSIST_EVENTS:        raw_event_count = {5'd0, ev_q.assist_pulse};
            PMU_INST_DECODED: begin
                case (umask[2:0])
                    3'd1:    raw_event_count = {5'd0, ev_q.decode_advance && !ev_q.decode_pair};
                    3'd2:    raw_event_count = {5'd0, ev_q.decode_advance && ev_q.decode_pair && !ev_q.decode_triple};
                    3'd3:    raw_event_count = {5'd0, ev_q.decode_advance && ev_q.decode_triple};
                    3'd4:    raw_event_count = {5'd0, ev_q.take_in_window && unhalted_q};
                    3'd5:    raw_event_count = {5'd0, ev_q.idq_full && unhalted_q};
                    default: raw_event_count = {4'd0, dec_insts};
                endcase
            end
            PMU_PARTIAL_RAT_STALLS: raw_event_count = {5'd0, |(rat_vec & rat_mask)};
            PMU_REP_STATS: begin
                if (umask[1:0] == 2'b01)      raw_event_count = {5'd0, ev_q.rep_fast_chunk};
                else if (umask[1:0] == 2'b10) raw_event_count = {5'd0, ev_q.rep_scalar_elem};
                else                          raw_event_count = ev_q.rep_elements;
            end
            PMU_BR_INST_DECODED: raw_event_count = {5'd0, ev_q.branch_decoded && unhalted_q};
            PMU_BTB_MISSES:      raw_event_count = {5'd0, ev_q.bac_clear && unhalted_q};
            PMU_BACLEARS:        raw_event_count = {5'd0, ev_q.bac_clear && unhalted_q};
            default:             raw_event_count = 6'd0;
        endcase
    endfunction

    logic [31:0] sel_arr[2];
    logic        cond_now[2];
    logic [5:0]  inc_comb[2];
    assign sel_arr[0] = perfevtsel0;
    assign sel_arr[1] = perfevtsel1;

    // Non-pipelined PMU evaluation: apply P6 USR/OS, CMASK/INV, edge detect, and master EN.
    always_comb begin : evaluate_pmcs
        logic master_en, priv_ok, thresh_met;
        logic [5:0] raw_cnt;
        logic [7:0] cmask;
        master_en = perfevtsel0[22];
        for (int i = 0; i < 2; i++) begin
            priv_ok = (cpl_q == 2'd3) ? sel_arr[i][16] : sel_arr[i][17];
            raw_cnt = priv_ok ? raw_event_count(sel_arr[i][7:0], sel_arr[i][15:8]) : 6'd0;
            cmask   = sel_arr[i][31:24];
            if (cmask == 8'd0) begin
                thresh_met = (raw_cnt != 6'd0);
                if (sel_arr[i][23]) thresh_met = !thresh_met;
                cond_now[i] = thresh_met;
                if (!master_en) inc_comb[i] = 6'd0;
                else if (sel_arr[i][18]) inc_comb[i] = {5'd0, cond_now[i] && !prev_cond_q[i]};
                else if (sel_arr[i][23]) inc_comb[i] = {5'd0, thresh_met};
                else inc_comb[i] = raw_cnt;
            end else begin
                thresh_met = ({2'd0, raw_cnt} >= cmask);
                if (sel_arr[i][23]) thresh_met = !thresh_met;
                cond_now[i] = thresh_met;
                if (!master_en) inc_comb[i] = 6'd0;
                else if (sel_arr[i][18]) inc_comb[i] = {5'd0, cond_now[i] && !prev_cond_q[i]};
                else inc_comb[i] = {5'd0, cond_now[i]};
            end
        end
        pmc_inc0 = inc_comb[0];
        pmc_inc1 = inc_comb[1];
    end

    // Non-pipelined PMU edge-detection history.
    always_ff @(posedge clk) begin : pmu_edge_hist
        if (!reset_n) begin
            prev_cond_q[0] <= 1'b0;
            prev_cond_q[1] <= 1'b0;
        end else begin
            prev_cond_q[0] <= cond_now[0];
            prev_cond_q[1] <= cond_now[1];
        end
    end
endmodule
