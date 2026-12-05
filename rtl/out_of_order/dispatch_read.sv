// Stage 32: held RS dispatch tokens, operand read/bypass and EU handoff.
// US5721855 Fig. 14 "Dispatch": dispatched micro-ops leave RS buffer 1410 for
// the execution units, and an accepted transfer clears the entry valid bit
// (rs_release). Signal map: token → dispatch_valid/index/tag; row read →
// rs_entries[dispatch_index] (integer port: integer_preview with the 1450 WB
// bypass) plus rs_dispatch_control; handoff → execution_capture/input.
// Shen & Lipasti §7.4.1 / Fig. 7.14; US5519864 scheduling/dispatch design.
// Fig. 7.14: five RS ports (IEU0, IEU1/JEU, AGU0 load address, AGU1 store
// address, STD). z86 keeps one integer path (P6 0+1), splits the two address
// AGUs (LDA on port 1 with z86 IO/CHECK/SEG; STA on port 2), and keeps P6
// port 4 STD into the MOB/SDB. STD is store data; it does not enter an AGU.
// Stage-31 scheduling and this dispatch helper belong to rs. Integer/STD capture
// a held operand slot. LDA/STA present RS operands in 32
// and latch them in the one-stage AGU (Fig. 7.4 pipe 33 / US5721855 Fig. 24a).
module dispatch_read
    import z86_pkg::*;
(
    input  logic                        clk,
    input  logic                        reset_n,
    input  logic                        init_valid,
    input  logic                        rat_clear,
    input  logic                        faulted,
    input  logic                        halted,
    input  logic                        recovery_active,
    input  uop_tag_t                    recovery_cutoff,

    input  rs_entry_t                   rs_entries[NS],
    input  rs_entry_t                   preview_entries[3],
    // Stage 32 controls read from RS distributed RAM at dispatch_index.
    input  execute_t                    rs_dispatch_control[DISPATCH_PORTS],
    input  logic [1:0]                  rs_control_lane[NS],
    output logic [1:0]                  dispatch_control_lane[DISPATCH_PORTS],
    input  logic [31:0]                 agu_a_data[2],
    input  logic [63:0]                 agu_b_data[2],
    input  logic [1:0]                  agu_a_ready = 2'b11,
    input  logic [1:0]                  agu_b_ready = 2'b11,
    input  logic [1:0]                  agu_f_ready = 2'b11,
    input  logic [1:0]                  agu_a_device = 2'b00,
    output logic [NS-1:0]              rs_release,
    output logic [$clog2(NS)-1:0]      preview_index[3],
    input  logic [NS-1:0]              rs_resident,
    input  logic [NS-1:0]              rs_int0_available,
    input  logic [NS-1:0]              rs_int1_available,
    input  logic [NS-1:0]              rs_mem_available,
    input  logic [NS-1:0]              rs_sta_available,
    input  logic [NS-1:0]              rs_std_available,
    input  logic [DISPATCH_PORTS-1:0] rs_selected_valid,
    input  logic [$clog2(NS)-1:0]     rs_selected[DISPATCH_PORTS],
    output logic [DISPATCH_PORTS-1:0] dispatch_valid,
    output logic [DISPATCH_PORTS-1:0] dispatch_ready_out,
    output logic [$clog2(NS)-1:0]     dispatch_index[DISPATCH_PORTS],
    output logic                      ordered_issue,

    output uop_tag_t                  dispatch_tag[DISPATCH_PORTS],
    input  uop_tag_t                  dispatch_macro[DISPATCH_PORTS],
    input  logic [DISPATCH_PORTS-1:0] dispatch_live,

    input  logic [31:0] macro_dispatch_nextip,
    input  logic [31:0] macro_dispatch_nlip,
    input  logic [31:0] macro_dispatch_predicted,
    input  logic        macro_dispatch_conditional,
    input  logic        macro_dispatch_streaming,
    input  logic [1:0]  macro_dispatch_branch_type,
    input  logic [4:0]  macro_dispatch_rsb_used,
    input  logic [10:0] macro_dispatch_train_ghr,
    input  logic [10:0] macro_dispatch_restore_ghr,
    input  logic [31:0] macro_dispatch_branch_target,
    input  uop_tag_t    macro_dispatch_last_tag,
    output logic [31:0] branch_nextip_q,
    output logic [31:0] branch_nlip_q,
    output logic [31:0] branch_prediction_q,
    output logic        branch_conditional_q,
    output logic        branch_streaming_q,
    output logic [1:0]  branch_type_q,
    output logic [4:0]  branch_rsb_used_q,
    output logic [10:0] branch_train_ghr_q,
    output logic [10:0] branch_restore_ghr_q,
    output logic [31:0] branch_static_target_q,
    output uop_tag_t    branch_last_tag_q,

    output logic [DISPATCH_PORTS-1:0] execution_valid,
    output logic [DISPATCH_PORTS-1:0] execution_kill,
    output execution_payload_t        execution_payload[DISPATCH_PORTS],
    input  logic [DISPATCH_PORTS-1:0] execution_consume,
    // LDA/STA skip the operand slot: stage 32 presents RS operands, stage 33
    // is the AGU latch (US5721855 Fig. 24a). Integer and STD keep a slot.
    input  logic                      lda_ready,
    input  logic                      sta_ready,
    output logic [DISPATCH_PORTS-1:0] execution_capture,
    output execution_payload_t        execution_input[DISPATCH_PORTS],
    output logic                      drained
);
    logic [DISPATCH_PORTS-1:0] dispatch_release, dispatch_ready;
    logic [DISPATCH_PORTS-1:0] execution_ready, capture_eligible;

    // Simulation experiment only: retain the P6-style datapath/resources, but
    // require program-order RS-to-operand dispatch instead of §7.4.1's ready
    // selection. Completion, MOB service and retirement are unchanged.
    // This is an authored comparison control, not an alternative P6 scheduler.
`ifndef SYNTHESIS
    bit compare_issue;
    int ordered_wait_cycles = 0;
    int dispatch_count = 0;
    initial begin
        ordered_issue = $test$plusargs("z86_ordered_issue");
        compare_issue = ordered_issue || $test$plusargs("z86_compare_issue");
    end
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid && !rat_clear && !halted && !faulted) begin
            if (ordered_issue && (|rs_resident) && !(|execution_capture))
                ordered_wait_cycles <= ordered_wait_cycles + 1;
            for (int p = 0; p < DISPATCH_PORTS; p++) begin
                if (execution_capture[p]) begin
                    dispatch_count <= dispatch_count + $countones(execution_capture);
                    if (ordered_issue) begin
                        for (int row = 0; row < NS; row++) begin
                            assert (!rs_entries[row].valid || rs_release[row] ||
                                    rs_entries[row].tag >= dispatch_tag[p])
                                else $fatal(1, "Ordered control dispatched past an older RS owner");
                        end
                    end
                end
            end
        end
    end
    final $display("P6_ISSUE_CONTROL ordered=%0d matched=%0d dispatches=%0d wait_cycles=%0d",
                   ordered_issue, compare_issue, dispatch_count, ordered_wait_cycles);
`endif
`ifdef SYNTHESIS
    assign ordered_issue = 1'b0;
`endif

    assign drained = !(|dispatch_valid) && !(|execution_valid);
    assign dispatch_ready_out = dispatch_ready;
    assign preview_index[0] = dispatch_index[PORT_P0];
    assign preview_index[1] = dispatch_index[PORT_P1];
    assign preview_index[2] = dispatch_index[PORT_P4];
    for (genvar port_index = 0; port_index < DISPATCH_PORTS; port_index++) begin : dispatch_ports
        localparam bit PORT_UNUSED = (SINGLE_ALU && port_index == PORT_P1) ||
                                     (SHARED_AGU && port_index == PORT_P3);
        if (PORT_UNUSED) begin : unused_dispatch_port
            assign execution_ready[port_index]      = 1'b0;
            assign execution_valid[port_index]      = 1'b0;
            assign execution_payload[port_index]    = '0;
            assign execution_kill[port_index]       = 1'b0;
            assign capture_eligible[port_index]     = 1'b0;
            assign execution_capture[port_index]    = 1'b0;
            assign execution_input[port_index]      = '0;
            assign dispatch_ready[port_index]       = 1'b0;
            assign dispatch_valid[port_index]       = 1'b0;
            assign dispatch_index[port_index]       = '0;
            assign dispatch_tag[port_index]         = '0;
            assign dispatch_control_lane[port_index] = '0;
            assign dispatch_release[port_index]     = 1'b0;
        end else begin : active_dispatch_port
        localparam bit HAS_SLOT = port_index == PORT_P0 || port_index == PORT_P1 || port_index == PORT_P4;
        localparam int PREVIEW_IDX = port_index == PORT_P0 ? 0 : port_index == PORT_P1 ? 1 : 2;
        rs_entry_t dispatch_entry;
        logic sources_ready;
        // 32: FF operands/identity from the row (execute_slot ports P0/P1/P4
        // with WB + Stage-33 EU bypass), execute controls from distributed RAM.
        always_comb begin
            dispatch_entry = HAS_SLOT ? preview_entries[PREVIEW_IDX] : rs_entries[dispatch_index[port_index]];
            if (port_index == PORT_P2) begin
                dispatch_entry.a.data   = {32'd0, agu_a_data[0]};
                dispatch_entry.a.ready  = agu_a_ready[0];
                dispatch_entry.a.device = agu_a_device[0];
                dispatch_entry.b.data   = agu_b_data[0];
                dispatch_entry.b.ready  = agu_b_ready[0];
                dispatch_entry.f.ready  = agu_f_ready[0];
            end else if (port_index == PORT_P3) begin
                dispatch_entry.a.data   = {32'd0, agu_a_data[1]};
                dispatch_entry.a.ready  = agu_a_ready[1];
                dispatch_entry.a.device = agu_a_device[1];
                dispatch_entry.b.data   = agu_b_data[1];
                dispatch_entry.b.ready  = agu_b_ready[1];
                dispatch_entry.f.ready  = agu_f_ready[1];
            end
            dispatch_entry.u = rs_dispatch_control[port_index];
            sources_ready = dispatch_entry.a.ready && dispatch_entry.b.ready && dispatch_entry.f.ready;
        end
        if (HAS_SLOT) begin : operand_slot
            execute_slot operands (
                .clk,
                .reset_n,
                .clear         (init_valid || rat_clear || execution_kill[port_index]),
                .input_valid   (execution_capture[port_index]),
                .input_ready   (execution_ready[port_index]),
                .input_payload (execution_input[port_index]),
                .valid         (execution_valid[port_index]),
                .consume       (execution_consume[port_index]),
                .payload       (execution_payload[port_index])
            );
        end else begin : agu_stage33
            // Port 2 (LDA) / Port 3 (STA): RS operands feed the AGU register directly.
            assign execution_ready[port_index] = port_index == PORT_P2 ? lda_ready : sta_ready;
            assign execution_valid[port_index] = 1'b0;
            assign execution_payload[port_index] = '0;
        end
        // §7.5.1.1: the EU owns its allocated PDst until it writes a result.
        // An operand slot cannot retire before transferring that result, and
        // clear/recovery explicitly kills the slot. Do not re-read ROB validity
        // ahead of EU eligibility and the shared WB arbitration/ready network.
        assign execution_kill[port_index] = execution_valid[port_index] &&
            (faulted || halted ||
             (recovery_active && execution_payload[port_index].tag > recovery_cutoff));
        // RS retains an unfinished ROB owner until this handoff. Its valid/full
        // tag and recovery gate authorize dispatch; avoid a second indexed ROB
        // validity read in the capture enable (chapter 7 §7.4.1.2).
        assign capture_eligible[port_index] = reset_n && !init_valid && !rat_clear && dispatch_valid[port_index] &&
            execution_ready[port_index] && !execution_kill[port_index] &&
            sources_ready &&
            (port_index == PORT_P0 ? rs_int0_available[dispatch_index[port_index]] :
             port_index == PORT_P1 ? rs_int1_available[dispatch_index[port_index]] :
             port_index == PORT_P2 ? (SHARED_AGU ? (rs_mem_available[dispatch_index[port_index]] || rs_sta_available[dispatch_index[port_index]])
                                                 : rs_mem_available[dispatch_index[port_index]]) :
             port_index == PORT_P3 ? (!SHARED_AGU && rs_sta_available[dispatch_index[port_index]]) :
             rs_std_available[dispatch_index[port_index]]);
`ifndef SYNTHESIS
        assign execution_capture[port_index] = capture_eligible[port_index] &&
            (!compare_issue ||
             (capture_eligible & ((DISPATCH_PORTS'(1) << port_index) - DISPATCH_PORTS'(1))) == '0);
`else
        assign execution_capture[port_index] = capture_eligible[port_index];
`endif
        // Payload selection does not depend on receiver readiness or unit grants.
        // Port 4 (STD) consumes only operand A; Ports 1/2/3 only consume 32-bit operands A and B.
        always_comb begin : dispatch_operands
            logic [63:0] ext_a, ext_b;
            execution_input[port_index] = '0;
            execution_input[port_index].u = dispatch_entry.u;
            execution_input[port_index].u.a = '0;
            execution_input[port_index].u.b = '0;
            execution_input[port_index].tag = dispatch_tag[port_index];
            execution_input[port_index].macrotag = dispatch_macro[port_index];
            ext_a = extract_operand(
                (port_index == PORT_P1 || port_index == PORT_P2 || port_index == PORT_P3) ? {32'd0, dispatch_entry.a.data[31:0]} : dispatch_entry.a.data,
                dispatch_entry.u.a);
            ext_b = extract_operand(
                (port_index == PORT_P1 || port_index == PORT_P2 || port_index == PORT_P3) ? {32'd0, dispatch_entry.b.data[31:0]} : dispatch_entry.b.data,
                dispatch_entry.u.b);
            execution_input[port_index].a = (port_index == PORT_P1 || port_index == PORT_P2 || port_index == PORT_P3) ? {32'd0, ext_a[31:0]} : ext_a;
            execution_input[port_index].a_fp = (port_index == PORT_P0 || port_index == PORT_P4) ? dispatch_entry.a.fp_hi : fp_hi22_t'('0);
            if (port_index != PORT_P4) begin
                execution_input[port_index].b = (port_index == PORT_P1 || port_index == PORT_P2 || port_index == PORT_P3) ? {32'd0, ext_b[31:0]} : ext_b;
                execution_input[port_index].b_fp = (port_index == PORT_P0) ? dispatch_entry.b.fp_hi : fp_hi22_t'('0);
                execution_input[port_index].flags = dispatch_entry.f.data;
                execution_input[port_index].flags_valid = dispatch_entry.f.flags_valid;
                execution_input[port_index].count_packet = dispatch_entry.count_packet;
                execution_input[port_index].device = dispatch_entry.a.device;
            end
        end
`ifndef SYNTHESIS
        // Simulation check: P1 and AGU dispatch ports never consume 64-bit operand A (or 64-bit B on P1/STA).
        always_ff @(posedge clk) if (reset_n && !init_valid && execution_capture[port_index]) begin
            if (port_index == PORT_P1 || port_index == PORT_P2 || port_index == PORT_P3)
                assert (dispatch_entry.u.a.size != 2'd3)
                    else $fatal(1, "Port %0d dispatched 64-bit operand A", port_index);
            if (port_index == PORT_P1 || port_index == PORT_P3)
                assert (dispatch_entry.u.b.size != 2'd3)
                    else $fatal(1, "Port %0d dispatched 64-bit operand B", port_index);
        end
`endif
        dispatch_token #(
            .INDEX_BITS ($clog2(NS)),
            .CTRL_BITS  (2)
        ) stage (
            .clk,
            .reset_n,
            .clear          (init_valid || rat_clear),
            .selected_valid (rs_selected_valid[port_index]),
            .selected_index (rs_selected[port_index]),
            .selected_tag   (rs_entries[rs_selected[port_index]].tag),
            .selected_ctrl  (rs_control_lane[rs_selected[port_index]]),
            .selected_ready (dispatch_ready[port_index]),
            .release_token  (dispatch_release[port_index]),
            .token_valid    (dispatch_valid[port_index]),
            .token_index    (dispatch_index[port_index]),
            .token_tag      (dispatch_tag[port_index]),
            .token_ctrl     (dispatch_control_lane[port_index])
        );
        // Release speculative tokens whose producer stalled (!sources_ready) so
        // the row stays in rs_buffer without blocking the dispatch port.
        assign dispatch_release[port_index] = dispatch_valid[port_index] &&
            (rat_clear || execution_capture[port_index] || !sources_ready ||
             !rs_entries[dispatch_index[port_index]].valid ||
             faulted || halted || (recovery_active && dispatch_tag[port_index] > recovery_cutoff));
        always_ff @(posedge clk) begin
            if (reset_n && !init_valid && !rat_clear && dispatch_valid[port_index] &&
                rs_entries[dispatch_index[port_index]].valid) begin
                assert (rs_entries[dispatch_index[port_index]].tag == dispatch_tag[port_index])
                    else $fatal(1, "Dispatch token tag diverged from resident RS row");
            end
            if (reset_n && execution_capture[port_index]) begin
                assert (dispatch_live[port_index] && sources_ready)
                    else $fatal(1, "Dispatch lost its ROB owner or promised source capture");
                assert (dispatch_control_lane[port_index] == rs_control_lane[dispatch_index[port_index]])
                    else $fatal(1, "Pre-registered dispatch_control_lane diverged from rs_control_lane");
                if (port_index == PORT_P2)
                    assert (rs_entries[dispatch_index[port_index]].u.kind != U_STD &&
                            (SHARED_AGU || rs_entries[dispatch_index[port_index]].u.kind != U_STA))
                    else $fatal(1, "STA/STD used the load-address port");
                if (port_index == PORT_P3)
                    assert (rs_entries[dispatch_index[port_index]].u.kind == U_STA)
                    else $fatal(1, "Non-STA used the store-address port");
                if (port_index == PORT_P4)
                    assert (rs_entries[dispatch_index[port_index]].u.kind == U_STD)
                    else $fatal(1, "Non-STD used the store-data port");
            end
        end
        end
    end
    always_comb begin : dispatch_transfer
        rs_release = '0;
        for (int port_index = 0; port_index < DISPATCH_PORTS; port_index++)
        if (execution_capture[port_index]) rs_release[dispatch_index[port_index]] = 1;
    end
    // Chapter 7 §7.4.1.2: each interface releases its own accepted dispatch.
    // Distinct held rows make token refill independent of the other port.
    always_ff @(posedge clk) begin
        if (reset_n && !init_valid) begin
            for (int a = 0; a < DISPATCH_PORTS; a++)
            for (int b = a + 1; b < DISPATCH_PORTS; b++)
                assert (!(dispatch_valid[a] && dispatch_valid[b]) ||
                        dispatch_index[a] != dispatch_index[b])
                    else $fatal(1, "Dispatch ports reserved the same RS row");
        end
    end
    localparam int BR_PORT = SINGLE_ALU ? PORT_P0 : PORT_P1;
    (* max_fanout = 24 *) logic branch_capture_p1;
    (* max_fanout = 32 *) logic [31:0] branch_train_pc_q;
    // Gate solely on BR_PORT's registered slot availability (`!execution_valid || execution_consume`),
    // keeping Stage-32 `execution_capture` off the ~190 branch_*_q FF `CE` pins (`ieu` only reads
    // `branch_*_q` when `execution_valid[BR_PORT] && u.kind == U_BR`).
    assign branch_capture_p1 = !execution_valid[BR_PORT] || execution_consume[BR_PORT];
    assign branch_nlip_q = branch_train_pc_q;
    // 32 -> 33: capture branch context and pre-decremented BTB train PC alongside P1 JEU handoff
    // (resetless in synthesis; `ieu` only reads `branch_*_q` when `execution_valid[BR_PORT] && U_BR`).
    always_ff @(posedge clk) begin : capture_branch_context
`ifndef SYNTHESIS
        if (!reset_n || init_valid) begin
            branch_nextip_q <= 0;
            branch_train_pc_q <= 32'hffff_ffff;
            branch_prediction_q <= 0;
            branch_conditional_q <= 0;
            branch_streaming_q <= 0;
            branch_type_q <= 0;
            branch_rsb_used_q <= 0;
            branch_train_ghr_q <= 11'd0;
            branch_restore_ghr_q <= 11'd0;
            branch_static_target_q <= 0;
            branch_last_tag_q <= 0;
        end else
`endif
        if (branch_capture_p1) begin
            branch_nextip_q <= macro_dispatch_nextip;
            branch_train_pc_q <= macro_dispatch_nlip - 32'd1;
            branch_prediction_q <= macro_dispatch_predicted;
            branch_conditional_q <= macro_dispatch_conditional;
            branch_streaming_q <= macro_dispatch_streaming;
            branch_type_q <= macro_dispatch_branch_type;
            branch_rsb_used_q <= macro_dispatch_rsb_used;
            branch_train_ghr_q <= macro_dispatch_train_ghr;
            branch_restore_ghr_q <= macro_dispatch_restore_ghr;
            branch_static_target_q <= macro_dispatch_branch_target;
            branch_last_tag_q <= macro_dispatch_last_tag;
        end
    end
endmodule
