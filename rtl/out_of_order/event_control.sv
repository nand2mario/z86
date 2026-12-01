// Retirement-selected MS assist: Shen & Lipasti §§7.5.1.1–7.5.1.2;
// US5586278 Figs. 4A–4B, exception/interrupt recovery paths. Authored narrow
// implementation: one event record; drain old owners before MS injection.
// This controller selects events, never executes an x86 instruction or frame.
// z86 samples the INTR level one clock before current-boundary qualification;
// this FPGA input cut is authored, not an exact P6 interrupt-latency claim.
module event_control (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        init_valid,
    input  logic        code32,
    input  logic        diagnostic_events,
    input  logic        fault_request,
    input  logic        assist_request,
    input  logic        software_request,
    input  logic [7:0]  requested_vector,
    input  logic [31:0] committed_ip,
    input  logic [4:0]  software_length,
    input  logic [4:0]  assist_length,
    input  logic        boundary,
    input  logic        halted,
    input  logic        debug_trap,
    input  logic        debugctl_btf,
    input  logic        interrupt_shadow,
    input  logic        debug_shadow,
    input  logic [31:0] eflags,
    input  logic        intr,
    input  logic        nmi,
    input  logic        iret_begin,
    input  logic        drained,
    input  logic        published,
    input  logic        post_commit_fault,
    output logic        busy,
    output logic        running,
    output logic        hold_retirement,
    output logic        flush,
    output logic        taking_debug,
    output logic        event_entry_btf,
    output logic        df_escalated,
    output logic        inject_valid,
    input  logic        inject_ready,
    output logic [7:0]  vector,
    output logic [31:0] saved_ip,
    output logic [4:0]  length,
    output logic        software,
    output logic        fault_delivery,
    output logic        ack_valid,
    input  logic        ack_ready,
    input  logic        ack_response,
    input  logic [7:0]  ack_vector,
    output logic        shutdown,
    output logic        delivered,
    input  logic        smc_busy = 1'b0
);
    typedef enum logic [2:0] {IDLE, DRAIN, ACK, WAIT_ACK, INJECT, RUN, SHUTDOWN} state_t;
    state_t state;
    logic nmi_previous, nmi_pending, nmi_blocked, needs_ack;
    logic intr_q;
    logic exception_event, assist_q;
    logic take_nmi, take_irq, take_debug, take_async, escalate_df;
    function automatic logic contributory(input logic [7:0] v);
        return v inside {8'd0, 8'd10, 8'd11, 8'd12, 8'd13};
    endfunction
    assign escalate_df = exception_event &&
        ((contributory(vector) && contributory(requested_vector)) ||
         (vector == 8'd14 && (contributory(requested_vector) || requested_vector == 8'd14)));
    assign running = state == RUN;
    assign busy = state != IDLE;
    // Hold retirement while an event drains/injects OR while a pending boundary
    // debug trap (#DB from TF/watchpoint) waits for `smc_busy` to clear so the
    // CPU stays at the exact architectural boundary and never drops the trap.
    assign hold_retirement = (busy && !running) || (!diagnostic_events && state == IDLE && take_debug);
    assign take_nmi = nmi_pending && !nmi_blocked;
    assign take_irq = intr_q && eflags[9] && !interrupt_shadow && !take_nmi;
    assign take_debug = debug_trap && !debug_shadow;
    assign take_async = !diagnostic_events && !smc_busy && state == IDLE &&
        (take_debug || ((boundary || halted) && (take_nmi || take_irq)));
    assign flush = take_async;
    assign taking_debug = take_async && take_debug;
    assign inject_valid = state == INJECT;
    assign ack_valid = state == ACK;
    assign shutdown = state == SHUTDOWN;
    // External IRQ sampling precedes stage-93 event selection. Only the pin
    // is sampled: IF/shadow and boundary checks use current committed state.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) intr_q <= 0;
        else intr_q <= intr;
    end

    // 93 event capture / drain and MS delivery control. Precise faults and
    // software events override ordinary state progress on the accepting edge.
    always_ff @(posedge clk) begin
        if (!reset_n || init_valid) begin
            state <= IDLE;
            vector <= 0;
            saved_ip <= 0;
            length <= 0;
            software <= 0;
            nmi_previous <= 0;
            nmi_pending <= 0;
            nmi_blocked <= 0;
            needs_ack <= 0;
            delivered <= 0;
            exception_event <= 0;
            fault_delivery <= 0;
            assist_q <= 0;
            event_entry_btf <= 0;
            df_escalated <= 0;
        end else begin
            nmi_previous <= nmi;
            if (nmi && !nmi_previous) nmi_pending <= 1;
            if (iret_begin) nmi_blocked <= 0;
            delivered <= published && running;
            case (state)
                DRAIN: if (drained) state <= needs_ack ? ACK : INJECT;
                ACK: if (ack_ready) state <= WAIT_ACK;
                WAIT_ACK: if (ack_response) begin
                    vector <= ack_vector;
                    state <= INJECT;
                end
                INJECT: if (inject_ready) begin
                    state <= assist_q ? IDLE : RUN;
                    assist_q <= 0;
                end
                RUN: if (published) begin
                    state <= IDLE;
                    event_entry_btf <= 0;
                    df_escalated <= 0;
                end
                default: ;
            endcase
            if (assist_request) begin
                state <= DRAIN;
                needs_ack <= 0;
                assist_q <= 1;
                software <= 0;
                fault_delivery <= 0;
                df_escalated <= 0;
                saved_ip <= (committed_ip + 32'(assist_length)) & (code32 ? 32'hffff_ffff : 32'h0000_ffff);
                length <= assist_length;
                vector <= requested_vector;
            end else if (fault_request || software_request || take_async) begin
                assist_q <= 0;
                state <= DRAIN;
                needs_ack <= take_async && take_irq && !take_debug;
                if (state == IDLE) begin
                    saved_ip <= (committed_ip + (software_request ? 32'(software_length) : 32'd0)) &
                        (code32 ? 32'hffff_ffff : 32'h0000_ffff);
                    length <= software_request ? software_length : 5'd0;
                    software <= software_request;
                    exception_event <= fault_request || take_debug;
                    fault_delivery <= fault_request;
                    df_escalated <= 0;
                    event_entry_btf <= eflags[8] && debugctl_btf &&
                        !(take_async && take_debug) &&
                        !(fault_request && requested_vector == 8'd1);
                    vector <= fault_request || software_request ? requested_vector :
                        take_debug ? 8'd1 : take_nmi ? 8'd2 : 8'd0;
                end else if (fault_request && running) begin
                    // A fault during delivery replaces the pending event. Contributory
                    // or #PF combinations escalate into #DF(0) per IA-32 Table 5-4;
                    // failure of #DF shuts down.
                    software <= 0;
                    if (post_commit_fault)
                        saved_ip <= committed_ip & (code32 ? 32'hffff_ffff : 32'h0000_ffff);
                    else if (software)
                        saved_ip <= (saved_ip - 32'(length)) & (code32 ? 32'hffff_ffff : 32'h0000_ffff);
                    length <= 0;
                    vector <= escalate_df ? 8'd8 : requested_vector;
                    df_escalated <= escalate_df;
                    if (requested_vector == 8'd1 && !escalate_df)
                        event_entry_btf <= 0;
                    if (exception_event && vector == 8'd8) state <= SHUTDOWN;
                    exception_event <= 1;
                    fault_delivery <= 1;
                end
                if (take_async && take_nmi && !take_debug) begin
                    nmi_pending <= 0;
                    nmi_blocked <= 1;
                end
            end
        end
    end
endmodule
