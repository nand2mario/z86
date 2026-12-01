// Stage 33 operand handoff after RS dispatch for integer and store-data ports.
// LDA/STA skip this slot and latch in the AGU. Consume and refill may coincide;
// clear wins over both. A stalled payload cannot depend on the RS row, which
// is released on input acceptance.
module execute_slot
    import z86_pkg::*;
(
    input  logic               clk,
    input  logic               reset_n,
    input  logic               clear,
    input  logic               input_valid,
    output logic               input_ready,
    input  execution_payload_t input_payload,
    output logic               valid,
    input  logic               consume,
    output execution_payload_t payload
);
    (* extract_reset = "no" *) execution_payload_t payload_q;
    // Cap fanout of hot EU decode/width controls and low operand A bits
    // (`u.size` previously reached fo=385; `a[4]` reached fo=408 / 1.69 ns driving crbus+ALU+shifter).
    (* extract_reset = "no", max_fanout = 32 *) logic [1:0] u_size_q;
    (* extract_reset = "no", max_fanout = 32 *) logic [4:0] u_op_q;
    (* extract_reset = "no", max_fanout = 32 *) kind_t      u_kind_q;
    (* extract_reset = "no", max_fanout = 32 *) logic [7:0] a_lo_q;

    assign input_ready = !valid || consume;
    // 33: capture 1-bit slot ownership on `clear`/`input_valid`, keeping late
    // Stage-32 `execution_capture` and `clear` off the ~210 payload FF `CE`/`R` pins.
    always_ff @(posedge clk) begin : capture_valid
        if (!reset_n || clear)
            valid <= 1'b0;
        else if (input_ready)
            valid <= input_valid;
    end
    // 33: capture dispatched EU payload unconditionally whenever slot is free/draining (`input_ready`).
    always_ff @(posedge clk) begin : capture_slot
`ifndef SYNTHESIS
        if (!reset_n) begin
            payload_q <= '0;
            u_size_q  <= 2'd0;
            u_op_q    <= 5'd0;
            u_kind_q  <= kind_t'('0);
            a_lo_q    <= 8'd0;
        end else
`endif
        if (input_ready) begin
            payload_q <= input_payload;
            u_size_q  <= input_payload.u.size;
            u_op_q    <= input_payload.u.op;
            u_kind_q  <= input_payload.u.kind;
            a_lo_q    <= input_payload.a[7:0];
        end
    end
    // 33: present captured payload using fanout-capped control registers.
    always_comb begin : drive_payload
        payload        = payload_q;
        payload.u.size = u_size_q;
        payload.u.op   = u_op_q;
        payload.u.kind = u_kind_q;
        payload.a[7:0] = a_lo_q;
    end
endmodule
