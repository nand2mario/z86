// Stages 40–41: one held MOB retry payload. Eligibility and age selection precede the
// register; forwarding and request construction consume only the held payload.
// Chapter 7 §7.6.2 / US5751983 Fig. 6: an unblocked load can continue;
// replay is for blocked attempts. Keep a register between forwarding and the
// request, but update a successful partial result here instead of reselecting it.
// The LB allocates in program order as a circular FIFO and releases an ordered
// prefix at its head, so the oldest eligible load is the first eligible row at
// or after `head` (v14 M1); simulation checks that against the tag order.
module memory_retry
    import z86_pkg::*;
    import z86_memory_pkg::*;
#(
    parameter int LOADS             = NL,
    parameter int INDEX_BITS        = $clog2(LOADS),
    parameter bit USE_DATA_OVERRIDE = 1'b0,
    parameter bit OMIT_DATA         = 1'b0
) (
    input  logic                  clk,
    input  logic                  reset_n,
    input  logic                  clear,
    input  logic [LOADS-1:0]      eligible,
    input  logic [INDEX_BITS-1:0] head,
    input  load_dispatch_t        candidates[LOADS],
    output logic [INDEX_BITS-1:0] next_index_out,
    input  logic [63:0]           next_data_override = 64'd0,
    output logic                  valid,
    output logic [INDEX_BITS-1:0] index,
    output load_dispatch_t        payload,
    input  logic                  consume,
    input  logic                  forward_valid,
    input  logic [63:0]           forward_data,
    input  logic [7:0]            forward_have
);
    logic [LOADS-1:0] available;
    logic next_valid;
    logic [INDEX_BITS-1:0] next_index;
    load_dispatch_t next_payload;
    (* max_fanout = 32 *) load_dispatch_t payload_q;
    assign payload        = payload_q;
    assign next_index_out = next_index;

    function automatic logic [INDEX_BITS-1:0] lb_add_wrap(
        input logic [INDEX_BITS-1:0] base_idx,
        input int unsigned delta
    );
        int unsigned sum;
        sum = int'(base_idx) + delta;
        return INDEX_BITS'(sum >= LOADS ? sum - LOADS : sum);
    endfunction

    // 40: the oldest eligible load, by LB position from its head.
    // Encode the binary winner index directly so `candidates[next_index]`
    // synthesizes as a compact MUXF8 tree instead of an NL-way 153-bit OR-mux.
    always_comb begin : select_oldest_retry
        logic [INDEX_BITS-1:0] row;
        available = eligible;
        // A consuming operation updates its LB entry at this edge. Do not
        // recapture the old entry before that update has crossed a register.
        if (valid) available[index] = 0;
        next_valid = |available;
        next_index = '0;
        for (int offset = LOADS - 1; offset >= 0; offset--) begin
            row = lb_add_wrap(head, offset);
            if (available[row]) next_index = row;
        end
    end
    // 40: mux selected retry candidate metadata and optional external LUTRAM data.
    always_comb begin : select_next_payload
        next_payload = candidates[next_index];
        if (OMIT_DATA) begin
            next_payload.data = 64'd0;
            next_payload.have = 8'd0;
        end else if (USE_DATA_OVERRIDE) begin
            next_payload.data = next_data_override;
        end
    end

`ifndef SYNTHESIS
    // 40 simulation check: the positional winner is the minimum tag among the
    // available rows, as the replaced tag matrix selected it.
    always_ff @(posedge clk) if (reset_n && !clear && next_valid)
        for (int other = 0; other < LOADS; other++)
            if (available[other] && INDEX_BITS'(other) != next_index)
                assert (candidates[other].tag > next_payload.tag)
                    else $fatal(1, "LB position order disagrees with load tag order");
`endif
    // 40 -> 41: hold the selected payload; a forwarding update refines it.
    always_ff @(posedge clk) begin
        if (!reset_n || clear) begin
            valid <= 0;
            index <= '0;
            payload_q <= '0;
        end else if (forward_valid) begin
            if (!OMIT_DATA) begin
                payload_q.data <= forward_data;
                payload_q.have <= forward_have;
            end
            payload_q.forward_checked <= 1;
            assert (valid && !consume && !payload_q.forward_checked)
                else $fatal(1, "Forwarding update lacks an unchecked dispatch owner");
        end else if (!valid || consume) begin
            valid <= next_valid;
            if (next_valid) begin
                index <= next_index;
                payload_q <= next_payload;
            end
        end
    end
endmodule
