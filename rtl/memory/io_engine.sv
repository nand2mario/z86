// Scalar nonspeculative I/O transaction owner.
// Shen & Lipasti §7.6.2 / US5751983 Fig. 6: memory ordering permission
// precedes external issue. z86 shares its memory transport with scalar I/O.
// Preserve accepted requests across recovery; only their returned completion
// may be discarded by the full-tag live check. No speculative clear input.
module io_engine
    import z86_pkg::*;
    import z86_memory_pkg::*;
(
    input  logic              clk,
    input  logic              reset_n,
    input  logic              launch,
    output logic              launch_ready,
    input  memory_execution_t operation,
    input  logic [31:0]       launch_data,
    input  logic              accepted,
    input  logic              response_valid,
    input  logic [31:0]       response_tag,
    input  logic [31:0]       response_data,
    output logic              request_valid,
    output memory_request_t   request,
    output logic              completion_valid,
    output writeback_t        candidate,
    input  logic              completion_live,
    input  logic              grant,
    output logic              paired_complete,
    output uop_tag_t          paired_macro,
    output logic              drained
);
    typedef struct packed {
        uop_tag_t tag, macrotag;
        logic [31:0] address, value, result;
        logic pending, waiting, write, complete, paired;
        logic [1:0] size;
        logic [2:0] progress;
    } io_state_t;
    (* extract_reset = "no" *) io_state_t state_q;
    io_state_t state_d, progress_state;
    assign launch_ready = !state_q.pending;
    assign drained = !state_q.pending;
    assign completion_valid = state_q.pending && state_q.complete && completion_live;
    assign paired_complete = grant && state_q.paired;
    assign paired_macro = state_q.macrotag;
    // 83: format completed I/O read result onto the 64-bit writeback bus.
    always_comb begin
        candidate = '0;
        candidate.tag = state_q.tag;
        candidate.data = {32'd0, state_q.result};
    end
    // 41/42: advance response state from registered `state_q` without routing `accepted`
    // (`d_ready`) through the response/fragment address adders. Real bus/cache responses
    // always arrive >= 1 cycle after acceptance.
    always_comb begin : response_progress
        logic [31:0] address;
        int bytes_left;
        progress_state = state_q;
        address = 0;
        bytes_left = 0;
        if (response_valid && state_q.pending && state_q.waiting &&
            32'(state_q.tag) == response_tag) begin
            address = state_q.address + 32'(state_q.progress);
            bytes_left = (1 << state_q.size) - int'(state_q.progress);
            if (bytes_left > 4 - int'(address & 3)) bytes_left = 4 - int'(address & 3);
            for (int z = 0; z < 4; z++)
                if (z < bytes_left)
                    progress_state.result[(int'(state_q.progress)+z)*8+:8] =
                        response_data[(int'(address&3)+z)*8+:8];
            progress_state.progress += 3'(bytes_left);
            progress_state.waiting = 0;
            if (int'(progress_state.progress) == (1 << state_q.size)) progress_state.complete = 1;
        end
    end
    // 41/42: form next I/O fragment strictly from registered/response state (independent of `accepted`).
    always_comb begin : next_fragment
        logic [31:0] address;
        address = progress_state.address + 32'(progress_state.progress);
        request_valid = progress_state.pending && !progress_state.waiting && !progress_state.complete;
        request = '0;
        request.owner = MEMORY_IO;
        request.tag = progress_state.tag;
        request.address = address & 32'hfffffffc;
        request.data = {32'd0, (progress_state.value >> (progress_state.progress * 8)) << (address[1:0] * 8)};
        request.be = {4'd0, 4'(((1 << ((1 << progress_state.size) - int'(progress_state.progress))) - 1) << address[1:0])};
        request.write = progress_state.write;
        request.io = 1;
        request.bypass = 1;
    end
    // 41/42: capture launched I/O request, mark accepted fragments waiting, and retire completed state.
    always_comb begin
        state_d = progress_state;
        if (accepted) state_d.waiting = 1'b1;
        if (launch) begin
            state_d.pending = 1;
            state_d.complete = 0;
            state_d.tag = operation.tag;
            state_d.macrotag = operation.macrotag;
            state_d.address = operation.address;
            state_d.value = launch_data;
            state_d.write = operation.op inside {IO_WRITE, IO_WRITE_PAIRED};
            state_d.paired = operation.op inside {IO_WRITE_PAIRED, IO_READ_PAIRED};
            state_d.size = operation.size;
            state_d.progress = 0;
            state_d.result = 0;
        end
        if (grant || (state_q.pending && state_q.complete && !completion_live)) begin
            state_d.pending = 0;
            state_d.complete = 0;
        end
    end
    // 41/42/83: reset only I/O lifecycle control bits; keep 130-bit payload FFs resetless.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            state_q.pending  <= 1'b0;
            state_q.waiting  <= 1'b0;
            state_q.complete <= 1'b0;
            state_q.paired   <= 1'b0;
            state_q.write    <= 1'b0;
            state_q.size     <= 2'd0;
            state_q.progress <= 3'd0;
        end else begin
            state_q <= state_d;
            if (launch) assert (launch_ready) else $fatal(1, "IO launched over a live transaction");
        end
    end
endmodule
