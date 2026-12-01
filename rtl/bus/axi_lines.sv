// AXI4 line transport with pipelined fills (v16 M4): 64-byte read bursts
// (four 128-bit INCR beats) issued while earlier ones are outstanding, and
// one dirty writeback at a time, for the non-blocking L2 (memory/l2_cache.sv).
// All reads use ID 0, so AXI returns them in issue order; a FIFO of the
// requesters' miss-buffer indices names each returning burst. AXI4 is ARM's
// AMBA interface, not a vendor one. The physical base is captured at
// acceptance; the owner must flush before changing allocations. Only a
// successful B response lets the cache release dirty ownership; the owner
// holds writeback_line stable from acceptance until writeback_done.
module axi_lines #(
    parameter integer OUTSTANDING = 4,
    parameter integer ID_BITS = 2
) (
    input  logic                clk,
    input  logic                reset_n,
    input  logic [39:0]         memory_base,
    // Fill requests, each named by its miss buffer.
    input  logic                read_valid,
    output logic                read_ready,
    input  logic [31:0]         read_address,
    input  logic [ID_BITS-1:0]  read_owner,
    // Fill beats, in issue order: the owner, the beat index and the data.
    output logic                beat_valid,
    output logic [ID_BITS-1:0]  beat_owner,
    output logic [1:0]          beat_index,
    output logic [127:0]        beat_data,
    output logic                beat_error,
    input  logic                writeback_valid,
    output logic                writeback_ready,
    input  logic [31:0]         writeback_address,
    input  logic [511:0]        writeback_line,
    output logic                writeback_done,
    output logic                writeback_error,
    output logic                idle,
    output logic [39:0]         araddr, awaddr,
    output logic [7:0]          arlen, awlen,
    output logic [2:0]          arsize, awsize,
    output logic [1:0]          arburst, awburst,
    output logic                arvalid, awvalid,
    input  logic                arready, awready,
    input  logic [127:0]        rdata,
    input  logic [1:0]          rresp, bresp,
    input  logic                rvalid, rlast, bvalid,
    output logic                rready, bready,
    output logic [127:0]        wdata,
    output logic [15:0]         wstrb,
    output logic                wvalid, wlast,
    input  logic                wready
);
    localparam integer COUNT_BITS = $clog2(OUTSTANDING + 1);
    logic ar_pending;
    logic [ID_BITS-1:0] owners [OUTSTANDING];
    logic [$clog2(OUTSTANDING)-1:0] owner_head, owner_tail;
    logic [COUNT_BITS-1:0] outstanding;
    logic [1:0] read_beat;
    logic wr_active, wr_address_sent, wr_data_sent;
    logic [1:0] wr_beat;
    assign read_ready = reset_n && !ar_pending && 32'(outstanding) < OUTSTANDING;
    assign writeback_ready = reset_n && !wr_active;
    assign idle = !ar_pending && outstanding == 0 && !wr_active;
    assign arlen = 3; assign awlen = 3;
    assign arsize = 4; assign awsize = 4;
    assign arburst = 1; assign awburst = 1;
    assign arvalid = ar_pending;
    assign rready = outstanding != 0;
    assign beat_valid = rvalid && rready;
    assign beat_owner = owners[owner_head];
    assign beat_index = read_beat;
    assign beat_data = rdata;
    assign beat_error = rresp != 0 || rlast != (read_beat == 3);
    assign awvalid = wr_active && !wr_address_sent;
    assign bready = wr_active && wr_address_sent && wr_data_sent;
    assign wvalid = wr_active && !wr_data_sent;
    assign wdata = writeback_line[wr_beat*128+:128];
    assign wstrb = 16'hffff;
    assign wlast = wr_beat == 3;

    // Non-pipelined control: the address handshake, the owner FIFO of
    // outstanding bursts and the writeback channel.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            ar_pending <= 0; araddr <= 0; owner_head <= 0; owner_tail <= 0;
            outstanding <= 0; read_beat <= 0;
            for (int e = 0; e < OUTSTANDING; e++) owners[e] <= 0;
            wr_active <= 0; wr_address_sent <= 0; wr_data_sent <= 0; wr_beat <= 0;
            writeback_done <= 0; writeback_error <= 0; awaddr <= 0;
        end else begin
            logic [COUNT_BITS-1:0] count;
            count = outstanding;
            writeback_done <= 0;
            if (read_valid && read_ready) begin
                ar_pending <= 1;
                araddr <= memory_base + {8'b0, read_address[31:6], 6'b0};
                owners[owner_tail] <= read_owner;
                owner_tail <= owner_tail + 1'b1;
                count = count + 1'b1;
            end
            if (arvalid && arready) ar_pending <= 0;
            if (beat_valid) begin
                read_beat <= read_beat + 1'b1;
                if (rlast || read_beat == 3) begin
                    read_beat <= 0;
                    owner_head <= owner_head + 1'b1;
                    count = count - 1'b1;
                end
            end
            outstanding <= count;
            if (writeback_valid && writeback_ready) begin
                wr_active <= 1; wr_address_sent <= 0; wr_data_sent <= 0; wr_beat <= 0;
                awaddr <= memory_base + {8'b0, writeback_address[31:6], 6'b0};
            end
            if (awvalid && awready) wr_address_sent <= 1;
            if (wvalid && wready) begin
                if (wlast) wr_data_sent <= 1;
                else wr_beat <= wr_beat + 1'b1;
            end
            if (bvalid && bready) begin
                writeback_done <= 1; writeback_error <= bresp != 0; wr_active <= 0;
            end
        end
    end
endmodule
