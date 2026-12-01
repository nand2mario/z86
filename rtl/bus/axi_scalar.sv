// AXI4 uncached single-beat access for the BBL (bbl.sv): a 4-, 8- or 16-byte read
// (AXI size 2, 3 or 4) or a byte-masked write, one at a time, on a 128-bit
// data bus. Writes wait for their B response (WRITE_OUTSTANDING=1),
// whose single-beat requests it reproduces for one client.
module axi_scalar (
    input  logic         clk,
    input  logic         reset_n,
    input  logic [39:0]  memory_base,
    input  logic         request_valid,
    output logic         request_ready,
    input  logic         request_write,
    input  logic [31:0]  request_address,   // aligned to the access size
    input  logic [2:0]   request_size,
    input  logic [127:0] request_data,      // in its byte lanes of the 16-byte word
    input  logic [15:0]  request_mask,
    output logic         response_valid,    // read data: the whole 128-bit beat
    output logic [127:0] response_data,
    output logic         response_error,
    output logic         idle,
    output logic [39:0]  araddr, awaddr,
    output logic [2:0]   arsize, awsize,
    output logic         arvalid, awvalid,
    input  logic         arready, awready,
    input  logic [127:0] rdata,
    input  logic [1:0]   rresp, bresp,
    input  logic         rvalid, rlast, bvalid,
    output logic         rready, bready,
    output logic [127:0] wdata,
    output logic [15:0]  wstrb,
    output logic         wvalid,
    input  logic         wready
);
    typedef enum logic [2:0] {IDLE, READ_ADDRESS, READ_DATA, WRITE, WRITE_RESPONSE} state_t;
    state_t state;
    logic address_sent, data_sent;
    logic [2:0] size_q;
    assign request_ready = reset_n && state == IDLE;
    assign idle = state == IDLE;
    assign arsize = size_q;
    assign awsize = size_q;
    assign arvalid = state == READ_ADDRESS;
    assign rready = state == READ_DATA;
    assign awvalid = state == WRITE && !address_sent;
    assign wvalid = state == WRITE && !data_sent;
    assign bready = state == WRITE_RESPONSE;
    // One request through its address, data and response phases.
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            state <= IDLE;
            address_sent <= 0;
            data_sent <= 0;
            size_q <= 3'd2;
            araddr <= 0;
            awaddr <= 0;
            wdata <= 0;
            wstrb <= 0;
            response_valid <= 0;
            response_data <= 0;
            response_error <= 0;
        end else begin
            response_valid <= 0;
            case (state)
                IDLE: if (request_valid) begin
                    size_q <= request_size;
                    address_sent <= 0;
                    data_sent <= 0;
                    if (request_write) begin
                        awaddr <= memory_base + {8'd0, request_address};
                        wdata <= request_data;
                        wstrb <= request_mask;
                        state <= WRITE;
                    end else begin
                        araddr <= memory_base + {8'd0, request_address};
                        state <= READ_ADDRESS;
                    end
                end
                READ_ADDRESS: if (arready) state <= READ_DATA;
                READ_DATA: if (rvalid) begin
                    response_data <= rdata;
                    response_error <= rresp != 0 || !rlast;
                    response_valid <= 1;
                    state <= IDLE;
                end
                WRITE: begin
                    if (awvalid && awready) address_sent <= 1;
                    if (wvalid && wready) data_sent <= 1;
                    if ((address_sent || awready) && (data_sent || wready)) state <= WRITE_RESPONSE;
                end
                WRITE_RESPONSE: if (bvalid) begin
                    response_error <= bresp != 0;
                    state <= IDLE;
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
