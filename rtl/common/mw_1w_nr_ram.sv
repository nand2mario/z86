// Multi-Read Single-Write Distributed/Register RAM Primitive:
// 1 synchronous write port + READ_PORTS independent asynchronous read ports.
// Uses scalar registers when DEPTH <= 2 (avoiding Vivado inferring full
// 32-deep RAM32M16 LUTRAMs for 2-entry LITE buffers) and replicated
// distributed LUTRAM banks when DEPTH > 2.
module mw_1w_nr_ram #(
    parameter int DEPTH      = 4,
    parameter int WIDTH      = 8,
    parameter int READ_PORTS = 2,
    parameter bit INIT_ZERO  = 1'b0,
    parameter int ADDR_BITS  = (DEPTH > 1) ? $clog2(DEPTH) : 1
) (
    input  logic                 clk,
    input  logic                 we,
    input  logic [ADDR_BITS-1:0] waddr,
    input  logic [WIDTH-1:0]     wdata,
    input  logic [ADDR_BITS-1:0] raddr[READ_PORTS],
    output logic [WIDTH-1:0]     rdata[READ_PORTS]
);
    generate
        if (DEPTH == 1) begin : gen_reg1
            logic [WIDTH-1:0] r0_q;
`ifndef SYNTHESIS
            initial if (INIT_ZERO) r0_q = '0;
`endif
            // 1-write scalar register for DEPTH == 1 (never inferred as LUTRAM).
            always_ff @(posedge clk) begin : write_reg1
                if (we) r0_q <= wdata;
            end
            for (genvar p = 0; p < READ_PORTS; p++) begin : read_reg1
                assign rdata[p] = r0_q;
            end
        end else if (DEPTH == 2) begin : gen_reg2
            // Explicit scalar registers avoid Vivado inferring 32-deep RAM32M16
            // LUTRAMs on 2-entry LITE fill buffers (`-1,024` LUTRAMs on KV260).
            logic [WIDTH-1:0] r0_q, r1_q;
`ifndef SYNTHESIS
            initial if (INIT_ZERO) begin
                r0_q = '0;
                r1_q = '0;
            end
`endif
            // 1-write 2-entry scalar register pair for DEPTH == 2.
            always_ff @(posedge clk) begin : write_reg2
                if (we) begin
                    if (waddr[0]) r1_q <= wdata;
                    else          r0_q <= wdata;
                end
            end
            for (genvar p = 0; p < READ_PORTS; p++) begin : read_reg2
                assign rdata[p] = raddr[p][0] ? r1_q : r0_q;
            end
        end else begin : gen_dist_ram
            for (genvar p = 0; p < READ_PORTS; p++) begin : read_bank
                (* ram_style = "distributed" *) logic [WIDTH-1:0] ram [0:DEPTH-1];
`ifndef SYNTHESIS
                initial if (INIT_ZERO) for (int i = 0; i < DEPTH; i++) ram[i] = '0;
`endif
                // Replicated 1W1R distributed LUTRAM bank for async read port p.
                always_ff @(posedge clk) begin : write_bank
                    if (we) ram[waddr] <= wdata;
                end
                assign rdata[p] = ram[raddr[p]];
            end
        end
    endgenerate
endmodule
