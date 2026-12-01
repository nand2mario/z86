// Simple dual-port synchronous RAM with byte write enables: one write port,
// one registered read port (latency 1, read-first), a common clock.
// Vendor-neutral by inference, as sdp_ram.sv; STYLE selects the Vivado
// mapping ("block", "ultra", or "distributed") and is ignored by other tools. No reset
// or initial contents: owners track validity themselves.
module sdp_ram_be #(
    parameter integer BYTES = 16,
    parameter integer ADDR_BITS = 8,
    parameter string  STYLE = "block"
) (
    input  logic                 clk,
    input  logic [BYTES-1:0]     write_enable,
    input  logic [ADDR_BITS-1:0] write_address,
    input  logic [BYTES*8-1:0]   write_data,
    input  logic                 read_enable,
    input  logic [ADDR_BITS-1:0] read_address,
    output logic [BYTES*8-1:0]   read_data
);
    logic [BYTES*8-1:0] read_q;
    assign read_data = read_q;
    // Storage with the requested primitive; byte-enabled write, one read.
    generate
        if (STYLE == "distributed") begin : distributed
            (* ram_style = "distributed" *) logic [BYTES*8-1:0] storage [0:(1<<ADDR_BITS)-1];
            always_ff @(posedge clk) begin
                for (int b = 0; b < BYTES; b++)
                    if (write_enable[b]) storage[write_address][b*8+:8] <= write_data[b*8+:8];
                if (read_enable) read_q <= storage[read_address];
            end
        end else if (STYLE == "ultra") begin : ultra
            (* ram_style = "ultra" *) logic [BYTES*8-1:0] storage [0:(1<<ADDR_BITS)-1];
            always_ff @(posedge clk) begin
                for (int b = 0; b < BYTES; b++)
                    if (write_enable[b]) storage[write_address][b*8+:8] <= write_data[b*8+:8];
                if (read_enable) read_q <= storage[read_address];
            end
        end else begin : block
            (* ram_style = "block" *) logic [BYTES*8-1:0] storage [0:(1<<ADDR_BITS)-1];
            always_ff @(posedge clk) begin
                for (int b = 0; b < BYTES; b++)
                    if (write_enable[b]) storage[write_address][b*8+:8] <= write_data[b*8+:8];
                if (read_enable) read_q <= storage[read_address];
            end
        end
    endgenerate
endmodule
