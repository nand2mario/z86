// Simple dual-port synchronous RAM: one write port, one registered read port
// (latency 1, read-first), a common clock. Vendor-neutral by inference; STYLE
// selects the Vivado mapping ("ultra", "block" or "distributed") and is ignored
// by other tools. No reset or initial contents: owners initialize by scrub.
// Simple dual-port BRAM primitive for L1/L2 caches and microcode tables,
// xpm_memory_sdpram with READ_LATENCY_B=1 and WRITE_MODE_B="read_first".
module sdp_ram #(
    parameter integer WIDTH = 128,
    parameter integer ADDR_BITS = 15,
    parameter string  STYLE = "block",
    parameter bit     INIT_ZERO = 1'b0
) (
    input  logic                 clk,
    input  logic                 write_enable,
    input  logic [ADDR_BITS-1:0] write_address,
    input  logic [WIDTH-1:0]     write_data,
    input  logic                 read_enable,
    input  logic [ADDR_BITS-1:0] read_address,
    output logic [WIDTH-1:0]     read_data
);
    logic [WIDTH-1:0] read_q;
    assign read_data = read_q;
    // Storage with the requested primitive; one write and one read per clock.
    generate
        if (STYLE == "ultra") begin : ultra
            (* ram_style = "ultra" *) logic [WIDTH-1:0] storage [0:(1<<ADDR_BITS)-1];
            initial if (INIT_ZERO) for (int i = 0; i < (1<<ADDR_BITS); i++) storage[i] = '0;
            always_ff @(posedge clk) begin
                if (write_enable) storage[write_address] <= write_data;
                if (read_enable) read_q <= storage[read_address];
            end
        end else if (STYLE == "distributed") begin : distributed
            (* ram_style = "distributed" *) logic [WIDTH-1:0] storage [0:(1<<ADDR_BITS)-1];
            initial if (INIT_ZERO) for (int i = 0; i < (1<<ADDR_BITS); i++) storage[i] = '0;
            always_ff @(posedge clk) begin
                if (write_enable) storage[write_address] <= write_data;
                if (read_enable) read_q <= storage[read_address];
            end
        end else begin : block
            (* ram_style = "block" *) logic [WIDTH-1:0] storage [0:(1<<ADDR_BITS)-1];
            initial if (INIT_ZERO) for (int i = 0; i < (1<<ADDR_BITS); i++) storage[i] = '0;
            always_ff @(posedge clk) begin
                if (write_enable) storage[write_address] <= write_data;
                if (read_enable) read_q <= storage[read_address];
            end
        end
    endgenerate
endmodule
