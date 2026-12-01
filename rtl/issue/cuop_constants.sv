// Stage-22 constant table (US5581717 Fig. 5, substages 542-544). The address
// is a Cuop immediate field carried as AIMM through the queue and the RAT, so
// this read happens on the issue side: synchronous 64-bit block-RAM CROM read.
module constant_table
    import z86_microcode_image_pkg::*;
#(
    parameter string IMAGE_DIR = "."
) (
    input  logic        clk,
    input  logic        enable,
    input  logic [8:0]  address,
    output logic [63:0] data,
    output logic        valid
);
    logic [63:0] crom_q;
    logic crom_valid_q;

    if (CUOP_CROM_USED) begin : captured_constants
        (* rom_style = "block" *) logic [63:0] values [0:511];
        initial $readmemh({IMAGE_DIR, "/crom.mem"}, values);
        // 21L: synchronous 64-bit CROM read into stage-22H operand mux.
        always_ff @(posedge clk) if (enable) crom_q <= values[address];
        assign crom_valid_q = 1'b1;
    end else begin : no_captured_constants
        assign crom_q = 64'd0;
        assign crom_valid_q = 1'b0;
    end
    assign data  = crom_q;
    assign valid = crom_valid_q;
endmodule
