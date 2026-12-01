// Construct one physical DWORD/QWORD fragment from registered LB byte coverage (1..8 bytes).
module load_fragment
    import z86_pkg::*;
#(
    parameter int DATA_BYTES = 4,
    parameter logic [31:0] CACHEABLE_LIMIT = 32'h0800_0000
) (
    input  logic        a20_enable,
    input  logic [31:0] address,
    input  logic [28:0] next_qword,
    input  logic        has_next_qword,
    input  logic [1:0]  size,
    input  logic [7:0]  have,
    input  logic        wide_enable,
    input  logic        use_precomputed_cacheable = 1'b0,
    input  logic        q0_cacheable = 1'b0,
    input  logic        q1_cacheable = 1'b0,
    output logic        needed,
    output logic        fragment_wide,
    output logic [31:0] fragment_address,
    output logic [DATA_BYTES-1:0] byte_enable
);
    localparam int IDX_BITS = DATA_BYTES > 4 ? 3 : 2;
    logic [7:0] required_mask, missing;
    logic [31:0] first_address, raw_first_dword;
    logic [28:0] eff_next_qword;
    logic [2:0] first_byte;
    logic [3:0] first_offset, lane_offset;
    logic first_q1, lane_q1;
    logic eff_cacheable, use_wide;
    // Stage 41: up to 8-byte (DSZ64) loads touch at most three aligned DWORDs
    // (word index first_offset[3:2] in 0..2) or two aligned QWORDs (q0, next_qword).
    // Precomputed per-QWORD cacheable bits decouple `use_wide` and `byte_enable`
    // from the 32-bit `first_address -> l2_cacheable` cone.
    always_comb begin : select_fragment
        eff_next_qword = has_next_qword ? next_qword : (address[31:3] + 29'd1);
        case (size)
            2'd0: required_mask = 8'h01;
            2'd1: required_mask = 8'h03;
            2'd2: required_mask = 8'h0f;
            default: required_mask = 8'hff;
        endcase
        missing = required_mask & ~have;
        needed = |missing;
        first_byte = 3'd0;
        for (int lane = 7; lane >= 0; lane--) if (missing[lane]) first_byte = 3'(lane);
        first_offset = {2'b00, address[1:0]} + {1'b0, first_byte};
        case (first_offset[3:2])
            2'd0:    raw_first_dword = {address[31:2], 2'b00};
            2'd1:    raw_first_dword = address[2] ? {eff_next_qword, 1'b0, 2'b00} : {address[31:3], 1'b1, 2'b00};
            default: raw_first_dword = {eff_next_qword, address[2], 2'b00};
        endcase
        first_q1 = address[2] ? (first_offset[3:2] != 2'd0) : first_offset[3];
        first_address = a20(raw_first_dword, a20_enable);
        eff_cacheable = use_precomputed_cacheable ? (first_q1 ? q1_cacheable : q0_cacheable)
                                                  : l2_cacheable(first_address, CACHEABLE_LIMIT);
        use_wide = (DATA_BYTES == 8) && wide_enable && needed && eff_cacheable;
        fragment_wide = use_wide;
        fragment_address = use_wide ? {first_address[31:3], 3'b000} : {first_address[31:2], 2'b00};
        byte_enable = '0;
        lane_offset = 4'd0;
        lane_q1 = 1'b0;
        for (int lane = 0; lane < 8; lane++) begin
            lane_offset = {2'b00, address[1:0]} + 4'(lane);
            lane_q1 = address[2] ? (lane_offset[3:2] != 2'd0) : lane_offset[3];
            if (needed && required_mask[lane]) begin
                if (use_wide) begin
                    if (lane_q1 == first_q1)
                        byte_enable[IDX_BITS'({address[2] ^ lane_offset[2], lane_offset[1:0]})] = 1'b1;
                end else if (lane_offset[3:2] == first_offset[3:2]) begin
                    byte_enable[IDX_BITS'(lane_offset[1:0])] = 1'b1;
                end
            end
        end
    end
endmodule
