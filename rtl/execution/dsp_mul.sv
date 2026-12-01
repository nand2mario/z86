//=============================================================================
// DSP-Based 32x32 Multiplier (derived from nand2mario/z386)
//=============================================================================
// Uses four 17x17 signed multipliers (fits in FPGA DSP blocks like DSP48).
// Computes 32x32->64 bit multiplication in 4 cycles instead of 32.
//
module dsp_mul (
    input               clk,
    input               reset_n,

    // Control
    input               start,          // Start multiplication
    input        [1:0]  op_size,        // 0=byte, 1=word, 2=dword
    input               is_signed,      // IMUL vs MUL

    // Operands
    input        [31:0] multiplicand,   // MULTMP
    input        [31:0] multiplier,     // TMPB

    // Result - positioned for z386 compatibility
    output reg   [63:0] product,        // Full 64-bit result
    output              done,           // Result valid for this cycle
    output reg          active          // Multiplication in progress (only for 32-bit)
);

    wire [15:0] Alo = multiplicand[15:0];
    wire [15:0] Ahi = multiplicand[31:16];
    wire [15:0] Blo = multiplier[15:0];
    wire [15:0] Bhi = multiplier[31:16];

    // Lower halves are zero-extended for 32-bit; for 8/16-bit p0 directly computes
    // the full signed/unsigned product, reusing the same 4 DSP48E2s (no separate p8/p16).
    wire signed [16:0] Alo_s = (op_size == 2'd0) ? (is_signed ? {{9{multiplicand[7]}}, multiplicand[7:0]} : {9'b0, multiplicand[7:0]}) :
                               (op_size == 2'd1) ? (is_signed ? {multiplicand[15], multiplicand[15:0]} : {1'b0, multiplicand[15:0]}) :
                                                   {1'b0, Alo};
    wire signed [16:0] Blo_s = (op_size == 2'd0) ? (is_signed ? {{9{multiplier[7]}}, multiplier[7:0]} : {9'b0, multiplier[7:0]}) :
                               (op_size == 2'd1) ? (is_signed ? {multiplier[15], multiplier[15:0]} : {1'b0, multiplier[15:0]}) :
                                                   {1'b0, Blo};
    wire signed [16:0] Ahi_s = is_signed ? {Ahi[15], Ahi} : {1'b0, Ahi};
    wire signed [16:0] Bhi_s = is_signed ? {Bhi[15], Bhi} : {1'b0, Bhi};

    // 4 parallel 17x17 DSP48E2 multipliers registered on `start` (M-stage), then summed
    // in a single 64-bit cycle for 32-bit (2 cycles total vs 4 sequential cycles).
    wire signed [33:0] p0 = Alo_s * Blo_s;
    wire signed [33:0] p1 = Alo_s * Bhi_s;
    wire signed [33:0] p2 = Ahi_s * Blo_s;
    wire signed [33:0] p3 = Ahi_s * Bhi_s;

    reg signed [33:0] p0_q, p1_q, p2_q, p3_q;
    reg [63:0] acc;
    reg        pipe_32;
    reg        done_r;

    // 33: 2-cycle 4-DSP multiplier (1 cycle for 8/16-bit, 2 cycles for 32-bit).
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            p0_q    <= 34'sd0;
            p1_q    <= 34'sd0;
            p2_q    <= 34'sd0;
            p3_q    <= 34'sd0;
            acc     <= 64'd0;
            pipe_32 <= 1'b0;
            active  <= 1'b0;
            done_r  <= 1'b0;
        end else begin
            done_r <= 1'b0;
            if (start && !pipe_32) begin
                p0_q <= p0;
                if (op_size == 2'd2) begin
                    p1_q    <= p1;
                    p2_q    <= p2;
                    p3_q    <= p3;
                    pipe_32 <= 1'b1;
                    active  <= 1'b1;
                end else begin
                    done_r <= 1'b1;
                end
            end else if (pipe_32) begin
                acc     <= {32'd0, p0_q[31:0]} +
                           {{14{p1_q[33]}}, p1_q, 16'b0} +
                           {{14{p2_q[33]}}, p2_q, 16'b0} +
                           {p3_q[31:0], 32'b0};
                pipe_32 <= 1'b0;
                active  <= 1'b0;
                done_r  <= 1'b1;
            end
        end
    end

    assign done = done_r;

    // The original shift-and-add positions results as:
    //   8-bit:  bits [39:24] contain the 16-bit product (upper in [39:32], lower in [31:24])
    //   16-bit: bits [47:16] contain the 32-bit product (upper in [47:32], lower in [31:16])
    //   32-bit: bits [63:0] contain the 64-bit product (upper in [63:32], lower in [31:0])
    always_comb begin
        case (op_size)
            2'd0: product = {24'b0, p0_q[15:8], p0_q[7:0], 24'b0};
            2'd1: product = {16'b0, p0_q[31:16], p0_q[15:0], 16'b0};
            default: product = acc;
        endcase
    end

endmodule
