// Extracted DIV7 non-restoring integer divider (radix-16, 4 bits/cycle +
// 8-bit zero-skip) with a private request/result lifetime. Inputs may change
// immediately after accept. The DIV7 recurrence keeps partial remainder R in
// [-d, d) as one 34-bit signed register with left-justified dividend, so every
// step is fixed-width (v13 E3; tests/rtl/reference/muldiv.sv). Pipelined U_MUL
// lives directly in execute_muldiv.sv.
module muldiv
    import z86_pkg::*;
(
    input  logic        clk,
    input  logic        reset_n,
    input  logic        req_valid,
    output logic        req_ready,
    input  logic        is_signed,
    input  logic [1:0]  size,
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [31:0] upper,
    input  uop_tag_t    tag,
    output logic        resp_valid,
    input  logic        resp_ready,
    output logic [31:0] lo,
    output logic [31:0] hi,
    output uop_tag_t    resp_tag,
    output logic        fault
);
    logic [1:0] state;
    logic [31:0] qr, dr, mask;
    logic [33:0] rr; // Partial remainder R, two's complement.
    logic sr, negq, negr, nonneg;
    int count, width;
    assign req_ready = state == 2'd0 && !resp_valid;
    // One DIV7 step: shift the next dividend bit into 2R, then subtract or
    // add the divisor by the sign of R (z386 div7_calc's recurrence).
    function automatic logic [33:0] step_div(input logic [33:0] r, input logic next_bit,
                                             input logic [31:0] d, input logic positive);
        logic [33:0] shifted;
        shifted = {r[32:0], next_bit};
        return positive ? shifted - {2'b0, d} : shifted + {2'b0, d};
    endfunction
    // 33: sequencer for radix-16 (4-bit/cycle + 8-bit zero-skip) DIV7 divider.
    always_ff @(posedge clk) begin : sequencer
        logic [63:0] dividend, absv;
        logic [33:0] nxt1, nxt2, nxt3, nxt4;
        logic [31:0] qfinal, rfinal, signbit;
        if (!reset_n) begin
            state <= 2'd0;
            resp_valid <= 0;
            fault <= 0;
            lo <= 0;
            hi <= 0;
            qr <= 0;
            rr <= 0;
            dr <= 0;
            mask <= 0;
            sr <= 0;
            count <= 0;
            width <= 0;
            negq <= 0;
            negr <= 0;
            nonneg <= 1;
            resp_tag <= 0;
        end else begin
            if (resp_valid && resp_ready) resp_valid <= 0;
            if (req_valid && req_ready) begin
                sr <= is_signed;
                resp_tag <= tag;
                fault <= 0;
                mask <= sizemask(size);
                width <= size == 0 ? 8 : size == 1 ? 16 : 32;
                dividend = size == 0 ? {48'b0, upper[7:0], a[7:0]} :
                    size == 1 ? {32'b0, upper[15:0], a[15:0]} : {upper, a};
                negr <= is_signed && upper[size==0?7 : size==1?15 : 31];
                negq <= is_signed && (upper[size==0?7 : size==1?15 : 31] ^ b[size==0?7 : size==1?15 : 31]);
                absv = (is_signed && upper[size==0?7 : size==1?15 : 31]) ? -dividend : dividend;
                // Left-justify the dividend's low half; R starts as its high half.
                qr <= (32'(absv) & sizemask(size)) << (size == 0 ? 24 : size == 1 ? 16 : 0);
                rr <= 34'(32'(absv >> (size == 0 ? 8 : size == 1 ? 16 : 32)) & sizemask(size));
                dr <= (is_signed && b[size==0?7 : size==1?15 : 31] ? -b : b) & sizemask(size);
                count <= size == 0 ? 8 : size == 1 ? 16 : 32;
                nonneg <= 1;
                state <= 2'd1;
            end
            if (state == 2'd1) begin
                if (dr == 0 || rr[31:0] >= dr) begin
                    fault <= 1;
                    resp_valid <= 1;
                    state <= 2'd0;
                    lo <= 0;
                    hi <= 0;
                end else state <= 2'd2;
            end
            if (state == 2'd2) begin
                if (rr == 34'd0 && nonneg && qr[31:24] == 8'd0 && count >= 8) begin
                    qr <= {qr[23:0], 8'd0};
                    count <= count - 8;
                    if (count == 8) state <= 2'd3;
                end else begin
                    nxt1 = step_div(rr, qr[31], dr, nonneg);
                    nxt2 = step_div(nxt1, qr[30], dr, !nxt1[33]);
                    nxt3 = step_div(nxt2, qr[29], dr, !nxt2[33]);
                    nxt4 = step_div(nxt3, qr[28], dr, !nxt3[33]);
                    qr <= {qr[27:0], !nxt1[33], !nxt2[33], !nxt3[33], !nxt4[33]};
                    rr <= nxt4;
                    nonneg <= !nxt4[33];
                    count <= count - 4;
                    if (count == 4) state <= 2'd3;
                end
            end
            if (state == 2'd3) begin
                signbit = 32'b1 << (width - 1);
                fault <= sr && (negq ? qr > signbit : qr >= signbit);
                qfinal = negq ? (-qr) & mask : qr;
                rfinal = nonneg ? rr[31:0] : 32'(rr + {2'b0, dr}) & mask;
                lo <= qfinal;
                hi <= negr ? (-rfinal) & mask : rfinal;
                resp_valid <= 1;
                state <= 2'd0;
            end
        end
    end
endmodule
