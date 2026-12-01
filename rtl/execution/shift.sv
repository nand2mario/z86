// Width-aware shift/rotate extraction from the z386 shifter semantics.
// Bounded combinational implementation; no P6 circuit or timing claim.
// Closed forms of the per-bit iteration (v13 E1), bit-identical to it
// (tests/rtl/reference/shift.sv, shift-equiv unit): n = count & 31 steps on a
// w-bit value, w = 8/16/32.
//   ROL/ROR   rotate the value replicated to 32 bits; CF is the bit that
//             last wrapped (result LSB/MSB).
//   RCL/RCR   rotate {CF, value} through w+1 bits by n mod (w+1).
//   SHL/SAL   (v << n); CF = v[w-n], or 0 once n > w.
//   SHR/SAR   ({v or sign-extended v, 32'b0} >> n); CF is the bit below.
module shift
    import z86_pkg::*;
(
    input  logic [31:0] value,
    input  logic [31:0] count,
    input  logic [31:0] flags,
    input  logic [1:0]  size,
    input  logic [2:0]  op,
    output logic [31:0] result,
    output logic [31:0] flags_out,
    output logic [31:0] write_mask
);
    // Bit w-1 (and w-2) of a w-bit value: the sign and the bit below it.
    function automatic logic top_bit(input logic [31:0] x, input logic [1:0] w_size);
        return w_size == 0 ? x[7] : w_size == 1 ? x[15] : x[31];
    endfunction
    function automatic logic second_bit(input logic [31:0] x, input logic [1:0] w_size);
        return w_size == 0 ? x[6] : w_size == 1 ? x[14] : x[30];
    endfunction

    // 34: 5-input LUT helpers for modular RCL/RCR counts (1 LUT5 per bit, zero divider chain).
    function automatic logic [4:0] mod9_5(input logic [4:0] x);
        case (x)
            5'd0,  5'd9,  5'd18, 5'd27: return 5'd0;
            5'd1,  5'd10, 5'd19, 5'd28: return 5'd1;
            5'd2,  5'd11, 5'd20, 5'd29: return 5'd2;
            5'd3,  5'd12, 5'd21, 5'd30: return 5'd3;
            5'd4,  5'd13, 5'd22, 5'd31: return 5'd4;
            5'd5,  5'd14, 5'd23:        return 5'd5;
            5'd6,  5'd15, 5'd24:        return 5'd6;
            5'd7,  5'd16, 5'd25:        return 5'd7;
            default:                    return 5'd8;
        endcase
    endfunction
    function automatic logic [4:0] rcl9_5(input logic [4:0] x);
        case (x)
            5'd0,  5'd9,  5'd18, 5'd27: return 5'd0;
            5'd1,  5'd10, 5'd19, 5'd28: return 5'd8;
            5'd2,  5'd11, 5'd20, 5'd29: return 5'd7;
            5'd3,  5'd12, 5'd21, 5'd30: return 5'd6;
            5'd4,  5'd13, 5'd22, 5'd31: return 5'd5;
            5'd5,  5'd14, 5'd23:        return 5'd4;
            5'd6,  5'd15, 5'd24:        return 5'd3;
            5'd7,  5'd16, 5'd25:        return 5'd2;
            default:                    return 5'd1;
        endcase
    endfunction
    function automatic logic [4:0] mod17_5(input logic [4:0] x);
        return (x >= 5'd17) ? (x - 5'd17) : x;
    endfunction
    function automatic logic [4:0] rcl17_5(input logic [4:0] x);
        return (x == 5'd0 || x == 5'd17) ? 5'd0 :
               (x > 5'd17) ? 5'(6'd34 - {1'b0, x}) : (5'd17 - x);
    endfunction

    // 34: unified 65-bit 5-stage funnel right-shifter (rshift in 0..31) covering
    // ROL/ROR/RCL/RCR/SHL/SHR/SAR across 8/16/32-bit widths.
    always_comb begin
        logic [31:0] m, v, replicated, signed_v;
        logic [4:0]  n, neg_n, rshift;
        logic [64:0] funnel_in;
        logic [32:0] funnel_out;
        logic c, oldsign;
        m = sizemask(size);
        v = value & m;
        n = count[4:0];
        neg_n = 5'd0 - n; // 32 - n for n in 1..31
        oldsign = top_bit(v, size);
        replicated = size == 0 ? {4{v[7:0]}} : size == 1 ? {2{v[15:0]}} : v;
        signed_v   = size == 0 ? {{24{v[7]}}, v[7:0]} : size == 1 ? {{16{v[15]}}, v[15:0]} : v;

        case (op)
            3'd0: begin // ROL
                funnel_in = {1'b0, replicated, replicated};
                rshift    = neg_n;
            end
            3'd1: begin // ROR
                funnel_in = {1'b0, replicated, replicated};
                rshift    = n;
            end
            3'd2: begin // RCL
                case (size)
                    2'd0: begin
                        funnel_in = {47'd0, flags[0], v[7:0], flags[0], v[7:0]};
                        rshift    = rcl9_5(n);
                    end
                    2'd1: begin
                        funnel_in = {31'd0, flags[0], v[15:0], flags[0], v[15:0]};
                        rshift    = rcl17_5(n);
                    end
                    default: begin
                        // Pre-shifted right by 1 bit so rshift = 32 - n (1..31, 5 bits).
                        funnel_in = {flags[0], v, flags[0], v[31:1]};
                        rshift    = neg_n;
                    end
                endcase
            end
            3'd3: begin // RCR
                case (size)
                    2'd0: begin
                        funnel_in = {47'd0, flags[0], v[7:0], flags[0], v[7:0]};
                        rshift    = mod9_5(n);
                    end
                    2'd1: begin
                        funnel_in = {31'd0, flags[0], v[15:0], flags[0], v[15:0]};
                        rshift    = mod17_5(n);
                    end
                    default: begin
                        funnel_in = {v, flags[0], v};
                        rshift    = n;
                    end
                endcase
            end
            3'd4, 3'd6: begin // SHL / SAL
                funnel_in = {1'b0, v, 32'd0};
                rshift    = neg_n;
            end
            default: begin // SHR / SAR
                funnel_in = {{32{op == 3'd7 ? oldsign : 1'b0}}, (op == 3'd7 ? signed_v : v), 1'b0};
                rshift    = n;
            end
        endcase
        funnel_out = 33'(funnel_in >> rshift);

        result = v;
        flags_out = flags;
        write_mask = 0;
        c = flags[0];
        if (n != 0) begin
            case (op)
                3'd0: begin
                    result = funnel_out[31:0] & m;
                    c = result[0];
                end
                3'd1: begin
                    result = funnel_out[31:0] & m;
                    c = top_bit(result, size);
                end
                3'd2, 3'd3: begin
                    result = funnel_out[31:0] & m;
                    c = size == 0 ? funnel_out[8] : size == 1 ? funnel_out[16] : funnel_out[32];
                end
                3'd4, 3'd6: begin
                    result = funnel_out[31:0] & m;
                    c = size == 0 ? funnel_out[8] : size == 1 ? funnel_out[16] : funnel_out[32];
                end
                default: begin
                    result = funnel_out[32:1] & m;
                    c = funnel_out[0];
                end
            endcase
            flags_out[0] = c;
            write_mask = 1;
            // SHL/SHR CF is undefined at or beyond the operand width. The
            // authored policy preserves undefined flags, as it does for OF.
            if ((op == 4 || op == 5 || op == 6) &&
                    {1'b0, n} >= (size == 0 ? 6'd8 : size == 1 ? 6'd16 : 6'd32))
                write_mask[0] = 0;
            if (op >= 4) begin
                flags_out[2] = ~^result[7:0];
                flags_out[6] = result == 0;
                flags_out[7] = top_bit(result, size);
                write_mask = write_mask | 32'hc4;
            end
            if (n == 1) begin
                case (op)
                    0, 2, 4, 6: flags_out[11] = top_bit(result, size) ^ c;
                    1, 3: flags_out[11] = top_bit(result, size) ^ second_bit(result, size);
                    5: flags_out[11] = oldsign;
                    7: flags_out[11] = 0;
                endcase
                write_mask = write_mask | 32'h800;
            end
        end
    end
endmodule
