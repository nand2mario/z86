// 32-bit IA-32 ALU and flags logic (derived from nand2mario/z386).
//
module alu
    import z86_pkg::*;
(
    input  [4:0]  op,           // ALUOPC
    input  [31:0] src,
    input  [31:0] dst,
    input  [1:0]  op_size,       // 0=byte, 1=word, 2=dword
    input  [31:0] flags,
    input         update_carry,  // gate CF updates

    output [31:0] result,
    output [31:0] flags_out
);

// ----------------------------------------------------------------
// Control signals common to all slices for this op
// ----------------------------------------------------------------
reg [31:0] arg1_bus;
reg [31:0] arg2_bus;
reg        carry_in0;

// use_override: when 1, bypass slices and use result_override
reg [31:0] result_override;
reg        use_override;

// ----------------------------------------------------------------
// Configure control/bus signals from op/src/dst/flags
// ----------------------------------------------------------------
wire is_byte = (op_size == 2'd0);
wire is_word = (op_size == 2'd1);
wire is_dword = (op_size == 2'd2);

// Operation family classification (reduces control decode logic depth)
wire is_add_family = (op == ALU_ADD) || (op == ALU_ADC) || (op == ALU_INC) || (op == ALU_INC2);
wire is_sub_family = (op == ALU_SUBT) || (op == ALU_SBB) || (op == ALU_CMP) ||
                      (op == ALU_DEC) || (op == ALU_DEC2) || (op == ALU_NEG);

// Decimal/ASCII adjust helper signals (operate on AL from dst, which contains SIGMA)
wire daa_low_adj  = (dst[3:0] > 4'd9) || flags[4];
wire daa_high_adj = (dst[7:0] > 8'h99) || flags[0];
// For DAA: carry from low nibble adjustment when AL + 6 > 0xFF
wire daa_low_carry = daa_low_adj && (dst[7:0] > 8'hF9);
// For DAS: borrow from low nibble adjustment when AL < 6 and we're subtracting 6
wire das_low_borrow = daa_low_adj && (dst[7:0] < 8'h06);
wire [7:0] daa_adj8 = ({8{daa_low_adj}}  & 8'h06) |
                        ({8{daa_high_adj}} & 8'h60);
wire aaa_cond = (dst[3:0] > 4'd9) || flags[4];
wire [31:0] aaa_adj = aaa_cond ? 32'h0000_0106 : 32'h0;

// 33: configure adder operands, carry-in, and override results from ALU op.
always @* begin
    arg1_bus        = src;
    arg2_bus        = dst;
    carry_in0       = 1'b0;
    result_override = dst;
    use_override    = 1'b0;

    case (op)
        // --- Arithmetic ---
        ALU_ADD: ;
        ALU_ADC: begin
            carry_in0 = flags[0];
        end
        ALU_SUBT, ALU_CMP: begin
            arg1_bus  = dst;
            arg2_bus  = ~src;
            carry_in0 = 1'b1;
        end
        ALU_SBB: begin
            arg1_bus  = dst;
            arg2_bus  = ~src;
            carry_in0 = ~flags[0];
        end
        ALU_INC: begin
            arg1_bus  = dst;
            arg2_bus  = 32'h0;
            carry_in0 = 1'b1;
        end
        ALU_DEC: begin
            arg1_bus  = dst;
            arg2_bus  = ~32'h1;
            carry_in0 = 1'b1;
        end
        ALU_INC2: begin
            arg1_bus  = dst;
            arg2_bus  = 32'h2;
        end
        ALU_DEC2: begin
            arg1_bus  = dst;
            arg2_bus  = ~32'h2;
            carry_in0 = 1'b1;
        end
        ALU_NEG: begin
            arg1_bus  = 32'h0;
            arg2_bus  = ~dst;
            carry_in0 = 1'b1;
        end

        // --- Decimal adjust ---
        ALU_DAA: begin
            arg1_bus  = dst;
            arg2_bus  = {24'h0, daa_adj8};
        end
        ALU_DAS: begin
            arg1_bus  = dst;
            arg2_bus  = ~{24'h0, daa_adj8};
            carry_in0 = 1'b1;
        end
        ALU_AAA: begin
            arg1_bus  = dst;
            arg2_bus  = aaa_adj;
        end
        ALU_AAS: begin
            arg1_bus  = dst;
            arg2_bus  = ~aaa_adj;
            carry_in0 = 1'b1;
        end

        // --- Logic / Pass-through (handled by `logic_result`) ---
        ALU_AND, ALU_OR, ALU_XOR, ALU_ANDN, ALU_PASS, ALU_PASS2: ;

        // --- NOT (override path) ---
        ALU_NOT: begin
            result_override = ~dst;
            use_override    = 1'b1;
        end

        // --- Extensions (override path) ---
        ALU_ZEXT: begin
            use_override = 1'b1;
            result_override = is_word ? {24'h0, dst[7:0]} :
                              is_dword ? {16'h0, dst[15:0]} : dst;
        end
        ALU_SEXT: begin
            use_override = 1'b1;
            result_override = is_word ? {{24{dst[7]}}, dst[7:0]} :
                              is_dword ? {{16{dst[15]}}, dst[15:0]} : dst;
        end
        ALU_ZEXT_B: begin
            use_override    = 1'b1;
            result_override = {24'h0, dst[7:0]};
        end
        ALU_SEXT_B: begin
            use_override    = 1'b1;
            result_override = {{24{dst[7]}}, dst[7:0]};
        end
        ALU_SEXTD: begin
            use_override = 1'b1;
            result_override = is_dword ? (dst[31] ? 32'hFFFF_FFFF : 32'h0) :
                                         (dst[15] ? 32'h0000_FFFF : 32'h0);
        end
        ALU_SIGN: begin
            use_override = 1'b1;
            result_override = is_byte  ? {32{dst[7]}} :
                              is_word  ? {32{dst[15]}} :
                                         {32{dst[31]}};
        end

        default: ;
    endcase
end

// ----------------------------------------------------------------
// Native 33-bit carry-chain adder (4x CARRY8) + direct bitwise ops.
// Replacing the per-bit `alu_slice_fn` generate loop eliminates the
// 14-LUT6 ripple-carry chain while preserving bit-exact results and
// byte/word/dword carry and overflow taps.
// ----------------------------------------------------------------
wire is_adjust = (op == ALU_DAA) || (op == ALU_DAS) || (op == ALU_AAA) || (op == ALU_AAS);
wire is_arith  = is_add_family || is_sub_family || is_adjust;
wire [32:0] add_sum = {1'b0, arg1_bus} + {1'b0, arg2_bus} + {32'd0, carry_in0};

reg [31:0] logic_result;
// 33: direct bitwise/pass ALU operations (zero carry-chain dependency).
always @* begin
    case (op)
        ALU_AND:  logic_result = src & dst;
        ALU_OR:   logic_result = src | dst;
        ALU_XOR:  logic_result = src ^ dst;
        ALU_ANDN: logic_result = ~src & dst;
        ALU_PASS: logic_result = dst;
        default:  logic_result = src;
    endcase
end

wire [31:0] slice_result = is_arith ? add_sum[31:0] : logic_result;

wire [31:0] alu_raw = use_override ? result_override : slice_result;
wire [31:0] alu_post = (op == ALU_AAA || op == ALU_AAS) ? {alu_raw[31:8], 4'h0, alu_raw[3:0]} :
                        (op == ALU_DAA || op == ALU_DAS) ? {dst[31:8], alu_raw[7:0]} :
                        alu_raw;

assign result = alu_post;  // CMP computes dst-src; microcode controls dest write

// ----------------------------------------------------------------
// 80386 flags (subset)
// ----------------------------------------------------------------
wire is_logic  = (op == ALU_AND) || (op == ALU_OR) || (op == ALU_XOR) || (op == ALU_ANDN);
wire is_extend = (op == ALU_ZEXT) || (op == ALU_SEXT);  // MOVZX/MOVSX don't modify flags
wire is_not    = (op == ALU_NOT);  // NOT doesn't modify any flags
// NOTE: Shifts are handled by the dedicated shifter module, not the ALU
wire is_inc    = (op == ALU_INC);
wire is_dec    = (op == ALU_DEC);
wire is_addfam = (op == ALU_ADD) || (op == ALU_ADC) || (op == ALU_INC) || (op == ALU_INC2);
wire is_subfam = (op == ALU_SUBT) || (op == ALU_SBB) || (op == ALU_CMP) || (op == ALU_DEC) || (op == ALU_DEC2) || (op == ALU_NEG);

wire [31:0] R = slice_result;
wire flag_byte_mode = is_byte || is_adjust;

// Per-size flag signals — fixed indices instead of dynamic R[msb_idx] (avoids 32:1 mux)
wire r_msb  = flag_byte_mode ? R[7] : (is_word ? R[15] : R[31]);
// Exact carry-out taps from `add_sum` (`cout[k] = cin[k+1] = sum[k+1] ^ a[k+1] ^ b[k+1]`).
wire cout_3 = is_arith && (add_sum[4] ^ arg1_bus[4] ^ arg2_bus[4]);

// OF: exact two's-complement overflow per size (`cin[m] ^ cout[m]`).
wire of_byte  = is_arith && (arg1_bus[7]  == arg2_bus[7])  && (add_sum[7]  != arg1_bus[7]);
wire of_word  = is_arith && (arg1_bus[15] == arg2_bus[15]) && (add_sum[15] != arg1_bus[15]);
wire of_dword = is_arith && (arg1_bus[31] == arg2_bus[31]) && (add_sum[31] != arg1_bus[31]);
wire of_arith = flag_byte_mode ? of_byte : (is_word ? of_word : of_dword);

// CF: carry out of MSB per size.
wire cf_byte  = is_arith && (add_sum[8]  ^ arg1_bus[8]  ^ arg2_bus[8]);
wire cf_word  = is_arith && (add_sum[16] ^ arg1_bus[16] ^ arg2_bus[16]);
wire cf_dword = is_arith && add_sum[32];
wire cout_msb = flag_byte_mode ? cf_byte : (is_word ? cf_word : cf_dword);

// Carry-free arithmetic zero flag (`(a + b + c0) == 0 mod 2^W` <=> `(a ^ b) == {(a | b)[W-2:0], c0}`),
// evaluated in 2 LUT levels in parallel with the 4x CARRY8 `add_sum` chain.
wire [31:0] zf_xor = arg1_bus ^ arg2_bus;
wire [31:0] zf_or  = {arg1_bus[30:0] | arg2_bus[30:0], carry_in0};
wire zf_b_eq = (zf_xor[7:0]   == zf_or[7:0]);
wire zf_w_eq = (zf_xor[15:8]  == zf_or[15:8]);
wire zf_d_eq = (zf_xor[31:16] == zf_or[31:16]);
wire zf_arith_fast = is_dword ? (zf_b_eq && zf_w_eq && zf_d_eq) :
                     is_word  ? (zf_b_eq && zf_w_eq) : zf_b_eq;
wire zf_logic_raw  = is_dword ? (R == 32'd0) : is_word ? (R[15:0] == 16'd0) : (R[7:0] == 8'd0);
wire zf_combined   = (is_arith && !use_override) ? zf_arith_fast : zf_logic_raw;

reg [31:0] f2;
always @* begin
    reg cf_cand;

    f2 = flags;
    cf_cand = flags[0];

    if (is_extend || is_not) begin
        // No flag updates for extension operations or NOT
        f2 = flags;
    end else begin
        // SF, ZF, PF - standard flag updates (not for AAA/AAS)
        if (!(op == ALU_AAA || op == ALU_AAS)) begin
            f2[7] = r_msb;
            f2[6] = zf_combined;
            // PF is always computed on low 8 bits regardless of operand size
            f2[2] = ~^R[7:0];
        end

        // OF - overflow flag (pre-computed per-size, no dynamic indexing)
        f2[11] = of_arith;

        // AF - auxiliary carry flag
        if (is_addfam) begin
            f2[4] = cout_3;
        end else if (is_subfam) begin
            f2[4] = ~cout_3;
        end else if (op == ALU_NOT || op == ALU_PASS || op == ALU_PASS2) begin
            f2[4] = flags[4];
        end else begin
            f2[4] = 1'b0;
        end

        // CF - carry flag
        cf_cand = flags[0];
        if (is_logic) begin
            cf_cand = 1'b0;
        end else if (is_addfam) begin
            cf_cand = cout_msb;
        end else if (is_subfam) begin
            if (op == ALU_NEG) cf_cand = (dst[31:0] != 32'h0000_0000);  // NEG: CF=1 if original != 0
            else               cf_cand = ~cout_msb;
        end
        f2[0] = update_carry ? cf_cand : flags[0];

        // Special handling for decimal adjust instructions
        if (op == ALU_DAA) begin
            f2[4]  = daa_low_adj;
            f2[0]  = daa_high_adj || daa_low_carry;  // CF includes carry from +6
            f2[11] = 1'b0;
        end else if (op == ALU_DAS) begin
            f2[4]  = daa_low_adj;
            f2[0]  = daa_high_adj || das_low_borrow;  // CF includes borrow from -6
            f2[11] = 1'b0;
        end else if (op == ALU_AAA || op == ALU_AAS) begin
            f2[4]  = aaa_cond;
            f2[0]  = aaa_cond;
        end
    end
end

assign flags_out = f2;

endmodule
