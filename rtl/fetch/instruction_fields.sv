// P6 ID field extraction (US5630083 Figs. 6, 8, 10; US5559974 Fig. 5).
// The shared buffer decodes prefix bytes and selects this instruction's
// vector in parallel with steering the opcode/operand view to the first
// opcode mark (US5630083 Figs. 6, 8 and 10A).
module instruction_fields
    import z86_pkg::*;
#(
    parameter int MAX_BYTES       = 15,
    parameter bit CHECK_MAX_BYTES = 1'b1
) (
    input  logic [119:0] bytes_in,
    input  prefixes_t    selected_prefixes,
    input  logic [3:0]   opcode_offset,
    input  logic         fast_hints_valid = 1'b0,
    input  logic         fast_escaped     = 1'b0,
    input  logic         fast_has_modrm   = 1'b0,

    output instruction_format_t format
);

    function automatic logic [7:0] byte_at(input logic [4:0] offset);
        return (!CHECK_MAX_BYTES || int'(offset) + int'(opcode_offset) < MAX_BYTES) ?
            8'(bytes_in >> (offset * 8)) : 8'd0;
    endfunction

    // 15L: extract opcode, ModR/M, SIB and immediate offset directly from the
    // first 4 pre-steered bytes (`bytes_in[31:0]`, zero variable barrel shifter,
    // and zero `opcode_offset` comparator chain when ILD already bounded length).
    // When Stage-14L precomputed `fast_escaped` and `fast_has_modrm`, bypass the
    // 8-LUT `0F` + ModR/M decode table on the critical `decode_classify` cone.
    always_comb begin : extract_fields
        logic [7:0] b0, b1, b2, b3, opcode, modrm, sib;
        logic [4:0] base_pos, position;
        format = '0;
        b0 = (!CHECK_MAX_BYTES || (0 + int'(opcode_offset) < MAX_BYTES)) ? bytes_in[7:0]   : 8'd0;
        b1 = (!CHECK_MAX_BYTES || (1 + int'(opcode_offset) < MAX_BYTES)) ? bytes_in[15:8]  : 8'd0;
        b2 = (!CHECK_MAX_BYTES || (2 + int'(opcode_offset) < MAX_BYTES)) ? bytes_in[23:16] : 8'd0;
        b3 = (!CHECK_MAX_BYTES || (3 + int'(opcode_offset) < MAX_BYTES)) ? bytes_in[31:24] : 8'd0;
        format.prefixes = selected_prefixes;
        format.prefixes.opcode_offset = opcode_offset;
        format.escaped = (!CHECK_MAX_BYTES && fast_hints_valid) ? fast_escaped : (b0 == 8'h0f);
        opcode = format.escaped ? b1 : b0;
        modrm  = format.escaped ? b2 : b1;
        sib    = format.escaped ? b3 : b2;
        base_pos = format.escaped ? 5'd2 : 5'd1;
        format.opcode = opcode;
        format.opcode_end = {1'b0, opcode_offset} + base_pos;
        if (!CHECK_MAX_BYTES && fast_hints_valid) begin
            format.has_modrm = fast_has_modrm;
        end else begin
            format.has_modrm = raw_opc_has_modrm({b1, b0});
        end
        if (format.has_modrm) begin
            format.has_sib = format.prefixes.address32 && modrm[7:6] != 3 && modrm[2:0] == 4;
            if (modrm[7:6] == 1) format.displacement_bytes = 1;
            if (modrm[7:6] == 2) format.displacement_bytes = format.prefixes.address32 ? 3'd4 : 3'd2;
            if (modrm[7:6] == 0 &&
                    (format.prefixes.address32 ?
                        (format.has_sib ? sib[2:0] == 5 : modrm[2:0] == 5) : modrm[2:0] == 6))
                format.displacement_bytes = format.prefixes.address32 ? 3'd4 : 3'd2;
        end
        position = base_pos + 5'(format.has_modrm) + 5'(format.has_sib);
        format.immediate_offset = {1'b0, opcode_offset} + position + 5'(format.displacement_bytes);
    end
endmodule
