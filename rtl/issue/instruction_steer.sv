// ID instruction steering: US5721855 Fig. 8 block 820, stage 15.
// P6 ID steering (Shen & Lipasti §7.3.3; US5630083 Figs. 8, 10A-C).
// Select a marked instruction. The ID input buffer 810 (id_input_buffer)
// instantiates one steer per decoder lane: lane 0 feeds decoder 840
// (full_decoder), lane 1 the partial decoder 845 (simple_decoder). Length
// comes from stored last-byte marks; prefix/operand extraction belongs to
// ID, not to another instruction scan.
module instruction_steer
    import z86_pkg::*;
(
    input  marked_instruction_window_t window,
    input  logic [4:0]                 byte_offset,
    input  logic                       dbit,
    input  prefix_byte_vector_t [15:0] prefix_vectors,
    output instruction_view_t          view
);
    // US5630083 Fig. 8: the limited decoder receives eight steered bytes.
    // Longer instructions remain marked but are resteered to decoder 0.
    parameter bit PARTIAL = 0;

    logic in_window;
    instruction_byte_mark_t start_mark;
    logic [4:0] length, raw_length;
    logic opcode_valid, last_valid;
    logic [3:0] opcode_absolute, opcode_offset, last_absolute;
    logic [15:0] last_marks, opcode_marks;
    logic [3:0]  last_grp_any, opcode_grp_any;
    logic [1:0]  last_grp_pos[4], opcode_grp_pos[4];
    prefixes_t selected_prefixes;
    prefix_byte_vector_t selected_prefix;
    logic is_single_prefix;

    // Stage 15: index start mark directly and locate first last/opcode marks in
    // place with compact 2-level 4x4 hierarchical encoders (eliminating 96-bit
    // barrel shifters and 16-way OR trees across steer[0..2]). `id_input_buffer`
    // masks `window.marks` at `>= window.count` on Stage-14L capture.
    assign in_window  = !byte_offset[4];
    assign start_mark = in_window ? window.marks[byte_offset[3:0]] : '0;

    for (genvar byte_index = 0; byte_index < 16; byte_index++) begin : mask_marks
        assign last_marks[byte_index] = byte_index >= int'(byte_offset) &&
            window.marks[byte_index].last;
        assign opcode_marks[byte_index] = byte_index >= int'(byte_offset) &&
            window.marks[byte_index].opcode;
    end
    for (genvar grp = 0; grp < 4; grp++) begin : mark_groups
        wire [3:0] lg = last_marks[grp*4 +: 4];
        wire [3:0] og = opcode_marks[grp*4 +: 4];
        assign last_grp_any[grp]   = |lg;
        assign last_grp_pos[grp]   = lg[0] ? 2'd0 : lg[1] ? 2'd1 : lg[2] ? 2'd2 : 2'd3;
        assign opcode_grp_any[grp] = |og;
        assign opcode_grp_pos[grp] = og[0] ? 2'd0 : og[1] ? 2'd1 : og[2] ? 2'd2 : 2'd3;
    end
    // Fig. 6 blocks 610/640/650: one candidate enters each lane's fast
    // path. A multi-prefix instruction bypasses this vector and is handled
    // by decoder 0's sequential prefix state; decoder 1 rejects it.
    // `opcode_valid && opcode_offset == 1` holds iff `byte_offset < 15`,
    // `byte_offset` is not an opcode byte and `byte_offset + 1` is an opcode byte;
    // indexing directly avoids waiting on the 16-byte first-opcode encoder.
    assign is_single_prefix = (byte_offset < 5'd15) &&
        !window.marks[byte_offset[3:0]].opcode &&
        window.marks[byte_offset[3:0] + 4'd1].opcode;
    // 15: encode resident marks via 4-group priority mux before prefix selection.
    always_comb begin
        last_valid = |last_grp_any;
        if      (last_grp_any[0]) last_absolute = {2'd0, last_grp_pos[0]};
        else if (last_grp_any[1]) last_absolute = {2'd1, last_grp_pos[1]};
        else if (last_grp_any[2]) last_absolute = {2'd2, last_grp_pos[2]};
        else if (last_grp_any[3]) last_absolute = {2'd3, last_grp_pos[3]};
        else                      last_absolute = 4'd0;

        opcode_valid = |opcode_grp_any;
        if      (opcode_grp_any[0]) opcode_absolute = {2'd0, opcode_grp_pos[0]};
        else if (opcode_grp_any[1]) opcode_absolute = {2'd1, opcode_grp_pos[1]};
        else if (opcode_grp_any[2]) opcode_absolute = {2'd2, opcode_grp_pos[2]};
        else if (opcode_grp_any[3]) opcode_absolute = {2'd3, opcode_grp_pos[3]};
        else                        opcode_absolute = 4'd0;

        raw_length    = ({1'b0, last_absolute} - byte_offset) + 5'd1;
        length        = (start_mark.start && last_valid && raw_length <= 5'd15) ? raw_length : 5'd0;
        opcode_offset = opcode_valid ? 4'({1'b0, opcode_absolute} - byte_offset) : 4'd0;
    end
    // 15: associate prefix data and metadata with the selected instruction.
    always_comb begin
        selected_prefixes = '0;
        selected_prefixes.present = opcode_valid;
        selected_prefixes.opcode_offset = opcode_offset;
        selected_prefix = is_single_prefix ? prefix_vectors[byte_offset[3:0]] : '0;
        selected_prefixes.operand32 = dbit ^ selected_prefix.operand32;
        selected_prefixes.address32 = dbit ^ selected_prefix.address32;
        selected_prefixes.locked = selected_prefix.locked;
        selected_prefixes.rep = selected_prefix.rep;
        selected_prefixes.segment_valid = selected_prefix.segment_valid;
        selected_prefixes.segment = selected_prefix.segment;
        view = '0;
        view.pc = window.pc + 32'(byte_offset);
        view.length = length;
        view.opcode_position = opcode_absolute;
        view.overlength = start_mark.start && start_mark.overlength;
        view.known = length != 0 && !start_mark.unknown;
        view.complete = view.known && !view.overlength && (!PARTIAL || length <= 8);
        view.prefixes = selected_prefixes;
    end
endmodule
