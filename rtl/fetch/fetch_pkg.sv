// IFU-private records (US5721855 Fig. 4): ISB halves and state, next-IP
// selection, ILD carry/selection/mark handoff, and the fetch line helpers.
// Shared identities, BTB results and instruction marks stay in z86_pkg.
package z86_fetch_pkg;
    import z86_pkg::*;

    // Prefix vectors, ILD predecode, BTB block/prediction records, and
    // IFU->ID marked/steered decode windows (US5721855 Fig. 4; US5630083).
    typedef struct packed {
        logic present, overlength;
        logic operand32, address32, locked;
        logic [1:0] rep;
        logic segment_valid;
        logic [2:0] segment;
        logic [3:0] opcode_offset;
    } prefixes_t;

    // US5630083 Fig. 6: one decoded candidate per retained byte, shared by ID lanes.
    typedef struct packed {
        logic operand32, address32, locked;
        logic [1:0] rep;
        logic segment_valid;
        logic [2:0] segment;
    } prefix_byte_vector_t;

    function automatic prefix_byte_vector_t decode_prefix_byte(input logic [7:0] value);
        prefix_byte_vector_t result;
        result = '0;
        case (value)
            8'h26: begin result.segment_valid = 1; result.segment = 0; end
            8'h2e: begin result.segment_valid = 1; result.segment = 1; end
            8'h36: begin result.segment_valid = 1; result.segment = 2; end
            8'h3e: begin result.segment_valid = 1; result.segment = 3; end
            8'h64: begin result.segment_valid = 1; result.segment = 4; end
            8'h65: begin result.segment_valid = 1; result.segment = 5; end
            8'h66: result.operand32 = 1;
            8'h67: result.address32 = 1;
            8'hf0: result.locked = 1;
            8'hf2: result.rep = 1;
            8'hf3: result.rep = 2;
            default: ;
        endcase
        return result;
    endfunction

    // US5630083 Fig. 8: byte marks live beside code before the rotator.
    typedef struct packed {
        logic start;
        logic opcode;
        logic last;
        logic unknown;
        logic overlength;
    } instruction_byte_mark_t;

    // 7-bit mode-independent per-byte ILD predecode (computed once on L1I fill
    // and stored in L1I BRAM alongside the 16-byte line).
    typedef enum logic [3:0] {
        ILD_OP1_NONE    = 4'd0,   // modrm=0, imm=0
        ILD_OP1_IMM8    = 4'd1,   // modrm=0, imm=1
        ILD_OP1_IMM16   = 4'd2,   // modrm=0, imm=2 (C2, CA)
        ILD_OP1_IMM24   = 4'd3,   // modrm=0, imm=3 (C8)
        ILD_OP1_IMMV    = 4'd4,   // modrm=0, imm=osz
        ILD_OP1_MOFFS   = 4'd5,   // modrm=0, imm=asz (A0..A3)
        ILD_OP1_PTR     = 4'd6,   // modrm=0, imm=osz+2 (9A, EA)
        ILD_OP1_M_NONE  = 4'd7,   // modrm=1, imm=0
        ILD_OP1_M_IMM8  = 4'd8,   // modrm=1, imm=1
        ILD_OP1_M_IMMV  = 4'd9,   // modrm=1, imm=osz
        ILD_OP1_M_F6    = 4'd10,  // modrm=1, F6 (modrm.reg<=1 ? 1 : 0)
        ILD_OP1_M_F7    = 4'd11,  // modrm=1, F7 (modrm.reg<=1 ? osz : 0)
        ILD_OP1_ESC0F   = 4'd12,  // 0F escape
        ILD_OP1_PFX_OTH = 4'd13,  // prefix (26,2E,36,3E,64,65,F0,F2,F3)
        ILD_OP1_PFX_66  = 4'd14,  // prefix 66
        ILD_OP1_PFX_67  = 4'd15   // prefix 67
    } ild_op1_t;

    typedef enum logic [2:0] {
        ILD_OP2_UNREC   = 3'd0,   // unrecognized 0F second byte
        ILD_OP2_PLAIN   = 3'd1,   // modrm=0, imm=0
        ILD_OP2_IMMV    = 3'd2,   // modrm=0, imm=osz (0F 80..8F)
        ILD_OP2_MODRM   = 3'd3,   // modrm=1, imm=0
        ILD_OP2_M_IMM8  = 3'd4    // modrm=1, imm=1 (0F A4, AC, BA)
    } ild_op2_t;

    typedef struct packed {
        ild_op1_t op1;
        ild_op2_t op2;
    } ild_byte_pre_t;

    function automatic ild_byte_pre_t ild_predecode_byte(input logic [7:0] b);
        ild_byte_pre_t p;
        if (b == 8'h66)
            p.op1 = ILD_OP1_PFX_66;
        else if (b == 8'h67)
            p.op1 = ILD_OP1_PFX_67;
        else if (b inside {8'h26, 8'h2e, 8'h36, 8'h3e, 8'h64, 8'h65, 8'hf0, 8'hf2, 8'hf3})
            p.op1 = ILD_OP1_PFX_OTH;
        else if (b == 8'h0f)
            p.op1 = ILD_OP1_ESC0F;
        else if (b == 8'hf6)
            p.op1 = ILD_OP1_M_F6;
        else if (b == 8'hf7)
            p.op1 = ILD_OP1_M_F7;
        else if (b inside {8'h6b, 8'h80, 8'h82, 8'h83, 8'hc0, 8'hc1, 8'hc6})
            p.op1 = ILD_OP1_M_IMM8;
        else if (b inside {8'h69, 8'h81, 8'hc7})
            p.op1 = ILD_OP1_M_IMMV;
        else if ((b < 8'h40 && !b[2]) || b[7:4] == 4'h8 || b[7:3] == 5'b11011 ||
                 b inside {8'h62, 8'h63, 8'hc4, 8'hc5, 8'hd0, 8'hd1, 8'hd2, 8'hd3, 8'hfe, 8'hff})
            p.op1 = ILD_OP1_M_NONE;
        else if ((b < 8'h40 && b[2:0] == 3'd4) || b[7:4] == 4'h7 || b[7:3] == 5'b10110 ||
                 b inside {8'h6a, 8'ha8, 8'hcd, 8'hd4, 8'hd5,
                           8'he0, 8'he1, 8'he2, 8'he3, 8'he4, 8'he5, 8'he6, 8'he7, 8'heb})
            p.op1 = ILD_OP1_IMM8;
        else if ((b < 8'h40 && b[2:0] == 3'd5) || b[7:3] == 5'b10111 ||
                 b inside {8'h68, 8'ha9, 8'he8, 8'he9})
            p.op1 = ILD_OP1_IMMV;
        else if (b inside {8'ha0, 8'ha1, 8'ha2, 8'ha3})
            p.op1 = ILD_OP1_MOFFS;
        else if (b inside {8'hc2, 8'hca})
            p.op1 = ILD_OP1_IMM16;
        else if (b == 8'hc8)
            p.op1 = ILD_OP1_IMM24;
        else if (b inside {8'h9a, 8'hea})
            p.op1 = ILD_OP1_PTR;
        else
            p.op1 = ILD_OP1_NONE;

        if (b inside {8'ha4, 8'hac, 8'hba})
            p.op2 = ILD_OP2_M_IMM8;
        else if (b inside {8'h00, 8'h01, 8'h02, 8'h03,
                           8'h20, 8'h21, 8'h22, 8'h23, 8'h24, 8'h26,
                           8'ha3, 8'ha5, 8'hab, 8'had, 8'haf,
                           8'hb0, 8'hb1, 8'hb2, 8'hb3, 8'hb4, 8'hb5, 8'hb6, 8'hb7,
                           8'hbb, 8'hbc, 8'hbd, 8'hbe, 8'hbf, 8'hc0, 8'hc1, 8'hc7} ||
                 b[7:4] inside {4'h4, 4'h9})
            p.op2 = ILD_OP2_MODRM;
        else if (b[7:4] == 4'h8)
            p.op2 = ILD_OP2_IMMV;
        else if (b inside {8'h06, 8'h08, 8'h09, 8'h0b, 8'hff,
                           8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h35,
                           8'ha0, 8'ha1, 8'ha2, 8'ha8, 8'ha9, 8'haa} ||
                 b[7:3] == 5'b11001)
            p.op2 = ILD_OP2_PLAIN;
        else
            p.op2 = ILD_OP2_UNREC;
        return p;
    endfunction

    function automatic ild_byte_pre_t [15:0] ild_predecode_line(input logic [127:0] line_data);
        ild_byte_pre_t [15:0] res;
        for (int i = 0; i < 16; i++)
            res[i] = ild_predecode_byte(line_data[i*8 +: 8]);
        return res;
    endfunction

    // Single-source-of-truth ModR/M presence predicate derived from `ild_predecode_byte`.
    function automatic logic raw_opc_has_modrm(input logic [15:0] opc16);
        ild_byte_pre_t p;
        if (opc16[7:0] == 8'h0f) begin
            p = ild_predecode_byte(opc16[15:8]);
            return p.op2 inside {ILD_OP2_MODRM, ILD_OP2_M_IMM8};
        end
        p = ild_predecode_byte(opc16[7:0]);
        return p.op1 inside {ILD_OP1_M_NONE, ILD_OP1_M_IMM8, ILD_OP1_M_IMMV, ILD_OP1_M_F6, ILD_OP1_M_F7};
    endfunction

    // US5630083 Fig. 8 / US5559974 Fig. 5 combinational opcode/ModR/M format record.
    typedef struct packed {
        prefixes_t prefixes;
        logic [7:0] opcode;
        logic escaped, has_modrm, has_sib;
        logic [4:0] opcode_end, immediate_offset;
        logic [2:0] displacement_bytes;
    } instruction_format_t;

    // 15L: extract opcode, ModR/M, SIB, displacement and immediate offset from the
    // first 4 pre-steered bytes (US5630083 Figs. 6/8/10; US5559974 Fig. 5).
    function automatic instruction_format_t extract_instruction_format(
        input logic [31:0] bytes32,
        input prefixes_t   selected_prefixes,
        input logic [3:0]  opcode_offset,
        input logic        fast_hints_valid = 1'b0,
        input logic        fast_escaped     = 1'b0,
        input logic        fast_has_modrm   = 1'b0,
        input bit          check_max_bytes  = 1'b0,
        input int          max_bytes        = 15
    );
        instruction_format_t format;
        logic [7:0] b0, b1, b2, b3, opcode, modrm, sib;
        logic [4:0] base_pos, position;
        format = '0;
        b0 = (!check_max_bytes || (0 + int'(opcode_offset) < max_bytes)) ? bytes32[7:0]   : 8'd0;
        b1 = (!check_max_bytes || (1 + int'(opcode_offset) < max_bytes)) ? bytes32[15:8]  : 8'd0;
        b2 = (!check_max_bytes || (2 + int'(opcode_offset) < max_bytes)) ? bytes32[23:16] : 8'd0;
        b3 = (!check_max_bytes || (3 + int'(opcode_offset) < max_bytes)) ? bytes32[31:24] : 8'd0;
        format.prefixes = selected_prefixes;
        format.prefixes.opcode_offset = opcode_offset;
        format.escaped = (!check_max_bytes && fast_hints_valid) ? fast_escaped : (b0 == 8'h0f);
        opcode = format.escaped ? b1 : b0;
        modrm  = format.escaped ? b2 : b1;
        sib    = format.escaped ? b3 : b2;
        base_pos = format.escaped ? 5'd2 : 5'd1;
        format.opcode = opcode;
        format.opcode_end = {1'b0, opcode_offset} + base_pos;
        format.has_modrm = (!check_max_bytes && fast_hints_valid) ?
            fast_has_modrm : raw_opc_has_modrm({b1, b0});
        if (format.has_modrm) begin
            format.has_sib = format.prefixes.address32 && modrm[7:6] != 3 && modrm[2:0] == 4;
            if (modrm[7:6] == 1) format.displacement_bytes = 3'd1;
            if (modrm[7:6] == 2) format.displacement_bytes = format.prefixes.address32 ? 3'd4 : 3'd2;
            if (modrm[7:6] == 0 &&
                    (format.prefixes.address32 ?
                        (format.has_sib ? sib[2:0] == 5 : modrm[2:0] == 5) : modrm[2:0] == 6))
                format.displacement_bytes = format.prefixes.address32 ? 3'd4 : 3'd2;
        end
        position = base_pos + 5'(format.has_modrm) + 5'(format.has_sib);
        format.immediate_offset = {1'b0, opcode_offset} + position + 5'(format.displacement_bytes);
        return format;
    endfunction

    // Stage-12 BTB block/prediction records (US5574871 Figs. 6–8).
    typedef struct packed {
        logic valid, taken, rsb_spec_applied;
        logic [3:0] end_offset;
        logic [31:0] target;
        logic [10:0] train_ghr, restore_ghr;
    } btb_prediction_t;

    typedef struct packed {
        logic valid, rsb_spec_applied;
        logic [3:0] rsb_spec_offset;
        logic [31:0] linear_base;
        logic [3:0] lookup_offset;
        logic [15:0] hit_marks;
        logic taken;
        logic [3:0] end_offset;
        logic [1:0] kind;
        logic [31:0] target;
        logic taken2;
        logic [3:0] end_offset2;
        logic [1:0] kind2;
        logic [31:0] target2;
        logic taken3;
        logic [3:0] end_offset3;
        logic [1:0] kind3;
        logic [31:0] target3;
        logic has_more_taken;
        logic [10:0] ghr;
    } btb_block_t;

    function automatic logic btb_result_covers(input btb_block_t result,
                                                input logic [31:0] linear_pc);
        logic [3:0] off;
        off = linear_pc[3:0];
        return result.valid &&
            result.linear_base == {linear_pc[31:4], 4'b0} &&
            result.lookup_offset <= off &&
            (!result.taken || result.end_offset >= off ||
             ((DECODE_WIDTH > 1) && result.taken2 && result.end_offset2 >= off) ||
             ((DECODE_WIDTH > 1) && result.taken3 && result.end_offset3 >= off) ||
             !result.has_more_taken);
    endfunction

    function automatic btb_block_t btb_slice_for_pc(input btb_block_t result,
                                                     input logic [31:0] linear_pc);
        btb_block_t s;
        logic [3:0] off;
        s   = result;
        off = linear_pc[3:0];
        s.taken2 = 1'b0; s.end_offset2 = 4'd0; s.kind2 = 2'd0; s.target2 = 32'd0;
        s.taken3 = 1'b0; s.end_offset3 = 4'd0; s.kind3 = 2'd0; s.target3 = 32'd0;
        s.has_more_taken = 1'b0;
        if (result.taken ? (result.end_offset >= off) :
                           (result.kind == 2'b01 && result.end_offset >= off)) begin
            s.rsb_spec_applied = result.rsb_spec_applied && result.taken &&
                                 (result.end_offset == result.rsb_spec_offset);
        end else if ((DECODE_WIDTH > 1) && result.taken2 && result.end_offset2 >= off) begin
            s.taken            = 1'b1;
            s.end_offset       = result.end_offset2;
            s.kind             = result.kind2;
            s.target           = result.target2;
            s.rsb_spec_applied = result.rsb_spec_applied &&
                                 (result.end_offset2 == result.rsb_spec_offset);
        end else if ((DECODE_WIDTH > 1) && result.taken3 && result.end_offset3 >= off) begin
            s.taken            = 1'b1;
            s.end_offset       = result.end_offset3;
            s.kind             = result.kind3;
            s.target           = result.target3;
            s.rsb_spec_applied = result.rsb_spec_applied &&
                                 (result.end_offset3 == result.rsb_spec_offset);
        end else begin
            s.taken            = 1'b0;
            s.end_offset       = 4'd0;
            s.kind             = 2'd0;
            s.target           = 32'd0;
            s.rsb_spec_applied = 1'b0;
        end
        return s;
    endfunction

    typedef struct packed {
        logic [31:0] pc;
        logic [127:0] bytes;
        instruction_byte_mark_t [15:0] marks;
        logic [15:0] page_fault;
        logic [15:0][3:0] pf_error;
        btb_block_t [1:0] predictions;
        logic [4:0] count;
    } marked_instruction_window_t;

    typedef struct packed {
        logic [31:0] pc;
        logic [4:0] length;
        logic [3:0] opcode_position;
        logic known, complete, overlength;
        prefixes_t prefixes;
    } instruction_view_t;

    typedef enum logic [1:0] {
        DECODE_NORMAL, DECODE_UNKNOWN, DECODE_OVERLENGTH
    } decode_diagnostic_t;

    typedef struct packed {
        logic [4:0] offset, length;
        logic [3:0] opcode_position;
        logic valid;
        decode_diagnostic_t diagnostic;
        prefixes_t prefixes;
        btb_prediction_t prediction;
        logic fast_hints_valid;
        logic fast_escaped;
        logic fast_has_modrm;
    } decode_lane_t;

    typedef struct packed {
        logic [127:0] bytes;
        logic [31:0] pc;
        logic [4:0] count;
        logic [15:0] page_fault;
        logic [15:0][3:0] pf_error;
        prefix_byte_vector_t [15:0] prefix_vectors;
        decode_lane_t [2:0] lanes;
    } decode_window_t;

    function automatic prefixes_t scan_prefixes(input logic [119:0] bytes_in,
                                               input logic [4:0] available);
        prefixes_t result;
        logic leading, is_prefix;
        logic [7:0] current;
        result = '0;
        leading = 1;
        for (int index = 0; index < 15; index++) begin
            current = bytes_in[index * 8 +: 8];
            is_prefix = current inside {
                8'h26, 8'h2e, 8'h36, 8'h3e, 8'h64, 8'h65, 8'h66, 8'h67, 8'hf0, 8'hf2, 8'hf3
            };
            if (leading && 5'(index) < available) begin
                if (!is_prefix) begin
                    result.present = 1;
                    result.opcode_offset = 4'(index);
                end else begin
                    case (current)
                        8'h66: result.operand32 = 1;
                        8'h67: result.address32 = 1;
                        8'hf0: result.locked = 1;
                        8'hf2: result.rep = 1;
                        8'hf3: result.rep = 2;
                        default: begin
                            result.segment_valid = 1;
                            case (current)
                                8'h26: result.segment = 0;
                                8'h2e: result.segment = 1;
                                8'h36: result.segment = 2;
                                8'h3e: result.segment = 3;
                                8'h64: result.segment = 4;
                                8'h65: result.segment = 5;
                                default: result.segment = 3;
                            endcase
                        end
                    endcase
                end
            end
            leading = leading && is_prefix;
        end
        result.overlength = leading && available >= 15;
        return result;
    endfunction

    function automatic logic real_code_extent(
        input logic [31:0] offset,
        input logic [4:0] byte_count
    );
        logic [5:0] block_end;
        block_end = {1'b0, offset[4:0]} + {1'b0, byte_count};
        return byte_count != 0 && offset[31:16] == 0 &&
            (offset[15:5] != 11'h7ff || block_end <= 6'd32);
    endfunction

    function automatic logic code_extent_ok(
        input logic [31:0] offset,
        input logic [4:0]  byte_count,
        input logic [31:0] cs_limit
    );
        logic [32:0] last_byte;
        last_byte = {1'b0, offset} + {28'd0, byte_count} - 33'd1;
        return byte_count != 5'd0 && last_byte <= {1'b0, cs_limit};
    endfunction

    // IFU byte storage, line identity and ILD mark handoff.

    localparam int FETCH_LINES = z86_pkg::FETCH_HALVES;

    typedef struct packed {
        logic valid, target, target_next, lookahead2;
        logic [31:0] pc;
    } fetch_select_t;

    typedef struct packed {
        logic valid, pending, page_fault;
        logic [3:0] pf_error;
        logic [31:0] base, id;
        logic [127:0] data;
        ild_byte_pre_t [15:0] pre;
        instruction_byte_mark_t [15:0] marks;
        btb_block_t prediction;
        logic [1:0] mark_epoch;
        logic marks_self_only;
        logic marks_from_zero;
        logic marks_cached;
    } fetch_line_t;

    typedef struct packed {
        fetch_line_t [FETCH_LINES-1:0] lines;
        logic [31:0] pc, epoch;
        logic held;
        logic [31:0] address, id;
        logic [2:0] outstanding;
        logic target_valid, target_deferred;
        logic [31:0] target_pc, target_raw_lin, target_next_pc, target_next_raw_lin;
        logic [31:0] mark_pc, mark_raw_lin, mark_next_raw_lin;
        logic [1:0] mark_epoch;
        logic [4:0] target_epoch;
        logic target_mark_attempted;
        logic target_next_rescan;
    } fetch_state_t;

    // IFU line helpers shared by pointer logic 440, next-IP 450 and the ISB
    // 410: the physical 16-byte block holding an IP offset (64K wrap when
    // !code32 before the segment base, full 32-bit EIP when code32, A20 after
    // it), and the offset of the next block along from an offset.
    function automatic logic [31:0] fetch_offset_mask(input logic [31:0] offset,
                                                      input logic code32);
        return code32 ? offset : {16'd0, offset[15:0]};
    endfunction
    function automatic logic [31:0] fetch_line_of(input logic [31:0] offset,
                                                  input logic [31:0] base,
                                                  input logic enable_a20,
                                                  input logic code32);
        return a20(base + fetch_offset_mask(offset, code32), enable_a20) & 32'hfffffff0;
    endfunction
    function automatic logic [31:0] fetch_successor_block_pc(input logic [31:0] offset,
                                                             input logic [31:0] base,
                                                             input logic code32);
        logic [3:0] linear_low4;
        logic [31:0] next_off;
        linear_low4 = base[3:0] + offset[3:0];
        next_off = offset + 32'd16 - {28'd0, linear_low4};
        return fetch_offset_mask(next_off, code32);
    endfunction

    // 2-LUT-level 32-bit equality avoids 4-stage CARRY8 comparator chains.
    function automatic logic eq32_no_carry(input logic [31:0] a, input logic [31:0] b);
        logic [10:0] eq_s;
        eq_s[0]  = (a[2:0]   == b[2:0]);
        eq_s[1]  = (a[5:3]   == b[5:3]);
        eq_s[2]  = (a[8:6]   == b[8:6]);
        eq_s[3]  = (a[11:9]  == b[11:9]);
        eq_s[4]  = (a[14:12] == b[14:12]);
        eq_s[5]  = (a[17:15] == b[17:15]);
        eq_s[6]  = (a[20:18] == b[20:18]);
        eq_s[7]  = (a[23:21] == b[23:21]);
        eq_s[8]  = (a[26:24] == b[26:24]);
        eq_s[9]  = (a[29:27] == b[29:27]);
        eq_s[10] = (a[31:30] == b[31:30]);
        return (&eq_s[5:0]) && (&eq_s[10:6]);
    endfunction

    // Single-increment next-block linear address (shared by pointer_logic, ild, ifbr),
    // handling 16-bit 0xffff -> 0x0000 IP wrap and arbitrary byte-aligned cs_base.
    function automatic logic [31:0] fast_succ_linear(
        input logic [31:0] cur_pc,
        input logic [31:0] base,
        input logic [31:0] base_p16,
        input logic [31:0] cur_lin,
        input logic [31:0] cur_lin_p16,
        input logic        is_code32
    );
        logic wraps16;
        logic [27:0] wrap_hi;
        wraps16 = !is_code32 && (cur_pc[15:4] == 12'hfff) && (cur_pc[3:0] >= cur_lin[3:0]);
        wrap_hi = (base[3:0] == 4'd0) ? base[31:4] : base_p16[31:4];
        return {wraps16 ? wrap_hi : cur_lin_p16[31:4], 4'b0000};
    endfunction

    function automatic logic [31:0] fast_succ_raw_lin(
        input logic [31:0] pc,
        input logic [31:0] base,
        input logic [31:0] cur_raw_lin,
        input logic        is_code32
    );
        logic wraps16;
        logic [27:0] wrap_hi;
        wraps16 = !is_code32 && (pc[15:4] == 12'hfff) && (pc[3:0] >= cur_raw_lin[3:0]);
        wrap_hi = (base[3:0] == 4'd0) ? base[31:4] : (base[31:4] + 28'd1);
        return {wraps16 ? wrap_hi : (cur_raw_lin[31:4] + 28'd1), 4'b0000};
    endfunction

    function automatic logic [31:0] fast_succ_from_pc(
        input logic [31:0] pc,
        input logic [31:0] base,
        input logic [31:0] base_p16,
        input logic        is_code32
    );
        logic [3:0] low4;
        logic wraps16;
        logic [27:0] wrap_hi;
        logic [31:0] seq_next;
        low4     = base[3:0] + pc[3:0];
        wraps16  = !is_code32 && (pc[15:4] == 12'hfff) && (pc[3:0] >= low4);
        wrap_hi  = (base[3:0] == 4'd0) ? base[31:4] : base_p16[31:4];
        seq_next = base_p16 + fetch_offset_mask(pc, is_code32);
        return {wraps16 ? wrap_hi : seq_next[31:4], 4'b0000};
    endfunction

    // US5758116 Figs. 3B/12: carry state between four-cell SCC iterations
    // and between blocks. z86 predecodes each start's full prefix grammar;
    // move carries its pending length and begun carries opcode positioning.
    // A diagnosed opcode may still owe its END next chunk.
    //
    // `pc` is the cursor this state belongs to. It can point inside an
    // instruction, so a pass must never run from that cursor without it: any
    // other cursor discards the state and starts a fresh instruction.
    typedef struct packed {
        logic valid;
        logic [31:0] pc;
        logic [15:0] move;
        logic begun;
        logic stop; // Finish a diagnosed opcode's pending END, then stop scanning.
    } fetch_ild_carry_t;

    // One registered four-byte chunk, masked into a resident 16-byte half.
    // block_pc names the sequential cursor it advances, or the original
    // speculative target. Target restart clears old grammar once; done yields
    // after a completed landing instruction, a terminal diagnostic or a stall.
    typedef struct packed {
        logic valid, target;
        logic restart, done, rescan; // First/final chunk of a speculative grammar scan.
        logic has_block_marks;
        logic [FETCH_LINES-1:0] block_sel;
        logic [31:0] block_id;
        logic [31:0] block_pc;
        logic [4:0]  target_epoch;
        logic [15:0] block_mask;
        instruction_byte_mark_t [15:0] marks;
        logic [5:0] marked_bytes;
    } fetch_mark_result_t;

    // Selection captures this identity/context together with the scanner's
    // byte payload. CS-base/A20/half lookup precede the payload register;
    // live identities qualify publication after the four-cell marking cone.

    // `block_pc` is the cursor value the pass began at. It travels with the
    // pass because the cursor can be moved while one is in flight, and a
    // result must never advance a cursor it did not start from.
    typedef struct packed {
        logic valid, target;
        logic [FETCH_LINES-1:0] block_sel, carry_sel;
        logic [31:0] block_id, carry_id;
        logic [31:0] block_pc;
        logic [4:0]  target_epoch;
        logic [3:0] start_offset;
        fetch_ild_carry_t carry_in;
    } fetch_mark_select_t;

    // Frontend inter-cluster channel structs (US5721855 Fig. 4 / Fig. 6).
    typedef struct packed {
        logic        clear;
        logic        train;
        logic        conditional;
        logic [1:0]  train_type;
        logic        taken;
        logic        mispredict;
        logic [31:0] pc;
        logic [31:0] target;
        logic [10:0] ghr;
    } predictor_train_t;

    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] restart_pc;
        logic        retain_blocks;
        logic        jeu_sel;
        logic [31:0] jeu_pc;
        logic [31:0] bac_pc;
    } frontend_restart_t;

    // Co-located L1I BRAM ILD mark cache line/writeback records (Stage 11-13).
    typedef struct packed {
        logic        valid;
        logic        code32;
        logic [4:0]  marked_end;
        logic [15:0] start;
        logic [15:0] opcode;
        logic [15:0] last;
    } icache_mark_line_t;

    typedef struct packed {
        logic        valid;
        logic [5:0]  block_id;
        logic        code32;
        logic [4:0]  marked_end;
        logic [15:0] start;
        logic [15:0] opcode;
        logic [15:0] last;
    } icache_mark_wb_t;

    typedef struct packed {
        logic            lookup_valid;
        logic [31:0]     lookup_linear;
        logic [31:0]     lookup_id;
        logic            valid;
        logic [31:0]     addr;
        logic [31:0]     id;
        logic            bypass;
        icache_mark_wb_t mark_wb;
    } icache_fetch_req_t;

    typedef struct packed {
        logic                 valid;
        logic [31:0]          id;
        logic [127:0]         data;
        ild_byte_pre_t [15:0] pre;
        icache_mark_line_t    marks;
    } icache_fetch_resp_t;
endpackage
