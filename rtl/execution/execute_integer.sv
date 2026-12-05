// Integer result calculation, independent of writeback arbitration.
// Shen & Lipasti §7.4.1 / Fig. 7.14; US5574942 Fig. 3: several functional
// units share a dispatch port. Preserve the existing operand/WB registers.
// Mul/div context updates and branch recovery are separate accepted transactions.
module execute_integer
    import z86_pkg::*;
#(
    parameter bit PORT1_ALU          = 0
) (
    input  execution_payload_t payload,
    input  logic [31:0]        branch_target,
    input  logic [7:0]         branch_fault,
    input  logic [31:0]        rrf_flags,
    input  logic               system_flags_written,
    input  logic [31:0]        cr0,
    input  logic [31:0]        cr4,
    input  logic [31:0]        control_read_data,
    input  logic               control_read_supported,
    input  logic               control_write_supported,
    input  logic               itlb_cmd_armed,
    input  logic [31:0]        cs_base,
    input  logic [31:0]        segment_cs_base,
    input  logic [31:0]        segment_cs_limit_plus1,
    input  control_protocol_t  control_protocol,
    input  logic [31:0]        live_reg37,
    input  logic [15:0]        desc_lookup_sel,
    input  logic               tentative_vm,
    input  logic [1:0]         segment_cpl,
    input  logic [15:0]        segments[6],
    output writeback_t         candidate,
    output writeback_t         bypass_candidate,
    output logic               supported
);
    // Architectural EFLAGS modification masks & 619 SIGEVENT / CREG.1CF / REG.37 protocol constants.
    localparam logic [31:0] EFLAGS_MOD_MASK         = 32'h003f_7fd5,
                            EFLAGS_MOD_MASK_NO_RF   = 32'h003e_7fd5;
    localparam logic [8:0]  SIGEVENT_COMPLETE_231   = 9'h0e7,
                            SIGEVENT_ITLB_FLUSH_204 = 9'h0cc,
                            SIGEVENT_TASK_EIP_92    = 9'h05c,
                            SIGEVENT_SYNC_98        = 9'h062;
    localparam logic [31:0] CREG1CF_EVENT_COMPLETE  = 32'd1,
                            CREG1CF_IRET_BEGIN      = 32'd4,
                            CREG1CF_IRQ_SHADOW_8    = 32'd8,
                            CREG1CF_IRQ_SHADOW_16   = 32'd16,
                            CREG1CF_FAULT_ENTRY     = 32'd32,
                            CREG1CF_ALT_162         = 32'd162,
                            CREG1CF_RESET_4000      = 32'h4000;
    localparam logic [31:0] REG37_FAR_BRANCH        = 32'h8000_0005,
                            REG37_IRET              = 32'h8004_0004,
                            REG37_EVENT_A           = 32'ha000_0004,
                            REG37_EVENT_B           = 32'hb000_0004,
                            REG37_CLOSE             = 32'h0000_00ff;

    logic [31:0] alu_result, alu_flags, shift_result, shift_flags, shift_mask;
    logic alu_packet;
    assign alu_packet = payload.u.op inside {ALU_ADD, ALU_OR, ALU_AND, ALU_SUBT,
        ALU_CMP, ALU_XOR, ALU_ADC, ALU_SBB, ALU_SUB_NZ};
    alu integer_alu (
        .op(payload.u.op == ALU_ADD_DF ? ALU_ADD :
            payload.u.op == ALU_SUB_NZ ? ALU_SUBT : payload.u.op),
        .src((payload.u.kind == U_ALU && payload.u.flags_local && payload.u.flags_read && payload.u.counted) ?
             (rrf_flags | 32'd2) :
             (payload.u.op == ALU_ADD_DF && rrf_flags[10] ? 32'd0 - payload.b[31:0] : payload.b[31:0])),
        .dst((payload.u.kind == U_ALU && payload.u.flags_local && payload.u.flags_read && !payload.u.counted) ?
             (rrf_flags | 32'd2) : payload.a[31:0]),
        .op_size(payload.u.size),
        .flags(unpack_execution_flags(payload.flags)),
        .update_carry(alu_packet || payload.u.mask[0]),
        .result(alu_result),
        .flags_out(alu_flags)
    );
    if (!PORT1_ALU) begin : p0_shifter
        shift shifter (
            .value(payload.a[31:0]),
            .count(payload.b[31:0]),
            .flags(unpack_execution_flags(payload.flags)),
            .size(payload.u.size),
            .op(payload.u.op[2:0]),
            .result(shift_result),
            .flags_out(shift_flags),
            .write_mask(shift_mask)
        );
    end else begin : p1_no_shifter
        assign shift_result = 32'd0;
        assign shift_flags = 32'd0;
        assign shift_mask = 32'd0;
    end
    // 33: shared effective-address calculation for U_EA (LEA / ADDR_ADD / EA_STRIDE)
    // reused by both `bypass_candidate` and full `candidate`.
    logic [31:0] ea_disp_c, ea_raw_c, ea_offset_c;
    assign ea_disp_c   = (payload.u.op == EA_STRIDE && rrf_flags[10]) ?
                         (32'd0 - payload.u.address.displacement) : payload.u.address.displacement;
    assign ea_raw_c    = payload.a[31:0] +
                         (payload.b[31:0] << (payload.u.address.enabled ? payload.u.address.scale : 2'd0)) +
                         (payload.u.address.enabled ? ea_disp_c : 32'd0);
    assign ea_offset_c = (!payload.u.address.enabled || !payload.u.address.addr32) ?
                         {16'd0, ea_raw_c[15:0]} : ea_raw_c;

    // 33: fast EU-bypass payload restricted strictly to `is_eu_bypass_producer`
    // integer kinds (zero dependence on `control_read_data`, `U_SYSTEM`, `U_FLAGS`,
    // `U_SEG`, `U_BAD`, `U_BIT`, `U_DOUBLE_SHIFT`, `U_BR`, `ALU_SUB_NZ`, `MOV_FLAG_EXTRACT`,
    // or fault decode; severs `control_registers -> eu_bypass0 -> rs_buffer`).
    always_comb begin : calculate_bypass
        execute_t u;
        logic [63:0] a, b, v;
        logic [31:0] a32, b32, f, fl;
        u   = payload.u;
        a   = payload.a;
        b   = payload.b;
        a32 = a[31:0];
        b32 = b[31:0];
        f   = unpack_execution_flags(payload.flags);
        v   = 64'd0;
        fl  = f;
        bypass_candidate           = '0;
        bypass_candidate.tag       = payload.tag;
        bypass_candidate.flag_mask = u.mask;
        case (u.kind)
            U_MOV: begin
                if (PORT1_ALU) begin
                    case (u.op)
                        MOV_BSWAP: begin
                            v = {32'd0, a32[7:0], a32[15:8], a32[23:16], a32[31:24]};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_EXTRACT_HI16: begin
                            v = {48'd0, a[31:16]};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_TRANSPORTUIP: begin
                            v = {32'd0, a32};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_FPEXTRACT_FLAGS: begin
                            v = {58'd0, pack_flags(f) & payload.flags_valid};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        default: begin
                            logic top_bit_mov;
                            v = {32'd0, a32 & sizemask(u.size)};
                            top_bit_mov = u.size == 2'd0 ? v[7] : u.size == 2'd1 ? v[15] : v[31];
                            bypass_candidate.local_flags = '{
                                value: (v[31:0] == 32'd0 ? 6'h08 : 6'h00) | (top_bit_mov ? 6'h10 : 6'h00),
                                valid: 6'h3f
                            };
                        end
                    endcase
                end else begin
                    case (u.op)
                        MOV_BSWAP: begin
                            v = {32'd0, a32[7:0], a32[15:8], a32[23:16], a32[31:24]};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_EXTRACT_HI32: begin
                            v = {32'd0, a[63:32]};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_EXTRACT_HI16: begin
                            v = {48'd0, a[31:16]};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_CONCAT: begin
                            int wbits;
                            wbits = 8 << u.size;
                            v = ((a & sizemask64(u.size)) << wbits) | (b & sizemask64(u.size));
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_WUINSERT_FLAGS: begin
                            v = a;
                            bypass_candidate.fp_hi = payload.a_fp;
                            fl = (f & ~FM) | unpack_flags(b[5:0]);
                            bypass_candidate.local_flags = '{value: b[5:0], valid: 6'h3f};
                            bypass_candidate.count_packet = '{valid: 1'b1, size: 2'd0, count: b[4:0]};
                        end
                        MOV_MOVEMERGEFLGS: begin
                            v = b & sizemask64(u.size);
                            bypass_candidate.fp_hi = payload.b_fp;
                            bypass_candidate.local_flags.value = pack_flags(f) & payload.flags_valid;
                            bypass_candidate.local_flags.valid = payload.flags_valid;
                        end
                        MOV_TRANSPORTUIP: begin
                            v = {32'd0, a32};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_FPEXTRACT_FLAGS: begin
                            v = {58'd0, pack_flags(f) & payload.flags_valid};
                            bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        default: begin
                            logic top_bit_mov;
                            v = a & sizemask64(u.size);
                            top_bit_mov = u.size == 2'd0 ? v[7] : u.size == 2'd1 ? v[15] : u.size == 2'd2 ? v[31] : v[63];
                            bypass_candidate.local_flags = '{
                                value: (v == 64'd0 ? 6'h08 : 6'h00) | (top_bit_mov ? 6'h10 : 6'h00),
                                valid: 6'h3f
                            };
                        end
                    endcase
                end
            end
            U_SET: v = {63'd0, cond(u.op, f)};
            U_SELECT: begin
                logic sel_take;
                sel_take = cond(u.op, f);
                v = sel_take ? a : b;
                if (!PORT1_ALU) bypass_candidate.fp_hi = sel_take ? payload.a_fp : payload.b_fp;
                bypass_candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
            end
            U_ALU: begin
                v  = {32'd0, alu_result & sizemask(u.size)};
                fl = alu_flags;
                if (alu_packet) begin
                    bypass_candidate.local_flags.value = pack_flags(alu_flags);
                    bypass_candidate.local_flags.valid = 6'h3f;
                end
            end
            U_FLAG_MERGE: if (!PORT1_ALU) begin
                v = b & sizemask64(u.size);
                bypass_candidate.fp_hi = payload.b_fp;
                bypass_candidate.local_flags.value = pack_flags(f) & payload.flags_valid;
                bypass_candidate.local_flags.valid = payload.flags_valid;
            end
            U_EA: begin
                v = {32'd0, ea_offset_c};
            end
            U_SHIFT: if (!PORT1_ALU) begin
                v = {32'd0, shift_result};
                fl = (f & ~shift_mask) | (shift_flags & shift_mask);
                bypass_candidate.flag_mask = u.mask & pack_flags(shift_mask);
                if (b32[4:0] != 5'd0)
                    bypass_candidate.local_flags = '{value: pack_flags(fl) & pack_flags(shift_mask), valid: pack_flags(shift_mask)};
                else
                    bypass_candidate.local_flags = '{value: pack_flags(f), valid: 6'h3f};
            end
            U_SEXT: begin
                if (u.op == SEXT_SIGN_WORD) v = {32'd0, a32[15] ? 32'hffff : 32'd0};
                else if (u.op == SEXT_WORD) v = {32'd0, {16{a32[15]}}, a32[15:0]};
                else v = {32'd0, {24{a32[7]}}, a32[7:0]};
                bypass_candidate.local_flags = '{
                    value: (v[31:0] == 32'd0 ? 6'h08 : 6'h00) | (v[31] ? 6'h10 : 6'h00),
                    valid: 6'h3f
                };
            end
            default: ;
        endcase
        if (u.merge_mode != 2'd0) begin
            logic [31:0] hi_src;
            hi_src = u.merge_from_b ? b32 : a32;
            case (u.merge_mode)
                2'd1: v = {32'd0, hi_src[31:8], v[7:0]};
                2'd2: v = {32'd0, hi_src[31:16], v[7:0], hi_src[7:0]};
                2'd3: v = {32'd0, hi_src[31:16], v[15:0]};
                default: ;
            endcase
        end
        bypass_candidate.data  = PORT1_ALU ? {31'd0, v[32:0]} : v;
        bypass_candidate.flags = fl;
    end

    // 33: calculate integer/packet/flag result and attached local predicates.
    always_comb begin : calculate
        execute_t u;
        logic [63:0] a, b, v;
        logic [31:0] a32, b32, f, fl, m, offset, linear, branch_value;
        logic [7:0] eventcode;
        u = payload.u;
        a = payload.a;
        b = payload.b;
        a32 = a[31:0];
        b32 = b[31:0];
        f = unpack_execution_flags(payload.flags);
        v = 0;
        fl = f;
        m = 0;
        offset = 0;
        linear = 0;
        branch_value = 0;
        eventcode = 0;
        supported = 1;
        candidate = '0;
        candidate.tag = payload.tag;
        candidate.flag_mask = u.mask;
        if (PORT1_ALU && (is_port0_only_uop(u.kind, u.op) || u.size == 2'd3)) begin
            eventcode = 8'd255;
            supported = 0;
        end else case (u.kind)
            U_MOV: begin
                if (PORT1_ALU) begin
                    case (u.op)
                        MOV_BSWAP: begin
                            v = {32'd0, a32[7:0], a32[15:8], a32[23:16], a32[31:24]};
                            candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_EXTRACT_HI16: begin
                            v = {48'd0, a[31:16]};
                            candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_TRANSPORTUIP: begin
                            v = {32'd0, a32};
                            candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        MOV_FPEXTRACT_FLAGS: begin
                            v = {58'd0, pack_flags(f) & payload.flags_valid};
                            candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                        end
                        default: begin
                            logic top_bit_mov;
                            v = {32'd0, a32 & sizemask(u.size)};
                            top_bit_mov = u.size == 2'd0 ? v[7] : u.size == 2'd1 ? v[15] : v[31];
                            candidate.local_flags = '{
                                value: (v[31:0] == 32'd0 ? 6'h08 : 6'h00) | (top_bit_mov ? 6'h10 : 6'h00),
                                valid: 6'h3f
                            };
                        end
                    endcase
                end else case (u.op)
                    MOV_BSWAP: begin
                        v = {32'd0, a32[7:0], a32[15:8], a32[23:16], a32[31:24]};
                        candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                    end
                    MOV_EXTRACT_HI32: begin
                        v = {32'd0, a[63:32]};
                        candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                    end
                    MOV_EXTRACT_HI16: begin
                        v = {48'd0, a[31:16]};
                        candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                    end
                    MOV_CONCAT: begin
                        int wbits;
                        wbits = 8 << u.size;
                        v = ((a & sizemask64(u.size)) << wbits) | (b & sizemask64(u.size));
                        candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                    end
                    MOV_WUINSERT_FLAGS: begin
                        v = a;
                        candidate.fp_hi = payload.a_fp;
                        fl = (f & ~FM) | unpack_flags(b[5:0]);
                        candidate.local_flags = '{value: b[5:0], valid: 6'h3f};
                        candidate.count_packet = '{valid: 1'b1, size: 2'd0, count: b[4:0]};
                    end
                    MOV_FLAG_EXTRACT, MOV_FLAG_EXTRACT_PREWRITE: begin
                        v = {32'd0, ((b[0] ? (rrf_flags & ~FM) : 32'd0) | (f & FM) | 32'd2) & sizemask(u.size)};
                        candidate.local_flags = '{value: 6'h00,
                            valid: u.op == MOV_FLAG_EXTRACT_PREWRITE ? 6'h00 : 6'h3f};
                        if (u.op == MOV_FLAG_EXTRACT_PREWRITE && system_flags_written)
                            eventcode = 8'd255; // E87 does not qualify a post-write version.
                    end
                    MOV_MOVEMERGEFLGS: begin
                        v = b & sizemask64(u.size);
                        candidate.fp_hi = payload.b_fp;
                        fl = f;
                        candidate.local_flags.value = pack_flags(f) & payload.flags_valid;
                        candidate.local_flags.valid = payload.flags_valid;
                    end
                    MOV_TRANSPORTUIP: begin
                        v = {32'd0, a32};
                        candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                    end
                    MOV_FPEXTRACT_FLAGS: begin
                        v = {58'd0, pack_flags(f) & payload.flags_valid};
                        candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                    end
                    MOV_CONTROL_REG37: begin
                        logic reg37_open_cmd, reg37_close_cmd, reg37_top;
                        v = a & sizemask64(u.size);
                        reg37_top = u.size == 2'd1 ? v[15] : v[31];
                        candidate.local_flags = '{
                            value: (v == 64'd0 ? 6'h08 : 6'h00) | (reg37_top ? 6'h10 : 6'h00),
                            valid: 6'h3f
                        };
`ifndef SYNTHESIS
                        if (!cr0[0] &&
                            !(a32 inside {32'd28, 32'd32, 32'd44, 32'd48}) &&
                            !(a32 == REG37_CLOSE && control_protocol.reg37_phase == REG37_IDLE) &&
                            !(control_protocol.reg37_input inside {32'd28, 32'd32, 32'd44, 32'd48})) begin
                            reg37_open_cmd = u.size == 2'd2 &&
                                (a32 inside {REG37_FAR_BRANCH, REG37_IRET, REG37_EVENT_A, REG37_EVENT_B});
                            reg37_close_cmd = u.size == 2'd2 && a32 == REG37_CLOSE &&
                                control_protocol.reg37_phase != REG37_IDLE;
                            if (reg37_open_cmd) begin
                                if (control_protocol.reg37_phase != REG37_IDLE)
                                    eventcode = FAULT_UNSUPPORTED;
                            end else if (reg37_close_cmd) begin
                                if (control_protocol.reg37_phase != REG37_OPEN) begin
                                    eventcode = FAULT_UNSUPPORTED;
                                end else if (control_protocol.reg37_input == REG37_FAR_BRANCH) begin
                                    if (!(control_protocol.working_cs_ready && control_protocol.cs_base_ready &&
                                          control_protocol.cs_checked && control_protocol.far_ip_ready))
                                        eventcode = FAULT_UNSUPPORTED;
                                end else if (control_protocol.reg37_input == REG37_IRET) begin
                                    if (!(control_protocol.iret_entry_requested && control_protocol.working_cs_ready &&
                                          control_protocol.cs_base_ready && control_protocol.cs_checked &&
                                          control_protocol.macro_len_written &&
                                          control_protocol.macro_len_packet == {segment_cs_limit_plus1, 32'd0}))
                                        eventcode = FAULT_UNSUPPORTED;
                                end else if (control_protocol.reg37_input inside {REG37_EVENT_A, REG37_EVENT_B}) begin
                                    if (!(control_protocol.event_completion_requested && control_protocol.cs_copied_r4 &&
                                          control_protocol.far_ip_ready && control_protocol.cs_base_ready &&
                                          control_protocol.cs_checked && control_protocol.event_frame_stores == 2'd3))
                                        eventcode = FAULT_UNSUPPORTED;
                                end else begin
                                    eventcode = FAULT_UNSUPPORTED;
                                end
                            end else if (control_protocol.reg37_phase != REG37_IDLE) begin
                                eventcode = FAULT_UNSUPPORTED;
                            end
                        end
`endif
                    end
                    MOV_EVENT_RETURN_IP: begin
                        v = {32'd0, a32};
                        candidate.local_flags = '{
                            value: (v == 64'd0 ? 6'h08 : 6'h00) | (a32[31] ? 6'h10 : 6'h00),
                            valid: 6'h3f
                        };
`ifndef SYNTHESIS
                        if (!cr0[0] && control_protocol.reg37_input != 32'd32 &&
                            !(control_protocol.reg37_phase == REG37_OPEN &&
                              (control_protocol.reg37_input inside {REG37_EVENT_A, REG37_EVENT_B}) &&
                              control_protocol.event_alt_requested && control_protocol.far_ip_ready &&
                              !control_protocol.event_return_recorded &&
                              a32 == control_protocol.expected_saved_ip))
                            eventcode = FAULT_UNSUPPORTED;
`endif
                    end
                    default: begin
                        logic top_bit_mov;
                        v = a & sizemask64(u.size);
                        top_bit_mov = u.size == 2'd0 ? v[7] : u.size == 2'd1 ? v[15] : u.size == 2'd2 ? v[31] : v[63];
                        candidate.local_flags = '{
                            value: (v == 64'd0 ? 6'h08 : 6'h00) | (top_bit_mov ? 6'h10 : 6'h00),
                            valid: 6'h3f
                        };
                    end
                endcase
            end
            U_SET: v = {63'd0, cond(u.op, f)};
            U_SELECT: begin
                if (!u.op[4]) begin
                    logic sel_take;
                    sel_take = cond(u.op, f);
                    v = sel_take ? a : b;
                    if (!PORT1_ALU) candidate.fp_hi = sel_take ? payload.a_fp : payload.b_fp;
                    candidate.local_flags = '{value: 6'h00, valid: 6'h3f};
                end else begin
                    logic pe, vm86, vme, pvi, pselect_first;
                    logic [1:0] cpl, iopl;
                    logic [31:0] sel32;
                    pe = cr0[0];
                    vm86 = pe && tentative_vm;
                    vme = cr4[0];
                    pvi = cr4[1];
                    cpl = !pe ? 2'd0 : vm86 ? 2'd3 : segment_cpl;
                    iopl = rrf_flags[13:12];
                    pselect_first = 0;
                    case (u.op)
                        SELECT_PSELECT_VM_NVME: pselect_first = vm86 && (iopl < 2'd3) && !vme;
                        SELECT_PSELECT_VM86:    pselect_first = vm86;
                        SELECT_PSELECT_IOPL:    pselect_first = !pe || (cpl <= iopl);
                        SELECT_PSELECT_CPL0:    pselect_first = cpl == 2'd0;
                        SELECT_PSELECT_VME:     pselect_first = vm86 && (iopl < 2'd3) && vme;
                        SELECT_PSELECT_VIF:     pselect_first = pe && (iopl < 2'd3) && ((vm86 && vme) || (!vm86 && cpl == 2'd3 && pvi));
                        SELECT_PSELECT_IOBM:    pselect_first = pe && (vm86 || (cpl > iopl));
                        SELECT_PSELECT_PM:      pselect_first = pe && !vm86;
                        SELECT_PSELECT_RM:      pselect_first = !pe;
                        SELECT_PSELECT_VIRQ:    pselect_first = pe && ((vm86 && vme) || (cpl == 2'd3 && pvi));
                        default: eventcode = FAULT_UNSUPPORTED;
                    endcase
                    sel32 = pselect_first ? a32 : b32;
                    v = {32'd0, sel32};
                    // 619 E231/E238: low32 selected, high32=0, CF=0, ZF=(!sel32), SF=sel32[31], retaining PF/AF/OF from src1.
                    candidate.local_flags.value = (pack_flags(f) & 6'h26) |
                        (sel32 == 32'd0 ? 6'h08 : 6'h00) |
                        (sel32[31] ? 6'h10 : 6'h00);
                    candidate.local_flags.valid = 6'h3f;
                end
            end
            U_BIT: if (!PORT1_ALU) begin
                logic [31:0] bit_src;
                bit_src = u.high8 ? rrf_flags :
                    (u.required_flags == 6'h3f) ? ((rrf_flags & ~FM) | (f & FM)) : a32;
                m = 32'd1 << (b32 & (u.size == 0 ? 32'd7 : u.size == 1 ? 32'd15 : 32'd31));
                if (u.op inside {BIT_SCAN_FORWARD, BIT_SCAN_REVERSE}) begin
                    v = {59'd0, bit_scan(bit_src & sizemask(u.size), u.op == BIT_SCAN_REVERSE)};
                    fl = (f & ~32'h40) | ((bit_src & sizemask(u.size)) == 0 ? 32'h40 : 32'd0);
                    candidate.local_flags.valid = 6'h08;
                end else begin
                    if (!cr0[0] && u.counted &&
                        !(control_protocol.reg37_phase == REG37_OPEN &&
                          (control_protocol.reg37_input inside {32'ha000_0004, 32'hb000_0004}) &&
                          !control_protocol.reg37_bit30 &&
                          a32 == control_protocol.reg37_input && b32 == 32'd30))
                        eventcode = 8'd255;
                    case (u.op)
                        BIT_TEST: v = {32'd0, bit_src & sizemask(u.size)};
                        BIT_COMPLEMENT: v = {32'd0, (bit_src ^ m) & sizemask(u.size)};
                        BIT_RESET: v = {32'd0, (bit_src & ~m) & sizemask(u.size)};
                        BIT_SET: v = {32'd0, (bit_src | m) & sizemask(u.size)};
                        default: eventcode = 255;
                    endcase
                    fl = (f & ~32'h0000_0041) | (((bit_src & sizemask(u.size)) == 32'd0) ? 32'h0000_0040 : 32'd0) |
                         {31'd0, (bit_src & m) != 0};
                    candidate.local_flags.valid = (u.op == BIT_TEST) ? 6'h09 : 6'h01;
                end
                candidate.local_flags.value = pack_flags(fl) & candidate.local_flags.valid;
            end
            U_FLAG_BYTE: if (!PORT1_ALU) begin
                case (u.op)
                    FLAG_BYTE_XOR_CF: begin
                        v = {63'd0, f[0] ^ a32[0]};
                        fl = (f & ~32'd1) | v[31:0];
                        candidate.local_flags.value = pack_flags(fl) & 6'd1;
                        candidate.local_flags.valid = 6'd1;
                    end
                    FLAG_BYTE_SET: begin
                        v = {56'd0, a32[7:0]};
                        fl = (f & ~32'hd5) | (a32 & 32'hd5);
                        candidate.local_flags.value = pack_flags(fl) & 6'h1f;
                        candidate.local_flags.valid = 6'h1f;
                    end
                    FLAG_BYTE_EXTRACT: v = {32'd0, (f & 32'hd5) | a32};
                    default: eventcode = 255;
                endcase
            end
            U_ALU: begin
                if (!PORT1_ALU && (u.op inside {ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS})) begin
                    // 33: E65 raw610..613 fixed AX/AL arithmetic and local
                    // predicates. AAS parity observes the +6 intermediate;
                    // architectural undefined flags still have packet values.
                    logic low_adjust, high_adjust;
                    logic [15:0] adjusted_word;
                    logic [7:0] adjusted_byte, parity_byte;
                    logic [5:0] adjusted_flags;
                    low_adjust = a32[3:0] > 4'd9 || f[4];
                    high_adjust = a32[7:0] > 8'h99 || f[0];
                    adjusted_flags = pack_flags(f) & 6'h20; // source1 OF
                    adjusted_word = a32[15:0];
                    adjusted_byte = a32[7:0];
                    parity_byte = a32[7:0] + (low_adjust ? 8'd6 : 8'd0);
                    if (u.op inside {ALU_AAA, ALU_AAS}) begin
                        adjusted_word = (u.op == ALU_AAA ?
                            a32[15:0] + (low_adjust ? 16'h106 : 16'd0) :
                            a32[15:0] - (low_adjust ? 16'h106 : 16'd0)) & 16'hff0f;
                        v = {48'd0, adjusted_word};
                        adjusted_flags[0] = low_adjust;
                        adjusted_flags[3] = adjusted_word == 16'd0;
                    end else begin
                        adjusted_byte = u.op == ALU_DAA ?
                            a32[7:0] + (low_adjust ? 8'd6 : 8'd0) + (high_adjust ? 8'h60 : 8'd0) :
                            a32[7:0] - (low_adjust ? 8'd6 : 8'd0) - (high_adjust ? 8'h60 : 8'd0);
                        v = {56'd0, adjusted_byte};
                        parity_byte = adjusted_byte;
                        adjusted_flags[0] = high_adjust ||
                            (u.op == ALU_DAS && low_adjust && a32[7:0] < 8'd6);
                        adjusted_flags[3] = adjusted_byte == 8'd0;
                        adjusted_flags[4] = adjusted_byte[7];
                    end
                    adjusted_flags[1] = ~^parity_byte;
                    adjusted_flags[2] = low_adjust;
                    fl = (f & ~FM) | unpack_flags(adjusted_flags);
                    candidate.local_flags = '{value: adjusted_flags, valid: 6'h3f};
                end else if (u.op == ALU_SUB_NZ) begin
                    if (a32 != 32'd0) begin
                        v = {32'd0, alu_result & sizemask(u.size)};
                        fl = alu_flags;
                        candidate.local_flags = '{value: pack_flags(alu_flags), valid: 6'h3f};
                    end else begin
                        v = 64'd0;
                        candidate.flag_mask = 6'h00;
                        candidate.suppressed = 1'b1;
                        candidate.local_flags = '{
                            value: 6'h08 | (pack_flags(f) & 6'h26),
                            valid: 6'h19 | (payload.flags_valid & 6'h26)
                        };
                    end
                end else begin
                    // The reused ALU computes all 32 slices. DSZ bounds the result
                    // even for full-cell microcode temps consumed by wider probes.
                    v = {32'd0, alu_result & sizemask(u.size)};
                    fl = alu_flags;
                    if (alu_packet) begin
                        candidate.local_flags.value = pack_flags(alu_flags);
                        candidate.local_flags.valid = 6'h3f;
                    end
                end
            end
            U_FLAG_MERGE: if (!PORT1_ALU) begin
                v = b & sizemask64(u.size);
                candidate.fp_hi = payload.b_fp;
                candidate.local_flags.value = pack_flags(f) & payload.flags_valid;
                candidate.local_flags.valid = payload.flags_valid;
            end
            U_EA: begin
                // Generated LEA and 619 ADDR_ADD use the renamed base/index pair
                // plus captured displacement (DF-signed when u.op == EA_STRIDE).
                // Real memory accesses always route through AGU (Ports 2/3).
                offset = ea_offset_c;
                v = {32'd0, offset};
                if (!PORT1_ALU && u.op == EA_REG37_FINAL && control_protocol.reg37_phase != REG37_IDLE)
                    eventcode = 8'd255;
            end
            U_BR: begin
                branch_value = branch_target;
                eventcode = branch_fault;
                v = {31'd0, cond(u.op, f), branch_value};
            end
            U_MICROBRANCH: begin
                if (u.op == BR_ABSOLUTE)
                    v = {48'd0, a32[15:0]};
                else if (u.high8)
                    v = cond(u.op, f) ? {48'd0, b32[15:0]} : 64'h0001_0000;
                else
                    v = {48'd0, cond(u.op, f) ? b32[15:0] : b32[31:16]};
                candidate.local_flags = '{value: pack_flags(f) & 6'h26, valid: 6'h3f};
            end
            U_SYSTEM: begin
                if (PORT1_ALU) begin
                    if (u.op == SYSTEM_MS_COUNT) v = {32'd0, b32};
                    else begin eventcode = 8'd255; supported = 0; end
                end else begin
                // Integer-only profile: no pending x87 operation/event owner.
                // WAIT still enforces MP && TS (#NM); EM alone does not fault.
                case (u.op)
                    SYSTEM_MS_COUNT: v = {32'd0, b32}; // Execution supplies src2 count and src1 CF/ZF to MS.
                    SYSTEM_MS_LOCAL: v = 0; // MS already performed test/decrement.
                    SYSTEM_IRET_BEGIN: v = 0;
                    SYSTEM_ELEMENT_BEGIN, SYSTEM_SEQUENCE_END: v = 0;
                    SYSTEM_SOFT_EVENT: v = {32'd0, a32};
                    SYSTEM_CHECK_IVT: begin
                        v = {32'd0, a32 << 2};
                        if (a32 > 255) eventcode = 8'd14;
                    end
                    SYSTEM_READ_CREG: begin
                        v = {32'd0, control_read_data};
                        if (!control_read_supported) eventcode = 255;
                        // 33: E159 counter reads produce clear local predicates;
                        // this does not qualify other CRBUS resources' packets.
                        if (a32[8:0] inside {[CREG_TSC_LOW:CREG_PMC1_HIGH]})
                            candidate.local_flags = '{value:6'h00,valid:6'h3f};
                    end
                    SYSTEM_COMMAND_CREG: begin
                        v = 64'd0;
                        if (b32[8:0] != CREG_1CE)
                            eventcode = 8'd255;
                    end
                    SYSTEM_CHECK_INST_BP: begin
                        v = 64'd0;
                    end
                    SYSTEM_WRITE_CREG: begin
                        v = {32'd0, a32};
                        if (b32[8:0] == CREG_1CF) begin
                            candidate.count_packet = '{valid: 1'b1, size: 2'd0, count: 5'd0};
                            if (a32 == CREG1CF_IRQ_SHADOW_8 || a32 == CREG1CF_IRQ_SHADOW_16)
                                candidate.irq_shadow = 1'b1;
`ifndef SYNTHESIS
                            if (cr0[0]) begin
                                if (!(a32 inside {32'd0, CREG1CF_EVENT_COMPLETE, CREG1CF_IRET_BEGIN,
                                                  CREG1CF_IRQ_SHADOW_8, CREG1CF_IRQ_SHADOW_16,
                                                  CREG1CF_FAULT_ENTRY, CREG1CF_ALT_162, CREG1CF_RESET_4000}))
                                    eventcode = FAULT_UNSUPPORTED;
                            end else if (control_protocol.reg37_phase == REG37_IDLE) begin
                                if (!(a32 inside {32'd0, CREG1CF_IRQ_SHADOW_8, CREG1CF_IRQ_SHADOW_16,
                                                  CREG1CF_ALT_162, CREG1CF_RESET_4000}))
                                    eventcode = FAULT_UNSUPPORTED;
                            end else if (control_protocol.reg37_phase == REG37_OPEN &&
                                         control_protocol.reg37_input == REG37_IRET) begin
                                if (!(a32 == CREG1CF_IRET_BEGIN && !control_protocol.iret_entry_requested))
                                    eventcode = FAULT_UNSUPPORTED;
                            end else if (control_protocol.reg37_phase == REG37_OPEN &&
                                         (control_protocol.reg37_input == REG37_EVENT_B ||
                                          control_protocol.reg37_input == CREG1CF_FAULT_ENTRY) &&
                                         a32 == CREG1CF_FAULT_ENTRY) begin
                                if (control_protocol.fault_entry_requested)
                                    eventcode = FAULT_UNSUPPORTED;
                            end else if (control_protocol.reg37_phase == REG37_OPEN &&
                                         (control_protocol.reg37_input inside {REG37_EVENT_A, REG37_EVENT_B, CREG1CF_FAULT_ENTRY}) &&
                                         a32 == CREG1CF_EVENT_COMPLETE) begin
                                if (!((control_protocol.reg37_input != REG37_EVENT_B ||
                                       control_protocol.fault_entry_requested) &&
                                      control_protocol.event_alt_requested &&
                                      !control_protocol.event_completion_requested &&
                                      control_protocol.event_return_recorded &&
                                      control_protocol.far_ip_ready &&
                                      control_protocol.event_frame_stores == 2'd3))
                                    eventcode = FAULT_UNSUPPORTED;
                            end else begin
                                eventcode = FAULT_UNSUPPORTED;
                            end
`endif
                        end
                        if (!control_write_supported) eventcode = FAULT_UNSUPPORTED;
                    end
                    SYSTEM_SET_NEXT_IP: begin
                        v = {32'd0, a32 & sizemask(u.size)};
`ifndef SYNTHESIS
                        if (!cr0[0] && control_protocol.reg37_phase != REG37_IDLE) begin
                            if (!(control_protocol.reg37_phase == REG37_OPEN &&
                                  control_protocol.working_cs_ready &&
                                  control_protocol.cs_base_ready &&
                                  control_protocol.cs_checked &&
                                  (a32 & sizemask(u.size)) == control_protocol.far_target &&
                                  b32 == segment_cs_base))
                                eventcode = FAULT_UNSUPPORTED;
                        end
`endif
                    end
                    SYSTEM_FE_SYNC, SYSTEM_LOADMAR, SYSTEM_LOADUAR: begin
                        v = 0;
                    end
                    SYSTEM_SIGEVENT: begin
                        if (u.counted) begin
                            // Conditional SIGEVENT(vector_or_packet, enable): b32 == 0 falls through.
                            v = 64'd0;
                            if (b32 != 32'd0) begin
                                flag_mask_t sig_pflags;
                                logic [4:0] sig_vec5;
                                sig_pflags = pack_flags(f);
                                sig_vec5 = a32[4:0] != 5'd0 ? a32[4:0] : sig_pflags[4:0];
                                eventcode = {3'd0, sig_vec5} + 8'd1;
                            end
                        end else begin
                            logic [8:0] sig_imm;
                            sig_imm = b32 != 32'd0 ? b32[8:0] : a32[8:0];
                            if (sig_imm == SIGEVENT_COMPLETE_231) begin
                                // #231 serializing completion boundary (INT/IRET/CALL FAR/JMP FAR/RETF/Task).
                                v = {32'd0, a32};
                                candidate.count_packet = '{valid: 1'b1, size: 2'd1, count: 5'd0};
`ifndef SYNTHESIS
                                if (!cr0[0]) begin
                                    if (!(control_protocol.reg37_phase == REG37_CLOSED &&
                                          control_protocol.working_cs_ready &&
                                          control_protocol.cs_base_ready &&
                                          control_protocol.cs_checked &&
                                          control_protocol.cs_copied_r4 &&
                                          control_protocol.macro_len_written &&
                                          control_protocol.macro_len_packet == {segment_cs_limit_plus1, 32'd0} &&
                                          a32 == control_protocol.far_target)) begin
                                        eventcode = FAULT_UNSUPPORTED;
                                    end else if (control_protocol.reg37_input == REG37_FAR_BRANCH) begin
                                        if (!control_protocol.far_ip_ready) eventcode = FAULT_UNSUPPORTED;
                                    end else if (control_protocol.reg37_input == REG37_IRET) begin
                                        if (!(control_protocol.iret_entry_requested && control_protocol.ss_copied_r5))
                                            eventcode = FAULT_UNSUPPORTED;
                                    end else if (control_protocol.reg37_input inside {REG37_EVENT_A, REG37_EVENT_B, CREG1CF_FAULT_ENTRY}) begin
                                        if (!(control_protocol.far_ip_ready &&
                                              control_protocol.event_completion_requested &&
                                              control_protocol.event_return_recorded &&
                                              control_protocol.event_frame_stores == 2'd3))
                                            eventcode = FAULT_UNSUPPORTED;
                                    end else begin
                                        eventcode = FAULT_UNSUPPORTED;
                                    end
                                end
`endif
                            end else if (sig_imm == SIGEVENT_ITLB_FLUSH_204) begin
                                // 37B1 / 1A4A SIGEVENT(#204): ITLB flush handshake after CREG.154.
                                v = 64'd0;
                                if (!itlb_cmd_armed) eventcode = FAULT_UNSUPPORTED;
                            end else if (sig_imm == SIGEVENT_TASK_EIP_92 && u.high8) begin
                                // 1D26: MACRO_IP := SIGEVENT(TMP3, #92, U2.20) stages incoming task EIP.
                                v = {32'd0, a32};
                                candidate.count_packet = '{valid: 1'b1, size: 2'd2, count: 5'd0};
                            end else if (sig_imm == SIGEVENT_SYNC_98) begin
                                v = 64'd0;
                                eventcode = 8'd2; // #DB (vector 1 + 1)
                            end else if (sig_imm == 9'h001) begin
                                eventcode = 8'd7; // #UD (vector 6 + 1)
                            end else if (sig_imm == 9'h041) begin
                                // 115C SIGEVENT(TMP0, #65): #GP(selector | IDT/EXT).
                                v = {48'd0, (desc_lookup_sel & 16'hfffc) | {14'd0, live_reg37[29:28]}};
                                eventcode = 8'd14;
                            end else if (sig_imm inside {9'h05c, 9'h0c1}) begin
                                v = 64'd0;
                                eventcode = 8'd14; // #GP(0) (vector 13 + 1)
                            end else if (b32 == 32'd0 && a32 < 32'd32) begin
                                v = 64'd0;
                                eventcode = a32[7:0] + 8'd1;
                            end else begin
                                eventcode = 8'd255;
                            end
                        end
                    end
                    SYSTEM_STAGE_CR0: v = {32'd0, (cr0 & ~32'd8) | (a32 & 32'd8)};
                    default: eventcode = 255;
                endcase
                end
            end
            U_SHIFT: if (!PORT1_ALU) begin
                v = {32'd0, shift_result};
                fl = (f & ~shift_mask) | (shift_flags & shift_mask);
                candidate.flag_mask = u.mask & pack_flags(shift_mask);
                if (b32[4:0] != 5'd0)
                    candidate.local_flags = '{value: pack_flags(fl) & pack_flags(shift_mask), valid: pack_flags(shift_mask)};
                else
                    candidate.local_flags = '{value: pack_flags(f), valid: 6'h3f};
            end
            U_DOUBLE_SHIFT: if (!PORT1_ALU) begin
                int width_bits, count_bits;
                logic [64:0] w65;
                logic [5:0]  rsh;
                logic [32:0] sh33;
                logic [31:0] v32;
                width_bits = u.size == 1 ? 16 : 32;
                count_bits = int'(payload.count_packet.count);
                // Single 65-bit right funnel shifter replaces 4x 64-bit shifters
                // while preserving E99 16-bit word-stream wrap for counts > 16.
                if (u.size == 1)
                    w65 = u.op[0] ? {16'd0, a32[15:0], b32[15:0], a32[15:0], 1'b0} :
                                    {17'd0, a32[15:0], b32[15:0], a32[15:0]};
                else
                    w65 = u.op[0] ? {b32, a32, 1'b0} : {1'b0, a32, b32};
                rsh  = u.op[0] ? {1'b0, payload.count_packet.count} :
                                 (6'd32 - {1'b0, payload.count_packet.count});
                sh33 = 33'(w65 >> rsh);
                if (count_bits == 0)
                    v32 = a32;
                else
                    v32 = u.op[0] ? sh33[32:1] : sh33[31:0];
                v32 &= sizemask(u.size);
                v = {32'd0, v32};
                candidate.flag_mask = 0;
                if (count_bits != 0) begin
                    logic [5:0] dsh_valid;
                    // E99 qualifies local CF/PF/ZF/SF throughout the word
                    // stream, including counts >16 (architecturally undefined).
                    dsh_valid = count_bits == 1 ? 6'h3b : 6'h1b;
                    candidate.flag_mask = u.mask & dsh_valid;
                    fl[0] = u.op[0] ? sh33[0] : (u.size == 1 ? sh33[16] : sh33[32]);
                    fl[2] = ~^v32[7:0];
                    fl[6] = v32 == 0;
                    fl[7] = v32[width_bits-1];
                    if (count_bits == 1) fl[11] = a32[width_bits-1] ^ v32[width_bits-1];
                    candidate.local_flags = '{value: pack_flags(fl) & dsh_valid, valid: dsh_valid};
                end else begin
                    candidate.local_flags = '{value: pack_flags(f), valid: 6'h3f};
                end
                if (!payload.count_packet.valid ||
                    (!u.flags_local && payload.count_packet.size != u.size))
                    eventcode = 255;
            end
            U_SEXT: begin
                if (u.op == SEXT_SIGN_WORD) v = {32'd0, a32[15] ? 32'hffff : 32'd0};
                else if (u.op == SEXT_WORD) v = {32'd0, {16{a32[15]}}, a32[15:0]};
                else v = {32'd0, {24{a32[7]}}, a32[7:0]};
                candidate.local_flags = '{
                    value: (v[31:0] == 32'd0 ? 6'h08 : 6'h00) | (v[31] ? 6'h10 : 6'h00),
                    valid: 6'h3f
                };
            end
            U_FLAGS: if (!PORT1_ALU) begin
                candidate.irq_shadow = u.op == FLAGS_STAGE_IRQ && !f[9];
                v = {32'd0, rrf_flags};
                fl = rrf_flags;
                case (u.op)
                    FLAGS_STAGE, FLAGS_STAGE_IRQ: begin
                        // The normal flags result feeds speculative readers;
                        // data carries the wider mask needed at retirement.
                        v = {32'd0, b32};
                        fl = (rrf_flags & ~b32) | (a32 & b32) | 32'd2;
                    end
                    FLAGS_MOV_SYS: begin
                        v = {32'd0, EFLAGS_MOD_MASK};
                        fl = (rrf_flags & ~EFLAGS_MOD_MASK) | (a32 & EFLAGS_MOD_MASK) | 32'd2;
                    end
                    FLAGS_OR_SYS: begin
                        // POPF/POPFD/STI never set RF=1 across macro completion (IA-32 Vol. 3 §15.3.1.1).
                        v = {32'd0, EFLAGS_MOD_MASK_NO_RF};
                        fl = (rrf_flags & ~EFLAGS_MOD_MASK) | ((a32 | b32) & EFLAGS_MOD_MASK) | 32'd2;
                    end
                    FLAGS_AND_SYS: begin
                        // CLI/system-flag clear never sets RF=1 across macro completion.
                        v = {32'd0, EFLAGS_MOD_MASK_NO_RF};
                        fl = (rrf_flags & ~EFLAGS_MOD_MASK) | ((a32 & b32) & EFLAGS_MOD_MASK) | 32'd2;
                    end
                    FLAGS_BTS_SYS: begin
                        logic [31:0] sys_base, bit_m;
                        sys_base = u.high8 ? rrf_flags : a32;
                        bit_m = 32'd1 << (b32 & 32'd31);
                        // When source 1 is SysFLAGS (STD/CLD/etc., u.high8==1), mask only the
                        // targeted bit so unmodified RF=1 from a prior IRETD is not treated as
                        // an explicit RF=1 write by rrf.sv (IA-32 SDM Vol. 3 §15.3.1.1).
                        v = {32'd0, (u.high8 ? bit_m : EFLAGS_MOD_MASK) & EFLAGS_MOD_MASK};
                        fl = (rrf_flags & ~EFLAGS_MOD_MASK) | ((sys_base | bit_m) & EFLAGS_MOD_MASK) | 32'd2;
                    end
                    FLAGS_BTR_SYS: begin
                        logic [31:0] sys_base, bit_m;
                        sys_base = u.high8 ? rrf_flags : a32;
                        bit_m = 32'd1 << (b32 & 32'd31);
                        v = {32'd0, (u.high8 ? bit_m : (EFLAGS_MOD_MASK_NO_RF | bit_m)) & EFLAGS_MOD_MASK};
                        fl = (rrf_flags & ~EFLAGS_MOD_MASK) | ((sys_base & ~bit_m) & EFLAGS_MOD_MASK) | 32'd2;
                    end
                    FLAGS_CMOV_SYS: begin
                        logic [31:0] cmov_val;
                        cmov_val = cond({1'b0, u.seg}, f) ? a32 : b32;
                        v = {32'd0, EFLAGS_MOD_MASK};
                        fl = (rrf_flags & ~EFLAGS_MOD_MASK) | (cmov_val & EFLAGS_MOD_MASK) | 32'd2;
                    end
                    1: v = {32'd0, (rrf_flags & 32'hffff0000) | (a32 & 32'h7fd5) | 32'd2};
                    5: v = {32'd0, rrf_flags ^ 32'd1};
                    8: v = {32'd0, rrf_flags & ~32'b1};
                    9: v = {32'd0, rrf_flags | 32'd1};
                    10: v = {32'd0, rrf_flags & ~32'h200};
                    11: v = {32'd0, rrf_flags | 32'h200};
                    12: v = {32'd0, rrf_flags & ~32'h400};
                    13: v = {32'd0, rrf_flags | 32'h400};
                    default: v = {32'd0, rrf_flags};
                endcase
            end
            U_SEG: if (!PORT1_ALU && (u.op inside {[5'd8:5'd13]})) begin
                v = {48'd0, segments[3'(u.op - 5'd8)]};
            end else begin
                supported = 0;
            end
            U_BAD: if (!PORT1_ALU) begin
                if (u.op[4]) begin
                    // 33: fetch-side #PF carries fault_linear in a32 and 4-bit error code in u.op[3:0].
                    v = {a32, 28'd0, u.op[3:0]};
                    eventcode = FAULT_PF;
                end else begin
                    eventcode = u.op == BAD_CODE_LIMIT ? FAULT_GP :
                        u.op == BAD_ENCODING ? FAULT_UD :
                        u.op == BAD_X87_NM ? FAULT_NM :
                        u.op == BAD_X87_MF ? FAULT_MF : FAULT_UNSUPPORTED;
                end
            end
            U_STOP: v = 0;
            default: begin eventcode = FAULT_UNSUPPORTED; supported = 0; end
        endcase

        // 33: optional in-place partial-register upper-bit merge (Stage-21 RAT elision).
        // Applied after local_flags/EFLAGS calculation so architectural and microcode
        // flags strictly reflect the unmerged 8-bit/16-bit operation width.
        if (u.merge_mode != 2'd0) begin
            logic [31:0] hi_src;
            hi_src = u.merge_from_b ? b32 : a32;
            case (u.merge_mode)
                2'd1: v = {32'd0, hi_src[31:8], v[7:0]};
                2'd2: v = {32'd0, hi_src[31:16], v[7:0], hi_src[7:0]};
                2'd3: v = {32'd0, hi_src[31:16], v[15:0]};
                default: ;
            endcase
        end
        if ((payload.flags_valid & u.required_flags) != u.required_flags) begin
            eventcode = FAULT_UNSUPPORTED;
            candidate.local_flags = '0;
        end
        candidate.data = PORT1_ALU ? {31'd0, v[32:0]} : v;
        candidate.flags = fl;
        candidate.fault = eventcode;
    end
endmodule
