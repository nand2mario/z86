package z86_pkg;
    // Integer ALU control selectors used by alu.sv and the integer datapath.
    localparam logic [4:0] ALU_ADD    = 5'b00000;
    localparam logic [4:0] ALU_OR     = 5'b00001;
    localparam logic [4:0] ALU_ADC    = 5'b00010;
    localparam logic [4:0] ALU_SBB    = 5'b00011;
    localparam logic [4:0] ALU_AND    = 5'b00100;
    localparam logic [4:0] ALU_SUBT   = 5'b00101;
    localparam logic [4:0] ALU_XOR    = 5'b00110;
    localparam logic [4:0] ALU_CMP    = 5'b00111;
    localparam logic [4:0] ALU_ANDN   = 5'b01011;    // AND-NOT: dst & ~src (for BTR instruction)
    localparam logic [4:0] ALU_AAS    = 5'b01110;  // ASCII adjust after subtraction
    localparam logic [4:0] ALU_SIGN   = 5'b01111; // Get sign of alu_dst
    localparam logic [4:0] ALU_PASS   = 5'b10000;
    localparam logic [4:0] ALU_PASS2  = 5'b10001;  // PASS with swapped src/dst operands
    localparam logic [4:0] ALU_ZEXT   = 5'b10010;  // Zero extension: op_size=dest, extends (dest-1)
    localparam logic [4:0] ALU_SEXT   = 5'b10011;  // Sign extension: op_size=dest, extends (dest-1)
    localparam logic [4:0] ALU_ZEXT_B = 5'b10100;  // Zero extension: always extends byte
    localparam logic [4:0] ALU_SEXT_B = 5'b10101;  // Sign extension: always extends byte
    localparam logic [4:0] ALU_DAA    = 5'b10110;
    localparam logic [4:0] ALU_DAS    = 5'b10111;
    localparam logic [4:0] ALU_INC    = 5'b11000;
    localparam logic [4:0] ALU_DEC    = 5'b11001;
    localparam logic [4:0] ALU_NOT    = 5'b11010;
    localparam logic [4:0] ALU_NEG    = 5'b11011;
    localparam logic [4:0] ALU_INC2   = 5'b11100;
    localparam logic [4:0] ALU_DEC2   = 5'b11101;
    localparam logic [4:0] ALU_SEXTD  = 5'b11110;  // Sign extension for CWD/CDQ (produces DX/EDX value)
    localparam logic [4:0] ALU_AAA    = 5'b11111;
    
    // =========================================================================
    // Compile-time Microarchitecture Profile
    // Select via -DZ86_PROFILE_LITE (1-decode/2-issue OOO, targeting Kria KV260
    // and mid-size FPGAs). Default (no define or -DZ86_PROFILE_FULL) is the
    // 3-wide P6 core targeting ZCU104 and larger FPGAs.
    // =========================================================================
`ifdef Z86_PROFILE_LITE
    // Tuned LITE profile (1-decode/2-issue OOO for <= 80% XCK26 LUTs & high Fmax):
    // 1-wide decode/rename/retire with 2K BTB + 8K Gshare, full IA-32 + 80-bit x87
    // ISA, single ALU/JEU port, compact Radix-2 FDIV/FSQRT, 8K/8K L1I/L1D, and
    // 256 KiB 2-way URAM L2.
    localparam int FETCH_HALVES        = 2;
    localparam int DECODE_WIDTH        = 1;
    localparam int BTB_ENTRIES         = 2048;
    localparam bit GSHARE_EN           = 1'b1;
    localparam bit LOOP_PRED_EN        = 1'b0;
    localparam bit SPEC_COND_EN        = 1'b0;
    localparam bit BAC_SPEC_RSB_EN     = 1'b0;
    localparam int ILD_SCAN_BYTES      = 4;
    localparam bit ILD_SPEC_TARGET_EN  = 1'b0;
    localparam int RENAME_LANES        = 1;
    localparam int RETIRE_LANES        = 1;
    localparam int NR = 16, NS = 8, NL = 4, NST = 4;
    localparam int WB_LANES            = 2;
    localparam bit SHARED_AGU          = 1'b1;
    localparam bit SINGLE_ALU          = 1'b1;
    localparam bit COMPACT_FP_DIV      = 1'b1;
    localparam bit HAS_PARALLEL_IFBR   = 1'b0;
    localparam bit RS_SYNC_WB_BANKS    = 1'b0;
    localparam bit RS_STD_EU_BYPASS    = 1'b0;
    localparam bit RS_AGU_LD_BYPASS    = 1'b0;
    localparam bit OMIT_RETRY_DATA     = 1'b1;
    localparam bit STORE_SINGLE_ROTATOR = 1'b1;
    localparam bit L1D_TAG_BRAM        = 1'b1;
    localparam bit SERIAL_CTX_BRAM     = 1'b1;
    localparam bit L1D_VIPT_FAST_HIT_EN = 1'b0;
    localparam int TLB_WAYS            = 2;
    localparam int TLB_4M_SLOTS        = 4;
    localparam int DCU_FBS             = 2;
    localparam int DCU_RECORDS         = 8;
    localparam int DCU_QUEUE           = 8;
    localparam int L1I_KIB             = 8;
    localparam int L1D_KIB             = 8;
    localparam int L2_KIB              = 256;
    localparam int L2_WAYS             = 2;
    localparam int L2_MSHRS            = 4;
    localparam int L2_WAITERS          = 4;
    localparam bit PREFETCH_EN         = 1'b0;
`else
    // Z86_PROFILE_FULL (ZCU104 default): authentic 3-wide Pentium Pro depth.
    localparam int FETCH_HALVES        = 3;
    localparam int DECODE_WIDTH        = 3;
    localparam int BTB_ENTRIES         = 2048;
    localparam bit GSHARE_EN           = 1'b1;
    localparam bit LOOP_PRED_EN        = 1'b1;
    localparam bit SPEC_COND_EN        = 1'b1;
    localparam bit BAC_SPEC_RSB_EN     = 1'b1;
    localparam int ILD_SCAN_BYTES      = 16;
    localparam bit ILD_SPEC_TARGET_EN  = 1'b1;
    localparam int RENAME_LANES        = 3;
    localparam int RETIRE_LANES        = 3;
    localparam int NR = 40, NS = 16, NL = 16, NST = 12;
    localparam int WB_LANES            = 3;
    localparam bit SHARED_AGU          = 1'b0;
    localparam bit SINGLE_ALU          = 1'b0;
    localparam bit COMPACT_FP_DIV      = 1'b0;
    localparam bit HAS_PARALLEL_IFBR   = 1'b1;
    localparam bit RS_SYNC_WB_BANKS    = 1'b0;
    localparam bit RS_STD_EU_BYPASS    = 1'b1;
    localparam bit RS_AGU_LD_BYPASS    = 1'b1;
    localparam bit OMIT_RETRY_DATA     = 1'b0;
    localparam bit STORE_SINGLE_ROTATOR = 1'b0;
    localparam bit L1D_TAG_BRAM        = 1'b0;
    localparam bit SERIAL_CTX_BRAM     = 1'b0;
    localparam bit L1D_VIPT_FAST_HIT_EN = 1'b1;
    localparam int TLB_WAYS            = 4;
    localparam int TLB_4M_SLOTS        = 8;
    localparam int DCU_FBS             = 4;
    localparam int DCU_RECORDS         = 16;
    localparam int DCU_QUEUE           = 16;
    localparam int L1I_KIB             = 16;
    localparam int L1D_KIB             = 16;
    localparam int L2_KIB              = 512;
    localparam int L2_WAYS             = 4;
    localparam int L2_MSHRS            = 4;
    localparam int L2_WAITERS          = 8;
    localparam bit PREFETCH_EN         = 1'b1;
`endif
    localparam int BTB_SET_BITS = $clog2(BTB_ENTRIES / 4);
    localparam int NLOG_INT = 32, NLOG = 40;
    localparam int ROB_IDX_BITS = $clog2(NR);
    // 86-bit internal FP packet upper 22 bits:
    // Full 86-bit packet = {sign, exp17[16:0], dtype[3:0], data[63:0]}.
    // - data[63:0] = M68[63:0] (external M64[60:0] in [63:3], 3 TRUNC67 guard bits in [2:0]).
    // - dtype[3:0] = M68[67:64] ({overflow/extra bit, J bit, quiet bit, M64[61]}).
    // - exp17[16:0] = biased FFFFh (external 15-bit exponent + C000h).
    typedef struct packed {
        logic        sign;
        logic [16:0] exp17;
        logic [3:0]  dtype;
    } fp_hi22_t;
    // Reconstruct 2-bit non-empty x87 value class from internal 86-bit packet (E33/E36):
    // 00=normal (finite, J=1, no extra overflow bit), 01=zero, 10=special/unsupported.
    function automatic logic [1:0] fp_class_from_packet(input logic [63:0] data, input fp_hi22_t hi);
        logic [63:0] m64;
        m64 = {hi.dtype[2:0], data[63:3]};
        if (hi.dtype[3])
            return 2'b10;
        if (hi.exp17 == 17'd0 && m64 == 64'd0)
            return 2'b01;
        if (hi.exp17 >= 17'h0c001 && hi.exp17 <= 17'h13ffe && hi.dtype[2])
            return 2'b00;
        return 2'b10;
    endfunction
    function automatic logic [1:0] fp_tag_from_packet(input logic occupied, input logic [63:0] data, input fp_hi22_t hi);
        return !occupied ? 2'b11 : fp_class_from_packet(data, hi);
    endfunction
    // Convert between internal 86-bit packet and external IEEE 80-bit extended image (E36).
    function automatic logic [79:0] fp_pack_ext80(input logic [63:0] data, input fp_hi22_t hi);
        logic [14:0] exp15;
        if (hi.exp17 == 17'd0)
            exp15 = 15'd0;
        else if (hi.exp17 == 17'h1ffff)
            exp15 = 15'h7fff;
        else
            exp15 = 15'(hi.exp17 - 17'h0c000);
        return {hi.sign, exp15, hi.dtype[2:0], data[63:3]};
    endfunction
    function automatic void fp_unpack_ext80(
        input  logic [79:0] ext80,
        output logic [63:0] data,
        output fp_hi22_t    hi
    );
        logic [14:0] exp15;
        logic [63:0] m64;
        exp15 = ext80[78:64];
        m64   = ext80[63:0];
        hi.sign  = ext80[79];
        hi.exp17 = (exp15 == 15'd0) ? 17'd0 :
                   (exp15 == 15'h7fff) ? 17'h1ffff :
                   ({2'b00, exp15} + 17'h0c000);
        hi.dtype = {1'b0, m64[63:61]};
        data     = {m64[60:0], 3'b000};
    endfunction
    // Exact 16-byte line SAB store-address filter (US5434987): 12 entries x 30 bits
    // eliminates 2 KiB set aliasing (which caused ~20% false L1I replays in Quake).
    typedef struct packed {
        logic        valid;
        logic        crosses_16b;
        logic [27:0] line0;
    } sb_sab_entry_t;
    typedef sb_sab_entry_t [NST-1:0] sb_sab_t;
    function automatic logic sb_sab_match(input sb_sab_t sab, input logic [27:0] target_line);
        logic [NST-1:0] hits;
        for (int r = 0; r < NST; r++)
            hits[r] = sab[r].valid &&
                (sab[r].line0 == target_line ||
                 (sab[r].crosses_16b && (sab[r].line0 + 28'd1) == target_line));
        return |hits;
    endfunction
    localparam logic [5:0] REG_37 = 6'd23, REG_MACRO_LEN = 6'd24,
        REG_EVENT_UIP = 6'd25, REG_MACRO_IP = 6'd26, REG_27 = 6'd27,
        REG_23 = 6'd28, REG_21 = 6'd29, REG_FCC = 6'd30, REG_FSW = 6'd31,
        REG_FST0 = 6'd32;
    localparam logic [7:0] REG_ST0 = 8'd40, REG_FP_IP_STATE = 8'd48;
    function automatic logic is_packet_cell(input logic [5:0] r);
        return (r >= 6'd8 && r < 6'd20) ||
               (r inside {REG_MACRO_LEN, REG_23, REG_21}) ||
               (r >= REG_FST0 && r < 6'(NLOG));
    endfunction
    function automatic logic is_fp_stack_reg(input logic [7:0] r);
        return r >= REG_ST0 && r < (REG_ST0 + 8'd8);
    endfunction
    function automatic logic is_fp_phys_reg(input logic [5:0] r);
        return r >= REG_FST0 && r < 6'(NLOG);
    endfunction
    localparam logic [4:0] BAD_UNSUPPORTED = 0, BAD_CODE_LIMIT = 1, BAD_ENCODING = 2,
        BAD_X87_NM = 3, BAD_X87_MF = 4;
    // Ordered identity within a drain epoch: 16-bit monotonic tag.
    // Single-LUT-level modulo-40 reduction + epoch-constant bias maps tags to physical ROB slots.
    localparam int UOP_TAG_BITS = 16;
    typedef logic [UOP_TAG_BITS-1:0] uop_tag_t;
    localparam logic [31:0] UOP_TAG_LIMIT = 32'h0000fff0;

    function automatic logic [5:0] tag_mod40(input uop_tag_t tag);
        logic [5:0] s;
        logic [2:0] m5;
        // 40 = 8 * 5 and 16 == 1 (mod 5), so (tag >> 3) mod 5 == sum of 4-bit nibbles mod 5.
        s = 6'(tag[6:3]) + 6'(tag[10:7]) + 6'(tag[14:11]) + 6'(tag[15]);
        case (s)
            6'd0,  6'd5,  6'd10, 6'd15, 6'd20, 6'd25, 6'd30, 6'd35, 6'd40, 6'd45: m5 = 3'd0;
            6'd1,  6'd6,  6'd11, 6'd16, 6'd21, 6'd26, 6'd31, 6'd36, 6'd41, 6'd46: m5 = 3'd1;
            6'd2,  6'd7,  6'd12, 6'd17, 6'd22, 6'd27, 6'd32, 6'd37, 6'd42:        m5 = 3'd2;
            6'd3,  6'd8,  6'd13, 6'd18, 6'd23, 6'd28, 6'd33, 6'd38, 6'd43:        m5 = 3'd3;
            6'd4,  6'd9,  6'd14, 6'd19, 6'd24, 6'd29, 6'd34, 6'd39, 6'd44:        m5 = 3'd4;
            default:                                                              m5 = 3'd0;
        endcase
        return {m5, tag[2:0]};
    endfunction

    function automatic logic [5:0] rob_add_wrap(input logic [5:0] idx, input logic [5:0] delta);
        if ((NR & (NR - 1)) == 0) begin
            logic [ROB_IDX_BITS-1:0] s;
            s = idx[ROB_IDX_BITS-1:0] + delta[ROB_IDX_BITS-1:0];
            return 6'(s);
        end else begin
            logic [6:0] sum;
            sum = 7'(idx) + 7'(delta);
            return sum >= 7'(NR) ? 6'(sum - 7'(NR)) : 6'(sum);
        end
    endfunction

    function automatic logic [5:0] rob_sub_wrap(input logic [5:0] a, input logic [5:0] b);
        if ((NR & (NR - 1)) == 0) begin
            logic [ROB_IDX_BITS-1:0] d;
            d = a[ROB_IDX_BITS-1:0] - b[ROB_IDX_BITS-1:0];
            return 6'(d);
        end else begin
            return a >= b ? (a - b) : 6'(7'(a) + 7'(NR) - 7'(b));
        end
    endfunction

    function automatic logic [5:0] rob_slot(input uop_tag_t tag, input logic [5:0] bias);
        if ((NR & (NR - 1)) == 0) begin
            logic [ROB_IDX_BITS-1:0] s;
            s = tag[ROB_IDX_BITS-1:0] + bias[ROB_IDX_BITS-1:0];
            return 6'(s);
        end else begin
            return rob_add_wrap(tag_mod40(tag), bias);
        end
    endfunction
    localparam logic [4:0] LD_READ = 0, LD_RMW = 1, LD_RAM_ONLY = 2;
    localparam logic [4:0] LD_SX8 = 3, LD_SX16 = 4, LD_ZX8 = 5, LD_ZX16 = 6;
    localparam logic [4:0] MEM_ATOMIC = 7;
    // x87 memory-conversion load subcodes (kind == U_LD).
    localparam logic [4:0] LD_FP_REAL32  = 5'd8,
                           LD_FP_REAL64  = 5'd9,
                           LD_FP_MANT64  = 5'd10,
                           LD_FP_SEXPT16 = 5'd11,
                           LD_FP_SINT16  = 5'd12,
                           LD_FP_RAW32   = 5'd13,
                           LD_FP_RAW64   = 5'd14;
    // Family-local execution control. Bit 1 carries MUL/DIV signedness;
    // [4:2] selects the result ownership protocol. MUL_PACKET / DIV_PACKET
    // implement 619 single-uop 64-bit packet multiply/divide.
    localparam logic [4:0] MUL_PAIRED = 0, MUL_LOW = 4, MUL_WIDE = 8, MUL_PACKET = 16;
    localparam logic [4:0] DIV_BYTE = 4, DIV_PACKED = 12, DIV_PACKET = 16;
    // U_MOV subcodes for 619 integer/packet/flag primitives.
    localparam logic [4:0] MOV_PASS = 0, MOV_BSWAP = 1, MOV_EXTRACT_HI32 = 2,
        MOV_EXTRACT_HI16 = 3, MOV_CONCAT = 4, MOV_WUINSERT_FLAGS = 5,
        MOV_FLAG_EXTRACT = 6, MOV_MOVEMERGEFLGS = 7, MOV_TRANSPORTUIP = 8,
        MOV_FLAG_EXTRACT_PREWRITE = 9, MOV_CONTROL_REG37 = 10,
        MOV_EVENT_RETURN_IP = 11, MOV_FPEXTRACT_FLAGS = 12;
    // U_SELECT subcodes: 0..15 are CMOV/CMOV2 condition codes; 16..26 are 619 PSELECT_* (200h-20Ah).
    localparam logic [4:0] SELECT_PSELECT_VM_NVME = 5'h10, SELECT_PSELECT_VM86 = 5'h11,
        SELECT_PSELECT_IOPL = 5'h12, SELECT_PSELECT_CPL0 = 5'h13,
        SELECT_PSELECT_VME = 5'h14, SELECT_PSELECT_VIF = 5'h15,
        SELECT_PSELECT_IOBM = 5'h17, SELECT_PSELECT_PM = 5'h18,
        SELECT_PSELECT_RM = 5'h19, SELECT_PSELECT_VIRQ = 5'h1a;
    // EA_OFFSET has no segment access; EA_STRIDE carries DF-sensitive string stride.
    localparam logic [4:0] EA_OFFSET = 16, EA_STRIDE = 17, EA_REG37_FINAL = 18;
    localparam logic [4:0] CHECK_READ_PROBE = 5'h00, CHECK_CS_OFFSET = 5'h01,
        CHECK_WRITE_PROBE = 5'h02, CHECK_WB_PROBE = 5'h11, CHECK_LEA_LINEAR = 5'h14,
        CHECK_SET_FP_DP = 5'h15;
    // Encoded fault codes carried in ROB/WB/MOB (`vector + 1`; 0 = none, 255 = unsupported).
    localparam logic [7:0] FAULT_NONE = 8'd0,
                           FAULT_DE   = 8'd1,   // #DE (vector 0)
                           FAULT_DB   = 8'd2,   // #DB (vector 1)
                           FAULT_NMI  = 8'd3,   // NMI (vector 2)
                           FAULT_BP   = 8'd4,   // #BP (vector 3)
                           FAULT_OF   = 8'd5,   // #OF (vector 4)
                           FAULT_BR   = 8'd6,   // #BR (vector 5)
                           FAULT_UD   = 8'd7,   // #UD (vector 6)
                           FAULT_NM   = 8'd8,   // #NM (vector 7)
                           FAULT_DF   = 8'd9,   // #DF (vector 8)
                           FAULT_TS   = 8'd11,  // #TS (vector 10)
                           FAULT_NP   = 8'd12,  // #NP (vector 11)
                           FAULT_SS   = 8'd13,  // #SS (vector 12)
                           FAULT_GP   = 8'd14,  // #GP (vector 13)
                           FAULT_PF   = 8'd15,  // #PF (vector 14)
                           FAULT_MF   = 8'd17,  // #MF (vector 16)
                           FAULT_AC   = 8'd18,  // #AC (vector 17)
                           FAULT_FP_ASSIST   = 8'hfb,
                           FAULT_REPLAY      = 8'hfc,
                           FAULT_DESC_ASSIST = 8'hfd,
                           FAULT_ASSIST      = 8'hfe,
                           FAULT_UNSUPPORTED = 8'hff;
    // FP assist tag seeded into TMP21[13:0] on x87 range/special assists.
    localparam logic [13:0] FP_ASSIST_R21_LO_TAG = 14'h0195;
    // P6 PERFEVTSEL0/1 event select codes (Intel SDM Vol. 3B §18.2 + z86 decode/REP extensions).
    typedef enum logic [7:0] {
        PMU_LD_BLOCKS            = 8'h03,
        PMU_SB_DRAINS            = 8'h04,
        PMU_MISALIGN_MEM_REF     = 8'h05,
        PMU_CYCLES_DIV_BUSY      = 8'h14,
        PMU_L2_LINES_IN          = 8'h24,
        PMU_L2_IFETCH            = 8'h28,
        PMU_DATA_MEM_REFS        = 8'h43,
        PMU_DCU_LINES_IN         = 8'h45,
        PMU_DCU_M_LINES_IN       = 8'h46,
        PMU_DCU_M_LINES_OUT      = 8'h47,
        PMU_DCU_HITS             = 8'h48,
        PMU_CPU_CLK_UNHALTED     = 8'h79,
        PMU_IFU_IFETCH           = 8'h80,
        PMU_IFU_IFETCH_MISS      = 8'h81,
        PMU_ITLB_MISS            = 8'h85,
        PMU_IFU_MEM_STALL        = 8'h86,
        PMU_ILD_STALL            = 8'h87,
        PMU_UOPS_DISPATCHED      = 8'ha0,
        PMU_RESOURCE_STALLS      = 8'ha2,
        PMU_INST_RETIRED         = 8'hc0,
        PMU_UOPS_RETIRED         = 8'hc2,
        PMU_BR_INST_RETIRED      = 8'hc4,
        PMU_BR_MISS_PRED_RETIRED = 8'hc5,
        PMU_ASSIST_EVENTS        = 8'hc8,
        PMU_INST_DECODED         = 8'hd0,
        PMU_PARTIAL_RAT_STALLS   = 8'hd2,
        PMU_REP_STATS            = 8'hd5,
        PMU_BR_INST_DECODED      = 8'he0,
        PMU_BTB_MISSES           = 8'he2,
        PMU_BACLEARS             = 8'he6
    } pmu_evt_e;
    // Packed PMU event sample bundle from core.sv into perf.sv (registered on entry).
    typedef struct packed {
        logic       halted;
        logic       faulted;
        logic [1:0] inst_retired;
        logic [1:0] uops_retired_step;
        logic       branch_resolved;
        logic       branch_mispredict;
        logic       assist_pulse;
        // Frontend / IDQ_EMPTY attribution inputs.
        logic       id_queue_empty;
        logic       fe_recovery_flush;
        logic       itlb_pmh_wait;
        logic       ifu_fetch_wait;
        logic       ild_mark_wait;
        logic       bac_redirect_wait;
        logic       ms_serial_prefix_wait;
        // 4-1-1 decode & branch frontend activity.
        logic       decode_advance;
        logic       decode_pair;
        logic       decode_triple;
        logic       take_in_window;
        logic       idq_full;
        logic       branch_decoded;
        logic       bac_clear;
        // Rename / Alloc / Execution / MOB hazards.
        logic       alstall_rob;
        logic       alstall_rs;
        logic       alstall_lb;
        logic       alstall_sb;
        logic       rat_partial_stall;
        logic       rat_flags_stall;
        logic       rat_fp_stall;
        logic [4:0] port_dispatch;
        logic       div_busy;
        logic       mob_ld_blocked;
        logic       mob_sb_drain;
        logic       mob_misalign;
        // REP string activity.
        logic       rep_fast_chunk;
        logic       rep_scalar_elem;
        logic [5:0] rep_elements;
        // Cache hierarchy activity.
        logic       icache_hit;
        logic       icache_miss;
        logic       dcache_req;
        logic       dcache_hit;
        logic       dcache_miss;
        logic       dcache_wb;
        logic       dcache_coal;
        logic       l2_hit;
        logic       l2_miss;
    } pmu_events_t;
    localparam logic [1:0] ALU_ALIAS_NONE = 2'd0, ALU_ALIAS_INT = 2'd1, ALU_ALIAS_BIT = 2'd2;
    localparam logic [4:0] IO_READ = 0, IO_WRITE = 1, IO_WRITE_PAIRED = 2, IO_READ_PAIRED = 3;
    localparam logic [4:0] FLAG_BYTE_XOR_CF = 0, FLAG_BYTE_SET = 1, FLAG_BYTE_EXTRACT = 2;
    localparam logic [4:0] BR_ALWAYS = 16, BR_ABSOLUTE = 17;
    localparam logic [4:0] BR_FAR = 18;
    localparam logic [4:0] BR_IRET = 19, BR_INTERRUPT = 20;
    localparam logic [4:0] FLAGS_SNAPSHOT = 0, FLAGS_STAGE = 2, FLAGS_STAGE_IRQ = 3,
        FLAGS_MOV_SYS = 14, FLAGS_OR_SYS = 15, FLAGS_AND_SYS = 16,
        FLAGS_BTS_SYS = 17, FLAGS_BTR_SYS = 18, FLAGS_CMOV_SYS = 19;
    localparam logic [4:0] SEG_WRITE_SS = 18;
    localparam logic [4:0] SEG_WRITE_SELECTOR = 19, SEG_BUILD = 20, SEG_MOVE = 21,
        SEG_SS_SHADOW = 22, SEG_READ_FIELD = 23, SEG_SYNC_CS_BASE = 24, SEG_SYNC_SASZ = 25;
    // ID's immediate command: bit13 valid, bits12:9 LSeg, bits8:0 field/test.
    localparam int SEG_COMMAND_VALID_BIT = 13;
    // Segment-file records hold the 16-entry P6 LSeg file (0..5 scratch/LINSEG,
    // 6 GDTR, 7 LDTR, 8..13 ES..GS, 14 IDTR, 15 TR).
    typedef struct packed {
        logic [15:0] selector;
        logic [31:0] base, limit;
        logic [15:0] access;
    } segment_state_t;
    typedef enum logic [3:0] {
        SEG_SELECTOR, SEG_BUILD_REAL, SEG_COPY, SEG_LEGACY_REAL,
        SEG_WRITE_ACCESS, SEG_WRITE_LIMIT, SEG_WRITE_BASE, SEG_WRITE_LINSEG,
        SEG_BUILD_DESC, SEG_INIT_SELECTOR
    } segment_command_t;
    localparam logic [2:0] SEG_CS = 1, SEG_TEMP0 = 6, SEG_TEMP1 = 7;
    localparam logic [3:0] LSEG_0 = 4'h0, LSEG_1 = 4'h1, LSEG_2 = 4'h2, LSEG_3 = 4'h3,
        LSEG_4 = 4'h4, LSEG_5 = 4'h5, LSEG_GDTR = 4'h6, LSEG_LDTR = 4'h7,
        LSEG_ES = 4'h8, LSEG_CS = 4'h9, LSEG_SS = 4'ha, LSEG_DS = 4'hb,
        LSEG_FS = 4'hc, LSEG_GS = 4'hd, LSEG_IDTR = 4'he, LSEG_TR = 4'hf;
    // Bijection between uop.seg (0..5 = ES..GS for compatibility) and 4-bit LSeg (0..15).
    function automatic logic [3:0] encode_uop_seg(input logic [3:0] lseg);
        if (lseg inside {[4'd8:4'd13]}) return lseg - 4'd8;
        if (lseg <= 4'd5) return lseg + 4'd8;
        return lseg;
    endfunction
    function automatic logic [3:0] decode_uop_lseg(input logic [3:0] seg);
        if (seg <= 4'd5) return seg + 4'd8;
        if (seg inside {[4'd8:4'd13]}) return seg - 4'd8;
        return seg;
    endfunction
    localparam logic [4:0] SYSTEM_WAIT_CHECK = 0, SYSTEM_FP_SYNC = 1, SYSTEM_STAGE_CR0 = 2;
    localparam logic [4:0] SYSTEM_READ_CREG = 3;
    localparam logic [4:0] SYSTEM_IRET_BEGIN = 4, SYSTEM_BIND_EVENT = 5, SYSTEM_CHECK_IVT = 6,
        SYSTEM_SOFT_EVENT = 7, SYSTEM_ELEMENT_BEGIN = 8, SYSTEM_SEQUENCE_END = 9, SYSTEM_MS_COUNT = 10,
        SYSTEM_MS_LOCAL = 11, SYSTEM_WRITE_CREG = 12, SYSTEM_SET_NEXT_IP = 13,
        SYSTEM_FE_SYNC = 14, SYSTEM_LOADMAR = 15, SYSTEM_LOADUAR = 16, SYSTEM_SIGEVENT = 17,
        SYSTEM_COMMAND_CREG = 18, SYSTEM_CHECK_INST_BP = 19;
    // Producer-driven control protocol state for REG.37, event/return CRBUS
    // requests and FP assist completion.
    typedef enum logic [1:0] {
        REG37_IDLE, REG37_OPEN, REG37_CLOSED
    } reg37_phase_t;
    typedef struct packed {
        reg37_phase_t reg37_phase;
        logic [31:0]  reg37_input;
        logic [31:0]  reg37_value;
        logic         reg37_bit30;
        logic         task_committed;
        logic         post_e7_committed;
        logic [31:0]  incoming_task_eip;
        logic         fault_entry_requested;
        logic         event_alt_requested;
        logic         event_completion_requested;
        logic         event_return_recorded;
        logic         iret_entry_requested;
        logic         cs_selector_ready;
        logic         working_cs_ready;
        logic         cs_base_ready;
        logic         cs_checked;
        logic         cs_copied_r4;
        logic         ss_copied_r5;
        logic         far_ip_ready;
        logic [31:0]  far_target;
        logic [31:0]  expected_saved_ip;
        logic [63:0]  macro_len_packet;
        logic         macro_len_written;
        logic [1:0]   event_frame_stores;
    } control_protocol_t;
    // Internal 9-bit CRBUS control-register addresses.
    localparam logic [8:0] CREG_MTRR_PHYS_FIRST = 9'h000, CREG_MTRR_PHYS_LAST = 9'h01f;
    localparam logic [8:0] CREG_022 = 9'h022, CREG_EBL_POWERON = 9'h02a;
    localparam logic [8:0] CREG_APIC_BASE_LOW = 9'h036, CREG_APIC_BASE_HIGH = 9'h037;
    localparam logic [8:0] CREG_DR0 = 9'h043, CREG_DR1 = 9'h044, CREG_DR2 = 9'h045,
        CREG_DR3 = 9'h046, CREG_DR7 = 9'h047, CREG_04E = 9'h04e, CREG_04F = 9'h04f, CREG_054 = 9'h054;
    localparam logic [8:0] CREG_A20MASK = 9'h062, CREG_CR3 = 9'h06b;
    localparam logic [8:0] CREG_MTRR_FIX64K_LOW = 9'h0a0, CREG_MTRR_FIX64K_HIGH = 9'h0a1;
    localparam logic [8:0] CREG_MTRR_FIX16K_FIRST = 9'h0b0, CREG_MTRR_FIX16K_LAST = 9'h0b3;
    localparam logic [8:0] CREG_MTRR_FIX4K_FIRST = 9'h0d0, CREG_MTRR_FIX4K_LAST = 9'h0df;
    localparam logic [8:0] CREG_MTRR_DEFTYPE_LOW = 9'h0fe, CREG_MTRR_DEFTYPE_HIGH = 9'h0ff;
    localparam logic [8:0] CREG_CR0 = 9'h100, CREG_CPL = 9'h101, CREG_105 = 9'h105,
        CREG_106 = 9'h106, CREG_109 = 9'h109;
    localparam logic [8:0] CREG_BIOS_SIGN_LOW = 9'h116, CREG_BIOS_SIGN_HIGH = 9'h117;
    localparam logic [8:0] CREG_CACHE_CONFIG = 9'h11d, CREG_FP_CONFIG_130 = 9'h130,
        CREG_FP_DP_134 = 9'h134, CREG_14F = 9'h14f, CREG_IFU_CACHE_CMD = 9'h150;
    localparam logic [8:0] CREG_154 = 9'h154, CREG_156 = 9'h156, CREG_159 = 9'h159, CREG_15B = 9'h15b;
    localparam logic [8:0] CREG_SCP0 = 9'h160, CREG_SCP15 = 9'h16f;
    localparam logic [8:0] CREG_CACHE_L2_SHIFT = 9'h172, CREG_173 = 9'h173, CREG_177 = 9'h177;
    localparam logic [8:0] CREG_MTRRCAP = 9'h178, CREG_MCG_CAP = 9'h179, CREG_MCG_STATUS = 9'h17a;
    localparam logic [8:0] CREG_CR2 = 9'h17b, CREG_CR4 = 9'h17c, CREG_DR6 = 9'h17d;
    localparam logic [8:0] CREG_TSC_LOW = 9'h180, CREG_TSC_HIGH = 9'h181;
    localparam logic [8:0] CREG_PMC0_LOW = 9'h182, CREG_PMC0_HIGH = 9'h183;
    localparam logic [8:0] CREG_PMC1_LOW = 9'h184, CREG_PMC1_HIGH = 9'h185;
    localparam logic [8:0] CREG_PERFEVTSEL0 = 9'h186, CREG_PERFEVTSEL1 = 9'h187;
    localparam logic [8:0] CREG_MSRPLA_ADDR = 9'h188, CREG_MSRPLA_DATA = 9'h189;
    localparam logic [8:0] CREG_DEBUGCTL_SHIFTED = 9'h18a, CREG_18B = 9'h18b, CREG_STEPPING = 9'h18c;
    localparam logic [8:0] CREG_FP_VALID_PHYS = 9'h1a3, CREG_1BE = 9'h1be,
        CREG_FP_OPCODE_1CA = 9'h1ca, CREG_FP_DP_CMD_1CB = 9'h1cb, CREG_1CD = 9'h1cd;
    localparam logic [8:0] CREG_1CE = 9'h1ce, CREG_1CF = 9'h1cf, CREG_1D2 = 9'h1d2;
    localparam logic [8:0] CREG_FP_CONTROL_WORD = 9'h1d8, CREG_DEBUGCTL = 9'h1d9, CREG_ICECTL = 9'h1df, CREG_BKUPTMPDR6 = 9'h1e0;
    // ADD's DF-dependent immediate alias; DF is sampled from committed EFLAGS.
    localparam logic [4:0] ALU_ADD_DF = 8, ALU_SUB_NZ = 9;
    // P6 Opcode[4:0], shared with the encoded BT/BTS/BTR/BTC/BSF/BSR words.
    localparam logic [4:0] BIT_TEST = 5'h04, BIT_SET = 5'h05, BIT_RESET = 5'h06, BIT_COMPLEMENT = 5'h07;
    localparam logic [4:0] BIT_SCAN_FORWARD = 5'h14, BIT_SCAN_REVERSE = 5'h15;
    function automatic logic [4:0] md_mode(input logic [4:0] control);
        return control & 5'h1c;
    endfunction
    localparam logic [4:0] SEXT_BYTE = 0, SEXT_SIGN_WORD = 1, SEXT_WORD = 2;
    localparam int NONE = 63, T0 = 8, T1 = 9, T2 = 10, T3 = 11, T4 = 12, TA = 12, TH = 13;
    // Port-0 x87 FP execution subcodes (kind == U_FP).
    localparam logic [4:0] FP_OP_MOV           = 5'd0,
                           FP_OP_MERGE         = 5'd1,
                           FP_OP_FXCH          = 5'd2,
                           FP_OP_XORS          = 5'd3,
                           FP_OP_CHECK         = 5'd4,
                           FP_OP_FSW_AND       = 5'd5,
                           FP_OP_FSW_WRITE     = 5'd6,
                           FP_OP_FCC_CLEAR     = 5'd7,
                           FP_OP_FIP_WRITE     = 5'd8,
                           FP_OP_SET_DP        = 5'd9,
                           FP_OP_EXTRACT_DTYPE = 5'd10,
                           FP_OP_INSERT_DTYPE  = 5'd11,
                           FP_OP_EXTRACT_EXP17 = 5'd12,
                           FP_OP_EXTRACT_SIGN  = 5'd13,
                           FP_OP_TOP_RESET     = 5'd14,
                           FP_OP_CALCTW        = 5'd15,
                           FP_OP_ANDNOT        = 5'd16,
                           FP_OP_ORDATATYPE    = 5'd17,
                           FP_OP_LOOKUP        = 5'd18,
                           FP_OP_EXTRACT_SUB   = 5'd19,
                           FP_OP_CENTER        = 5'd20,
                           FP_OP_MERGE_SE      = 5'd21,
                           FP_OP_INSERT_SUB    = 5'd22,
                           FP_OP_MANT_ADDSUB   = 5'd23,
                           FP_OP_PREP_SINT     = 5'd24,
                           FP_OP_EXAMINE       = 5'd25,
                           FP_OP_CHK_SPEC      = 5'd26;
    // Multi-cycle / pipelined Port-0 x87 execution subcodes (kind == U_FP_PIPE).
    localparam logic [4:0] FP_PIPE_READROM     = 5'd0,
                           FP_PIPE_ADD         = 5'd1,
                           FP_PIPE_SUB         = 5'd2,
                           FP_PIPE_NORM        = 5'd3,
                           FP_PIPE_MUL         = 5'd4,
                           FP_PIPE_DIV         = 5'd5,
                           FP_PIPE_SQRT        = 5'd6,
                           FP_PIPE_REM         = 5'd7,
                           FP_PIPE_CMP_X87     = 5'd8,
                           FP_PIPE_CMP_EF      = 5'd9,
                           FP_PIPE_NORM_SIGEXP = 5'd10,
                           FP_PIPE_SHIFT_EXP   = 5'd11,
                           FP_PIPE_MUL_PART    = 5'd12,
                           FP_PIPE_NORM_SINT   = 5'd13,
                           FP_PIPE_CVT_FIX     = 5'd14,
                           FP_PIPE_ADD_FIX     = 5'd15;
    // Port-4 FSTD.* submodes carried in execute_t.mask[2:0] when u.op[4] == 1.
    localparam logic [2:0] FP_STD_REAL32     = 3'd0,
                           FP_STD_REAL64     = 3'd1,
                           FP_STD_REAL32_RAW = 3'd2,
                           FP_STD_REAL64_RAW = 3'd3,
                           FP_STD_DSZ        = 3'd4,
                           FP_STD_SEXPT16    = 3'd5,
                           FP_STD_MANT64     = 3'd6;
    // Stage-93 FP stack/exchange/status/environment retirement actions.
    typedef enum logic [3:0] {
        FP_RET_NONE      = 4'd0,
        FP_RET_PUSH      = 4'd1,  // 012: mark slot_b occupied, TOP--
        FP_RET_MARK_DST  = 4'd2,  // 014: mark slot_b occupied
        FP_RET_POP_MARK  = 4'd3,  // 011: mark slot_b occupied, TOP++
        FP_RET_FSTP      = 4'd4,  // 091: mark slot_b occupied, free slot_a (old ST0), TOP++
        FP_RET_FREE_POP  = 4'd5,  // 0B1: free slot_a (old ST0), TOP++
        FP_RET_FREE_SLOT = 4'd6,  // 0B4: free slot_a
        FP_RET_INC_TOP   = 4'd7,  // 031: TOP++
        FP_RET_DEC_TOP   = 4'd8,  // 032: TOP--
        FP_RET_FXCH      = 4'd9,  // 070: swap RfRAT[slot_a] <-> RfRAT[slot_b], mark both occupied
        FP_RET_SYNC_0F4  = 4'd10, // 070/0F4: mark slot_a occupied
        FP_RET_TOP_RESET = 4'd11, // 24BD: TOP <= 0
        FP_RET_FIP_WRITE = 4'd12, // 24B5: FIP <= data[63:32]
        FP_RET_FCC_CLEAR = 4'd13, // FNINIT prefix: clear FCC (C3..C0)
        FP_RET_FSW_AND   = 4'd14, // FNCLEX: FSW[7:0] &= data[7:0], B = ES
        FP_RET_FSW_WRITE = 4'd15  // 24BC: FSW <= data[15:0], B = ES
    } fp_retire_op_t;
    typedef struct packed {
        fp_retire_op_t op;
        logic [2:0]    slot_a;
        logic [2:0]    slot_b;
        logic [1:0]    fcc_write; // 0=none, 1=clear_c1, 2=c1_from_wb, 3=all4_from_wb
        logic          env_reg;
        logic          env_mem;
    } fp_retire_t;
    localparam logic [31:0] FM = 32'h8d5;
    typedef struct packed {
        logic valid, closed, serial, md, flags_state, branch, conditional, fault_prefix, streaming;
        logic [1:0] rep_compare;
        logic [2:0] string_bytes;
        logic string_source, addr32;
        // US5574871 Table 1: 00 conditional, 01 return, 10 call, 11 other unconditional.
        logic [1:0] branch_type;
        uop_tag_t tag;
        logic [31:0] pc, branch_target;
        logic [4:0] count, length;
        logic [10:0] fop11;
    } macro_descriptor_t;
    typedef enum logic [4:0] {
        U_MOV          = 5'd0,
        U_ALU          = 5'd1,
        U_EA           = 5'd3,
        U_LD           = 5'd4,
        U_STD          = 5'd5,
        U_STA          = 5'd6,
        U_BR           = 5'd7,
        U_MUL          = 5'd8,
        U_DIV          = 5'd9,
        U_SHIFT        = 5'd11,
        U_SEXT         = 5'd12,
        U_SEG          = 5'd13,
        U_FLAGS        = 5'd14,
        U_IO           = 5'd15,
        U_STOP         = 5'd16,
        U_BAD          = 5'd17,
        U_FLAG_MERGE   = 5'd18,
        U_SET          = 5'd19,
        U_FLAG_BYTE    = 5'd20,
        U_BIT          = 5'd21,
        U_SELECT       = 5'd22,
        U_CHECK_ADDR   = 5'd23,
        U_FP           = 5'd24,
        U_DOUBLE_SHIFT = 5'd25,
        U_FP_PIPE      = 5'd26,
        U_SYSTEM       = 5'd28,
        U_MICROBRANCH  = 5'd29
    } kind_t;
    function automatic logic has_ms_feedback(input kind_t kind, input logic [4:0] op);
        return (kind == U_MICROBRANCH && op != BR_ALWAYS) || (kind == U_SYSTEM && op == SYSTEM_MS_COUNT);
    endfunction
    function automatic logic is_zero_exec_uop(input kind_t kind, input logic [4:0] op);
        return (kind == U_FP && op == FP_OP_FXCH) || (kind == U_MICROBRANCH && op == BR_ALWAYS);
    endfunction
    function automatic logic is_segment_update(input kind_t kind, input logic [4:0] op);
        return kind == U_SEG && op inside {SEG_WRITE_SELECTOR, SEG_BUILD, SEG_MOVE};
    endfunction
    function automatic logic is_agu_segment_op(input kind_t kind, input logic [4:0] op);
        return kind == U_SEG && op inside {
            SEG_WRITE_SELECTOR, SEG_BUILD, SEG_MOVE,
            SEG_READ_FIELD, SEG_SYNC_CS_BASE, SEG_SYNC_SASZ
        };
    endfunction
    // Five levels of half selection, shared by 16/32-bit scans. The caller
    // masks the operand width and handles zero separately.
    function automatic logic [4:0] bit_scan(input logic [31:0] value, input logic reverse_scan);
        logic [31:0] candidates;
        logic [4:0] index;
        logic upper;
        candidates = value;
        index = 0;
        for (int level = 4; level >= 0; level--) begin
            upper = reverse_scan ? ((candidates >> (1 << level)) != 0) :
                ((candidates & ((32'd1 << (1 << level)) - 1)) == 0);
            if (upper) begin
                candidates = candidates >> (1 << level);
                index[level] = 1;
            end else candidates = candidates & ((32'd1 << (1 << level)) - 1);
        end
        return value == 0 ? 5'd0 : index;
    endfunction
    typedef struct packed {
        logic imm;
        // A logical name and a literal are alternatives, as at source read.
        // Register selectors are zero-extended five-bit names; lane is separate.
        logic [31:0] selector;
        logic [1:0] size;
        logic high8;
    } source_t;
    typedef logic [5:0] flag_mask_t;  // OF,SF,ZF,AF,PF,CF
    // RS/EU flags are arithmetic predicates plus the IF snapshot used by
    // interrupt-shadow staging. System EFLAGS remains a separate 32-bit value.
    typedef logic [6:0] execution_flags_t;  // IF,OF,SF,ZF,AF,PF,CF
    typedef struct packed {
        flag_mask_t value, valid;
    } local_flags_t;
    // Authored G-DOUBLE packet, owned by the same physical producer as data.
    typedef struct packed {
        logic valid;
        logic [1:0] size;
        logic [4:0] count;
    } count_packet_t;
    // Decoded address context follows the two renamed base/index operands.
    // Consumed by the AGU; it is not a third register dependency.
    typedef struct packed {
        logic enabled, addr32;
        logic [1:0] scale;
        logic [31:0] displacement;
    } address_t;
    // Chapter 7 §7.3.3 / US5673427 Fig. 6: one shared payload accompanies
    // logical controls through ID and RAT. Alias binding uses source_t only
    // as a combinational decoder local; no wide uop exists in the pipeline.
    typedef struct packed {
        logic imm;
        logic [7:0] selector;
        logic [1:0] size;
        logic high8;
    } logical_source_t;
    localparam logic [7:0] LITERAL_ZERO = 0, LITERAL_PAYLOAD = 1;
    typedef struct packed {
        kind_t kind;
        logical_source_t a, b;
        logic [7:0] dest;
        logic [1:0] size;
        logic dest_size_override;
        logic [1:0] dest_size;
        logic [4:0] op;
        flag_mask_t mask;
        logic flags_read, high8, flags_local;
        flag_mask_t required_flags;
        logic [3:0] seg;
        logic address_enabled, addr32, address_counted, alloc_line, cache_maint, flow_fl3;
        logic [1:0] scale;
        logic displacement_payload;
        // AIMM (US5581717 Fig. 5, substage 536-538): the immediate as far as the
        // decoder resolves it -- a sign-extended Cuop literal, a MAR immediate or
        // a displacement. When `immediate_rom` is set it is instead a 9-bit index
        // into the CROM table. Stage 22 performs that read and the final select, so
        // the table has one port per issue slot rather than one per decode lane.
        logic [31:0] immediate;
        logic immediate_rom;
        logic [15:0] uip;
    } uop_t;
    // Decode rejection is carried as a narrow queue sideband until queue
    // exit. Both fallback rows and the queue read mux use this same payload.
    function automatic uop_t bad_uop(input logic [4:0] code);
        uop_t result;
        result = '0;
        result.kind = U_BAD;
        result.op = code;
        result.dest = 8'(NONE);
        result.a = '{1'b1, LITERAL_ZERO, 2'd2, 1'b0};
        result.b = '{1'b1, LITERAL_ZERO, 2'd2, 1'b0};
        return result;
    endfunction
    function automatic uop_t bad_uop_pf(input logic [3:0] pf_err, input logic [31:0] fault_linear);
        uop_t result;
        result = '0;
        result.kind = U_BAD;
        result.op = {1'b1, pf_err};
        result.dest = 8'(NONE);
        result.a = '{1'b1, LITERAL_PAYLOAD, 2'd2, 1'b0};
        result.b = '{1'b1, LITERAL_ZERO, 2'd2, 1'b0};
        result.immediate = fault_linear;
        return result;
    endfunction
    typedef struct packed {
        uop_t u;
        logic [3:0] flow;
    } auop_t;
    function automatic logic [31:0] literal_value(input uop_t u, input logical_source_t source);
        return source.selector == LITERAL_PAYLOAD ? u.immediate : 32'd0;
    endfunction
    // Dependencies have been captured before these records are stored in RS/ROB.
    typedef struct packed {
        logic [1:0] size;
        logic high8;
    } extraction_t;
    localparam int COMPLETE_LANES = WB_LANES + 2;
    localparam int DISPATCH_PORTS = 5;
    localparam int PORT_P0 = 0, PORT_P1 = 1, PORT_P2 = 2, PORT_P3 = 3, PORT_P4 = 4;
    localparam int WB_MULDIV = 0, WB_LOAD = 1, WB_INTEGER = 2, WB_INTEGER1 = 3,
        WB_MEMORY = 4, WB_IO = 5, WB_STD = 5, WB_SOURCES = 6;
    typedef struct packed {
        uop_tag_t tag;
        logic [63:0] data;
        fp_hi22_t fp_hi;
        logic [31:0] flags;
        logic irq_shadow, suppressed;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        count_packet_t count_packet;
        logic [7:0] fault;
        logic device;
    } writeback_t;
    typedef struct packed {
        kind_t kind;
        extraction_t a, b;
        logic [1:0] size;
        logic [4:0] op;
        flag_mask_t mask;
        logic flags_read, flags_local;
        flag_mask_t required_flags;
        logic high8, counted, alloc_line, cache_maint, reg37_write;
        logic [1:0] merge_mode;   // 0=none, 1=lo8(AL), 2=hi8(AH), 3=lo16(AX)
        logic       merge_from_b; // 0=upper from payload.a, 1=upper from payload.b
        logic       merge_b_addr; // 1=U_LD where payload.b is ALSO EA index (keep in AGU sum)
        logic [3:0] seg;
        address_t address;
    } execute_t;
    // Dispatch has consumed source names, readiness and subregister selection.
    // The execution slot owns these values independently of the released RS row.
    typedef struct packed {
        execute_t u;
        uop_tag_t tag, macrotag;
        logic [63:0] a, b;
        fp_hi22_t a_fp, b_fp;
        execution_flags_t flags;
        flag_mask_t flags_valid;
        count_packet_t count_packet;
        logic device;
    } execution_payload_t;
    typedef struct packed {
        kind_t kind;
        logic [1:0] size;
        logic [4:0] op;
        uop_tag_t tag, macrotag;
        logic [31:0] address;
        logic [28:0] next_qword;
        logic [63:0] data;
        logic device, canceled, counted, alloc_line, cache_maint;
        logic needs_translation, user_mode;
        logic [1:0] merge_mode;   // 0=none, 1=lo8(AL), 2=hi8(AH), 3=lo16(AX)
        logic [7:0] fault;
    } memory_execution_t;
    typedef struct packed {
        kind_t kind;
        logic [5:0] dest;
        extraction_t lane;
        flag_mask_t mask;
        logic [4:0] op;
        logic eom, flow_fl3;
        logic [15:0] uip;
        fp_retire_t fp;
    } retire_t;
    typedef struct packed {
        logic valid, done;
        retire_t u;
        uop_tag_t tag, macrotag;
        logic [63:0] data;
        fp_hi22_t fp_hi;
        logic [31:0] flags;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        count_packet_t count_packet;
        logic [7:0] fault;
        logic irq_shadow, suppressed;
        logic device;
    } rob_entry_t;
    // Execution/dispatch/WB ownership reply. Result values and retirement
    // controls remain inside ROB; full query tags still qualify identity reuse.
    typedef struct packed {
        logic valid, done;
        uop_tag_t macrotag;
        kind_t kind;
        flag_mask_t mask;
    } rob_owner_t;
    // Stage-22 source reply: no retirement operation, macro identity or IRQ state.
    // US5452426 Fig. 5 carries source data and validity independently of control.
    // Full tags qualify row reuse; fault completion never makes an operand ready.
    typedef struct packed {
        logic valid, done;
        uop_tag_t tag;
        logic [63:0] data;
        fp_hi22_t fp_hi;
        logic [31:0] flags;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        count_packet_t count_packet;
        logic [7:0] fault;
        logic device;
    } rob_source_t;
    // Completed, fault-free ROB result held between retirement read and RRF write.
    // The control stage checked the bounded macro or the next streamed µop.
    typedef struct packed {
        retire_t u;
        uop_tag_t tag, macrotag;
        logic [63:0] data;
        fp_hi22_t fp_hi;
        logic [31:0] flags;
        logic irq_shadow, suppressed;
        flag_mask_t flag_mask;
        local_flags_t local_flags;
        count_packet_t count_packet;
    } retirement_payload_t;
    function automatic flag_mask_t pack_flags(input logic [31:0] f);
        return {f[11], f[7], f[6], f[4], f[2], f[0]};
    endfunction
    function automatic logic [31:0] unpack_flags(input flag_mask_t f);
        logic [31:0] v;
        v = 0;
        {v[11], v[7], v[6], v[4], v[2], v[0]} = f;
        return v;
    endfunction
    function automatic execution_flags_t pack_execution_flags(input logic [31:0] f);
        return {f[9], pack_flags(f)};
    endfunction
    function automatic logic [31:0] unpack_execution_flags(input execution_flags_t f);
        logic [31:0] value;
        value = unpack_flags(f[5:0]);
        value[9] = f[6];
        return value;
    endfunction
    // True iff `u.mask` carries an architectural integer EFLAGS (OF/SF/ZF/AF/PF/CF)
    // write mask rather than an x87/memory sub-opcode overlay (U_LD/U_STA/U_STD/U_FP).
    function automatic logic uop_mask_is_eflags(input kind_t kind);
        return !(kind inside {U_LD, U_STA, U_STD, U_FP});
    endfunction
    // US6047369 Figs. 15D–17: constant-count shifts/rotates advertise their
    // statically defined flag subset at rename; dynamic counts advertise 0.
    function automatic flag_mask_t guaranteed_flags(input uop_t u);
        if (!uop_mask_is_eflags(u.kind))
            return 6'd0;
        if (u.kind == U_SHIFT) begin
            if (u.b.imm && !u.immediate_rom) begin
                logic [4:0] sh_n;
                flag_mask_t sh_mask;
                sh_n = u.b.selector == LITERAL_PAYLOAD ? u.immediate[4:0] : 5'd0;
                if (sh_n == 5'd0) return 6'd0;
                sh_mask = 6'h01;
                if ((u.op[2:0] inside {3'd4, 3'd5, 3'd6}) &&
                    {1'b0, sh_n} >= (u.size == 2'd0 ? 6'd8 : u.size == 2'd1 ? 6'd16 : 6'd32))
                    sh_mask[0] = 1'b0;
                if (u.op[2:0] >= 3'd4) sh_mask |= 6'h1a;
                if (sh_n == 5'd1) sh_mask[5] = 1'b1;
                return u.mask & sh_mask;
            end
            return 6'd0;
        end
        if (u.kind == U_DOUBLE_SHIFT || (u.kind == U_ALU && u.op == ALU_SUB_NZ))
            return 6'd0;
        return u.mask;
    endfunction

    // US5689674 Figs. 3–6: classify RS dispatch-port eligibility across P0–P4.
    function automatic logic is_port234_uop(input kind_t kind, input logic [4:0] op);
        return kind inside {U_LD, U_IO, U_CHECK_ADDR, U_STA, U_STD} || is_agu_segment_op(kind, op);
    endfunction
    function automatic logic is_port1_only_uop(input kind_t kind, input logic [4:0] op);
        return kind inside {U_BR, U_MICROBRANCH} || (kind == U_SYSTEM && op == SYSTEM_MS_COUNT);
    endfunction
    function automatic logic is_port0_only_uop(input kind_t kind, input logic [4:0] op);
        return (kind inside {U_MUL, U_DIV, U_SHIFT, U_DOUBLE_SHIFT, U_BIT, U_FLAG_BYTE, U_FLAGS,
                             U_FLAG_MERGE, U_BAD, U_FP, U_FP_PIPE}) ||
            (kind == U_SYSTEM && op != SYSTEM_MS_COUNT) ||
            (kind == U_SEG && !is_agu_segment_op(kind, op)) ||
            (kind == U_ALU && (op inside {ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS})) ||
            (kind == U_MOV && (op inside {MOV_CONTROL_REG37, MOV_EVENT_RETURN_IP,
                                          MOV_FLAG_EXTRACT, MOV_FLAG_EXTRACT_PREWRITE,
                                          MOV_EXTRACT_HI32, MOV_CONCAT, MOV_MOVEMERGEFLGS,
                                          MOV_WUINSERT_FLAGS})) ||
            (kind == U_EA && !(op inside {EA_OFFSET, EA_STRIDE}));
    endfunction
    // US6101597: single-cycle non-faulting, non-suppressing P0/P1 producers
    // whose Stage-32 token wakes dependent P0/P1/P4 consumers for Stage-33 bypass.
    function automatic logic is_eu_bypass_producer(input execute_t u);
        return !u.reg37_write && (
            (u.kind == U_ALU && !(u.op inside {ALU_SUB_NZ, ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS})) ||
            (u.kind == U_MOV && !(u.op inside {MOV_CONTROL_REG37, MOV_EVENT_RETURN_IP,
                                               MOV_FLAG_EXTRACT, MOV_FLAG_EXTRACT_PREWRITE})) ||
            (u.kind inside {U_SHIFT, U_SEXT, U_SET, U_FLAG_MERGE}) ||
            (u.kind == U_SELECT && !u.op[4]) ||
            (u.kind == U_EA && (u.op inside {EA_OFFSET, EA_STRIDE})) ||
            (u.kind == U_FP && (u.op inside {FP_OP_MOV, FP_OP_MERGE, FP_OP_XORS,
                                             FP_OP_EXTRACT_DTYPE, FP_OP_INSERT_DTYPE,
                                             FP_OP_EXTRACT_EXP17, FP_OP_EXTRACT_SIGN})));
    endfunction
    // Stage 33->32: registered non-faulting predicate for integer early wakeup
    // (`early0_valid` / `early1_valid`). Keeps combinational IEU fault trees
    // (MMIO/A20/segment/control_protocol) off the Stage-32 RS wakeup path while
    // preserving single-cycle wakeup on every non-faulting integer µop.
    function automatic logic is_integer_early_wake_ok(
        input execution_payload_t p,
        input bit                 PORT1
    );
        execute_t u;
        u = p.u;
        if ((p.flags_valid & u.required_flags) != u.required_flags)
            return 1'b0;
        if (PORT1 && (is_port0_only_uop(u.kind, u.op) || u.size == 2'd3))
            return 1'b0;
        case (u.kind)
            U_ALU, U_SHIFT, U_SEXT, U_SET, U_FLAG_MERGE, U_MICROBRANCH, U_FLAGS, U_STOP:
                return 1'b1;
            U_MOV:
                return !(u.op inside {MOV_FLAG_EXTRACT_PREWRITE, MOV_CONTROL_REG37, MOV_EVENT_RETURN_IP});
            U_SELECT:
                return !u.op[4] || (u.op[3:0] inside {4'h0, 4'h1, 4'h2, 4'h3, 4'h4, 4'h5, 4'h7, 4'h8, 4'h9, 4'ha});
            U_BIT:
                return (u.op inside {BIT_SCAN_FORWARD, BIT_SCAN_REVERSE}) ||
                    (!u.counted && (u.op inside {BIT_TEST, BIT_COMPLEMENT, BIT_RESET, BIT_SET}));
            U_FLAG_BYTE:
                return u.op inside {FLAG_BYTE_XOR_CF, FLAG_BYTE_SET, FLAG_BYTE_EXTRACT};
            U_EA:
                return u.op inside {EA_OFFSET, EA_STRIDE};
            U_DOUBLE_SHIFT:
                return p.count_packet.valid && (u.flags_local || p.count_packet.size == u.size);
            U_SEG:
                return u.op inside {[5'd8:5'd13], SEG_SS_SHADOW};
            U_FP:
                return u.op inside {FP_OP_MOV, FP_OP_MERGE, FP_OP_FXCH, FP_OP_XORS,
                                    FP_OP_FSW_AND, FP_OP_FSW_WRITE, FP_OP_FCC_CLEAR,
                                    FP_OP_FIP_WRITE, FP_OP_SET_DP, FP_OP_EXTRACT_DTYPE,
                                    FP_OP_INSERT_DTYPE, FP_OP_EXTRACT_EXP17,
                                    FP_OP_EXTRACT_SIGN, FP_OP_TOP_RESET};
            default:
                return 1'b0;
        endcase
    endfunction
    function automatic execute_t execution(input uop_t u, input logic [31:0] feedback_token = 0);
        execute_t e;
        e = '0;
        e.kind = u.kind;
        e.a = '{u.a.size, u.a.high8};
        e.b = '{u.b.size, u.b.high8};
        e.size = u.size;
        e.op = u.op;
        e.mask = u.mask;
        e.flags_read = u.flags_read;
        e.flags_local = u.flags_local;
        e.required_flags = u.required_flags;
        e.high8 = u.high8;
        e.counted = u.address_counted;
        e.alloc_line = u.alloc_line;
        e.cache_maint = u.cache_maint;
        e.reg37_write = u.dest == 8'(REG_37);
        e.seg = u.seg;
        e.address = '{u.address_enabled, u.addr32, u.scale,
            has_ms_feedback(u.kind, u.op) ? feedback_token :
            (u.displacement_payload ? u.immediate : 32'd0)};
        return e;
    endfunction
    function automatic extraction_t written_lane(input uop_t u);
        extraction_t lane;
        // TMP0..TMPB (8..19), MACRO_LEN (24), REG.23 (28), REG.21 (29), and FST0..FST7 (32..39)
        // store 64/86-bit packets; TMPC..TMPE, REG.37, EVENT_UIP, MACRO_IP, REG.27, FCC, FSW store 32-bit cells.
        lane.size = u.dest < 8 ? (u.dest_size_override ? u.dest_size : u.size) :
            (is_fp_stack_reg(u.dest) ? 2'd3 :
             ((u.dest >= 20 && !is_packet_cell(u.dest[5:0])) ? 2'd2 : 2'd3));
        lane.high8 = lane.size == 0 && u.high8;
        return lane;
    endfunction
    function automatic retire_t retirement(input uop_t u);
        retire_t r;
        r = '0;
        r.kind = u.kind;
        r.dest = is_fp_stack_reg(u.dest) ? 6'(NONE) : u.dest[5:0];
        r.lane = written_lane(u);
        // IRET has no GPR destination, but retirement needs its operand size
        // to preserve upper EFLAGS for a word frame. Reuse the otherwise
        // unused lane size instead of adding storage to every ROB entry.
        if (u.kind == U_BR && u.op == BR_IRET) r.lane.size = u.size;
        // System descriptor-table STA.LOCK.DSZ64 (GDTR/LDTR/SEG.3 Accessed/Busy RMWs)
        // commits its Store Buffer entry on STA retirement; user STA.LOCK waits for [EOM].
        if (u.kind == U_STA && u.op == MEM_ATOMIC &&
            (decode_uop_lseg(u.seg) inside {LSEG_GDTR, LSEG_LDTR, LSEG_3}))
            r.lane.high8 = 1'b1;
        r.mask = u.mask;
        r.op = u.op;
        r.flow_fl3 = u.flow_fl3;
        r.uip = u.uip;
        return r;
    endfunction
    typedef struct packed {
        logic ready;
        uop_tag_t tag;
        logic [63:0] data;
        fp_hi22_t fp_hi;
        logic device;
    } operand_t;
    typedef struct packed {
        logic ready;
        uop_tag_t tag;
        execution_flags_t data;
        flag_mask_t flags_valid;
    } flag_operand_t;

    // P6 PSrc: the RRF bit selects the address space of one physical name.
    // ROB names retain the full lifetime tag until the reuse protocol changes.
    typedef struct packed {
        logic rrf;
        uop_tag_t address;
    } psrc_t;

    // Stage-21 source kind: imm selects the separate AIMM path; otherwise name
    // selects RRF or ROB (Shen & Lipasti §7.3.4; US5452426 Fig. 5).
    // No literal value passes through RAT. Extraction already resides in RS.
    typedef struct packed {
        logic imm;
        psrc_t name;
    } read_source_t;
    // RS control/PSrc write at 21L supplies the ROB/RRF read addresses in 22H.
    // These are names, not values; immediate data takes a parallel input path.
    typedef struct packed {
        read_source_t a, b;
        logic flags_in_rob, flags_local;
        uop_tag_t flags_tag;
    } source_names_t;
    typedef struct packed {
        operand_t a, b;
        flag_operand_t f;
        count_packet_t count_packet;
    } source_values_t;
    typedef struct packed {
        logic [31:0] value;
        logic rom;
        logic a_payload, b_payload;
    } issue_immediate_t;

    typedef struct packed {
        logic valid, initialized, port1;
        uop_tag_t tag;
        execute_t u;
        operand_t a, b;
        flag_operand_t f;
        count_packet_t count_packet;
    } rs_entry_t;
    function automatic source_t imm(input logic [31:0] v);
        source_t s;
        s = '0;
        s.imm = 1;
        s.size = 2;
        s.selector = v;
        return s;
    endfunction
    function automatic source_t regsrc(input int n, input int sz = 2);
        source_t s;
        s = '0;
        s.selector = {27'd0, 5'(n)};
        s.size = 2'(sz);
        if (sz == 0 && n >= 4 && n < 8) begin
            s.selector = {27'd0, 5'(n - 4)};
            s.high8 = 1;
        end
        return s;
    endfunction
    function automatic logic [31:0] sizemask(input logic [1:0] sz);
        return sz == 0 ? 32'hff : sz == 1 ? 32'hffff : 32'hffffffff;
    endfunction
    function automatic logic [63:0] sizemask64(input logic [1:0] sz);
        return sz == 0 ? 64'hff : sz == 1 ? 64'hffff :
            sz == 2 ? 64'hffff_ffff : 64'hffff_ffff_ffff_ffff;
    endfunction
    function automatic logic [63:0] extract(input logic [63:0] v, input source_t s);
        logic [63:0] r;
        r[7:0]   = s.high8 ? v[15:8] : v[7:0];
        r[15:8]  = (s.size != 2'd0) ? v[15:8] : 8'd0;
        r[31:16] = s.size[1] ? v[31:16] : 16'd0;
        r[63:32] = (s.size == 2'd3) ? v[63:32] : 32'd0;
        return r;
    endfunction
    function automatic logic [63:0] extract_operand(input logic [63:0] v, input extraction_t s);
        logic [63:0] r;
        r[7:0]   = s.high8 ? v[15:8] : v[7:0];
        r[15:8]  = (s.size != 2'd0) ? v[15:8] : 8'd0;
        r[31:16] = s.size[1] ? v[31:16] : 16'd0;
        r[63:32] = (s.size == 2'd3) ? v[63:32] : 32'd0;
        return r;
    endfunction
    function automatic logic cond(input logic [4:0] cc, input logic [31:0] f);
        logic v;
        case (cc[3:1])
            0: v = f[11];
            1: v = f[0];
            2: v = f[6];
            3: v = f[0] | f[6];
            4: v = f[7];
            5: v = f[2];
            6: v = f[7] ^ f[11];
            7: v = f[6] | (f[7] ^ f[11]);
        endcase
        return cc[4] || (v ^ cc[0]);
    endfunction
    function automatic logic [31:0] a20(input logic [31:0] p, input logic enable);
        return enable ? p : p & 32'hffefffff;
    endfunction
    // v16 memory type (doc/specification/cache.md "Memory types"; the P6
    // MTRR role of US5561814, without registers): write-back RAM below the
    // platform's cacheable limit except the VGA aperture A0000-BFFFFh, so
    // the C0000-FFFFFh ROM shadow is cached; everything else is uncached.
    // Fetch, the DCU and the coherent port all use this one function.
    function automatic logic l2_cacheable(input logic [31:0] p, input logic [31:0] limit);
        return p < limit && p[31:17] != 15'h5;
    endfunction

    // Instruction grammar, macro aliases and pre-allocation metadata.
    // Macro aliases implemented so far. Shared by the Cuops from one decoded
    // instruction; these selectors are distinct from RAT physical producers.
    typedef struct packed {
        logic operand32;
        logic stack32;
        // Explicitly admitted macro data width, independent of operand/address
        // mode. Initially XADD C0/C1; other families cannot request the D alias.
        logic data_size_valid;
        logic [1:0] data_size;
        logic [2:0] string_bytes;
        logic [1:0] alu_alias_family;
        logic [2:0] alu_group;
        logic [3:0] condition;
        logic [2:0] opreg;
        logic opreg_valid;
        logic [2:0] modreg, modrm;
        logic modrm_valid;
        logic modrm_register;
        // MAR register specifier view, independent of destination OPSZ
        // for MOVSX/MOVZX and SETcc (US5559974 Figs. 3/4 field extraction).
        logic modrm_size_valid;
        logic [1:0] modrm_size;
        logic [31:0] immediate;
        logic immediate_valid;
        logic [15:0] immediate_second;
        logic immediate_second_valid;
        // Compiler-derived multi-access effect constraint, not an x86 opcode.
        logic ram_only_loads;
        // Code-segment-relative NEXTIP + displacement, before DSZ truncation.
        logic [31:0] relative_ip;
        // BAC result retained to avoid adding IP arithmetic to alias expansion.
        logic [31:0] next_ip;
        logic [31:0] cs_base;
        address_t address;
        logic base_present, index_present;
        logic [2:0] base, index, segment;
    } macro_alias_t;

    // US5559974 Fig. 5 UAR 562: raw SRC1/SRC2/DEST bytes, not values.
    // Authored role/qualifier state preserves donor views and overloaded slots.
    // Ordinary qualifier[2:0] is the view (upper bits zero); flag roles use
    // all six bits as a mask. See uop_alias_pkg and microcode/MANUAL.md.
    typedef struct packed {
        logic valid;
        logic [2:0][7:0] selector;
        logic [2:0][3:0] role;
        logic [2:0][5:0] qualifier;
    } micro_alias_t;

    // Combinational UAR readout, shared by the four output alias muxes. Only
    // micro_alias_t is registered; this decoded view is never ROM/state data.
    typedef struct packed {
        logic valid;
        logic [2:0] usable;
        logic [2:0][15:0] operand;
        logic [2:0][1:0] size_alias;
    } micro_alias_view_t;

    // Current macro admission envelope. Templates retain the existing 72-bit word
    // plus context; this metadata does not describe a second execution encoding.
    typedef struct packed {
        logic [31:0] pc, direct_target, predicted_target;
        logic [4:0] count, length, stores, loads;
        logic serial, md, flags_state, branch, conditional, predicted_taken, fault_prefix, streaming;
        // Streamed frame/IO/string effects use the ordinary SB. Nonzero
        // string_bytes additionally selects per-element identity barriers.
        logic buffered_stores;
        logic [1:0] rep_compare;
        logic [2:0] string_bytes;
        logic string_source, addr32;
        // US5574871 Table 1, carried until JEU trains the BTB entry.
        logic [1:0] branch_type;
        // Return-stack occupancy after this instruction's own call or return.
        // Fig. 11b restores this pointer when the jump unit mispredicts it.
        logic [4:0] rsb_used;
        logic [10:0] train_ghr, restore_ghr;
        logic [10:0] fop11;
        logic [1:0] x87_gate; // 0=none, 1=nonwait (#NM), 2=waiting (#NM/#MF)
    } macro_info_t;

    // ID stage 15→16 context. These bits stay with the registered image row;
    // decoder 2 consumes the resource and fault policy while expanding it.
    typedef struct packed {
        logic [31:0] pc, target, prediction_target;
        logic prediction_taken;
        logic [4:0] count, length, stores, loads;
        logic serial, md, flags_state, branch, conditional, dynamic, fault_prefix, interrupt_flow;
        // Streamed frame/IO/string effects use the ordinary SB.
        logic buffered_stores;
        logic [1:0] rep_compare;
        logic [2:0] string_bytes;
        logic string_source, addr32;
        logic [1:0] branch_type;
        logic [4:0] rsb_used;
        logic [10:0] train_ghr, restore_ghr;
        logic [10:0] fop11;
        logic [1:0] x87_gate;
    } decode_metadata_t;

    // BAC stage-15 transaction (US5721855 Fig. 11a). The token selects the
    // existing decoder-0 context; decoder 1 increments it on acceptance so an
    // old response cannot update its replacement MAR. payload is
    // the signed relative displacement or the absolute immediate target.
    // kind: 0 nonbranch BTB false mark, 1 relative, 2 indirect, 3 absolute.
    typedef struct packed {
        logic [31:0] pc, payload, prediction_target;
        logic [4:0] length;
        logic [1:0] kind, token;
        logic lane2;
        logic conditional, serial, wide, operand32, near_call, near_ret;
        logic prediction_enabled, prediction_hit, prediction_taken, rsb_spec_applied;
        logic fast_spec_valid, fast_early_take, fast_cond;
    } bac_request_t;

    typedef struct packed {
        logic [31:0] pc, target, relative_ip, prediction_target;
        logic prediction_taken;
        logic [4:0] rsb_used;
        logic [1:0] token;
        logic lane2;
    } bac_result_t;

    typedef struct packed {
        logic present, overlength;
        logic operand32, address32, locked;
        logic [1:0] rep;
        logic segment_valid;
        logic [2:0] segment;
        logic [3:0] opcode_offset;
    } prefixes_t;

    // US5630083 Fig. 6: one decoded candidate per retained byte, shared by
    // both ID lanes. This authored nine-bit encoding is not the patent's
    // unspecified 13-bit vector layout.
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
            8'h26: begin
                result.segment_valid = 1;
                result.segment = 0;
            end
            8'h2e: begin
                result.segment_valid = 1;
                result.segment = 1;
            end
            8'h36: begin
                result.segment_valid = 1;
                result.segment = 2;
            end
            8'h3e: begin
                result.segment_valid = 1;
                result.segment = 3;
            end
            8'h64: begin
                result.segment_valid = 1;
                result.segment = 4;
            end
            8'h65: begin
                result.segment_valid = 1;
                result.segment = 5;
            end
            8'h66: result.operand32 = 1;
            8'h67: result.address32 = 1;
            8'hf0: result.locked = 1;
            8'hf2: result.rep = 1;
            8'hf3: result.rep = 2;
            default: ;
        endcase
        return result;
    endfunction

    // US5630083 Fig. 8 / US5559974 Fig. 5: stored byte marks steer the
    // instruction before ID field extraction. This combinational format
    // record supplies classification/aliases; it is not a per-uop payload.
    typedef struct packed {
        prefixes_t prefixes;
        logic [7:0] opcode;
        logic escaped, has_modrm, has_sib;
        logic [4:0] opcode_end, immediate_offset;
        logic [2:0] displacement_bytes;
    } instruction_format_t;

    // US5630083 Fig. 8: byte marks live beside code before the rotator.
    // The two diagnostic bits are authored: preserve unknown/overlength
    // rejection without making speculative predecode deliver a CPU fault.
    typedef struct packed {
        logic start;
        logic opcode;
        logic last;
        logic unknown;
        logic overlength;
    } instruction_byte_mark_t;

    // 7-bit mode-independent per-byte ILD predecode (computed once on L1I fill
    // and stored in L1I BRAM alongside the 16-byte line, eliminating 16x 256-entry
    // 1-byte and 0F opcode tables from Stage-13H ild_predecode).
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
        // Primary 1-byte opcode / prefix / 0F classification.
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

        // 0F escape second-byte classification.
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

    // One stage-12 BTB block lookup accompanies fetched bytes through IFBR.
    // The ways are resolved inside the BTB: one earliest taken prediction and
    // byte marks for all matching branches, including not-taken hits. ID can
    // validate marks without carrying four targets (US5574871 Figs. 6–8).
    typedef struct packed {
        logic valid, taken, rsb_spec_applied;
        logic [3:0] end_offset;
        logic [31:0] target;
        logic [10:0] train_ghr, restore_ghr;
    } btb_prediction_t;

    typedef struct packed {
        logic valid, rsb_spec_applied;
        logic [31:0] linear_base;
        logic [3:0] lookup_offset;
        logic [15:0] hit_marks;
        logic taken;
        logic [3:0] end_offset;
        logic [1:0] kind;
        logic [31:0] target;
        logic [10:0] ghr;
    } btb_block_t;

    // A block result remains usable as the sequential cursor advances. Once
    // it passes a predicted-taken branch, another lookup must select the next
    // branch in the block (or confirm there is none).
    function automatic logic btb_result_covers(input btb_block_t result,
                                                input logic [31:0] linear_pc);
        return result.valid &&
            result.linear_base == {linear_pc[31:4], 4'b0} &&
            result.lookup_offset <= linear_pc[3:0] &&
            (!result.taken || result.end_offset >= linear_pc[3:0]);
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

    // Combinational ID steering view, not a stored per-uop record.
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

    // Both decode lanes refer to the same retained 16-byte ID window.
    // These are combinational annotations, not copies of instruction bytes.
    typedef struct packed {
        logic [4:0] offset, length;
        logic [3:0] opcode_position;
        logic valid; // Steering offers a complete instruction or explicit diagnostic.
        decode_diagnostic_t diagnostic;
        prefixes_t prefixes;
        btb_prediction_t prediction;
        logic fast_hints_valid;
        logic fast_escaped;
        logic fast_has_modrm;
    } decode_lane_t;

    // Pure two-byte opcode ModR/M presence predicate (`opc16 = {b1, b0}` starting at first opcode byte).
    function automatic logic raw_opc_has_modrm(input logic [15:0] opc16);
        logic       esc;
        logic [7:0] op;
        esc = (opc16[7:0] == 8'h0f);
        op  = esc ? opc16[15:8] : opc16[7:0];
        if (esc) begin
            return (op inside {8'h00, 8'h01, 8'h02, 8'h03,
                8'h20, 8'h21, 8'h22, 8'h23, 8'h24, 8'h26,
                8'ha3, 8'ha4, 8'ha5, 8'hab, 8'hac, 8'had, 8'haf,
                8'hb0, 8'hb1, 8'hb2, 8'hb3, 8'hb4, 8'hb5, 8'hb6, 8'hb7,
                8'hba, 8'hbb, 8'hbc, 8'hbd, 8'hbe, 8'hbf, 8'hc0, 8'hc1, 8'hc7}) ||
                (op[7:4] inside {4'h4, 4'h9});
        end else begin
            return (op < 8'h40 && !op[2]) ||
                op[7:4] == 4'h8 || op[7:3] == 5'b11011 ||
                (op inside {8'h62, 8'h63, 8'h69, 8'h6b, 8'hc0, 8'hc1,
                    8'hc4, 8'hc5, 8'hc6, 8'hc7, 8'hd0, 8'hd1, 8'hd2, 8'hd3,
                    8'hf6, 8'hf7, 8'hfe, 8'hff});
        end
    endfunction

    typedef struct packed {
        logic [127:0] bytes;
        logic [31:0] pc;
        logic [4:0] count;
        logic [15:0] page_fault;
        logic [15:0][3:0] pf_error;
        prefix_byte_vector_t [15:0] prefix_vectors;
        decode_lane_t [2:0] lanes;
    } decode_window_t;

    // Prefix facts precede XLAT lookup (US5559974 Fig. 6). Repeated 66/67
    // overrides do not toggle the default size; the last segment/REP wins.
    // This bounded combinational scan is authored, not P6's prefix circuit.
    function automatic prefixes_t scan_prefixes(input logic [119:0] bytes_in,
                                               input logic [4:0] available);
        prefixes_t result;
        logic leading, is_prefix;
        logic [7:0] byte_value;
        result = '0;
        leading = 1;
        for (int index = 0; index < 15; index++) begin
            byte_value = bytes_in[index*8 +: 8];
            is_prefix = byte_value inside {8'h26, 8'h2e, 8'h36, 8'h3e, 8'h64, 8'h65,
                8'h66, 8'h67, 8'hf0, 8'hf2, 8'hf3};
            if (leading && 5'(index) < available) begin
                if (!is_prefix) begin
                    result.present = 1;
                    result.opcode_offset = 4'(index);
                end else begin
                    case (byte_value)
                        8'h66: result.operand32 = 1;
                        8'h67: result.address32 = 1;
                        8'hf0: result.locked = 1;
                        8'hf2: result.rep = 1;
                        8'hf3: result.rep = 2;
                        default: begin
                            result.segment_valid = 1;
                            case (byte_value)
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

    // Instruction lengths are bounded to 15 bytes (the input accommodates 31).
    // Only the last 32-byte block can cross the real-mode code limit. Keep the
    // length-dependent sum six bits wide, outside the 32-bit IP/target datapath.
    function automatic logic real_code_extent(
        input logic [31:0] offset,
        input logic [4:0] byte_count
    );
        logic [5:0] block_end;
        block_end = {1'b0, offset[4:0]} + {1'b0, byte_count};
        return byte_count != 0 && offset[31:16] == 0 &&
            (offset[15:5] != 11'h7ff || block_end <= 6'd32);
    endfunction

    // General IA-32 code-segment limit check: last instruction byte must neither
    // exceed CS.limit nor wrap 32-bit EIP past FFFFFFFFh.
    function automatic logic code_extent_ok(
        input logic [31:0] offset,
        input logic [4:0]  byte_count,
        input logic [31:0] cs_limit
    );
        logic [32:0] last_byte;
        last_byte = {1'b0, offset} + {28'd0, byte_count} - 33'd1;
        return byte_count != 5'd0 && last_byte <= {1'b0, cs_limit};
    endfunction

    function automatic macro_info_t decode_macro_header(input decode_metadata_t metadata);
        macro_info_t header;
        header = '0;
        header.pc = metadata.pc;
        header.count = metadata.count;
        header.length = metadata.length;
        header.stores = metadata.stores;
        header.loads = metadata.loads;
        header.serial = metadata.serial;
        header.fault_prefix = metadata.fault_prefix;
        header.streaming = metadata.dynamic;
        header.buffered_stores = metadata.buffered_stores;
        header.rep_compare = metadata.rep_compare;
        header.string_bytes = metadata.string_bytes;
        header.string_source = metadata.string_source;
        header.addr32 = metadata.addr32;
        header.md = metadata.md;
        header.flags_state = metadata.flags_state;
        header.branch = metadata.branch;
        header.conditional = metadata.conditional;
        header.branch_type = metadata.branch_type;
        header.rsb_used = metadata.rsb_used;
        header.train_ghr = metadata.train_ghr;
        header.restore_ghr = metadata.restore_ghr;
        header.direct_target = metadata.target;
        header.predicted_taken = metadata.prediction_taken;
        header.predicted_target = metadata.prediction_target;
        header.fop11 = metadata.fop11;
        header.x87_gate = metadata.x87_gate;
        return header;
    endfunction

    // -------------------------------------------------------------------------
    // Stage-16L precomputed RAT & fRAT sidebands (eliminates Stage-21H SIMM/ctrl
    // LUTRAM + row_writer_q mux + 150-line FP opcode decode from RAT critical path).
    // -------------------------------------------------------------------------
    localparam logic [7:0] FP_IMM_POP_MARK   = 8'h11,
                           FP_IMM_PUSH       = 8'h12,
                           FP_IMM_MARK_DST   = 8'h14,
                           FP_IMM_PUSH_FBLD  = 8'h1a,
                           FP_IMM_CHK_ST0    = 8'h24,
                           FP_IMM_INC_TOP    = 8'h31,
                           FP_IMM_DEC_TOP    = 8'h32,
                           FP_IMM_CHK_ST7    = 8'h3c,
                           FP_IMM_POP_SRC1   = 8'h79,
                           FP_IMM_FSTP       = 8'h91,
                           FP_IMM_FREE_POP   = 8'hb1,
                           FP_IMM_FREE_SLOT  = 8'hb4,
                           FP_IMM_POP_SRC2   = 8'hb9,
                           FP_IMM_SYNC_0F4   = 8'hf4;

    localparam logic [7:0] FP_U2_CMP_EF      = 8'h0f,
                           FP_U2_CLEAR_C1    = 8'h49,
                           FP_U2_CMP_X87     = 8'h4d,
                           FP_U2_PUB_PE      = 8'h50,
                           FP_U2_PUB_PE_C1   = 8'h59,
                           FP_U2_CMP_EF_POP  = 8'h8f,
                           FP_U2_FSTA_POP    = 8'hb1,
                           FP_U2_CLEAR_C1_P  = 8'hc9,
                           FP_U2_CMP_X87_P   = 8'hcd,
                           FP_U2_PUB_PE_C1_P = 8'hd9;

    localparam logic [1:0] FP_FCC_WR_NONE    = 2'd0,
                           FP_FCC_WR_CLR_C1  = 2'd1,
                           FP_FCC_WR_C1_WB   = 2'd2,
                           FP_FCC_WR_ALL4_WB = 2'd3;

    typedef struct packed {
        flag_mask_t guaranteed_fmask;
        logic       z24_imm;
        logic       z16_imm;
        logic       z8_mid_imm;
        logic       z8_lo_imm;
        logic       merge_b_base;
        logic       merge_b_cs_dep;
    } rat_int_predec_t;

    typedef struct packed {
        fp_retire_op_t op;
        logic [1:0]    fcc_write;
        logic [3:0]    fcc_wr_mask;
        logic          env_reg;
        logic          env_mem;
        logic          a_stk;
        logic          b_stk;
        logic          d_stk;
        logic          slot_a_is_a;
        logic          slot_a_is_b;
        logic          slot_b_is_b;
        logic          chk_src_b;
        logic          chk_dst_occ;
        logic          chk_st0_empty;
        logic          chk_fxch;
        logic          pipe_arith_src;
        logic          pipe_pop_guard;
        logic          is_merge;
        logic          is_check_wait;
        logic          is_cmp_x87;
    } fp_rat_dec_t;

    typedef struct packed {
        rat_int_predec_t int_dec;
        fp_rat_dec_t     fp_dec;
    } rat_predec_t;

    function automatic rat_int_predec_t compute_rat_int_predec(input uop_t u);
        rat_int_predec_t r;
        extraction_t dl_p;
        logic gpr_partial_b0;
        logic imm_ok, a_is_zero, a_is_pay, b_is_zero, b_is_pay;
        logic imm_mov_zero, imm_mov_pay, imm_and_zero, imm_and_pay;
        logic imm_shr_hi24, imm_shr_hi16;
        logic imm_hi16_z, imm_mid8_z, imm_lo8_z, imm_hi24_z;
        dl_p           = written_lane(u);
        gpr_partial_b0 = (u.dest != 8'(NONE)) && (u.dest < 8'd8) && (dl_p.size < 2'd2) &&
                         u.b.imm && (u.b.selector == 8'(LITERAL_ZERO));
        imm_ok       = !u.immediate_rom;
        a_is_zero    = (u.a.selector == LITERAL_ZERO);
        a_is_pay     = (u.a.selector == LITERAL_PAYLOAD);
        b_is_zero    = (u.b.selector == LITERAL_ZERO);
        b_is_pay     = (u.b.selector == LITERAL_PAYLOAD);
        imm_hi16_z   = (u.immediate[31:16] == 16'd0);
        imm_mid8_z   = (u.immediate[15:8]  == 8'd0);
        imm_lo8_z    = (u.immediate[7:0]   == 8'd0);
        imm_hi24_z   = imm_hi16_z && imm_mid8_z;
        imm_mov_zero = (u.kind == U_MOV) && (u.op == 5'd0) && u.a.imm && imm_ok && a_is_zero;
        imm_mov_pay  = (u.kind == U_MOV) && (u.op == 5'd0) && u.a.imm && imm_ok && a_is_pay;
        imm_and_zero = (u.kind == U_ALU) && (u.op == ALU_AND) && u.b.imm && imm_ok && b_is_zero;
        imm_and_pay  = (u.kind == U_ALU) && (u.op == ALU_AND) && u.b.imm && imm_ok && b_is_pay;
        imm_shr_hi24 = (u.kind == U_SHIFT) && (u.op == 5'd5) && u.b.imm && imm_ok &&
                       b_is_pay && (u.immediate[4:3] == 2'b11);
        imm_shr_hi16 = (u.kind == U_SHIFT) && (u.op == 5'd5) && u.b.imm && imm_ok &&
                       b_is_pay && u.immediate[4];
        r.guaranteed_fmask = guaranteed_flags(u);
        r.z24_imm          = imm_mov_zero || imm_and_zero || imm_shr_hi24 ||
                             ((imm_mov_pay || imm_and_pay) && imm_hi24_z);
        r.z16_imm          = imm_mov_zero || imm_and_zero || imm_shr_hi16 ||
                             ((imm_mov_pay || imm_and_pay) && imm_hi16_z);
        r.z8_mid_imm       = imm_mov_zero || imm_and_zero ||
                             (imm_mov_pay && imm_mid8_z) || (imm_and_pay && imm_hi24_z);
        r.z8_lo_imm        = imm_mov_zero || (imm_mov_pay && imm_lo8_z);
        r.merge_b_base     = gpr_partial_b0 &&
            ((u.kind == U_MOV && u.op == 5'd0) ||
             (u.kind == U_SET) ||
             (u.kind == U_SEXT) ||
             (u.kind == U_LD && (dl_p.size == 2'd0) &&
              (u.op inside {LD_READ, LD_RMW, LD_RAM_ONLY}) && !u.address_counted));
        r.merge_b_cs_dep   = gpr_partial_b0 && (u.kind == U_LD) && (dl_p.size == 2'd1) &&
            (u.op inside {LD_READ, LD_RMW, LD_RAM_ONLY}) && !u.address_counted;
        return r;
    endfunction

    function automatic fp_rat_dec_t decode_fp_rat_uop(input uop_t u);
        fp_rat_dec_t d;
        logic [7:0] fp_imm8, fp_u2;
        logic [3:0] fcc_m;
        fp_imm8 = u.immediate[7:0];
        fp_u2   = u.immediate[15:8];
        fcc_m   = 4'd0;
        d       = '0;
        d.a_stk = !u.a.imm && is_fp_stack_reg(u.a.selector);
        d.b_stk = !u.b.imm && is_fp_stack_reg(u.b.selector);
        d.d_stk = is_fp_stack_reg(u.dest);

        if (u.kind == U_FP) begin
            d.fcc_write = (fp_u2 == FP_U2_CLEAR_C1 || fp_u2 == FP_U2_CLEAR_C1_P) ? FP_FCC_WR_CLR_C1 : FP_FCC_WR_NONE;
            d.env_reg   = (u.op != FP_OP_FSW_AND) && u.immediate[16];
            d.env_mem   = (u.op != FP_OP_FSW_AND) && u.immediate[17];
            if (d.fcc_write != FP_FCC_WR_NONE) d.fcc_wr_mask = 4'b0010;
            case (u.op)
                FP_OP_MOV: begin
                    case (fp_imm8)
                        FP_IMM_PUSH, FP_IMM_PUSH_FBLD: begin
                            d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_MARK_DST: begin
                            d.op = FP_RET_MARK_DST; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_POP_MARK: begin
                            d.op = FP_RET_POP_MARK; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_FSTP: begin
                            d.op = FP_RET_FSTP; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_FREE_POP:  d.op = FP_RET_FREE_POP;
                        FP_IMM_FREE_SLOT: begin d.op = FP_RET_FREE_SLOT; d.slot_a_is_b = 1'b1; end
                        FP_IMM_INC_TOP:   d.op = FP_RET_INC_TOP;
                        FP_IMM_DEC_TOP:   d.op = FP_RET_DEC_TOP;
                        FP_IMM_CHK_ST0:   d.chk_st0_empty = 1'b1;
                        FP_IMM_CHK_ST7:   d.chk_dst_occ = d.d_stk;
                        default: ;
                    endcase
                end
                FP_OP_FXCH: begin
                    if (fp_imm8 == FP_IMM_SYNC_0F4) begin
                        d.op = FP_RET_SYNC_0F4;
                    end else begin
                        d.op = FP_RET_FXCH;
                        d.slot_b_is_b = 1'b1;
                        d.chk_fxch = d.env_reg;
                    end
                end
                FP_OP_CHECK:     d.is_check_wait = (u.immediate[1:0] != 2'd0);
                FP_OP_MERGE:     d.is_merge = 1'b1;
                FP_OP_FCC_CLEAR: begin
                    fcc_m         = (u.mask[3:0] == 4'd0 && !u.mask[5]) ? 4'b1111 : u.mask[3:0];
                    d.env_reg     = u.mask[4];
                    d.op          = FP_RET_FCC_CLEAR;
                    d.fcc_write   = (fcc_m == 4'b1111) ? FP_FCC_WR_ALL4_WB :
                                    (fcc_m != 4'd0 ? FP_FCC_WR_C1_WB : FP_FCC_WR_NONE);
                    d.fcc_wr_mask = fcc_m;
                end
                FP_OP_FSW_AND: begin
                    d.op = FP_RET_FSW_AND; d.fcc_write = FP_FCC_WR_C1_WB; d.fcc_wr_mask = 4'b0010;
                end
                FP_OP_FSW_WRITE: begin
                    d.op = FP_RET_FSW_WRITE; d.fcc_write = FP_FCC_WR_ALL4_WB; d.fcc_wr_mask = 4'b1111;
                end
                FP_OP_FIP_WRITE: d.op = FP_RET_FIP_WRITE;
                FP_OP_TOP_RESET: d.op = FP_RET_TOP_RESET;
                FP_OP_EXAMINE: begin
                    if (u.immediate[18] || u.immediate[19]) begin
                        d.fcc_write = FP_FCC_WR_ALL4_WB; d.fcc_wr_mask = 4'b1111;
                    end
                end
                FP_OP_MERGE_SE: begin
                    if (fp_imm8 == FP_IMM_PUSH && d.d_stk) begin
                        d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1;
                    end
                end
                FP_OP_INSERT_SUB: begin
                    if (fp_imm8 == FP_IMM_DEC_TOP && fp_u2[7]) d.op = FP_RET_DEC_TOP;
                    else if (d.d_stk)                          d.op = FP_RET_MARK_DST;
                end
                default: begin
                    if (d.d_stk) d.op = FP_RET_MARK_DST;
                end
            endcase
        end else if (u.kind == U_FP_PIPE) begin
            d.env_reg        = u.immediate[16];
            d.env_mem        = u.immediate[17];
            d.pipe_arith_src = (u.op inside {FP_PIPE_ADD, FP_PIPE_SUB, FP_PIPE_MUL, FP_PIPE_DIV,
                                             FP_PIPE_SQRT, FP_PIPE_CMP_X87, FP_PIPE_CMP_EF});
            d.is_cmp_x87     = (u.op == FP_PIPE_CMP_X87);
            if (u.op == FP_PIPE_CMP_X87 && (fp_u2 inside {FP_U2_CMP_X87, FP_U2_CMP_X87_P})) begin
                d.fcc_write = FP_FCC_WR_ALL4_WB; d.fcc_wr_mask = 4'b1111;
            end else if (fp_u2 inside {FP_U2_CLEAR_C1, FP_U2_PUB_PE_C1, FP_U2_CLEAR_C1_P, FP_U2_PUB_PE_C1_P,
                                       FP_U2_PUB_PE, FP_U2_CMP_EF_POP, FP_U2_CMP_EF}) begin
                d.fcc_write = FP_FCC_WR_C1_WB; d.fcc_wr_mask = 4'b0010;
            end
            if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_PUSH && d.d_stk) begin
                d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1;
            end else if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_DEC_TOP && d.d_stk) begin
                d.op = FP_RET_DEC_TOP;
            end else if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_POP_SRC1 && fp_u2[7]) begin
                d.op = d.d_stk ? FP_RET_FSTP : FP_RET_FREE_POP;
                d.slot_a_is_a = 1'b1;
                d.pipe_pop_guard = 1'b1;
            end else if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_POP_SRC2 && fp_u2[7]) begin
                d.op = FP_RET_FSTP;
                d.slot_a_is_b = 1'b1;
                d.pipe_pop_guard = 1'b1;
            end else if (d.d_stk) begin
                d.op = FP_RET_MARK_DST;
                d.pipe_pop_guard = 1'b1;
            end
        end else if (u.kind == U_LD && (u.op inside {LD_FP_REAL32, LD_FP_REAL64, LD_FP_MANT64, LD_FP_SEXPT16, LD_FP_SINT16, LD_FP_RAW32, LD_FP_RAW64})) begin
            d.env_mem = u.high8;
            if (u.op inside {LD_FP_REAL32, LD_FP_REAL64}) begin
                d.fcc_write   = d.d_stk ? FP_FCC_WR_CLR_C1 : FP_FCC_WR_C1_WB;
                d.fcc_wr_mask = 4'b0010;
                if (d.d_stk) begin
                    d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1;
                end
            end else if (u.op == LD_FP_SEXPT16 && u.mask[0]) begin
                d.fcc_write = FP_FCC_WR_CLR_C1; d.fcc_wr_mask = 4'b0010;
            end
        end else if (u.kind == U_STA && (u.high8 || u.mask[4])) begin
            d.env_mem = u.high8;
            if (u.mask[4]) d.op = FP_RET_INC_TOP;
        end else if (u.kind == U_CHECK_ADDR && u.op == CHECK_SET_FP_DP) begin
            d.env_reg = 1'b1; d.env_mem = 1'b1;
        end else if (u.kind == U_STD && u.op[4]) begin
            if (u.high8) begin
                d.fcc_write = FP_FCC_WR_C1_WB; d.fcc_wr_mask = 4'b0010;
            end else if (fp_u2 inside {FP_U2_CLEAR_C1, FP_U2_CLEAR_C1_P}) begin
                d.fcc_write = FP_FCC_WR_CLR_C1; d.fcc_wr_mask = 4'b0010;
            end
            if ((fp_imm8 == FP_IMM_FREE_POP || fp_imm8 == FP_IMM_POP_SRC1) && fp_u2[7])
                d.op = FP_RET_FREE_POP;
            else if (fp_imm8 == FP_IMM_FREE_SLOT && fp_u2[7])
                d.op = FP_RET_FREE_SLOT;
        end else if (u.kind == U_SELECT && d.d_stk) begin
            d.env_reg = 1'b1;
        end
        return d;
    endfunction
endpackage
