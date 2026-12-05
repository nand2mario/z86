"""Pure-word-content static predecode for z86 72-bit Cuops (derived from issue_pkg.sv).

Strictly a deterministic function of the 72-bit Cuop word alone — never takes
uIP, ROM address, entry row, form name, or runtime MAR/UAR aliases. Relocating
any 72-bit Cuop word to another address produces the exact same 72-bit
cuop_predecode_t record.

Consumed by alias_mux (PREDECODE_OPERATION=1) to replace three combinational
copies of the 168-opcode family decoder (~5-6k LUTs) with synchronous BRAM
reads in cuop_tables and simple_decoder. Verified bit-exact against
issue_pkg.sv in simulation and tb_cuop_predecode.
"""
from . import isa

ACTION_GOTO = 2
ACTION_BRANCH = 3
ACTION_LOOP = 7

# kind_t values (rtl/z86_pkg.sv)
U_MOV = 0
U_ALU = 1
U_EA = 3
U_LD = 4
U_STD = 5
U_STA = 6
U_BR = 7
U_MUL = 8
U_DIV = 9
U_SHIFT = 11
U_SEXT = 12
U_SEG = 13
U_FLAGS = 14
U_IO = 15
U_STOP = 16
U_BAD = 17
U_FLAG_MERGE = 18
U_SET = 19
U_FLAG_BYTE = 20
U_BIT = 21
U_SELECT = 22
U_CHECK_ADDR = 23
U_FP = 24
U_DOUBLE_SHIFT = 25
U_FP_PIPE = 26
U_SYSTEM = 28
U_MICROBRANCH = 29

# Subcodes (rtl/z86_pkg.sv)
LD_READ, LD_RMW, LD_SX8, LD_SX16, MEM_ATOMIC = 0, 1, 3, 4, 7
LD_FP_REAL32, LD_FP_REAL64, LD_FP_MANT64, LD_FP_SEXPT16, LD_FP_SINT16 = 8, 9, 10, 11, 12
LD_FP_RAW32, LD_FP_RAW64 = 13, 14
MUL_PACKET, DIV_PACKET = 16, 16
MOV_PASS, MOV_BSWAP, MOV_EXTRACT_HI32, MOV_EXTRACT_HI16 = 0, 1, 2, 3
MOV_CONCAT, MOV_WUINSERT_FLAGS, MOV_FLAG_EXTRACT, MOV_MOVEMERGEFLGS = 4, 5, 6, 7
MOV_TRANSPORTUIP, MOV_FLAG_EXTRACT_PREWRITE, MOV_CONTROL_REG37 = 8, 9, 10
MOV_EVENT_RETURN_IP, MOV_FPEXTRACT_FLAGS = 11, 12
EA_OFFSET, EA_STRIDE, EA_REG37_FINAL = 16, 17, 18
CHECK_READ_PROBE, CHECK_CS_OFFSET, CHECK_WRITE_PROBE = 0, 1, 2
CHECK_WB_PROBE, CHECK_LEA_LINEAR, CHECK_SET_FP_DP = 0x11, 0x14, 0x15
IO_READ, IO_WRITE_PAIRED, IO_READ_PAIRED = 0, 2, 3
FLAG_BYTE_XOR_CF, FLAG_BYTE_SET = 0, 1
BR_ALWAYS, BR_ABSOLUTE = 16, 17
FLAGS_MOV_SYS, FLAGS_OR_SYS, FLAGS_AND_SYS = 14, 15, 16
FLAGS_BTS_SYS, FLAGS_BTR_SYS, FLAGS_CMOV_SYS = 17, 18, 19
SEG_WRITE_SELECTOR, SEG_BUILD, SEG_MOVE = 19, 20, 21
SEG_READ_FIELD, SEG_SYNC_CS_BASE, SEG_SYNC_SASZ = 23, 24, 25
SYSTEM_READ_CREG, SYSTEM_MS_COUNT, SYSTEM_MS_LOCAL = 3, 10, 11
SYSTEM_WRITE_CREG, SYSTEM_SET_NEXT_IP, SYSTEM_FE_SYNC = 12, 13, 14
SYSTEM_LOADMAR, SYSTEM_LOADUAR, SYSTEM_SIGEVENT = 15, 16, 17
SYSTEM_COMMAND_CREG, SYSTEM_CHECK_INST_BP = 18, 19
ALU_SUB_NZ = 9
ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS = 0x1F, 0x0E, 0x16, 0x17
BIT_TEST, BIT_SCAN_FORWARD, BIT_SCAN_REVERSE = 0x04, 0x14, 0x15
SEXT_BYTE, SEXT_WORD = 0, 2
FP_OP_MOV, FP_OP_MERGE, FP_OP_FXCH, FP_OP_XORS, FP_OP_CHECK = 0, 1, 2, 3, 4
FP_OP_FSW_AND, FP_OP_FSW_WRITE, FP_OP_FCC_CLEAR, FP_OP_FIP_WRITE = 5, 6, 7, 8
FP_OP_SET_DP, FP_OP_EXTRACT_DTYPE, FP_OP_INSERT_DTYPE = 9, 10, 11
FP_OP_EXTRACT_EXP17, FP_OP_EXTRACT_SIGN, FP_OP_TOP_RESET = 12, 13, 14
FP_OP_CALCTW, FP_OP_ANDNOT, FP_OP_ORDATATYPE, FP_OP_LOOKUP = 15, 16, 17, 18
FP_OP_EXTRACT_SUB, FP_OP_CENTER, FP_OP_MERGE_SE, FP_OP_INSERT_SUB = 19, 20, 21, 22
FP_OP_MANT_ADDSUB, FP_OP_PREP_SINT, FP_OP_EXAMINE, FP_OP_CHK_SPEC = 23, 24, 25, 26
FP_PIPE_READROM, FP_PIPE_ADD, FP_PIPE_SUB, FP_PIPE_NORM = 0, 1, 2, 3
FP_PIPE_MUL, FP_PIPE_DIV, FP_PIPE_SQRT, FP_PIPE_REM = 4, 5, 6, 7
FP_PIPE_CMP_X87, FP_PIPE_CMP_EF = 8, 9
FP_PIPE_NORM_SIGEXP, FP_PIPE_SHIFT_EXP, FP_PIPE_MUL_PART = 10, 11, 12
FP_PIPE_NORM_SINT, FP_PIPE_CVT_FIX, FP_PIPE_ADD_FIX = 13, 14, 15
FP_STD_REAL32, FP_STD_REAL64, FP_STD_REAL32_RAW, FP_STD_REAL64_RAW = 0, 1, 2, 3
FP_STD_DSZ, FP_STD_SEXPT16, FP_STD_MANT64 = 4, 5, 6

# LSeg / OA / IA / LR constants
LSEG_GDTR, LSEG_LDTR, LSEG_ES, LSEG_CS, LSEG_SS, LSEG_IDTR = 6, 7, 8, 9, 10, 14
OA_SCALE, OA_OP, OA_DSZ, OA_ASZ = 1, 2, 4, 8
IA_ZERO, IA_FIELD, IA_ADDRESS, IA_ZERO_OFFSET = 0x00, 0x04, 0x05, 0x06
IA_INST_S1, IA_CROM_S2, IA_LITERAL_S1, IA_OP_BYTES_S1 = 0x09, 0x0C, 0x0E, 0x0F
IA_MS_LOOP, IA_INST_S2, IA_CROM_S1, IA_LITERAL_S2 = 0x10, 0x11, 0x14, 0x16
IA_INST2_S2, IA_STRING_SLOT, IA_STRING_CONTEXT = 0x17, 0x1C, 0x1D
LR_CONST, LR_SINK, LR_FSW, LR_SFLAGS, LR_FCC, LR_AFLAGS, LR_FP_IP_STATE = 0x00, 0x01, 0x1E, 0x1F, 0x24, 0x25, 0x26
LR_27, LR_37, LR_MEM = 0x27, 0x37, 0xD0
CREG_FP_OPCODE_1CA, CREG_FP_DP_CMD_1CB, CREG_1CE = 0x1CA, 0x1CB, 0x1CE

# Predecode enum encodings (must match cuop_predecode_t in issue_pkg.sv)
SZ_FIXED0, SZ_FIXED1, SZ_FIXED2, SZ_FIXED3 = 0, 1, 2, 3
SZ_MACRO_OPSZ, SZ_MACRO_ASZ, SZ_MACRO_SASZ = 4, 5, 6

ESZ_OPSIZE, ESZ_FIXED0, ESZ_FIXED1, ESZ_FIXED2, ESZ_FIXED3, ESZ_CC1_ASZ = 0, 1, 2, 3, 4, 5

OPA_S1, OPA_S2, OPA_IMM0, OPA_IMM_NZ, OPA_IMM1, OPA_CS_BASE, OPA_REL = 0, 1, 2, 3, 4, 5, 6
OPB_S2, OPB_S1, OPB_IMM0, OPB_IMM_NZ, OPB_IMM1, OPB_REG37, OPB_REL = 0, 1, 2, 3, 4, 5, 6

IMM_NONE = 0
IMM_S1_RAW_SEXT = 1
IMM_S2_RAW_SEXT = 2
IMM_DISP_RAW_SEXT = 3
IMM_DISP_ALIAS = 4
IMM_S1_CROM = 5
IMM_S2_CROM = 6
IMM_S1_ALIAS_IMM = 7
IMM_S2_ALIAS_IMM = 8
IMM_S1_ALIAS_IMM2 = 9
IMM_S2_ALIAS_IMM2 = 10
IMM_S1_OP_BYTES = 11
IMM_S2_OP_BYTES = 12
IMM_S2_NEXT_IP = 13
IMM_S2_REL_IP = 14
IMM_DISP_STRING_SLOT = 15
IMM_DISP_STRING_CTX = 16
IMM_OP_RAW_ZEXT = 17
IMM_OP_IA_IMM = 18
IMM_OP_UIP_TARGET = 19
IMM_OP_CS_BASE = 20
IMM_OP_CONST1 = 21
IMM_DISP_SEG = 22
IMM_S1_CS_BASE = 23
IMM_DISP_FP_CTRL = 24
IMM_DISP_FP_CTRL_ENV = 25
IMM_DISP_FP_CHECK = 26
IMM_DISP_FP_PIPE = 27

U2_FLAGS = {
    0x09: 0x01, 0x0A: 0x1F, 0x0E: 0x1F, 0x0B: 0x36,
    0x0C: 0x0D, 0x0D: 0x0D, 0x1C: 0x0D,
    0x0F: 0x3F, 0x1E: 0x3F, 0x1F: 0x3F,
    0x12: 0x28, 0x13: 0x28, 0x16: 0x28, 0x17: 0x28,
    0x18: 0x08, 0x19: 0x21, 0x1A: 0x3B, 0x1B: 0x3E, 0x1D: 0x2D,
}

COND_FLAGS = (0x20, 0x01, 0x08, 0x09, 0x10, 0x02, 0x30, 0x38)


def _pack(fields):
    """Pack cuop_predecode_t bit-for-bit identically to issue_pkg.sv."""
    v = 0
    layout = (
        ('reserved', 4), ('valid', 1), ('fields_ok', 1), ('kind', 5), ('op', 5),
        ('mask', 6), ('required_flags', 6),
        ('flags_local', 1), ('flags_read', 1), ('addr_enabled', 1),
        ('addr_counted', 1), ('alloc_line', 1), ('cache_maint', 1),
        ('high8_force', 1), ('high8_clear', 1), ('seg_enable', 1),
        ('seg_cmov_sys', 1), ('oa_cond', 1), ('is_movsx', 1),
        ('is_ld_read', 1), ('is_ld_sx', 1), ('is_rdseg_u1', 1),
        ('is_mem_op', 1), ('is_io_op_a', 1), ('is_m_br_rel', 1),
        ('size_mode', 3), ('exp_size_ov', 3),
        ('op_a_mode', 3), ('op_b_mode', 3), ('imm_mode', 5),
        ('s1_pkt64', 1), ('s2_pkt64', 1), ('s2_target_uip', 1),
        ('seq_action', 3), ('loop_cmd', 2), ('uar_load', 1),
    )
    assert sum(w for _, w in layout) == 72
    for name, width in layout:
        val = int(fields.get(name, 0))
        assert 0 <= val < (1 << width), f'{name}={val} overflows {width}b'
        v = (v << width) | val
    return v


def predecode_cuop_word(word: int) -> int:
    """Return the 72-bit cuop_predecode_t record for a single 72-bit Cuop word."""
    if word == 0:
        return 0
    raw = isa.unpack_cuop(word)
    opcode = raw.opcode
    oa = raw.oa
    u1 = raw.u1
    u2 = raw.u2
    seg = raw.seg
    ia = raw.ia
    imm = raw.imm
    src1 = raw.src1
    src2 = raw.src2
    dest = raw.dst

    # Dynamic ALU/BIT (400h/OA_OP|OA_DSZ) and FPALU.MGRP0 (660h/OA_OP)
    # run their tiny runtime paths in alias_mux (valid=0).
    if (opcode == 0x400 and oa == (OA_OP | OA_DSZ)) or (opcode == 0x660 and oa == OA_OP):
        return 0

    oa_cond = 0
    eff_oa = oa
    if oa & OA_OP:
        if (opcode & 0xFF0) in (0x180, 0x240, 0x280, 0x310, 0x350, 0x380, 0x390):
            oa_cond = 1
            eff_oa = oa & ~OA_OP
        else:
            return 0  # invalid OA_OP; let runtime reject

    # OA_DSZ / op_size mode
    dsz_code = (opcode >> 7) & 7
    size_mode = SZ_FIXED2
    fixed_op_size = 2  # None when dynamic
    is_fp_arith400 = (0x400 <= opcode < 0x800) and ((opcode & 0xC7F) in (0x468, 0x469, 0x46C, 0x46E))
    if (opcode in (0x842, 0x843, 0x848, 0x849, 0xB42, 0xB43, 0xB49, 0xBC3, 0xBC9,
                   0x432, 0x433, 0x733, 0x7B3,
                   0x66A, 0x76A, 0x7EA, 0x7EB,
                   0x465, 0x565, 0x665, 0x765,
                   0x56D, 0x66D, 0x76D,
                   0x4E7, 0x567, 0x667, 0x767,
                   0x660, 0x6E0, 0x760, 0x7E0) or
            is_fp_arith400):
        size_mode, fixed_op_size = SZ_FIXED3, 3
    elif opcode in (0xAC2, 0xAC3, 0xAC8, 0xAC9, 0xA42, 0xA43, 0xA49, 0x6B2, 0x6B3, 0x633, 0xCCC):
        size_mode, fixed_op_size = SZ_FIXED2, 2
    elif opcode in (0x942, 0x943, 0x9C2, 0x9C3, 0x9C9, 0x533, 0x5B3):
        size_mode, fixed_op_size = SZ_FIXED1, 1
    elif opcode < 0x400:
        if eff_oa & OA_DSZ:
            size_mode = SZ_MACRO_OPSZ
            fixed_op_size = None
        elif opcode in (0x028, 0x030, 0x0A0, 0x0A1, 0x0A5, 0x0E3, 0x0E4,
                        0x121, 0x124,
                        0x220, 0x221, 0x223, 0x225, 0x226, 0x227,
                        0x228, 0x229, 0x22A, 0x22B, 0x22C, 0x22D, 0x22F,
                        0x262, 0x263, 0x264, 0x265, 0x266, 0x267, 0x26A, 0x26B):
            size_mode = SZ_FIXED3
            fixed_op_size = 3
    elif eff_oa & OA_DSZ:
        if dsz_code in (0, 4):
            size_mode = SZ_MACRO_OPSZ
            fixed_op_size = None
        elif dsz_code == 1:
            size_mode = SZ_MACRO_ASZ
            fixed_op_size = None
        elif dsz_code in (2, 6):
            size_mode = SZ_MACRO_SASZ
            fixed_op_size = None
        else:
            return 0
    else:
        if dsz_code in (0, 4):
            size_mode, fixed_op_size = SZ_FIXED2, 2
        elif dsz_code == 1:
            size_mode, fixed_op_size = SZ_FIXED0, 0
        elif dsz_code == 2:
            size_mode, fixed_op_size = SZ_FIXED1, 1
        elif dsz_code == 6:
            size_mode, fixed_op_size = SZ_FIXED3, 3
        else:
            return 0

    s1_pkt64 = int(((opcode & 0xC7F) in (0x464, 0x466, 0x430)) or
                   (opcode in (0x020, 0x024, 0x028, 0x029, 0x060, 0x061, 0x062, 0x063, 0x064, 0x065, 0x066,
                               0x0E3, 0x0E4, 0x120, 0x121, 0x122, 0x124, 0x160, 0x161, 0x162,
                               0x221, 0x226, 0x229, 0x22A, 0x22B, 0x22C, 0x22D,
                               0x262, 0x263, 0x264, 0x265, 0x266, 0x267, 0x26A, 0x26B,
                               0x465, 0x565, 0x665, 0x765, 0x4E7, 0x567, 0x667, 0x767)))
    s2_pkt64 = int(((opcode & 0xC7F) == 0x430) or
                   (opcode in (0x020, 0x024, 0x025, 0x028, 0x029, 0x060, 0x0A0, 0x0A1, 0x0A5, 0x0E0, 0x0E3, 0x0E4,
                               0x160, 0x161, 0x1C1, 0x1C6, 0x220, 0x221, 0x226, 0x227, 0x229, 0x22A, 0x22B, 0x22C, 0x22D,
                               0x262, 0x263, 0x264, 0x265, 0x266, 0x267, 0x26A, 0x26B,
                               0x432, 0x433, 0x533, 0x5B3, 0x633, 0x6B2, 0x6B3, 0x733, 0x7B3,
                               0x465, 0x565, 0x665, 0x765, 0x4E7, 0x567, 0x667, 0x767,
                               0x56D, 0x66D, 0x76D, 0x660, 0x6E0, 0x760, 0x7E0)))

    s1_const = src1 == LR_CONST
    s2_const = src2 == LR_CONST
    d_sink = dest == LR_SINK
    d_is_gpr = (not d_sink) and (
        (0x08 <= dest <= 0x0F) or (0x28 <= dest <= 0x2F) or (0x38 <= dest <= 0x3F) or
        (0x50 <= dest <= 0x77) or (dest >= 0x80)
    )
    s1_aflags = src1 == LR_AFLAGS
    s2_aflags = src2 == LR_AFLAGS
    d_aflags = dest == LR_AFLAGS
    s1_sflags = src1 == LR_SFLAGS
    s2_sflags = src2 == LR_SFLAGS
    d_sflags = dest == LR_SFLAGS
    s2_target_uip = int(
        (opcode in (0x010, 0x090, 0x093, 0x210, 0x250)) or
        ((opcode & 0xFF0) in (0x310, 0x350))
    )

    lit_special = (
        opcode in (0x000, 0x010, 0x020, 0x024, 0x02A, 0x030, 0x031, 0x032, 0x033, 0x034,
                   0x035, 0x036, 0x038, 0x03A, 0x03C, 0x040, 0x070, 0x090, 0x093, 0x0B0,
                   0x0E3, 0x121, 0x124, 0x130, 0x131, 0x134, 0x1C5, 0x1C6, 0x210, 0x220,
                   0x223, 0x225, 0x226, 0x227, 0x228, 0x22F, 0x250,
                   0x432, 0x433, 0x533, 0x5B3, 0x633, 0x6B2, 0x6B3, 0x733, 0x7B3,
                   0x465, 0x565, 0x665, 0x765, 0x4E7, 0x567, 0x667, 0x767,
                   0x66A, 0x76A, 0x7EA, 0x7EB, 0x660, 0x6E0, 0x760, 0x7E0) or
        (opcode == 0x600 and d_sink and ia == 0 and imm == 0x031 and u2 == 0x080) or
        ((opcode & 0xFF0) in (0x310, 0x350)) or is_fp_arith400
    )
    imm_mode = IMM_NONE
    lit_used_s1 = False
    lit_used_s2 = False
    if not lit_special:
        if ia == IA_ZERO:
            if imm != 0:
                return 0
        elif ia == IA_FIELD:
            imm_mode = IMM_DISP_RAW_SEXT
        elif ia == IA_ADDRESS:
            if imm != 8:
                return 0
            imm_mode = IMM_DISP_ALIAS
        elif ia == IA_ZERO_OFFSET:
            if imm != 0:
                return 0
            imm_mode = IMM_NONE
        elif ia == IA_INST_S1:
            lit_used_s1 = True
            if imm == 0x000:
                imm_mode = IMM_S1_ALIAS_IMM
            elif imm == 0x010:
                imm_mode = IMM_S1_OP_BYTES
            elif imm == 0x011:
                imm_mode = IMM_S1_CS_BASE
            else:
                return 0
        elif ia == IA_CROM_S2:
            lit_used_s2 = True
            imm_mode = IMM_S2_CROM
        elif ia == IA_LITERAL_S1:
            lit_used_s1 = True
            imm_mode = IMM_S1_RAW_SEXT
        elif ia == IA_OP_BYTES_S1:
            lit_used_s1 = True
            if imm == 0x008:
                imm_mode = IMM_S1_ALIAS_IMM2
            elif imm == 0x010:
                imm_mode = IMM_S1_OP_BYTES
            else:
                return 0
        elif ia == IA_INST_S2:
            lit_used_s2 = True
            if imm == 0x000:
                imm_mode = IMM_S2_ALIAS_IMM
            elif imm == 0x010:
                imm_mode = IMM_S2_OP_BYTES
            elif imm == 0x011:
                imm_mode = IMM_NONE
            elif imm == 0x012:
                imm_mode = IMM_S2_NEXT_IP
            else:
                return 0
        elif ia == IA_CROM_S1:
            lit_used_s1 = True
            imm_mode = IMM_S1_CROM
        elif ia == IA_LITERAL_S2:
            lit_used_s2 = True
            imm_mode = IMM_S2_RAW_SEXT
        elif ia == IA_INST2_S2:
            if imm != 8:
                return 0
            lit_used_s2 = True
            imm_mode = IMM_S2_REL_IP if (opcode & 0xFF0) in (0x280, 0x380) else IMM_S2_ALIAS_IMM2
        elif ia == IA_STRING_SLOT:
            if imm >= 8:
                return 0
            imm_mode = IMM_DISP_STRING_SLOT
        elif ia == IA_STRING_CONTEXT:
            if imm != 0x010:
                return 0
            imm_mode = IMM_DISP_STRING_CTX
        else:
            return 0

    f = dict(
        valid=1, fields_ok=1, kind=U_BAD, op=0, mask=0, required_flags=0,
        flags_local=0, flags_read=0, addr_enabled=0, addr_counted=0,
        alloc_line=0, cache_maint=0, high8_force=0, high8_clear=0,
        seg_enable=0, seg_cmov_sys=0, oa_cond=oa_cond, is_movsx=0,
        is_ld_read=0, is_ld_sx=0, is_rdseg_u1=0, is_mem_op=0,
        is_io_op_a=0, is_m_br_rel=0, size_mode=size_mode,
        exp_size_ov=ESZ_OPSIZE, op_a_mode=OPA_S1, op_b_mode=OPB_S2,
        imm_mode=imm_mode, s1_pkt64=s1_pkt64, s2_pkt64=s2_pkt64,
        s2_target_uip=s2_target_uip, seq_action=0, loop_cmd=0, uar_load=0,
    )

    if opcode >= 0x800:
        f['is_mem_op'] = 1
        f['op_a_mode'] = OPA_S2
        f['op_b_mode'] = OPB_S1
        f['addr_enabled'] = 1
        lo = opcode & 0xC0F
        if lo in (0x804, 0x805, 0x80C, 0x80D):
            f['kind'] = U_LD
            f['op'] = MEM_ATOMIC if (opcode & 1) else (LD_RMW if (opcode & 8) else LD_READ)
            f['seg_enable'] = 1
            if f['op'] == LD_READ:
                f['is_ld_read'] = 1
            if (ia == IA_FIELD and imm in (2, 4) and not u1 and
                    seg in (LSEG_GDTR, LSEG_LDTR, LSEG_IDTR) and s1_const):
                f['op_b_mode'] = OPB_REG37
        elif (opcode & 0xC7F) == 0xC48:
            f['kind'] = U_LD
            f['op'] = LD_READ
            f['addr_counted'] = 1
            f['seg_enable'] = 1
        elif lo == 0x806 or (opcode == 0x949 and d_is_gpr):
            f['kind'] = U_LD
            f['is_ld_sx'] = 1
            f['op'] = LD_SX8 if fixed_op_size == 0 else LD_SX16
            f['seg_enable'] = 1
        elif lo in (0x800, 0x801) or opcode == 0xF46:
            f['kind'] = U_STA
            f['op'] = MEM_ATOMIC if lo == 0x801 else 0
            f['alloc_line'] = int(opcode == 0xF46)
            f['seg_enable'] = 1
        elif (opcode & 0xC7F) == 0xC44:
            f['kind'] = U_STA
            f['op'] = 0
            f['addr_counted'] = 1
            f['seg_enable'] = 1
        elif lo == 0xC00 and seg == 0:
            f['kind'] = U_EA
            f['op'] = EA_OFFSET
        elif opcode == 0xCC1 and seg == 1 and not u1 and u2 in (0, 8, 0x20):
            f['kind'] = U_EA
            if ia == IA_STRING_CONTEXT:
                f['op'] = EA_STRIDE
            elif dest == LR_37 and ia == IA_FIELD and imm == 0xFF and s1_const and s2_const:
                f['op'] = EA_REG37_FINAL
            else:
                f['op'] = EA_OFFSET
            f['exp_size_ov'] = ESZ_FIXED2 if oa == 0 else ESZ_CC1_ASZ
        elif opcode == 0xCC1 and (u1 or seg != 1):
            f['kind'] = U_CHECK_ADDR
            f['op'] = CHECK_CS_OFFSET
            f['exp_size_ov'] = ESZ_FIXED2
            f['seg_enable'] = 1
        elif opcode == 0xE41:
            f['kind'] = U_CHECK_ADDR
            f['op'] = CHECK_LEA_LINEAR
            f['seg_enable'] = 1
        elif opcode == 0xCCD:
            f['kind'] = U_CHECK_ADDR
            f['op'] = CHECK_WB_PROBE
            f['seg_enable'] = 1
        elif opcode in (0xC05, 0xC85, 0xD05, 0xE05, 0xC03, 0xC83, 0xD03, 0xE03):
            f['kind'] = U_IO
            f['op'] = (IO_READ_PAIRED if seg == 1 else IO_READ) if (opcode & 4) else IO_WRITE_PAIRED
            f['addr_enabled'] = 0
            f['op_a_mode'] = OPA_S2 if s1_const else OPA_S1
            f['is_io_op_a'] = 1
            f['op_b_mode'] = OPB_IMM0
        elif opcode in (0x848, 0x849, 0xAC8, 0xAC9, 0x949, 0x9C9, 0xA49, 0xB49, 0xBC9):
            f['kind'] = U_LD
            if opcode in (0x848, 0x849):
                f['op'] = LD_FP_REAL64
                f['high8_force'] = int((opcode & 1) == 0)
                f['high8_clear'] = int((opcode & 1) == 1)
            elif opcode in (0xAC8, 0xAC9):
                f['op'] = LD_FP_REAL32
                f['high8_force'] = int((opcode & 1) == 0)
                f['high8_clear'] = int((opcode & 1) == 1)
            elif opcode == 0x949:
                f['op'] = LD_FP_SINT16
                f['exp_size_ov'] = ESZ_FIXED1
                f['high8_force'] = int(ia == IA_ADDRESS)
                f['high8_clear'] = int(ia != IA_ADDRESS)
            elif opcode == 0x9C9:
                f['op'] = LD_FP_SEXPT16
                f['exp_size_ov'] = ESZ_FIXED1
                f['high8_clear'] = 1
                f['mask'] = int((u2 & 0xFF) == 0x49)
            elif opcode == 0xA49:
                f['op'] = LD_FP_RAW32
                f['exp_size_ov'] = ESZ_FIXED2
                f['high8_force'] = int(ia == IA_ADDRESS)
                f['high8_clear'] = int(ia != IA_ADDRESS)
            elif opcode == 0xB49:
                f['op'] = LD_FP_RAW64
                f['exp_size_ov'] = ESZ_FIXED3
                f['high8_force'] = int(ia == IA_ADDRESS)
                f['high8_clear'] = int(ia != IA_ADDRESS)
            else:
                f['op'] = LD_FP_MANT64
                f['exp_size_ov'] = ESZ_FIXED3
                f['high8_force'] = int(ia == IA_ADDRESS)
                f['high8_clear'] = int(ia != IA_ADDRESS)
            f['seg_enable'] = 1
        elif opcode in (0x842, 0x843, 0xAC2, 0xAC3, 0x942, 0x943, 0xA42, 0xA43,
                        0xB42, 0xB43, 0x9C2, 0x9C3, 0xBC3):
            f['kind'] = U_STA
            f['op'] = 0
            f['high8_force'] = int((opcode & 1) == 0)
            f['high8_clear'] = int((opcode & 1) == 1)
            f['mask'] = (0x08 if opcode == 0x9C2 else 0) | (0x10 if (u2 & 0xFF) == 0xB1 else 0)
            f['seg_enable'] = 1
        elif opcode == 0xCCC:
            f['kind'] = U_CHECK_ADDR
            f['op'] = CHECK_SET_FP_DP
            f['exp_size_ov'] = ESZ_FIXED2
            f['seg_enable'] = 1
        elif opcode in (0xC0B, 0xC1B, 0xCC9, 0xC4B, 0xCCB, 0xD4B, 0xF0B):
            f['kind'] = U_CHECK_ADDR
            f['op'] = CHECK_WRITE_PROBE if (opcode & 2) else CHECK_READ_PROBE
            f['seg_enable'] = 1
        else:
            return 0
    elif opcode >= 0x400:
        fam = opcode & 0xC7F
        if not d_sflags and fam not in (0x400, 0x402, 0x430, 0x432, 0x433, 0x460, 0x465, 0x467,
                                        0x468, 0x469, 0x46A, 0x46B, 0x46C, 0x46D, 0x46E, 0x46F):
            if (u2 >> 6) == 0:
                f['mask'] = U2_FLAGS.get(u2 & 0x1F, 0)
        if fam == 0x400:
            if d_sflags:
                f['kind'] = U_FLAGS
                f['op'] = FLAGS_MOV_SYS
                f['op_a_mode'] = OPA_S2 if (not s2_const or lit_used_s2) else OPA_S1
                f['op_b_mode'] = OPB_IMM0
            elif dest == LR_FSW and opcode in (0x500, 0x600):
                f['kind'] = U_FP
                f['op'] = FP_OP_FSW_WRITE
                f['exp_size_ov'] = ESZ_FIXED1
                f['op_a_mode'] = OPA_IMM0
                f['op_b_mode'] = OPB_S1 if lit_used_s1 else OPB_S2
            elif d_sink and opcode == 0x600 and ia == 0 and imm == 0x031 and u2 == 0x080:
                f['kind'] = U_FP
                f['op'] = FP_OP_MOV
                f['exp_size_ov'] = ESZ_FIXED3
                f['op_a_mode'] = OPA_IMM0
                f['op_b_mode'] = OPB_IMM0
                f['imm_mode'] = IMM_DISP_FP_CTRL
            else:
                f['kind'] = U_MOV
                if dest == LR_37:
                    f['op'] = MOV_CONTROL_REG37
                elif dest == LR_27:
                    f['op'] = MOV_EVENT_RETURN_IP
                else:
                    f['op'] = MOV_PASS
                f['op_a_mode'] = OPA_S1 if lit_used_s1 else OPA_S2
                f['op_b_mode'] = OPB_S1 if (not lit_used_s1 and not s1_const) else OPB_IMM0
        elif fam == 0x402:
            f['is_movsx'] = 1
            f['kind'] = U_SEXT if (fixed_op_size is not None and fixed_op_size < 2) else U_MOV
            f['op'] = SEXT_BYTE if fixed_op_size == 0 else (SEXT_WORD if fixed_op_size == 1 else MOV_PASS)
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S2 if (not s2_const or lit_used_s2) else OPA_S1
            f['op_b_mode'] = OPB_S1 if (not s2_const and not s1_const) else OPB_IMM0
        elif fam in (0x408, 0x409, 0x40C, 0x40D, 0x40E):
            if d_sflags:
                f['kind'] = U_FLAGS
                f['op'] = FLAGS_OR_SYS if opcode == 0x609 else FLAGS_AND_SYS
            elif dest == LR_FSW and opcode in (0x50C, 0x509, 0x609):
                f['kind'] = U_FP
                f['op'] = FP_OP_FSW_AND
                f['exp_size_ov'] = ESZ_FIXED1
                f['mask'] = 1 if opcode != 0x50C else 0
            else:
                f['kind'] = U_ALU
                f['op'] = opcode & 7
                if s1_sflags or s2_sflags:
                    f['flags_local'] = 1
                    f['flags_read'] = 1
                    f['addr_counted'] = int(s2_sflags)
                    f['required_flags'] = 0
        elif fam in (0x40A, 0x40B):
            f['kind'] = U_ALU
            f['op'] = 2 | (opcode & 1)
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['required_flags'] = 0x01
        elif fam in (0x404, 0x405, 0x406, 0x407, 0x414, 0x415):
            if d_sflags:
                f['kind'] = U_FLAGS
                f['op'] = FLAGS_BTS_SYS if opcode == 0x605 else FLAGS_BTR_SYS
                f['high8_force'] = int(s1_sflags)
            else:
                f['kind'] = U_BIT
                f['op'] = opcode & 0x1F
                if (dest == LR_37 and opcode == 0x605 and src1 == LR_37 and
                        s2_const and ia == IA_LITERAL_S2 and imm == 30 and u2 == 0):
                    f['addr_counted'] = 1
                if (opcode & 0x1F) in (BIT_SCAN_FORWARD, BIT_SCAN_REVERSE):
                    f['op_a_mode'] = OPA_S2 if not s2_const else OPA_S1
                    f['op_b_mode'] = OPB_IMM0
                elif (opcode & 0x1F) == BIT_TEST and (s1_aflags or s1_sflags):
                    f['flags_read'] = 1
                    f['high8_force'] = int(s1_sflags)
                    f['high8_clear'] = int(not s1_sflags)
                    f['required_flags'] = 0x3F if s1_aflags else 0
        elif fam in (0x420, 0x421, 0x422, 0x423, 0x424, 0x425, 0x427, 0x42C, 0x42D):
            f['kind'] = U_SHIFT
            op_sh = 2 if fam == 0x42C else (3 if fam == 0x42D else (opcode & 7))
            f['op'] = op_sh
            if op_sh in (2, 3):
                f['flags_local'] = int(not s1_aflags)
                f['flags_read'] = int(s1_aflags)
                f['required_flags'] = 0x01
        elif fam in (0x42E, 0x42F):
            f['kind'] = U_DOUBLE_SHIFT
            f['op'] = opcode & 1
            f['flags_local'] = 1
            f['required_flags'] = 0
        elif fam == 0x430:
            f['kind'] = U_STD
            f['op'] = 0
            f['mask'] = 0
            f['op_a_mode'] = OPA_S2 if (not s2_const or lit_used_s2) else OPA_S1
            f['op_b_mode'] = OPB_IMM0
        elif fam in (0x432, 0x433) and opcode in (0x432, 0x433, 0x533, 0x5B3, 0x633, 0x6B2, 0x6B3, 0x733, 0x7B3):
            pub_std = (opcode in (0x433, 0x6B3)) and ((u2 & 0xFF) in (0x49, 0x59, 0xC9, 0xD9))
            std_mode = {
                0x6B3: FP_STD_REAL32, 0x433: FP_STD_REAL64,
                0x6B2: FP_STD_REAL32_RAW, 0x432: FP_STD_REAL64_RAW,
                0x533: FP_STD_DSZ, 0x633: FP_STD_DSZ, 0x733: FP_STD_DSZ,
                0x5B3: FP_STD_SEXPT16, 0x7B3: FP_STD_MANT64,
            }[opcode]
            f['kind'] = U_STD
            f['op'] = 0x10
            f['high8_force'] = int(pub_std)
            f['high8_clear'] = int(not pub_std)
            f['mask'] = std_mode
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_CTRL
        elif fam == 0x460 and opcode in (0x660, 0x6E0, 0x760, 0x7E0):
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_ADD_FIX
            f['exp_size_ov'] = ESZ_FIXED3
            f['mask'] = 0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif fam == 0x465 and opcode in (0x465, 0x565, 0x665, 0x765):
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_NORM_SINT
            f['exp_size_ov'] = ESZ_FIXED3 if opcode == 0x765 else ESZ_FIXED2
            f['mask'] = 0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif fam == 0x467 and opcode in (0x4E7, 0x567, 0x667, 0x767):
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_CVT_FIX
            f['exp_size_ov'] = ESZ_FIXED3
            f['mask'] = 0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif fam == 0x46D and opcode in (0x56D, 0x66D, 0x76D):
            f['kind'] = U_FP
            f['op'] = FP_OP_PREP_SINT
            f['exp_size_ov'] = ESZ_FIXED3
            f['mask'] = 0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif fam in (0x468, 0x469, 0x46C, 0x46E):
            f['kind'] = U_FP_PIPE
            f['op'] = {0x468: FP_PIPE_ADD, 0x469: FP_PIPE_MUL,
                       0x46C: FP_PIPE_SUB, 0x46E: FP_PIPE_DIV}[fam]
            f['exp_size_ov'] = ESZ_FIXED3
            f['mask'] = 0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x66A, 0x76A, 0x7EA, 0x7EB):
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_NORM
            f['exp_size_ov'] = ESZ_FIXED3
            f['mask'] = 0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif fam in (0x461, 0x463):
            f['kind'] = U_MUL
            f['op'] = MUL_PACKET | (opcode & 2)
        elif fam in (0x464, 0x466):
            f['kind'] = U_DIV
            f['op'] = DIV_PACKET | (opcode & 2)
        elif fam == 0x46F:
            if dest == LR_FP_IP_STATE and opcode == 0x66F:
                f['kind'] = U_FP
                f['op'] = FP_OP_FIP_WRITE
                f['exp_size_ov'] = ESZ_FIXED3
            else:
                f['kind'] = U_MOV
                f['op'] = MOV_CONCAT
        elif fam in (0x410, 0x411, 0x412, 0x413):
            f['kind'] = U_ALU
            f['op'] = (ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS)[opcode & 3]
            f['flags_read'] = 1
            f['required_flags'] = 0x25
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_IMM0
        elif fam == 0x441:
            f['kind'] = U_ALU
            f['op'] = ALU_SUB_NZ
            f['flags_local'] = 1
            f['required_flags'] = 0
        else:
            return 0
    else:
        # 000h..3FFh
        if opcode == 0x000:
            f['kind'] = U_MOV
            f['op'] = MOV_PASS
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x010:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_MS_LOCAL
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
            f['seq_action'] = ACTION_LOOP
            f['loop_cmd'] = 2
        elif opcode == 0x020:
            env_reg = (u2 in (0x049, 0x0C9)) or (src1 == 0 and src2 == 0 and dest == 1 and imm == 0 and u2 == 0)
            f['kind'] = U_FP
            f['op'] = FP_OP_MOV
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_CTRL_ENV if env_reg else IMM_DISP_FP_CTRL
        elif opcode == 0x021:
            f['kind'] = U_MOV
            f['op'] = MOV_BSWAP
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S2 if not s2_const else OPA_S1
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x022:
            f['kind'] = U_FP
            f['op'] = FP_OP_MERGE
            f['exp_size_ov'] = ESZ_FIXED1
        elif opcode == 0x024:
            env_reg = u2 in (0x049, 0x0C9)
            f['kind'] = U_FP
            f['op'] = FP_OP_XORS
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_CTRL_ENV if env_reg else IMM_DISP_FP_CTRL
        elif opcode == 0x025:
            f['kind'] = U_FP
            f['op'] = FP_OP_CALCTW
            f['exp_size_ov'] = ESZ_FIXED2
        elif opcode == 0x028:
            f['kind'] = U_FP
            f['op'] = FP_OP_ANDNOT
            f['exp_size_ov'] = ESZ_FIXED3
        elif opcode == 0x029:
            f['kind'] = U_FP
            f['op'] = FP_OP_ORDATATYPE
            f['exp_size_ov'] = ESZ_FIXED2
        elif opcode == 0x02A:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_SIGEVENT
            f['high8_force'] = int(not d_sink)
            f['high8_clear'] = int(d_sink)
            if ia == 0 and not s2_const:
                f['addr_counted'] = 1
                f['flags_local'] = int(not s1_const)
                f['required_flags'] = 0
                f['op_a_mode'] = OPA_S1
                f['op_b_mode'] = OPB_S2
            elif ia == IA_LITERAL_S1 and not s2_const:
                f['addr_counted'] = 1
                f['imm_mode'] = IMM_OP_RAW_ZEXT
                f['op_a_mode'] = OPA_IMM1 if imm != 0 else OPA_IMM0
                f['op_b_mode'] = OPB_S2
            else:
                if not s1_const or not s2_const:
                    f['imm_mode'] = IMM_OP_IA_IMM
                    f['op_a_mode'] = OPA_S1 if not s1_const else OPA_S2
                    f['op_b_mode'] = OPB_IMM1 if ((ia != 0) or (imm != 0)) else OPB_IMM0
                else:
                    f['imm_mode'] = IMM_OP_RAW_ZEXT
                    f['op_a_mode'] = OPA_IMM1 if imm != 0 else OPA_IMM0
                    f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x030:
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_READROM
            f['exp_size_ov'] = ESZ_FIXED3
            f['op_a_mode'] = OPA_S2 if not s2_const else OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x031, 0x032):
            fixed_creg = ia == IA_LITERAL_S1 and s1_const
            cmd_1ce = opcode == 0x031 and fixed_creg and imm == CREG_1CE and d_sink and s2_const and u2 == 0
            zero_1ca = opcode == 0x031 and fixed_creg and imm in (CREG_FP_OPCODE_1CA, CREG_FP_DP_CMD_1CB) and d_sink and s2_const
            f['kind'] = U_SYSTEM
            f['op'] = (SYSTEM_COMMAND_CREG if cmd_1ce else SYSTEM_WRITE_CREG) if opcode == 0x031 else SYSTEM_READ_CREG
            if fixed_creg:
                f['imm_mode'] = IMM_OP_RAW_ZEXT
            if opcode == 0x031:
                f['op_a_mode'] = OPA_IMM0 if (cmd_1ce or zero_1ca) else OPA_S2
                f['op_b_mode'] = (OPB_IMM1 if imm != 0 else OPB_IMM0) if fixed_creg else OPB_S1
            else:
                f['op_a_mode'] = (OPA_IMM1 if imm != 0 else OPA_IMM0) if fixed_creg else OPA_S1
                f['op_b_mode'] = OPB_IMM0 if s2_const else OPB_S2
        elif opcode in (0x033, 0x038, 0x03C):
            f['kind'] = U_SEG
            f['op'] = SEG_WRITE_SELECTOR if opcode == 0x033 else (SEG_BUILD if opcode == 0x03C else SEG_MOVE)
            f['seg_enable'] = 1
            if opcode == 0x03C:
                f['op_a_mode'] = OPA_S1
                f['op_b_mode'] = OPB_S2
            else:
                f['op_a_mode'] = OPA_S2 if not s2_const else OPA_S1
                f['op_b_mode'] = OPB_S1 if (not s2_const and not s1_const) else OPB_IMM0
            f['imm_mode'] = IMM_DISP_SEG
        elif opcode == 0x034:
            f['kind'] = U_SEG
            f['op'] = SEG_SYNC_CS_BASE
            f['seg_enable'] = 1
            f['op_a_mode'] = OPA_S2 if not s2_const else OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_SEG
        elif opcode in (0x035, 0x036):
            f['kind'] = U_FP
            f['op'] = FP_OP_LOOKUP
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x03A:
            f['kind'] = U_SEG
            f['seg_enable'] = 1
            if u1 and imm == 0 and s1_const:
                f['is_rdseg_u1'] = 1
                f['op'] = SEG_READ_FIELD
                f['op_a_mode'] = OPA_S1
                f['op_b_mode'] = OPB_IMM0
                f['imm_mode'] = IMM_DISP_SEG
            elif not u1 and imm == 0 and (8 <= seg <= 13) and s1_const:
                f['op'] = 8 + (seg - 8)
                f['op_a_mode'] = OPA_IMM0
                f['op_b_mode'] = OPB_IMM0
                f['imm_mode'] = IMM_NONE
            else:
                f['op'] = SEG_READ_FIELD
                f['op_a_mode'] = OPA_S1
                f['op_b_mode'] = OPB_IMM0
                f['imm_mode'] = IMM_DISP_SEG
        elif opcode == 0x040:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_MS_LOCAL
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
            f['seq_action'] = ACTION_LOOP
            f['loop_cmd'] = 3
        elif opcode == 0x060:
            f['kind'] = U_MOV
            f['op'] = MOV_FPEXTRACT_FLAGS
            f['flags_local'] = 1
            f['required_flags'] = 0
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x061:
            f['kind'] = U_FP
            f['op'] = FP_OP_EXTRACT_EXP17
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x062:
            f['kind'] = U_FP
            f['op'] = FP_OP_EXTRACT_DTYPE
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
        elif opcode in (0x063, 0x065, 0x066):
            f['kind'] = U_FP
            f['op'] = FP_OP_EXTRACT_SUB
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x064:
            f['kind'] = U_FP
            f['op'] = FP_OP_EXTRACT_SIGN
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x070:
            env_reg = u2 in (0x049, 0x0C9)
            f['kind'] = U_FP
            f['op'] = FP_OP_FXCH
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_CTRL_ENV if env_reg else IMM_DISP_FP_CTRL
        elif opcode == 0x090:
            f['kind'] = U_MOV
            f['op'] = MOV_TRANSPORTUIP
            f['imm_mode'] = IMM_OP_UIP_TARGET
            target = ((src2 & 31) << 9) | imm
            f['op_a_mode'] = OPA_IMM1 if target != 0 else OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
        elif opcode in (0x0A0, 0x0A1, 0x0A5):
            f['kind'] = U_FP
            f['op'] = FP_OP_CENTER
            f['exp_size_ov'] = ESZ_FIXED3
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_S2
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x0B0:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_CHECK_INST_BP
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_S1
        elif opcode == 0x0D1:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_MS_COUNT
            f['flags_local'] = 1
            f['required_flags'] = 0x09
            f['seq_action'] = ACTION_LOOP
            f['loop_cmd'] = 1
        elif opcode == 0x0D2:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_LOADUAR
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_IMM0
            f['uar_load'] = 1
        elif opcode == 0x0D4:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_FE_SYNC
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x0D8:
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_SET_NEXT_IP
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_IMM0 if s1_const else OPB_S1
        elif opcode == 0x0E0:
            f['kind'] = U_FLAG_MERGE
            f['exp_size_ov'] = ESZ_FIXED3
            if d_aflags and (u2 >> 5) == 0:
                f['mask'] = U2_FLAGS.get(u2 & 0x1F, 0)
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['required_flags'] = 0x3F if s1_aflags else f['mask']
        elif opcode in (0x0E3, 0x0E4):
            f['kind'] = U_FP
            f['op'] = FP_OP_MERGE_SE
            f['exp_size_ov'] = ESZ_FIXED3
            f['flags_local'] = int((not s1_const) and (not s1_aflags))
            f['required_flags'] = 0
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_S2
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x130, 0x131, 0x134):
            if opcode == 0x130 and ia == IA_LITERAL_S2 and imm == 2:
                f['kind'] = U_STOP
                f['op_a_mode'] = OPA_IMM0
                f['op_b_mode'] = OPB_IMM0
            elif opcode == 0x131:
                f['kind'] = U_STA
                f['op'] = 0x18
                f['cache_maint'] = 1
                f['addr_enabled'] = 0
                if ia == IA_FIELD:
                    f['imm_mode'] = IMM_OP_RAW_ZEXT
                    f['op_a_mode'] = OPA_IMM1 if imm != 0 else OPA_IMM0
                else:
                    f['op_a_mode'] = OPA_S2 if (not s2_const and not lit_used_s2) else OPA_IMM0
                f['op_b_mode'] = OPB_IMM0
            else:
                f['kind'] = U_STA
                f['op'] = 0x10
                f['addr_enabled'] = 0
                f['op_a_mode'] = OPA_S2 if (not s2_const and not lit_used_s2) else OPA_IMM0
                f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x120:
            u2_lo = u2 & 0xFF
            if u2_lo in (0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x50, 0x59, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD, 0xD9):
                fcc_m = 0 if u2_lo == 0x50 else {9: 0x2, 0xA: 0x4, 0xB: 0x6, 0xC: 0xD}.get(u2 & 0xF, 0xF)
                pub_pe = 0x20 if u2_lo in (0x50, 0x59, 0xD9) else 0
                env_reg = 0x10 if u2_lo in (0x49, 0x4D, 0x59, 0xC9, 0xCD, 0xD9) else 0
                f['kind'] = U_FP
                f['op'] = FP_OP_FCC_CLEAR
                f['exp_size_ov'] = ESZ_FIXED3
                f['mask'] = pub_pe | env_reg | fcc_m
            else:
                f['kind'] = U_MOV
                f['op'] = MOV_WUINSERT_FLAGS
                f['exp_size_ov'] = ESZ_FIXED3
                if (u2 >> 5) == 0 and (u2 & 0x1F) != 0:
                    f['mask'] = U2_FLAGS.get(u2 & 0x1F, 0)
        elif opcode in (0x121, 0x124):
            f['kind'] = U_FP
            f['op'] = FP_OP_INSERT_SUB
            f['exp_size_ov'] = ESZ_FIXED3
            if opcode == 0x121 and ia == 0:
                f['flags_local'] = int((not s1_const) and (not s1_aflags))
                f['required_flags'] = 0
            f['op_a_mode'] = OPA_IMM0 if (opcode == 0x121 and ia == IA_LITERAL_S2) else OPA_S1
            f['op_b_mode'] = OPB_IMM0 if (ia == IA_LITERAL_S2) else OPB_S2
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x122:
            f['kind'] = U_FP
            f['op'] = FP_OP_INSERT_DTYPE
            f['exp_size_ov'] = ESZ_FIXED3
            f['flags_local'] = 1
            f['required_flags'] = 0
        elif opcode in (0x160, 0x161):
            f['kind'] = U_MOV
            f['op'] = MOV_EXTRACT_HI16 if (opcode & 1) else MOV_EXTRACT_HI32
            f['op_a_mode'] = OPA_S1 if not s1_const else OPA_S2
            f['op_b_mode'] = OPB_S2 if (not s1_const and not s2_const) else OPB_IMM0
        elif opcode == 0x162:
            f['kind'] = U_FP
            f['op'] = FP_OP_EXTRACT_SUB
            f['exp_size_ov'] = ESZ_FIXED2
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x1C0:
            if not (s1_aflags or s1_sflags):
                return 0
            f['kind'] = U_MOV
            f['op'] = MOV_FLAG_EXTRACT_PREWRITE if (s2_sflags and u2 == 0) else MOV_FLAG_EXTRACT
            f['flags_read'] = 1
            f['required_flags'] = 0x3F
            f['op_a_mode'] = OPA_IMM0
            if s1_sflags or s2_sflags:
                f['imm_mode'] = IMM_OP_CONST1
                f['op_b_mode'] = OPB_IMM1
            else:
                f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x1C1:
            f['kind'] = U_MOV
            f['op'] = MOV_MOVEMERGEFLGS
            f['exp_size_ov'] = ESZ_FIXED3
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['mask'] = 0x3F if u2 == 0x00F else 0
            f['required_flags'] = 0x3F if s1_aflags else f['mask']
        elif opcode in (0x1C2, 0x1C3):
            f['kind'] = U_FLAG_BYTE
            f['exp_size_ov'] = ESZ_FIXED0
            if opcode == 0x1C2:
                if not (s1_const and not s2_const):
                    return 0
                f['op'] = FLAG_BYTE_SET
                f['mask'] = 0x1F
                f['op_a_mode'] = OPA_S2
                f['op_b_mode'] = OPB_IMM0
            else:
                if not (s1_aflags and s2_const):
                    return 0
                f['op'] = FLAG_BYTE_XOR_CF
                f['mask'] = 0x01
                f['flags_read'] = 1
                f['required_flags'] = 0x01
                f['imm_mode'] = IMM_OP_CONST1
                f['op_a_mode'] = OPA_IMM1
                f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x1C5:
            f['kind'] = U_FP
            f['op'] = FP_OP_CHECK
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_CHECK
        elif opcode == 0x1C6:
            f['kind'] = U_FP
            f['op'] = FP_OP_EXAMINE
            f['exp_size_ov'] = ESZ_FIXED3
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_S2
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x1C8, 0x1C9):
            f['kind'] = U_SYSTEM
            f['op'] = SYSTEM_LOADMAR
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_IMM0
        elif opcode == 0x1CA:
            f['kind'] = U_SEG
            f['op'] = SEG_SYNC_SASZ
            f['seg_enable'] = 1
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_SEG
        elif opcode in (0x200, 0x201, 0x202, 0x203, 0x204, 0x205, 0x207, 0x208, 0x209, 0x20A):
            f['kind'] = U_SELECT
            f['op'] = 0x10 | (opcode & 0xF)
        elif opcode in (0x210, 0x250, 0x093):
            f['kind'] = U_MICROBRANCH
            f['op'] = BR_ALWAYS
            f['seq_action'] = ACTION_GOTO
            f['imm_mode'] = IMM_OP_UIP_TARGET
            target = ((src2 & 31) << 9) | imm
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_IMM1 if target != 0 else OPB_IMM0
        elif opcode == 0x220:
            f['kind'] = U_FP
            f['op'] = FP_OP_CHK_SPEC
            f['exp_size_ov'] = ESZ_FIXED3
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_S2
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x221, 0x22D):
            f['kind'] = U_FP
            f['op'] = FP_OP_MANT_ADDSUB
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x223, 0x22F):
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_CMP_EF if opcode == 0x22F else FP_PIPE_CMP_X87
            f['exp_size_ov'] = ESZ_FIXED3
            if opcode == 0x22F and (u2 & 0xFF) in (0x0F, 0x8F):
                f['mask'] = 0x3F
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x225:
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_SQRT
            f['exp_size_ov'] = ESZ_FIXED3
            f['op_a_mode'] = OPA_S1 if not s1_const else OPA_S2
            f['op_b_mode'] = OPB_IMM0
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x226:
            f['kind'] = U_FP
            f['op'] = FP_OP_EXAMINE
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x227:
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_NORM_SIGEXP
            f['exp_size_ov'] = ESZ_FIXED3
            f['op_a_mode'] = OPA_IMM0
            f['op_b_mode'] = OPB_S2
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x228:
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_REM
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x229, 0x22A, 0x22B):
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_SHIFT_EXP
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode == 0x22C:
            f['kind'] = U_FP_PIPE
            f['op'] = FP_PIPE_MUL_PART
            f['exp_size_ov'] = ESZ_FIXED3
            f['imm_mode'] = IMM_DISP_FP_PIPE
        elif opcode in (0x262, 0x263, 0x264, 0x265, 0x266, 0x267, 0x26A, 0x26B):
            f['kind'] = U_SELECT
            f['exp_size_ov'] = ESZ_FIXED3
            f['op'] = opcode & 0xF
            f['flags_local'] = 1
            f['required_flags'] = COND_FLAGS[(opcode & 0xF) >> 1]
        elif opcode in (0x290, 0x2D0):
            f['kind'] = U_MICROBRANCH
            f['op'] = BR_ABSOLUTE
            f['op_a_mode'] = OPA_S2
            f['op_b_mode'] = OPB_S1 if not s1_const else OPB_IMM0
            f['seq_action'] = ACTION_BRANCH
        elif opcode in (0x291, 0x292, 0x298):
            f['kind'] = U_BR
            f['op'] = BR_ABSOLUTE
            f['exp_size_ov'] = ESZ_FIXED2
            f['imm_mode'] = IMM_OP_CS_BASE
            f['op_a_mode'] = OPA_CS_BASE
            f['op_b_mode'] = OPB_S2
        elif (opcode & 0xFF0) == 0x180:
            f['kind'] = U_SET
            f['exp_size_ov'] = ESZ_FIXED0
            f['op'] = opcode & 0xF
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['required_flags'] = COND_FLAGS[(opcode & 0xF) >> 1]
        elif (opcode & 0xFF0) == 0x240:
            if d_sflags:
                f['kind'] = U_FLAGS
                f['op'] = FLAGS_CMOV_SYS
                f['seg_cmov_sys'] = 1
            else:
                f['kind'] = U_SELECT
                f['op'] = opcode & 0xF
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['required_flags'] = COND_FLAGS[(opcode & 0xF) >> 1]
        elif (opcode & 0xFF0) in (0x310, 0x350):
            f['kind'] = U_MICROBRANCH
            f['op'] = opcode & 0xF
            f['high8_force'] = 1
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['required_flags'] = COND_FLAGS[(opcode & 0xF) >> 1]
            f['seq_action'] = ACTION_BRANCH
            f['imm_mode'] = IMM_OP_UIP_TARGET
            target = ((src2 & 31) << 9) | imm
            f['op_b_mode'] = OPB_IMM1 if target != 0 else OPB_IMM0
        elif (opcode & 0xFF0) == 0x390:
            f['kind'] = U_MICROBRANCH
            f['op'] = opcode & 0xF
            f['high8_force'] = 1
            f['flags_local'] = int(not s1_aflags)
            f['flags_read'] = int(s1_aflags)
            f['required_flags'] = COND_FLAGS[(opcode & 0xF) >> 1]
            f['op_a_mode'] = OPA_S1
            f['op_b_mode'] = OPB_S2
            f['seq_action'] = ACTION_BRANCH
        elif (opcode & 0xFF0) in (0x280, 0x380):
            f['kind'] = U_BR
            is_uncond = (opcode & 0xFF0) == 0x280
            f['op'] = BR_ALWAYS if is_uncond else (opcode & 0xF)
            if not is_uncond:
                f['flags_local'] = int(not s1_aflags)
                f['flags_read'] = int(s1_aflags)
                f['required_flags'] = COND_FLAGS[(opcode & 0xF) >> 1]
            else:
                f['oa_cond'] = 0  # BR_ALWAYS never overrides op[3:0]
            f['is_m_br_rel'] = 1
            if f['flags_local']:
                f['op_a_mode'] = OPA_S1
                f['op_b_mode'] = OPB_REL
            else:
                f['op_a_mode'] = OPA_REL
                f['op_b_mode'] = OPB_IMM0
        else:
            return 0

    return _pack(f)
