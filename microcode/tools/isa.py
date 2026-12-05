"""Clean-room 72-bit z86 Cuop ISA definitions, packer, and unpacker.

Derived strictly from microcode/MANUAL.md and rtl/
(z86_uop_pkg.sv, issue_pkg.sv, z86_pkg.sv). Zero external ROM dependencies.
"""
from __future__ import annotations

from dataclasses import dataclass

# ---------------------------------------------------------------------------
# 72-bit Cuop word bitfield layout (MSB -> LSB: OA..FlowM)
# ---------------------------------------------------------------------------
FIELDS = (
    ("flow", 0, 4),
    ("imm", 4, 9),
    ("ia", 13, 5),
    ("seg", 18, 4),
    ("u1", 22, 1),
    ("dst", 23, 8),
    ("src1", 31, 8),
    ("src2", 39, 8),
    ("u2", 47, 9),
    ("opcode", 56, 12),
    ("oa", 68, 4),
)


@dataclass(frozen=True)
class CuopWord:
    opcode: int
    dst: int = 0x01      # 0x01 = sink / unused
    src1: int = 0x00     # 0x00 = zero / const
    src2: int = 0x00     # 0x00 = zero / const
    oa: int = 0x0
    ia: int = 0x00
    imm: int = 0x000
    seg: int = 0x0
    u1: int = 0
    u2: int = 0x000
    flow: int = 0x0

    def pack(self) -> int:
        vals = {
            "flow": self.flow,
            "imm": self.imm,
            "ia": self.ia,
            "seg": self.seg,
            "u1": self.u1,
            "dst": self.dst,
            "src1": self.src1,
            "src2": self.src2,
            "u2": self.u2,
            "opcode": self.opcode,
            "oa": self.oa,
        }
        word = 0
        for name, lsb, width in FIELDS:
            v = vals[name]
            mask = (1 << width) - 1
            if not (0 <= v <= mask):
                raise ValueError(f"Cuop field {name}={v:#x} out of {width}-bit range")
            word |= v << lsb
        return word

    @classmethod
    def unpack(cls, word: int) -> "CuopWord":
        if not (0 <= word < (1 << 72)):
            raise ValueError(f"Cuop word {word:#x} out of 72-bit range")
        d = {name: (word >> lsb) & ((1 << width) - 1) for name, lsb, width in FIELDS}
        return cls(**d)


# ---------------------------------------------------------------------------
# Operation modifiers (OA[3:0])
# ---------------------------------------------------------------------------
OA_NONE = 0x0
OA_SCALE = 0x1
OA_OP = 0x2
OA_DSZ = 0x4
OA_ASZ = 0x8

OA_NAMES = {
    "OA_NONE": OA_NONE,
    "OA_SCALE": OA_SCALE,
    "OA_OP": OA_OP,
    "OA_DSZ": OA_DSZ,
    "OA_ASZ": OA_ASZ,
    "OA_SCALE_ASZ": OA_SCALE | OA_ASZ,
    "OA_DSZ_ASZ": OA_DSZ | OA_ASZ,
    "OA_OP_DSZ": OA_OP | OA_DSZ,
    "OA_SCALE_DSZ_ASZ": OA_SCALE | OA_DSZ | OA_ASZ,
}

# ---------------------------------------------------------------------------
# Immediate / Constant-ROM selectors (IA[4:0])
# ---------------------------------------------------------------------------
IA_ZERO = 0x00
IA_FIELD = 0x04
IA_ADDRESS = 0x05
IA_ZERO_OFFSET = 0x06
IA_INST_S1 = 0x09
IA_CROM_S2 = 0x0C
IA_LITERAL_S1 = 0x0E
IA_OP_BYTES_S1 = 0x0F
IA_MS_LOOP = 0x10
IA_INST_S2 = 0x11
IA_CROM_S1 = 0x14
IA_LITERAL_S2 = 0x16
IA_INST2_S2 = 0x17
IA_STRING_SLOT = 0x1C
IA_STRING_CONTEXT = 0x1D

IA_NAMES = {
    "IA_ZERO": IA_ZERO,
    "IA_FIELD": IA_FIELD,
    "IA_ADDRESS": IA_ADDRESS,
    "IA_ZERO_OFFSET": IA_ZERO_OFFSET,
    "IA_INST_S1": IA_INST_S1,
    "IA_CROM_S2": IA_CROM_S2,
    "IA_LITERAL_S1": IA_LITERAL_S1,
    "IA_OP_BYTES_S1": IA_OP_BYTES_S1,
    "IA_MS_LOOP": IA_MS_LOOP,
    "IA_INST_S2": IA_INST_S2,
    "IA_CROM_S1": IA_CROM_S1,
    "IA_LITERAL_S2": IA_LITERAL_S2,
    "IA_INST2_S2": IA_INST2_S2,
    "IA_STRING_SLOT": IA_STRING_SLOT,
    "IA_STRING_CONTEXT": IA_STRING_CONTEXT,
}

# ---------------------------------------------------------------------------
# FlowM[3:0] markers (issue_pkg.sv / microsequencer.sv)
# ---------------------------------------------------------------------------
FLOW_NONE = 0x0
FLOW_BOM = 0x1
FLOW_EOM = 0x2
FLOW_BOM_EOM = 0x3
FLOW_FL3 = 0x8       # Interruptible string checkpoint marker [Fl3] (issue_pkg.sv:1147)

FLOW_FLAGS = {
    "NONE": 0x0,
    "BOM": 0x1,
    "EOM": 0x2,
    "FL3": 0x8,
}

# ---------------------------------------------------------------------------
# Logical Register Selectors (8-bit, issue_pkg.sv)
# ---------------------------------------------------------------------------
REGISTERS: dict[str, int] = {
    # Special
    "ZERO": 0x00,
    "ZERO_VAL": 0x00,
    "CONST": 0x00,
    "SINK": 0x01,
    "NONE": 0x01,
    # Temps (64/86-bit packet cells)
    "TMP0": 0x02, "TMP1": 0x03, "TMP2": 0x04, "TMP3": 0x05, "TMP4": 0x06, "TMP5": 0x07,
    "TMP6": 0x18, "TMP7": 0x19, "TMP8": 0x1A, "TMP9": 0x1B,
    "TMP10": 0x1C, "TMPA": 0x1C,
    "TMP11": 0x1D, "TMPB": 0x1D,
    "FP_TMP_OP": 0x21, "REG21": 0x21, "REG.21": 0x21,
    "TMP_AUX": 0x23, "REG23": 0x23, "REG.23": 0x23,
    # Temps (32-bit cells)
    "TMPC": 0x34, "TMPD": 0x35, "TMPE": 0x36,
    # Fixed 8-bit GPRs
    "AL": 0x08, "CL": 0x09, "DL": 0x0A, "BL": 0x0B,
    "AH": 0x0C, "CH": 0x0D, "DH": 0x0E, "BH": 0x0F,
    # Fixed 16-bit GPRs
    "AX": 0x28, "CX": 0x29, "DX": 0x2A, "BX": 0x2B,
    "SP": 0x2C, "BP": 0x2D, "SI": 0x2E, "DI": 0x2F,
    # Fixed 32-bit GPRs
    "EAX": 0x38, "ECX": 0x39, "EDX": 0x3A, "EBX": 0x3B,
    "ESP": 0x3C, "EBP": 0x3D, "ESI": 0x3E, "EDI": 0x3F,
    # Macro operand-size GPRs (OPSZ)
    "rAX": 0x88, "rCX": 0x89, "rDX": 0x8A, "rBX": 0x8B,
    "rSP": 0x8C, "rBP": 0x8D, "rSI": 0x8E, "rDI": 0x8F,
    "EAX_OPSZ": 0x88, "ECX_OPSZ": 0x89, "EDX_OPSZ": 0x8A, "EBX_OPSZ": 0x8B,
    "ESP_OPSZ": 0x8C, "EBP_OPSZ": 0x8D, "ESI_OPSZ": 0x8E, "EDI_OPSZ": 0x8F,
    # Macro address-size GPRs (ASZ)
    "aAX": 0x98, "aCX": 0x99, "aDX": 0x9A, "aBX": 0x9B,
    "aSP": 0x9C, "aBP": 0x9D, "aSI": 0x9E, "aDI": 0x9F,
    "EAX_ASZ": 0x98, "ECX_ASZ": 0x99, "EDX_ASZ": 0x9A, "EBX_ASZ": 0x9B,
    "ESP_ASZ": 0x9C, "EBP_ASZ": 0x9D, "ESI_ASZ": 0x9E, "EDI_ASZ": 0x9F,
    # Macro stack-address-size GPRs (SASZ)
    "sAX": 0xA8, "sCX": 0xA9, "sDX": 0xAA, "sBX": 0xAB,
    "sSP": 0xAC, "sBP": 0xAD, "sSI": 0xAE, "sDI": 0xAF,
    "EAX_SASZ": 0xA8, "ECX_SASZ": 0xA9, "EDX_SASZ": 0xAA, "EBX_SASZ": 0xAB,
    "ESP_SASZ": 0xAC, "EBP_SASZ": 0xAD, "ESI_SASZ": 0xAE, "EDI_SASZ": 0xAF,
    # Flags, event, system, and x87 control registers
    "FSW": 0x1E,
    "SYSFLAGS": 0x1F, "SystemFlags": 0x1F, "SFLAGS": 0x1F,
    "FCC": 0x24,
    "FLAGS": 0x25, "ArithFLAGS": 0x25, "AFLAGS": 0x25,
    "FP_IP_STATE": 0x26,
    "EVENT_ERRCODE": 0x27, "REG27": 0x27, "REG.27": 0x27,
    "MACRO_LEN": 0x31, "REG.31": 0x31,
    "EVENT_UIP": 0x32, "REG.32": 0x32,
    "MACRO_IP": 0x33, "REG.33": 0x33,
    "SEG_FAULT_CTX": 0x37, "REG37": 0x37, "REG.37": 0x37,
    # x87 stack aliases
    "ST0": 0x10, "ST1": 0x11, "ST2": 0x12, "ST3": 0x13,
    "ST4": 0x14, "ST5": 0x15, "ST6": 0x16, "ST7": 0x17,
    "STi": 0x54, "@ST(i)": 0x54,
    # MAR / UAR macro aliases
    "@REG_OP": 0xC4, "@REG_op": 0xC4,
    "@REG_RM": 0xC8, "@REG_sss": 0xC8,
    "@REG_RM16": 0x68, "REG_sss16": 0x68,
    "@REG_RM32": 0x78, "REG_sss32": 0x78,
    "@REG_REG": 0xCC, "@REG_ddd": 0xCC,
    "@REG_MEM": 0xD0, "@REG_mem": 0xD0,
    "@UAR_DST": 0xF0,
    "@UAR_SRC1": 0xF1,
    "@UAR_SRC2": 0xF2,
    "@UAR_FP_SRC2": 0x79,
}

# ---------------------------------------------------------------------------
# Logical Segment Selectors (LSeg[3:0], z86_pkg.sv:344-347)
# When u1=1 on memory ops, hardware substitutes {1'b1, macro_segment} (DS/override).
# ---------------------------------------------------------------------------
LSEG: dict[str, int] = {
    "LSEG0": 0x0, "FLAT": 0x0,
    "LSEG1": 0x1, "LINSEG": 0x1,
    "LSEG2": 0x2, "TEMP0": 0x2,
    "LSEG3": 0x3, "TEMP1": 0x3,
    "LSEG4": 0x4, "LSEG5": 0x5,
    "GDTR": 0x6, "GDT": 0x6,
    "LDTR": 0x7, "LDT": 0x7,
    "ES": 0x8, "CS": 0x9, "SS": 0xA, "DS": 0xB, "FS": 0xC, "GS": 0xD,
    "IDTR": 0xE, "IDT": 0xE,
    "TR": 0xF, "TSS": 0xF,
}

# ---------------------------------------------------------------------------
# Arithmetic Flag Publication Profiles (U2[4:0], issue_pkg.sv:151-166)
# ---------------------------------------------------------------------------
FLAG_PROFILES: dict[str, int] = {
    "F_NONE": 0x00,
    "F_SYS": 0x08,       # Non-EFLAGS / SystemFlags marker
    "F_CF": 0x09,
    "F_SZAPC": 0x0A,
    "F_OSAP": 0x0B,
    "F_ZAC": 0x0C,
    "F_SAHF": 0x0E,      # SAHF (SF,ZF,AF,PF,CF)
    "F_ALL": 0x0F,       # OF,SF,ZF,AF,PF,CF
    "F_OSZAPC": 0x0F,
    "F_EFLAGS": 0x11,    # FLAG_EXTRACT combined architectural EFLAGS image
    "F_OZ": 0x12,
    "F_ZF": 0x18,
    "F_OC": 0x19,        # OF,CF
    "F_OSZPC": 0x1A,
    "F_OSZAP": 0x1B,     # INC/DEC (all except CF)
    "F_OZAC": 0x1D,
}

# ---------------------------------------------------------------------------
# Extended U2 Control & x87 Status/Stack Modifiers (z86_uop_pkg.sv:396-405)
# ---------------------------------------------------------------------------
U2_MODIFIERS: dict[str, int] = {
    "EVENT_FAULT": 0x20,    # SIGEVENT fault/trap mode
    "F_TRANSPORT": 0x21,    # MOVEMERGEFLGS: transport local arithmetic flags
    "FP_CLR_C1": 0x49,      # clear/publish FSW.C1 (or WUINSERT.FLAGS C1 mask)
    "FP_CLR_C2": 0x4A,      # WUINSERT.FLAGS C2 mask
    "FP_CMP_CC": 0x4D,      # FCOM/FUCOM/FXAM publish C3,C2,C1,C0
    "FP_PUB_PE": 0x50,      # publish PE
    "FP_PE_C1": 0x59,       # publish PE + C1
    "FP_STACK_POP": 0x80,   # pop stack / apply stack-op without C1/PE write
    "FP_CMP_EF_POP": 0x8F,  # FCOMIP/FUCOMIP publish EFLAGS + C1 + pop
    "FP_FSTA_POP": 0xB1,    # FSTA.SEXPT16.FDP pop TOP++
    "FP_CLR_C1_POP": 0xC9,  # clear/publish C1 + stack op
    "FP_CMP_CC_POP": 0xCD,  # FCOMP/FUCOMP publish C3,C2,C1,C0 + pop
    "FP_PE_C1_POP": 0xD9,   # publish PE + C1 + stack op
}

# ---------------------------------------------------------------------------
# x87 Stack & Compare Controls (IA_ZERO + imm[8:0], z86_uop_pkg.sv:381-394)
# ---------------------------------------------------------------------------
FP_STACK_OPS: dict[str, int] = {
    "FP_POP_MARK": 0x011,       # mark dest occupied, TOP++
    "FP_PUSH": 0x012,           # push to ST7: mark occupied, TOP--
    "FP_MARK_DST": 0x014,       # FST ST(i): mark dest occupied, retain TOP
    "FP_PUSH_FBLD": 0x01A,      # FBLD push to ST7: mark occupied, TOP--
    "FP_CHK_ST0": 0x024,        # unary op ST0 occupancy check
    "FP_INC_TOP": 0x031,        # FINCSTP: TOP++
    "FP_DEC_TOP": 0x032,        # FDECSTP: TOP--
    "FP_CHK_ST7": 0x03C,        # FPTAN/FSINCOS ST7 empty check
    "FP_CHK_ST0_BIN": 0x05C,    # binary op ST0 occupancy check
    "FP_POP_SRC1": 0x079,       # FCOMP/FSUBRP/FDIVRP: pop src1 (old ST0)
    "FP_FSTP": 0x091,           # FSTP ST(i): mark dest, free old ST0, TOP++
    "FP_FREE_POP": 0x0B1,       # free old ST0 + TOP++
    "FP_FREE_SLOT": 0x0B4,      # FFREE ST(i): free source slot
    "FP_POP_SRC2": 0x0B9,       # FADDP/FMULP/FSUBP/FDIVP: pop src2 (old ST0)
    "FP_SYNC_ST0": 0x0F4,       # mark ST0 occupied
    "FP_UNORDERED": 0x100,      # FUCOM: unordered compare (imm[8]=1)
    "FP_UNORDERED_POP": 0x179,  # FUCOMP: unordered compare + pop
}

# ---------------------------------------------------------------------------
# SEGBUILD Modes (segment_unit.sv:104-120; imm = {mode[4:0], dest_lseg[3:0]})
# ---------------------------------------------------------------------------
SEGBUILD_MODES: dict[str, int] = {
    "RAW": 0x00,
    "DATA": 0x01,
    "STACK": 0x02,
    "JMP_FAR": 0x03,
    "CALL_FAR": 0x04,
    "RETF": 0x05,
    "JMP_GATE_CS": 0x07,
    "CALL_GATE_CS": 0x08,
    "TSS_BACKLINK": 0x0A,
    "TSS_AVAIL": 0x0B,
    "IDT_GATE": 0x0C,
    "LDTR": 0x0E,
    "QUERY_LSL": 0x0F,
    "QUERY_LAR": 0x10,
    "QUERY_VERR": 0x11,
    "QUERY_VERW": 0x12,
    "OUTER_DATA": 0x13,
}

# ---------------------------------------------------------------------------
# Control Register Bus Addresses (9-bit, z86_pkg.sv:398-427)
# ---------------------------------------------------------------------------
CREGS: dict[str, int] = {
    "CR_EBL_POWERON": 0x02A,
    "CR_APIC_BASE_LO": 0x036,
    "CR_APIC_BASE_HI": 0x037,
    "CR_DR0": 0x043,
    "CR_DR1": 0x044,
    "CR_DR2": 0x045,
    "CR_DR3": 0x046,
    "CR_DR7": 0x047,
    "CR_A20MASK": 0x062,
    "CR_CR3": 0x06B,
    "CR_MTRR_FIX64K_LO": 0x0A0,
    "CR_MTRR_FIX64K_HI": 0x0A1,
    "CR_MTRR_DEFTYPE_LO": 0x0FE,
    "CR_MTRR_DEFTYPE_HI": 0x0FF,
    "CR_CR0": 0x100,
    "CR_CPL": 0x101,
    "CR_CACHE_CONFIG": 0x11D,
    "CR_BIOS_SIGN_LO": 0x116,
    "CR_BIOS_SIGN_HI": 0x117,
    "CR_FP_DP": 0x134,
    "CR_CACHE_CMD": 0x150,
    "CR_TLB_FLUSH": 0x154,
    "CR_MTRRCAP": 0x178,
    "CR_MCG_CAP": 0x179,
    "CR_MCG_STATUS": 0x17A,
    "CR_CR2": 0x17B,
    "CR_CR4": 0x17C,
    "CR_DR6": 0x17D,
    "CR_TSC_LO": 0x180,
    "CR_TSC_HI": 0x181,
    "CR_PMC0_LO": 0x182,
    "CR_PMC0_HI": 0x183,
    "CR_PMC1_LO": 0x184,
    "CR_PMC1_HI": 0x185,
    "CR_PERFEVTSEL0": 0x186,
    "CR_PERFEVTSEL1": 0x187,
    "CR_STEPPING": 0x18C,
    "CR_FP_VALID_PHYS": 0x1A3,
    "CR_FP_OPCODE": 0x1CA,
    "CR_FP_DP_CMD": 0x1CB,
    "CR_ALT_DR6": 0x1CE,
    "CR_EVENT_COMMIT": 0x1CF,
    "CR_FP_CW": 0x1D8,
    "FP_CONTROL_WORD": 0x1D8,
    "CR_DEBUGCTL": 0x1D9,
}

# SIGEVENT special immediate codes (9-bit, synced with rtl/z86_pkg.sv)
SIGEVENTS: dict[str, int] = {
    "SIGEVENT_TASK_EIP_92": 0x05C,
    "SIGEVENT_SYNC_98": 0x062,
    "SIGEVENT_ITLB_FLUSH_204": 0x0CC,
    "SIGEVENT_COMPLETE_231": 0x0E7,
}

X87_CHECK_MODES: dict[str, int] = {
    "X87_NONWAIT": 0,
    "X87_WAITING": 1,
    "X87_FWAIT": 2,
}

# ---------------------------------------------------------------------------
# 12-bit Condition Codes (low 4 bits of JCC/CMOV/SETCC/U_JCC families)
# ---------------------------------------------------------------------------
CONDITIONS: dict[str, int] = {
    "O": 0x0, "NO": 0x1, "C": 0x2, "B": 0x2, "NC": 0x3, "AE": 0x3,
    "Z": 0x4, "E": 0x4, "NZ": 0x5, "NE": 0x5, "BE": 0x6, "NA": 0x6,
    "A": 0x7, "NBE": 0x7, "S": 0x8, "NS": 0x9, "P": 0xA, "PE": 0xA,
    "NP": 0xB, "PO": 0xB, "L": 0xC, "NGE": 0xC, "GE": 0xD, "NL": 0xD,
    "LE": 0xE, "NG": 0xE, "G": 0xF, "NLE": 0xF,
}

# ---------------------------------------------------------------------------
# 12-bit Cuop Opcodes (synced strictly with rtl/issue/z86_uop_pkg.sv)
# ---------------------------------------------------------------------------
DSZ_ENCODINGS = {
    "OPSZ": 0x000,
    "DSZ_OPSZ": 0x000,
    "DSZ?": 0x000,
    "DSZ8": 0x080,
    "DSZ16": 0x100,
    "DSZ32": 0x200,
    "DSZ64": 0x300,
}

OPCODES: dict[str, int] = {
    # 000h..3FFh control, system, segment, branch, FP misc
    "MS_ENTRY": 0x000,
    "MISJMP": 0x010,
    "FMOV": 0x020,
    "BSWAP": 0x021,
    "FMERGE": 0x022,
    "FXORS": 0x024,
    "FCALCTW": 0x025,
    "FANDNOT": 0x028,
    "FPORDATATYPE": 0x029,
    "SIGEVENT": 0x02A,
    "FREADROM": 0x030,
    "MOVETOCREG": 0x031,
    "MOVEFROMCREG": 0x032,
    "WRSEGFLD": 0x033,
    "SYNC_CS_BASE": 0x034,
    "FPOPCLASS": 0x035,
    "FPLOOKUP": 0x036,
    "MOVSEG": 0x038,
    "RDSEGFLD": 0x03A,
    "SEGBUILD": 0x03C,
    "MISDECLP": 0x040,
    "FPEXTRACT_FLAGS": 0x060,
    "FPEXTRACT_EXP17": 0x061,
    "FPEXTRACT_DTYPE": 0x062,
    "FPEXTRACT_SEM2": 0x063,
    "FPEXTRACT_SIGN": 0x064,
    "FPEXTRACT_FRAC5": 0x065,
    "FPEXTRACT_SEM4": 0x066,
    "FXCH": 0x070,
    "TRANSPORTUIP": 0x090,
    "U_JMP_NT_093": 0x093,
    "FCENTER_FRAC4": 0x0A0,
    "FCENTER_FRAC2": 0x0A1,
    "FCENTER_FRAC5": 0x0A5,
    "CHECK_INST_BP": 0x0B0,
    "PMH_LOAD_LOCK_PTE": 0x0B6,
    "PMH_LOAD_LOCK_PDE": 0x0B9,
    "WRMSLOOPCTRFBR": 0x0D1,
    "LOADUAR": 0x0D2,
    "FE_SYNC": 0x0D4,
    "SET_NEXT_IP": 0x0D8,
    "MERGE": 0x0E0,
    "WUMERGE_SIGNEXP17": 0x0E3,
    "WUMERGE_SIGN": 0x0E4,
    "WUINSERT_FLAGS": 0x120,
    "WUINSERT_EXP17": 0x121,
    "WUINSERT_DTYPE": 0x122,
    "WUINSERT_SIGN": 0x124,
    "BUS_SPECIAL": 0x130,
    "CACHE_MAINT": 0x131,
    "MOB_FENCE": 0x134,
    "PMH_STORE_PTE": 0x135,
    "PMH_STORE_PDE": 0x136,
    "INTEXTRACT_HI32": 0x160,
    "INTEXTRACT_HI16": 0x161,
    "INTEXTRACT_UP32": 0x162,
    "SETCC.CC": 0x180,
    "FLAG_EXTRACT": 0x1C0,
    "MOVEMERGEFLGS": 0x1C1,
    "SAHF": 0x1C2,
    "CMC": 0x1C3,
    "X87_CHECK": 0x1C5,
    "FXAM": 0x1C6,
    "LOADMAR_FP": 0x1C8,
    "LOADMAR": 0x1C9,
    "SYNC_SASZ": 0x1CA,
    "PSELECT_VM_NO_VME": 0x200,
    "PSELECT_VM86": 0x201,
    "PSELECT_IOPL": 0x202,
    "PSELECT_CPL0": 0x203,
    "PSELECT_VME": 0x204,
    "PSELECT_VIRTUAL_IF": 0x205,
    "PSELECT_IO_BITMAP": 0x207,
    "PSELECT_PM": 0x208,
    "PSELECT_RM": 0x209,
    "PSELECT_VIRQ_MODE": 0x20A,
    "U_JMP": 0x210,
    "FMOV_CHK_SPEC": 0x220,
    "FADD_MANT": 0x221,
    "FCOMPARE_X87": 0x223,
    "FSQRT": 0x225,
    "FEXAMINE": 0x226,
    "FNORM_SIGEXP": 0x227,
    "FREM_TRUNC": 0x228,
    "FSHR_EXP17_JAM": 0x229,
    "FSHR_EXP17": 0x22A,
    "FSHL_EXP17": 0x22B,
    "FMUL_MANT36_PART": 0x22C,
    "FSUB_MANT": 0x22D,
    "FCOMPARE": 0x22F,
    "CMOV.CC": 0x240,
    "U_JMP_NT": 0x250,
    "CMOV2_C": 0x262, "CMOV2_NC": 0x263, "CMOV2_Z": 0x264, "CMOV2_NZ": 0x265,
    "CMOV2_BE": 0x266, "CMOV2_NBE": 0x267, "CMOV2_P": 0x26A, "CMOV2_NP": 0x26B,
    "M_JMP_REL": 0x280,
    "U_JMP_INDIR": 0x290,
    "M_RET": 0x291,
    "M_CALL_INDIR": 0x292,
    "M_JMP_INDIR": 0x298,
    "U_JMP_INDIR_N": 0x2D0,
    "M_JCC_REL": 0x380,
    # 400h..7FFh FP/STRD/specific sized opcodes
    "FSTD.REAL64.RAW": 0x432, "FSTD.REAL64": 0x433,
    "FSTD.DSZ16": 0x533, "FSTD.SEXPT16": 0x5B3,
    "FSTD.DSZ32": 0x633, "FSTD.REAL32.RAW": 0x6B2, "FSTD.REAL32": 0x6B3,
    "FSTD.DSZ64": 0x733, "FSTD.MANT64": 0x7B3,
    "FADD.RCPC": 0x468, "FADD.TRUNC67": 0x4E8, "FADD.RNE64": 0x568, "FADD.RC64": 0x7E8,
    "FSUB.RCPC": 0x46C, "FSUB.TRUNC67": 0x4EC, "FSUB.RNE64": 0x56C, "FSUB.RC64": 0x7EC,
    "FMUL.RCPC": 0x669, "FMUL.TRUNC67": 0x6E9, "FMUL.RNE64": 0x769, "FMUL.RC64": 0x7E9,
    "FDIV.RCPC": 0x66E, "FDIV.TRUNC67": 0x6EE, "FDIV.RNE64": 0x76E, "FDIV.RC64": 0x7EE,
    "FADD_FIX.RC24": 0x660, "FADD_FIX.RCPC": 0x6E0,
    "FADD_FIX.RC53": 0x760, "FADD_FIX.RC64": 0x7E0,
    "FNORM_SINT": 0x465, "FNORM_SINT16": 0x565, "FNORM_SINT32": 0x665, "FNORM_SINT64": 0x765,
    "FPREP_SINT16": 0x56D, "FPREP_SINT32": 0x66D, "FPREP_SINT64": 0x76D,
    "FCVT_FIX.TRUNC": 0x4E7, "FCVT_FIX.RC16": 0x567, "FCVT_FIX.RC32": 0x667, "FCVT_FIX.RC": 0x767,
    "FPNORM.RC24": 0x66A, "FPNORM.RC53": 0x76A, "FPNORM.RC64": 0x7EA, "FPNORM": 0x7EB,
    "WUCONCAT.DSZ32": 0x66F,
    # 800h..FFFh FP memory, I/O, checks, LEA
    "FSTA.REAL64.FDP": 0x842, "FSTA.REAL64": 0x843,
    "FLD.REAL64.FDP": 0x848, "FLD.REAL64": 0x849,
    "FSTA.DSZ16": 0x942, "FSTA.RAW16": 0x943, "FLD.SINT16": 0x949,
    "FSTA.SEXPT16.FDP": 0x9C2, "FSTA.SEXPT16": 0x9C3, "FLD.SEXPT16": 0x9C9,
    "FSTA.DSZ32": 0xA42, "FSTA.RAW32": 0xA43, "FLD.RAW32": 0xA49,
    "FSTA.REAL32.FDP": 0xAC2, "FSTA.REAL32": 0xAC3,
    "FLD.REAL32.FDP": 0xAC8, "FLD.REAL32": 0xAC9,
    "FSTA.DSZ64": 0xB42, "FSTA.RAW64": 0xB43, "FLD.RAW64": 0xB49,
    "FSTA.MANT64": 0xBC3, "FLD.MANT64": 0xBC9,
    "PORTOUT.OPSZ": 0xC03, "PORTIN.OPSZ": 0xC05,
    "PORTOUT.DSZ8": 0xC83, "PORTIN.DSZ8": 0xC85,
    "PORTOUT.DSZ16": 0xD03, "PORTIN.DSZ16": 0xD05,
    "PORTOUT.DSZ32": 0xE03, "PORTIN.DSZ32": 0xE05,
    "CHECK_STACK": 0xC0B,
    "CHECK_WRITE.OPSZ": 0xC4B,
    "CHECK_READ.DSZ8": 0xCC9,
    "CHECK_WRITE.DSZ8": 0xCCB,
    "SET_FP_DP": 0xCCC,
    "CHECK_MEM_WB.DSZ8": 0xCCD,
    "CHECK_WRITE.DSZ16": 0xD4B,
    "CHECK_WRITE.DSZ64": 0xF0B,
    "LEA_LINEAR": 0xE41,
    "STA.ALLOC.DSZ64": 0xF46,
    "LOADSX8": 0x8C6,
    # Aliases used in clean-room & authored XLAT syntax
    "ALU.MGRP0": 0x400,
    "FPALU.MGRP0": 0x660,
    "ADDR_ADD": 0xCC1,
    "ADDR_ADD.ASZ32": 0xCC1,
    "U_JMP.NT": 0x250,
    "U_JMP_INDIR.NT": 0x2D0,
    "WUINSERT.FLAGS": 0x120,
    "WUINSERT.EXP17": 0x121,
    "WUINSERT.DTYPE": 0x122,
    "WUINSERT.SIGN": 0x124,
    "WUMERGE.SIGNEXP17": 0x0E3,
    "WUMERGE.SIGN": 0x0E4,
    "INTEXTRACT.HI32": 0x160,
    "INTEXTRACT.HI16": 0x161,
    "INTEXTRACT.UP32": 0x162,
    "FCOMPARE.X87": 0x223,
    "FNORM.SIGEXP": 0x227,
    "FREM.TRUNC": 0x228,
    "FNORM.SINT": 0x465, "FNORM.SINT16": 0x565, "FNORM.SINT32": 0x665, "FNORM.SINT64": 0x765,
    "FPREP.SINT16": 0x56D, "FPREP.SINT32": 0x66D, "FPREP.SINT64": 0x76D,
    "FCVT.FIX.TRUNC": 0x4E7, "FCVT.FIX.RC16": 0x567, "FCVT.FIX.RC32": 0x667, "FCVT.FIX.RC": 0x767,
    "FADD.FIX.RC24": 0x660, "FADD.FIX.RCPC": 0x6E0, "FADD.FIX.RC53": 0x760, "FADD.FIX.RC64": 0x7E0,
    "CMOV2.C": 0x262, "CMOV2.NC": 0x263, "CMOV2.Z": 0x264, "CMOV2.NZ": 0x265,
    "CMOV2.BE": 0x266, "CMOV2.NBE": 0x267, "CMOV2.P": 0x26A, "CMOV2.NP": 0x26B,
    "LOAD.NZ.DSZ_OPSZ": 0xC48, "LOAD.NZ": 0xC48,
    "STA.NZ.DSZ_OPSZ": 0xC44, "STA.NZ": 0xC44,
    "SUB.NZ.DSZ32": 0x641,
    "XLOAD": 0x80C, "XLOAD.DSZ8": 0x8CC, "XLOAD.DSZ16": 0x90C, "XLOAD.DSZ32": 0xA0C,
    "XLOAD.LOCK": 0x80D, "XLOAD.LOCK.DSZ8": 0x8CD, "XLOAD.LOCK.DSZ16": 0x90D, "XLOAD.LOCK.DSZ32": 0xA0D,
    "AAA": 0x610, "AAS": 0x611, "DAA": 0x612, "DAS": 0x613,
}

# Add conditional branch & CMOV/SETCC families
for _cc_name, _cc_val in CONDITIONS.items():
    OPCODES[f"U_JCC_T.{_cc_name}"] = 0x310 | _cc_val
    OPCODES[f"U_JCC.T.{_cc_name}"] = 0x310 | _cc_val
    OPCODES[f"U_JCC_N.{_cc_name}"] = 0x350 | _cc_val
    OPCODES[f"U_JCC.N.{_cc_name}"] = 0x350 | _cc_val
    OPCODES[f"U_JCC_INDIR_T.{_cc_name}"] = 0x390 | _cc_val
    OPCODES[f"U_JCC_INDIR.T.{_cc_name}"] = 0x390 | _cc_val
    OPCODES[f"M_JCC_REL.{_cc_name}"] = 0x380 | _cc_val
    OPCODES[f"CMOV.{_cc_name}"] = 0x240 | _cc_val
    OPCODES[f"SETCC.{_cc_name}"] = 0x180 | _cc_val

# Add sized 400h..7FFh integer / shift / bit / mul / div / STRD families
_SIZED_ARITH_BASES = {
    "MOVE": 0x400, "MOVSX": 0x402,
    "BT": 0x404, "BTEST": 0x404, "BTS": 0x405, "BTR": 0x406, "BTC": 0x407,
    "ADD": 0x408, "OR": 0x409, "ADC": 0x40A, "SBB": 0x40B,
    "AND": 0x40C, "SUB": 0x40D, "XOR": 0x40E,
    "BSF": 0x414, "BSR": 0x415,
    "ROL": 0x420, "ROR": 0x421, "RCL": 0x422, "RCR": 0x423,
    "SHL": 0x424, "SHR": 0x425, "SAR": 0x427,
    "SHLC": 0x42C, "SHRC": 0x42D, "SHLD": 0x42E, "SHRD": 0x42F,
    "STRD": 0x430, "SUB_NZ": 0x441,
    "MUL": 0x461, "IMUL": 0x463, "DIV": 0x464, "IDIV": 0x466,
    "WUCONCAT": 0x46F,
}
for _op_name, _base in _SIZED_ARITH_BASES.items():
    OPCODES[_op_name] = _base
    for _dsz_name, _dsz_bits in DSZ_ENCODINGS.items():
        OPCODES[f"{_op_name}.{_dsz_name}"] = _base | _dsz_bits

# Memory opcodes with ASZ (bit 6: 0=16, 1=32), SCALE (bits 5:4: 0..3 -> 1,2,4,8), DSZ (bits 9:7)
_MEM_BASES = {
    "STA": 0x800,
    "STA.LOCK": 0x801,
    "LOAD": 0x804,
    "LOAD.LOCK": 0x805,
    "LOAD_SX": 0x806,
    "XLOAD": 0x80C,
    "XLOAD.LOCK": 0x80D,
    "LEA": 0xC00,
    "CHECK_WRITE": 0xC0B,
}


def encode_mem_opcode(base_name: str, dsz: str = "OPSZ", asz: int = 32, scale: int = 1) -> int:
    """Encode an 800h..FFFh memory/LEA opcode from clean symbolic attributes."""
    if base_name not in _MEM_BASES:
        raise ValueError(f"Unknown memory opcode base: {base_name}")
    if dsz not in DSZ_ENCODINGS:
        raise ValueError(f"Unknown DSZ: {dsz}")
    scale_bits = {1: 0, 2: 1, 4: 2, 8: 3}.get(scale)
    if scale_bits is None:
        raise ValueError(f"Invalid scale {scale}; expected 1, 2, 4, or 8")
    if asz not in (16, 32):
        raise ValueError(f"Invalid ASZ {asz}; expected 16 or 32")
    return _MEM_BASES[base_name] | DSZ_ENCODINGS[dsz] | ((1 if asz == 32 else 0) << 6) | (scale_bits << 4)


def resolve_opcode(mnemonic: str) -> int:
    """Resolve any clean-room mnemonic (fixed, sized, conditional, or memory) to 12-bit opcode."""
    if mnemonic in OPCODES:
        return OPCODES[mnemonic]
    if mnemonic.startswith("UOP.") and len(mnemonic) == 7:
        return int(mnemonic[4:], 16)
    parts = mnemonic.split(".")
    # Support symbolic memory syntax: LOAD.DSZ32.ASZ32.SC4, LOAD.ASZ32.SC1.DSZ?.0, STA.LOCK.DSZ16.ASZ16.SC1
    if parts[0] in _MEM_BASES or (len(parts) >= 2 and f"{parts[0]}.{parts[1]}" in _MEM_BASES):
        if len(parts) >= 2 and f"{parts[0]}.{parts[1]}" in _MEM_BASES:
            base = f"{parts[0]}.{parts[1]}"
            mods = parts[2:]
        else:
            base = parts[0]
            mods = parts[1:]
        dsz = "OPSZ"
        asz = 32
        scale = 1
        for m in mods:
            if m == "0":
                continue
            elif m in DSZ_ENCODINGS:
                dsz = m
            elif m == "ASZ16":
                asz = 16
            elif m == "ASZ32":
                asz = 32
            elif m.startswith("SC") and m[2:].isdigit():
                scale = int(m[2:])
            else:
                raise ValueError(f"Unknown memory modifier '{m}' in '{mnemonic}'")
        return encode_mem_opcode(base, dsz=dsz, asz=asz, scale=scale)
    raise ValueError(f"Unknown Cuop opcode mnemonic: '{mnemonic}'")


unpack_cuop = CuopWord.unpack
