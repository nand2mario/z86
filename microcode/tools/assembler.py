"""Clean-room symbolic assembler for z86 MSROM, CROM, and XLAT sources.

Features:
- Symbolic .const declarations auto-allocated & deduplicated into 512 x 64-bit CROM.
- Symbolic FPROM(name) lookup backed by tools/gen_fprom.py.
- Named MSROM labels automatically aligned to triad slot 0 (uIP = 4 * triad).
- Automatic 3-Cuop/triad packing with explicit flow control (.end, .goto).
- Parameterized hardware entry bindings (.entry RM_EVENT_DELIVERY label, etc.).
- Relocation support (base_triad_offset) for testing zero uIP dependence.

Zero dependencies on any external or vendor ROM.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import re

from . import isa
from .gen_fprom import FpromTable, build_fprom

MAX_MSROM_TRIADS = 2048
MAX_CROM_ENTRIES = 512

REQUIRED_ENTRIES = (
    "RM_EVENT_DELIVERY",
    "PM_EVENT_DELIVERY",
    "DESC_ASSIST",
    "REP_ASSIST",
    "FP_ASSIST",
)

# Sequencer action codes matching rtl/issue/microsequencer.sv & z86_microcode_image_pkg
ACTION_NEXT = 0
ACTION_END = 1
ACTION_GOTO = 2
ACTION_BRANCH = 3
ACTION_FAULT = 4
ACTION_CHECKPOINT = 5
ACTION_EVENT = 6
ACTION_LOOP = 7

# Direct-target opcodes encoding 14-bit target uIP in {src2[4:0], imm[8:0]} with IA_INST_S2 (issue_pkg.sv:956)
DIRECT_TARGET_OPCODES = {
    isa.OPCODES["MISJMP"],
    isa.OPCODES["TRANSPORTUIP"],
    isa.OPCODES["U_JMP_NT_093"],
    isa.OPCODES["U_JMP"],
    isa.OPCODES["U_JMP_NT"],
}
for _cc in isa.CONDITIONS:
    DIRECT_TARGET_OPCODES.add(isa.OPCODES[f"U_JCC_T.{_cc}"])
    DIRECT_TARGET_OPCODES.add(isa.OPCODES[f"U_JCC_N.{_cc}"])

# Unconditional direct micro-jumps resolved locally in Stage-15 MS via ACTION_GOTO (issue_pkg.sv:2267)
GOTO_OPCODES = {
    isa.OPCODES["U_JMP"],
    isa.OPCODES["U_JMP_NT"],
    isa.OPCODES["U_JMP_NT_093"],
}

# Opcodes that end a triad as a microbranch stop (ACTION_BRANCH)
MICROBRANCH_OPCODES = {
    isa.OPCODES["U_JMP_INDIR"],
    isa.OPCODES["U_JMP_INDIR_N"],
}
for _cc in isa.CONDITIONS:
    MICROBRANCH_OPCODES.add(isa.OPCODES[f"U_JCC_T.{_cc}"])
    MICROBRANCH_OPCODES.add(isa.OPCODES[f"U_JCC_N.{_cc}"])
    MICROBRANCH_OPCODES.add(isa.OPCODES[f"U_JCC_INDIR_T.{_cc}"])

LOOP_OPCODES = {
    isa.OPCODES["MISJMP"],
    isa.OPCODES["MISDECLP"],
    isa.OPCODES["WRMSLOOPCTRFBR"],
}


@dataclass
class ParsedInstr:
    source_file: str
    line_no: int
    flow: int
    dst: int
    opcode: int
    mnemonic: str
    src1: int
    src2: int
    oa: int
    ia: int
    imm: int
    seg: int
    u1: int
    u2: int
    target_label: str | None = None
    crom_ref: tuple[int, str] | None = None   # (slot 1 or 2, const name)
    fprom_ref: str | None = None


@dataclass
class Triad:
    index: int
    uip: int
    words: tuple[int, int, int]
    mask: int              # 3-bit lane mask (0b001, 0b011, 0b111)
    action: int
    target: int            # target uIP for ACTION_GOTO / ACTION_LOOP, else 0
    labels: tuple[str, ...] = ()


@dataclass
class AssembledProgram:
    triads: list[Triad]
    labels: dict[str, int]        # label -> uIP (4 * triad_idx)
    entries: dict[str, int]       # hardware entry name -> uIP
    crom: list[int]               # 512 x 64-bit
    crom_symbols: dict[str, int]  # const name -> CROM index
    fprom: FpromTable


def _parse_int(tok: str) -> int:
    tok = tok.strip().replace("_", "")
    return int(tok, 0)


def _split_args(arg_str: str) -> list[str]:
    args: list[str] = []
    depth = 0
    cur: list[str] = []
    for ch in arg_str:
        if ch == "(":
            depth += 1
            cur.append(ch)
        elif ch == ")":
            depth -= 1
            cur.append(ch)
        elif ch == "," and depth == 0:
            s = "".join(cur).strip()
            if s:
                args.append(s)
            cur = []
        else:
            cur.append(ch)
    s = "".join(cur).strip()
    if s:
        args.append(s)
    return args


def _strip_comment(line: str) -> str:
    for marker in (";", "//"):
        idx = line.find(marker)
        if idx != -1:
            line = line[:idx]
    return line.strip()


def _parse_flow_prefix(text: str) -> tuple[int, str]:
    flow = 0
    while text.startswith("["):
        end = text.find("]")
        if end == -1:
            raise ValueError(f"Unclosed flow marker bracket in: {text}")
        inner = text[1:end].strip()
        for part in inner.split("."):
            key = part.strip().upper()
            if key not in isa.FLOW_FLAGS:
                raise ValueError(f"Unknown flow marker '{part}' in [{inner}]")
            flow |= isa.FLOW_FLAGS[key]
        text = text[end + 1:].strip()
    return flow, text


class OpenAssembler:
    """Two-pass clean-room symbolic MSROM/CROM assembler."""

    def __init__(self, fprom: FpromTable | None = None, base_triad_offset: int = 0):
        self.fprom = fprom if fprom is not None else build_fprom()
        if not (0 <= base_triad_offset < MAX_MSROM_TRIADS):
            raise ValueError(f"base_triad_offset {base_triad_offset} out of range")
        self.base_triad_offset = base_triad_offset
        self.crom_values: list[int] = [0]
        self.crom_by_val: dict[int, int] = {0: 0}
        self.crom_symbols: dict[str, int] = {"ZERO64": 0}
        self.entries_pending: dict[str, str] = {}
        self.items: list[tuple[str, object]] = []  # ('label', name) | ('instr', ParsedInstr) | ('dir', (kind, arg))

    def alloc_crom(self, name: str, value: int) -> int:
        val64 = value & ((1 << 64) - 1)
        if name in self.crom_symbols:
            existing = self.crom_values[self.crom_symbols[name]]
            if existing != val64:
                raise ValueError(f"Conflicting .const {name}: {existing:#x} vs {val64:#x}")
            return self.crom_symbols[name]
        if val64 in self.crom_by_val:
            idx = self.crom_by_val[val64]
            self.crom_symbols[name] = idx
            return idx
        if len(self.crom_values) >= MAX_CROM_ENTRIES:
            raise ValueError(f"CROM overflow (> {MAX_CROM_ENTRIES} entries)")
        idx = len(self.crom_values)
        self.crom_values.append(val64)
        self.crom_by_val[val64] = idx
        self.crom_symbols[name] = idx
        return idx

    def parse_source(self, text: str, source_file: str = "<string>") -> None:
        for line_no, raw in enumerate(text.splitlines(), 1):
            line = _strip_comment(raw)
            if not line:
                continue
            try:
                self._parse_line(line, source_file, line_no)
            except Exception as exc:
                raise ValueError(f"{source_file}:{line_no}: {exc}") from exc

    def parse_file(self, path: Path) -> None:
        self.parse_source(path.read_text(), source_file=str(path))

    def _parse_line(self, line: str, source_file: str, line_no: int) -> None:
        # Directives
        if line.startswith(".const "):
            m = re.match(r"^\.const\s+([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.+)$", line)
            if not m:
                raise ValueError(f"Invalid .const syntax: {line}")
            self.alloc_crom(m.group(1), _parse_int(m.group(2)))
            return
        if line.startswith(".entry "):
            parts = line.split()
            if len(parts) != 3:
                raise ValueError(f"Invalid .entry syntax (expected .entry ROLE LABEL): {line}")
            role, label = parts[1], parts[2]
            if role in self.entries_pending:
                raise ValueError(f"Duplicate .entry binding for {role}")
            self.entries_pending[role] = label
            return
        if line == ".end":
            self.items.append(("dir", ("end", None)))
            return
        if line.startswith(".goto "):
            parts = line.split()
            if len(parts) != 2:
                raise ValueError(f"Invalid .goto syntax: {line}")
            self.items.append(("dir", ("goto", parts[1])))
            return

        # Label definition (standalone or prefixing an instruction)
        m_lbl = re.match(r"^([A-Za-z_][A-Za-z0-9_]*):\s*(.*)$", line)
        if m_lbl:
            self.items.append(("label", m_lbl.group(1)))
            rest = m_lbl.group(2).strip()
            if not rest:
                return
            line = rest

        self.items.append(("instr", self._parse_cuop_expr(line, source_file, line_no)))

    def _parse_cuop_expr(self, line: str, source_file: str, line_no: int) -> ParsedInstr:
        # Instruction: [FLOW] [DST :=] MNEMONIC(args...)
        flow, rest = _parse_flow_prefix(line)
        dst = isa.REGISTERS["SINK"]
        if ":=" in rest:
            lhs, rhs = rest.split(":=", 1)
            dst_tok = lhs.strip()
            if dst_tok not in isa.REGISTERS:
                raise ValueError(f"Unknown destination register '{dst_tok}'")
            dst = isa.REGISTERS[dst_tok]
            rest = rhs.strip()

        m_call = re.match(r"^([A-Za-z0-9_.?]+)\s*\((.*)\)$", rest)
        if not m_call:
            raise ValueError(f"Expected MNEMONIC(args...): {rest}")
        mnemonic = m_call.group(1)
        opcode = isa.resolve_opcode(mnemonic)
        args = _split_args(m_call.group(2))

        src1 = isa.REGISTERS["ZERO"]
        src2 = isa.REGISTERS["ZERO"]
        oa = isa.OA_NONE
        ia = isa.IA_ZERO
        imm = 0
        ia_set = False
        imm_set = False
        seg = 0
        u1 = 0
        u2 = 0
        target_label: str | None = None
        crom_ref: tuple[int, str] | None = None
        fprom_ref: str | None = None

        def _set_ia(new_ia: int, tok_desc: str) -> None:
            nonlocal ia, ia_set
            if ia_set and ia != new_ia:
                raise ValueError(
                    f"Conflicting IA channel on single Cuop ({tok_desc}): "
                    f"IA already 0x{ia:02X}, cannot set 0x{new_ia:02X}"
                )
            ia = new_ia
            ia_set = True

        def _set_imm(new_imm: int, tok_desc: str) -> None:
            nonlocal imm, imm_set
            new_imm &= 0x1FF
            if imm_set and imm != new_imm:
                raise ValueError(
                    f"Conflicting 9-bit immediate on single Cuop ({tok_desc}): "
                    f"imm already 0x{imm:03X}, cannot set 0x{new_imm:03X} "
                    f"(stage one value into a TMP register first)"
                )
            imm = new_imm
            imm_set = True

        # Track whether a single positional argument should be placed in src2
        # (matches issue_pkg.sv for MOVE, MOVSX, BSWAP, BSF/BSR, SET_NEXT_IP, FMOV,
        # FREADROM, FSQRT, FPNORM, FCVT, FNORM, FPREP, FADD_FIX, FSTD, STRD,
        # BUS_SPECIAL, WUINSERT_FLAGS, M_RET/M_CALL_INDIR/M_JMP_INDIR, etc.)
        s1_unary_opcodes = {
            0x060, 0x061, 0x062, 0x063, 0x064, 0x065, 0x066,  # FPEXTRACT_*
            0x032,  # MOVEFROMCREG
            0x034,  # SYNC_CS_BASE
            0x1C0,  # FLAG_EXTRACT
            0x1C3,  # XLAT_CMC
            0x1C5,  # X87_CHECK
            0x02A,  # SIGEVENT (when single literal)
        }
        is_s1_unary = (opcode in s1_unary_opcodes) or ((opcode & 0xFF0) == 0x180)
        explicit_s1_ia = False

        pos_slot = 0  # 0 -> src1, 1 -> src2
        for tok in args:
            # Named modifier functions
            m_fn = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\((.*)\)$", tok)
            if m_fn:
                fn_name = m_fn.group(1).upper()
                fn_arg = m_fn.group(2).strip()
                if fn_name == "CROM":
                    if pos_slot == 0:
                        _set_ia(isa.IA_CROM_S1, tok)
                        crom_ref = (1, fn_arg)
                        pos_slot = 1
                    elif pos_slot == 1:
                        _set_ia(isa.IA_CROM_S2, tok)
                        crom_ref = (2, fn_arg)
                        pos_slot = 2
                    else:
                        raise ValueError("CROM() operand in position > 2")
                    continue
                if fn_name == "FPROM":
                    fprom_ref = fn_arg
                    _set_ia(isa.IA_LITERAL_S2, tok)
                    pos_slot = 2
                    continue
                if fn_name == "CREG":
                    _set_ia(isa.IA_LITERAL_S1, tok)
                    _set_imm(isa.CREGS[fn_arg] if fn_arg in isa.CREGS else _parse_int(fn_arg), tok)
                    explicit_s1_ia = True
                    pos_slot = max(pos_slot, 1)
                    continue
                if fn_name == "BUILD":
                    bparts = [p.strip() for p in fn_arg.split(",")]
                    if len(bparts) != 2:
                        raise ValueError(f"BUILD(MODE, LSEG) expects 2 arguments, got '{fn_arg}'")
                    bmode_s, blseg_s = bparts[0].upper(), bparts[1].upper()
                    if bmode_s not in isa.SEGBUILD_MODES:
                        raise ValueError(f"Unknown SEGBUILD mode '{bparts[0]}'")
                    if blseg_s not in isa.LSEG:
                        raise ValueError(f"Unknown SEGBUILD destination segment '{bparts[1]}'")
                    _set_ia(isa.IA_FIELD, tok)
                    _set_imm((isa.SEGBUILD_MODES[bmode_s] << 4) | isa.LSEG[blseg_s], tok)
                    continue
                if fn_name == "DST_SEG":
                    dlseg_s = fn_arg.upper()
                    if dlseg_s not in isa.LSEG:
                        raise ValueError(f"Unknown DST_SEG target '{fn_arg}'")
                    _set_ia(isa.IA_FIELD, tok)
                    _set_imm(isa.LSEG[dlseg_s], tok)
                    continue
                if fn_name == "DISP":
                    _set_ia(isa.IA_FIELD, tok)
                    _set_imm(_parse_int(fn_arg), tok)
                    continue
                if fn_name == "OFFSET":
                    val = _parse_int(fn_arg)
                    if not (-256 <= val <= 255):
                        raise ValueError(f"OFFSET({fn_arg}) out of signed 9-bit range (-256..255)")
                    _set_ia(isa.IA_LITERAL_S1, tok)
                    _set_imm(val, tok)
                    explicit_s1_ia = True
                    pos_slot = max(pos_slot, 1)
                    continue
                if fn_name == "LOOP_DEC":
                    _set_ia(isa.IA_MS_LOOP, tok)
                    _set_imm(_parse_int(fn_arg), tok)
                    continue
                if fn_name == "IMM":
                    _set_imm(_parse_int(fn_arg), tok)
                    continue
                if fn_name == "U2":
                    u2 = _parse_int(fn_arg) & 0x1FF
                    continue
                if fn_name == "U1":
                    u1 = _parse_int(fn_arg) & 0x1
                    continue
                if fn_name == "OA":
                    if fn_arg in isa.OA_NAMES:
                        oa |= isa.OA_NAMES[fn_arg]
                    else:
                        oa |= _parse_int(fn_arg) & 0xF
                    continue
                if fn_name == "IA":
                    if fn_arg in isa.IA_NAMES:
                        _set_ia(isa.IA_NAMES[fn_arg], tok)
                    else:
                        _set_ia(_parse_int(fn_arg) & 0x1F, tok)
                    continue
                if fn_name == "LSEG" or fn_name == "SEG":
                    if fn_arg in isa.LSEG:
                        seg = isa.LSEG[fn_arg]
                    else:
                        seg = _parse_int(fn_arg) & 0xF
                    continue
                if fn_name == "TARGET":
                    target_label = fn_arg
                    continue
                raise ValueError(f"Unknown operand modifier '{fn_name}({fn_arg})'")

            # Bare symbolic modifiers & authored XLAT tokens
            if tok in isa.FLAG_PROFILES:
                u2 = (u2 & ~0x1F) | isa.FLAG_PROFILES[tok]
                continue
            if tok in isa.U2_MODIFIERS:
                u2 = isa.U2_MODIFIERS[tok]
                continue
            if tok in isa.FP_STACK_OPS:
                _set_ia(isa.IA_ZERO, tok)
                _set_imm(isa.FP_STACK_OPS[tok], tok)
                continue
            if tok in isa.CREGS:
                _set_ia(isa.IA_LITERAL_S1, tok)
                _set_imm(isa.CREGS[tok], tok)
                explicit_s1_ia = True
                pos_slot = max(pos_slot, 1)
                continue
            if tok in isa.X87_CHECK_MODES:
                _set_ia(isa.IA_LITERAL_S1, tok)
                _set_imm(isa.X87_CHECK_MODES[tok], tok)
                explicit_s1_ia = True
                pos_slot = max(pos_slot, 1)
                continue
            if tok == "SEG_OVR":
                u1 = 1
                continue
            if tok == "DESC_READ":
                _set_ia(isa.IA_FIELD, tok)
                _set_imm(0x002, tok)
                continue
            if tok == "DESC_READ_TSS":
                _set_ia(isa.IA_FIELD, tok)
                _set_imm(0x003, tok)
                continue
            if tok == "DESC_READ_TI":
                _set_ia(isa.IA_FIELD, tok)
                _set_imm(0x004, tok)
                continue
            if tok == "CS_SYNC":
                _set_ia(isa.IA_LITERAL_S1, tok)
                _set_imm(0x102, tok)
                explicit_s1_ia = True
                pos_slot = max(pos_slot, 1)
                continue
            if tok == "M_CS_BASE":
                _set_ia(isa.IA_INST_S1, tok)
                _set_imm(0x011, tok)
                explicit_s1_ia = True
                pos_slot = max(pos_slot, 1)
                continue
            if tok == "M_NEXT_IP":
                _set_ia(isa.IA_INST_S2, tok)
                _set_imm(0x012, tok)
                pos_slot = max(pos_slot, 2)
                continue
            if tok == "M_FAR_SEL":
                _set_ia(isa.IA_INST2_S2, tok)
                _set_imm(0x008, tok)
                pos_slot = max(pos_slot, 2)
                continue
            if tok == "FLAGS_ALL":
                u2 = (u2 & ~0x1F) | 0x0F
                continue
            if tok == "FLAGS_CF_OF":
                u2 = (u2 & ~0x1F) | 0x19
                continue
            if tok == "FLAGS_X87_CC":
                u2 = 0x4D
                continue
            if tok == "FP_CMP_POP":
                u2 = 0xCD
                continue
            if tok == "IA_UADDR":
                continue
            if tok == "M_DISP":
                _set_ia(isa.IA_ADDRESS, tok)
                _set_imm(0x008, tok)
                continue
            if tok == "ZERO_OFFSET":
                _set_ia(isa.IA_ZERO_OFFSET, tok)
                _set_imm(0x000, tok)
                if pos_slot == 0:
                    pos_slot = 1
                continue
            if tok == "M_STRIDE":
                _set_ia(isa.IA_STRING_CONTEXT, tok)
                _set_imm(0x010, tok)
                if pos_slot == 0:
                    pos_slot = 1
                continue
            if tok == "M_IMM":
                if pos_slot == 0:
                    _set_ia(isa.IA_INST_S1, tok)
                    _set_imm(0x000, tok)
                    pos_slot = 1
                elif pos_slot == 1:
                    _set_ia(isa.IA_INST_S2, tok)
                    _set_imm(0x000, tok)
                    pos_slot = 2
                else:
                    raise ValueError("M_IMM in position > 2")
                continue
            if tok == "M_OPSZ":
                if pos_slot == 0:
                    _set_ia(isa.IA_INST_S1, tok)
                    _set_imm(0x010, tok)
                    pos_slot = 1
                elif pos_slot == 1:
                    _set_ia(isa.IA_INST_S2, tok)
                    _set_imm(0x010, tok)
                    pos_slot = 2
                else:
                    raise ValueError("M_OPSZ in position > 2")
                continue
            if tok.startswith("STR_SLOT."):
                _set_ia(isa.IA_STRING_SLOT, tok)
                _set_imm(int(tok.split(".", 1)[1], 16), tok)
                continue
            if tok.startswith("EA_OFFSET9."):
                _set_ia(isa.IA_FIELD, tok)
                _set_imm(int(tok.split(".", 1)[1], 0), tok)
                if pos_slot == 0:
                    pos_slot = 1
                continue
            if tok.startswith("LIT9_S1."):
                _set_ia(isa.IA_LITERAL_S1, tok)
                _set_imm(int(tok.split(".", 1)[1], 0), tok)
                explicit_s1_ia = True
                pos_slot = max(pos_slot, 1)
                continue
            if tok.startswith("CONST."):
                _, ia_s, imm_s = tok.split(".")
                _set_ia(int(ia_s, 16), tok)
                _set_imm(int(imm_s, 16), tok)
                if pos_slot < 2:
                    pos_slot += 1
                continue
            m_ia_hex = re.fullmatch(r"IA([0-9A-Fa-f]{2})\.([0-9A-Fa-f]{3})", tok)
            if m_ia_hex:
                _set_ia(int(m_ia_hex.group(1), 16), tok)
                _set_imm(int(m_ia_hex.group(2), 16), tok)
                if ia in (0x09, 0x0E, 0x0F, 0x14):
                    explicit_s1_ia = True
                    pos_slot = max(pos_slot, 1)
                elif ia in (0x0C, 0x11, 0x16, 0x17):
                    pos_slot = max(pos_slot, 2)
                continue
            if tok.startswith("OA."):
                oa |= int(tok.split(".", 1)[1], 16) & 0xF
                continue
            if tok.startswith("U1."):
                u1 = int(tok.split(".", 1)[1], 16) & 0x1
                continue
            if tok.startswith("U2."):
                u2 = int(tok.split(".", 1)[1], 16) & 0x1FF
                continue
            if tok.startswith("SEG."):
                seg = int(tok.split(".", 1)[1], 16) & 0xF
                continue
            if tok.startswith("SEG_") and tok[4:] in isa.LSEG:
                seg = isa.LSEG[tok[4:]]
                continue
            if tok.startswith("SEG_FIELD."):
                fld_map = {
                    "SEL": 0, "SELECTOR": 0, "ACCESS": 1, "LIMIT": 2, "BASE": 3,
                    "INIT_SEL": 4, "DPL": 6, "FP_FCS": 9, "FP_FDS": 10, "FP_DBASE": 11,
                }
                fld_name = tok.split(".", 1)[1].upper()
                if fld_name not in fld_map:
                    raise ValueError(f"Unknown segment field '{tok}'")
                _set_ia(isa.IA_FIELD, tok)
                _set_imm(fld_map[fld_name], tok)
                continue
            if tok in isa.OA_NAMES:
                oa |= isa.OA_NAMES[tok]
                continue
            if tok in isa.IA_NAMES:
                _set_ia(isa.IA_NAMES[tok], tok)
                continue

            # Inline immediate literal (#val): signed 9-bit (-256..255); use .const/CROM for >= 256
            if tok.startswith("#"):
                val = _parse_int(tok[1:])
                if not (-256 <= val <= 255):
                    raise ValueError(f"Signed 9-bit inline immediate out of range (-256..255): {tok} (use CROM)")
                _set_imm(val, tok)
                if pos_slot == 0:
                    _set_ia(isa.IA_LITERAL_S1, tok)
                    pos_slot = 1
                elif pos_slot == 1:
                    _set_ia(isa.IA_LITERAL_S2, tok)
                    pos_slot = 2
                else:
                    raise ValueError("Inline immediate in position > 2")
                continue

            # Register operand (also supports REG.XX raw hex)
            if tok in isa.REGISTERS:
                reg_id = isa.REGISTERS[tok]
                if pos_slot == 0:
                    src1 = reg_id
                    pos_slot = 1
                elif pos_slot == 1:
                    src2 = reg_id
                    pos_slot = 2
                else:
                    raise ValueError(f"Unexpected 3rd register operand '{tok}'")
                continue
            m_reg = re.fullmatch(r"REG\.([0-9A-Fa-f]{2})", tok)
            if m_reg:
                reg_id = int(m_reg.group(1), 16)
                if pos_slot == 0:
                    src1 = reg_id
                    pos_slot = 1
                elif pos_slot == 1:
                    src2 = reg_id
                    pos_slot = 2
                else:
                    raise ValueError(f"Unexpected 3rd register operand '{tok}'")
                continue

            # Target label for direct-target / microbranch / loop instructions
            if (
                opcode in DIRECT_TARGET_OPCODES
                or opcode in GOTO_OPCODES
                or opcode in MICROBRANCH_OPCODES
                or opcode in LOOP_OPCODES
            ) and re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", tok):
                target_label = tok
                continue

            raise ValueError(f"Unknown operand or modifier '{tok}'")

        # Unary-in-src2 promotion: when a single positional argument was provided
        # to a src2-unary Cuop (MOVE, MOVSX, BSWAP, BSF/BSR, SET_NEXT_IP, FMOV,
        # FPNORM, FSQRT, FCVT, FNORM, FPREP, FSTD, STRD, WUINSERT_FLAGS,
        # BUS_SPECIAL, etc.), place it in src2 / S2 IA channel as required by issue_pkg.sv.
        if pos_slot == 1 and not is_s1_unary and not explicit_s1_ia and target_label is None:
            if src1 != isa.REGISTERS["ZERO"]:
                src2 = src1
                src1 = isa.REGISTERS["ZERO"]
            elif ia == isa.IA_LITERAL_S1:
                ia = isa.IA_LITERAL_S2
            elif ia == isa.IA_INST_S1:
                ia = isa.IA_INST_S2
            elif ia == isa.IA_CROM_S1 and crom_ref is not None:
                ia = isa.IA_CROM_S2
                crom_ref = (2, crom_ref[1])

        return ParsedInstr(
            source_file=source_file,
            line_no=line_no,
            flow=flow,
            dst=dst,
            opcode=opcode,
            mnemonic=mnemonic,
            src1=src1,
            src2=src2,
            oa=oa,
            ia=ia,
            imm=imm,
            seg=seg,
            u1=u1,
            u2=u2,
            target_label=target_label,
            crom_ref=crom_ref,
            fprom_ref=fprom_ref,
        )

    def parse_cuop(self, text: str, source_file: str = "<xlat>", line_no: int = 1) -> ParsedInstr:
        """Parse a single Cuop instruction string without appending to MSROM."""
        line = _strip_comment(text)
        if not line:
            raise ValueError(f"{source_file}:{line_no}: empty Cuop line")
        return self._parse_cuop_expr(line, source_file, line_no)

    def encode_parsed(self, ins: ParsedInstr, labels: dict[str, int] | None = None) -> int:
        """Encode a ParsedInstr into its 72-bit Cuop word using current CROM/FPROM/labels."""
        src2 = ins.src2
        ia = ins.ia
        imm = ins.imm
        if ins.crom_ref is not None:
            _, cname = ins.crom_ref
            if cname not in self.crom_symbols:
                raise ValueError(
                    f"{ins.source_file}:{ins.line_no}: undefined CROM constant '{cname}'"
                )
            imm = self.crom_symbols[cname]
        if ins.fprom_ref is not None:
            if ins.fprom_ref not in self.fprom.symbols:
                raise ValueError(
                    f"{ins.source_file}:{ins.line_no}: undefined FPROM constant '{ins.fprom_ref}'"
                )
            imm = self.fprom.symbols[ins.fprom_ref]
        if ins.target_label is not None:
            if labels is None or ins.target_label not in labels:
                raise ValueError(
                    f"{ins.source_file}:{ins.line_no}: undefined target label '{ins.target_label}'"
                )
            t_uip = labels[ins.target_label]
            if ins.opcode in DIRECT_TARGET_OPCODES:
                ia = isa.IA_INST_S2
                src2 = (t_uip >> 9) & 0x1F
                imm = t_uip & 0x1FF
        return isa.CuopWord(
            opcode=ins.opcode,
            dst=ins.dst,
            src1=ins.src1,
            src2=src2,
            oa=ins.oa,
            ia=ia,
            imm=imm,
            seg=ins.seg,
            u1=ins.u1,
            u2=ins.u2,
            flow=ins.flow,
        ).pack()

    def link(self) -> AssembledProgram:
        """Pass 1: pack instructions into triads & resolve labels. Pass 2: encode 72-bit words."""
        # Group into raw triads: list of (triad_idx, labels, instrs, action, target_label)
        raw_triads: list[tuple[int, list[str], list[ParsedInstr], int, str | None]] = []
        labels: dict[str, int] = {}

        cur_triad_idx = self.base_triad_offset
        cur_labels: list[str] = []
        cur_instrs: list[ParsedInstr] = []

        def _make_goto_uip(uip: int) -> ParsedInstr:
            return ParsedInstr(
                source_file="<pad-goto>",
                line_no=0,
                flow=0,
                dst=isa.REGISTERS["SINK"],
                opcode=isa.OPCODES["U_JMP_NT"],
                mnemonic="U_JMP_NT",
                src1=isa.REGISTERS["ZERO"],
                src2=(uip >> 9) & 0x1F,
                oa=isa.OA_NONE,
                ia=isa.IA_INST_S2,
                imm=uip & 0x1FF,
                seg=0,
                u1=0,
                u2=0,
                target_label=None,
            )

        def _is_terminal_instr(ins: ParsedInstr) -> bool:
            return (
                (ins.opcode in GOTO_OPCODES)
                or (ins.opcode in (0x290, 0x2D0))  # U_JMP_INDIR / U_JMP_INDIR_N (unconditional)
                or bool(ins.flow & isa.FLOW_EOM)
            )

        def flush_triad(action: int, target_label: str | None = None, *, pad_fallthrough: bool = False) -> None:
            nonlocal cur_triad_idx, cur_labels, cur_instrs
            if not cur_instrs:
                if action != ACTION_NEXT:
                    raise ValueError(f"Directive with action={action} on empty triad")
                return
            if pad_fallthrough and len(cur_instrs) < 3 and not _is_terminal_instr(cur_instrs[-1]):
                next_uip = (cur_triad_idx + 1) * 4
                cur_instrs.append(_make_goto_uip(next_uip))
                if len(cur_instrs) == 2 and cur_instrs[0].opcode not in (MICROBRANCH_OPCODES | LOOP_OPCODES):
                    action = ACTION_GOTO
                    target_label = None
            if cur_triad_idx >= MAX_MSROM_TRIADS:
                raise ValueError(f"MSROM capacity exceeded (> {MAX_MSROM_TRIADS} triads)")
            raw_triads.append((cur_triad_idx, cur_labels, cur_instrs, action, target_label))
            cur_triad_idx += 1
            cur_labels = []
            cur_instrs = []

        def _next_instr_is_bom(idx: int) -> bool:
            for j in range(idx + 1, len(self.items)):
                k2, p2 = self.items[j]
                if k2 == "label":
                    continue
                if k2 == "instr":
                    return bool(p2.flow & isa.FLOW_BOM)  # type: ignore[union-attr]
                return False
            return False

        entry_label_set = set(self.entries_pending.values())

        for item_idx, (kind, payload) in enumerate(self.items):
            if kind == "label":
                name = str(payload)
                if name in labels:
                    raise ValueError(f"Duplicate label '{name}'")
                must_align = (name in entry_label_set) or _next_instr_is_bom(item_idx)
                if cur_instrs and must_align:
                    flush_triad(ACTION_NEXT, pad_fallthrough=True)
                labels[name] = cur_triad_idx * 4 + len(cur_instrs)
                if len(cur_instrs) == 0:
                    cur_labels.append(name)
            elif kind == "dir":
                d_kind, d_arg = payload  # type: ignore[misc]
                if d_kind == "end":
                    flush_triad(ACTION_END)
                elif d_kind == "goto":
                    if len(cur_instrs) == 3:
                        flush_triad(ACTION_NEXT)
                    cur_instrs.append(
                        ParsedInstr(
                            source_file="<goto>",
                            line_no=0,
                            flow=0,
                            dst=isa.REGISTERS["SINK"],
                            opcode=isa.OPCODES["U_JMP_NT"],
                            mnemonic="U_JMP_NT",
                            src1=isa.REGISTERS["ZERO"],
                            src2=isa.REGISTERS["ZERO"],
                            oa=isa.OA_NONE,
                            ia=isa.IA_INST_S2,
                            imm=0,
                            seg=0,
                            u1=0,
                            u2=0,
                            target_label=str(d_arg),
                        )
                    )
                    flush_triad(ACTION_GOTO, str(d_arg))
            elif kind == "instr":
                ins: ParsedInstr = payload  # type: ignore[assignment]
                cur_instrs.append(ins)
                # Terminate triad immediately on EOM, goto, or 3rd slot.
                # Conditional branches & loop ops stay open so fallthrough Cuops pack
                # directly into the remaining slot(s) of the same triad (matching P6
                # cuop_tables out_fallthrough semantics).
                if ins.opcode in GOTO_OPCODES:
                    flush_triad(ACTION_GOTO, ins.target_label)
                elif ins.opcode in (0x290, 0x2D0):
                    flush_triad(ACTION_BRANCH)
                elif ins.flow & isa.FLOW_EOM:
                    flush_triad(ACTION_END)
                elif len(cur_instrs) == 3:
                    if ins.opcode in MICROBRANCH_OPCODES:
                        flush_triad(ACTION_BRANCH, ins.target_label)
                    elif ins.opcode in LOOP_OPCODES:
                        flush_triad(ACTION_LOOP, ins.target_label)
                    else:
                        flush_triad(ACTION_NEXT)

        if cur_instrs:
            flush_triad(ACTION_END)

        # Resolve hardware entry bindings
        entries: dict[str, int] = {}
        for role, lbl in self.entries_pending.items():
            if lbl not in labels:
                raise ValueError(f".entry {role} references undefined label '{lbl}'")
            entries[role] = labels[lbl]

        # Pass 2: encode 72-bit words and resolve symbolic CROM/FPROM/label references
        triads: list[Triad] = []
        for t_idx, t_labels, t_instrs, action, t_target_lbl in raw_triads:
            encoded = [0, 0, 0]
            for lane, ins in enumerate(t_instrs):
                encoded[lane] = self.encode_parsed(ins, labels)

            target_uip = 0
            if t_target_lbl is not None:
                if t_target_lbl not in labels:
                    raise ValueError(f"Undefined jump target label '{t_target_lbl}'")
                target_uip = labels[t_target_lbl]

            mask = (1 << len(t_instrs)) - 1
            triads.append(
                Triad(
                    index=t_idx,
                    uip=t_idx * 4,
                    words=(encoded[0], encoded[1], encoded[2]),
                    mask=mask,
                    action=action,
                    target=target_uip,
                    labels=tuple(t_labels),
                )
            )

        crom_padded = self.crom_values + [0] * (MAX_CROM_ENTRIES - len(self.crom_values))
        return AssembledProgram(
            triads=triads,
            labels=labels,
            entries=entries,
            crom=crom_padded,
            crom_symbols=dict(self.crom_symbols),
            fprom=self.fprom,
        )
