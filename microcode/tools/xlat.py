"""Clean-room x86 instruction form descriptors, KEY cubes, and frontend contracts.

Strictly derived from rtl/issue/{field_locator,full_decoder,microsequencer,issue_pkg}.sv.
Zero references to any external or vendor ROM.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import re

from . import isa
from .assembler import (
    ACTION_BRANCH,
    ACTION_END,
    ACTION_GOTO,
    ACTION_LOOP,
    ACTION_NEXT,
)

# 22-bit classifier KEY layout matching field_locator.sv
KEY_FIELDS = (
    ("opcode", 8),
    ("map", 1),
    ("mod", 2),
    ("reg", 3),
    ("osz", 1),
    ("asz", 1),
    ("rep", 2),
    ("lock", 1),
    ("rm", 3),
)
KEY_BITS = sum(w for _, w in KEY_FIELDS)  # 22

ROUTES = {
    "xlat1": 1,
    "xlat4": 2,
    "msrom": 3,
    "xlat4_then_msrom": 4,
}

IMMEDIATES = {
    "none": 0,
    "8": 1,
    "W": 2,
    "s8": 3,
    "16": 4,
    "A": 5,
    "16_8": 6,
    "ptr": 7,
}

IMMEDIATE_FIELDS = {
    "none": (),
    "8": ((8, False),),
    "W": (("W", False),),
    "s8": ((8, True),),
    "16": ((16, False),),
    "A": (("A", False),),
    "16_8": ((16, False), (8, False)),
    "ptr": (("W", False), (16, False)),
}

SEQUENCES = {
    "ordinary": 0,
    "frame_atomic": 1,
    "frame_ss_prefix": 2,
    "frame_dynamic": 3,
    "rep": 4,
    "atomic_rmw": 5,
    "interrupt": 6,
    "microcode": 7,
}


def pack_key(values: dict[str, int]) -> int:
    out = 0
    shift = 0
    for name, width in KEY_FIELDS:
        v = values.get(name, 0)
        mask = (1 << width) - 1
        out |= (v & mask) << shift
        shift += width
    return out


@dataclass(frozen=True)
class Cube:
    value: int
    mask: int

    def intersects(self, other: Cube) -> bool:
        return not ((self.value ^ other.value) & self.mask & other.mask)


@dataclass(frozen=True)
class FormContract:
    packed: int
    state_access: int = 0
    needs_df: bool = False
    ram_only_loads: bool = False


@dataclass
class XlatForm:
    """One x86 instruction form mapping classifier KEY cubes to XLAT/MSROM."""

    name: str
    opcode: str               # "XX" or "0FXX", optionally "/MASK"
    modrm: str = "none"       # "none" | "reg" | "mem" | "any"
    group: int | None = None  # 0..7 or None
    rm: tuple[int, ...] | None = None  # distinct 0..7 or None
    osz: str = "16,32"        # "16" | "32" | "16,32"
    asz: str = "16,32"        # "16" | "32" | "16,32"
    rep: str = "none"         # "none" | "f2" | "f3" | "f2,f3" | "any"
    lock: str = "no"          # "no" | "yes" | "any"
    imm: str = "none"         # key of IMMEDIATES
    route: str = "xlat1"      # key of ROUTES
    sequence: str = "ordinary"  # key of SEQUENCES
    cuops: list[str] = field(default_factory=list)  # inline Cuop strings for xlat1/xlat4/xlat4_then_msrom
    entry_label: str | None = None  # MSROM label for route == "msrom" or "xlat4_then_msrom"
    fallthrough: bool = False       # True if XLAT4 ends in conditional branch that falls through to EOM

    def cubes(self) -> list[Cube]:
        if self.route not in ROUTES:
            raise ValueError(f"{self.name}: invalid route '{self.route}'")
        if self.imm not in IMMEDIATES:
            raise ValueError(f"{self.name}: invalid imm '{self.imm}'")
        if self.sequence not in SEQUENCES:
            raise ValueError(f"{self.name}: invalid sequence '{self.sequence}'")
        if self.route == "msrom" and not self.entry_label:
            raise ValueError(f"{self.name}: route=msrom requires entry_label")
        if self.route == "xlat4_then_msrom" and not self.entry_label:
            raise ValueError(f"{self.name}: route=xlat4_then_msrom requires entry_label")

        parts = self.opcode.split("/")
        if len(parts) > 2 or not re.fullmatch(r"(?:0[Ff])?[0-9a-fA-F]{2}", parts[0]):
            raise ValueError(f"{self.name}: invalid opcode '{self.opcode}'")
        opc = int(parts[0][-2:], 16)
        opc_mask = int(parts[1], 16) if len(parts) == 2 else 0xFF
        if not (0 <= opc_mask <= 0xFF) or (opc & ~opc_mask):
            raise ValueError(f"{self.name}: opcode {opc:#x} has unmasked bits for mask {opc_mask:#x}")
        is_0f = int(len(parts[0]) == 4)

        mod_map = {"none": [0], "reg": [1], "mem": [2], "any": [1, 2]}
        rep_map = {"none": [0], "f2": [1], "f3": [2], "f2,f3": [1, 2], "any": [0, 1, 2]}
        lock_map = {"no": [0], "yes": [1], "any": [0, 1]}
        if self.modrm not in mod_map or self.rep not in rep_map or self.lock not in lock_map:
            raise ValueError(f"{self.name}: invalid modrm/rep/lock partition")
        if self.group is not None and (self.group not in range(8) or self.modrm == "none"):
            raise ValueError(f"{self.name}: group={self.group} requires ModR/M")
        if self.rm is not None:
            if self.modrm not in ("reg", "mem") or not self.rm or set(self.rm) - set(range(8)):
                raise ValueError(f"{self.name}: invalid rm={self.rm}")

        osizes = sorted(set(int(x) for x in self.osz.split(",")))
        asizes = sorted(set(int(x) for x in self.asz.split(",")))
        if set(osizes) - {16, 32} or set(asizes) - {16, 32}:
            raise ValueError(f"{self.name}: osz/asz must be subsets of 16,32")

        out: list[Cube] = []
        for osz_v in osizes:
            for asz_v in asizes:
                for m in mod_map[self.modrm]:
                    for r in rep_map[self.rep]:
                        for lk in lock_map[self.lock]:
                            vals = {
                                "opcode": opc,
                                "map": is_0f,
                                "mod": m,
                                "reg": self.group or 0,
                                "osz": int(osz_v == 32),
                                "asz": int(asz_v == 32),
                                "rep": r,
                                "lock": lk,
                            }
                            masks = {
                                "opcode": opc_mask,
                                "map": 1,
                                "mod": 3,
                                "reg": 7 if self.group is not None else 0,
                                "osz": 1,
                                "asz": 1,
                                "rep": 3,
                                "lock": 1,
                            }
                            for rm_v in (self.rm if self.rm is not None else (0,)):
                                vals["rm"] = rm_v
                                masks["rm"] = 7 if self.rm is not None else 0
                                out.append(Cube(pack_key(vals), pack_key(masks)))
        return out


@dataclass
class CompiledForm:
    form: XlatForm
    cubes: list[Cube]
    words: list[int]               # encoded 72-bit XLAT words (empty for route == "msrom")
    entry_uip: int | None = None   # for route == "msrom"
    cont_uip: int | None = None    # for route == "xlat4_then_msrom"


def cuop_stop(word: int) -> tuple[int, int]:
    """Return (action, target_uip) for a single 72-bit Cuop word (matches issue_pkg.sv)."""
    raw = isa.unpack_cuop(word)
    op = raw.opcode
    target = ((raw.src2 & 0x1F) << 9) | raw.imm
    if raw.flow & isa.FLOW_EOM:
        return ACTION_END, 0
    if op in (0x010, 0x040, 0x0D1):
        return ACTION_LOOP, target if op == 0x010 else 0
    if op in (0x210, 0x250, 0x093):
        return ACTION_GOTO, target
    if (op & 0xFF0) in (0x310, 0x350, 0x390) or op in (0x290, 0x2D0):
        return ACTION_BRANCH, target if (op & 0xFF0) in (0x310, 0x350) else 0
    return ACTION_NEXT, 0


def _trace_straight_line(compiled: CompiledForm, rom_by_uip: dict[int, int]) -> list[int]:
    code = list(compiled.words)
    uip = compiled.entry_uip if compiled.entry_uip is not None else compiled.cont_uip
    seen: set[int] = set()
    while uip is not None:
        if uip in seen or (uip & 3) == 3 or uip not in rom_by_uip or rom_by_uip[uip] == 0:
            raise ValueError(f"{compiled.form.name}: invalid or cyclic MSROM continuation at uIP {uip:#x}")
        seen.add(uip)
        w = rom_by_uip[uip]
        code.append(w)
        act, tgt = cuop_stop(w)
        if act == ACTION_END:
            break
        if act == ACTION_GOTO:
            uip = tgt
            continue
        if act != ACTION_NEXT:
            raise ValueError(
                f"{compiled.form.name}: nonlinear flow (action={act}) requires sequence=microcode/rep"
            )
        uip += 2 if (uip & 3) == 2 else 1
    if not code:
        raise ValueError(f"{compiled.form.name}: empty Cuop sequence")
    if compiled.entry_uip is not None or compiled.cont_uip is not None:
        if cuop_stop(code[-1])[0] != ACTION_END:
            raise ValueError(f"{compiled.form.name}: MSROM flow has no [EOM] termination")
    return code


def derive_contract(compiled: CompiledForm, rom_by_uip: dict[int, int]) -> FormContract:
    """Derive 25-bit frontend_contract_t strictly from the form's Cuops."""
    profile = compiled.form.sequence
    if profile in ("microcode", "rep"):
        if (
            compiled.entry_uip is None
            and compiled.cont_uip is None
            and not (compiled.form.fallthrough and compiled.words and cuop_stop(compiled.words[-1])[0] == ACTION_BRANCH)
        ):
            raise ValueError(f"{compiled.form.name}: dynamic MS ownership requires entry or continuation")
        packed = (1 << 24) | (1 << 22) | (1 << 21) | (1 << 20) | (1 << 5) | 1
        return FormContract(packed=packed, state_access=3, needs_df=(profile == "rep"), ram_only_loads=False)

    streaming = profile in ("frame_dynamic", "frame_ss_prefix")
    if profile != "ordinary" and not streaming:
        raise ValueError(f"{compiled.form.name}: unsupported sequence profile '{profile}'")

    code = _trace_straight_line(compiled, rom_by_uip)
    loads = 0
    stores = 0
    addresses = 0
    branch_kind = 0
    muldiv = False
    system_flags_write = False
    needs_df = False
    segment_read = False
    serial_system = False
    conditional = False

    opcodes: list[int] = []
    for word in code:
        f = isa.unpack_cuop(word)
        op = f.opcode
        opcodes.append(op)
        if op >= 0x800:
            family = op & 0xC0F
            if op == 0xCC1 and f.seg == 1:
                needs_df |= f.ia == isa.IA_STRING_CONTEXT
            elif family in (0x804, 0x805, 0x806, 0x80C, 0x80D) or op in (
                0x949, 0x9C9, 0xA49, 0xB49, 0xBC9, 0x848, 0x849, 0xAC8, 0xAC9
            ):
                loads += 1
            elif family in (0x800, 0x801) or op in (
                0x842, 0x843, 0xAC2, 0xAC3, 0x942, 0x943, 0xA42, 0xA43,
                0xB42, 0xB43, 0x9C2, 0x9C3, 0xBC3
            ):
                addresses += 1
            elif family == 0xC0B or op == 0xCCC:
                pass  # CHECK_STACK / CHECK_WRITE / SET_FP_DP (no LB/SB allocation)
            elif family != 0xC00:
                raise ValueError(f"{compiled.form.name}: unqualified memory Cuop {op:03X}")
        elif (op & 0xC7F) == 0x430 or op in (0x432, 0x433, 0x533, 0x5B3, 0x633, 0x6B2, 0x6B3, 0x733, 0x7B3):
            stores += 1
        elif (
            (op & 0xC7F) in (0x468, 0x469, 0x46C, 0x46E)
            or op in (
                0x66A, 0x76A, 0x7EA, 0x7EB,
                0x465, 0x565, 0x665, 0x765,
                0x4E7, 0x567, 0x667, 0x767,
                0x56D, 0x66D, 0x76D,
                0x660, 0x6E0, 0x760, 0x7E0,
            )
        ):
            pass  # Port-0 pipelined x87 arithmetic/convert
        elif (op & 0xC7F) in (
            0x400, 0x402, 0x404, 0x405, 0x406, 0x407,
            0x408, 0x409, 0x40C, 0x40D, 0x40E,
            0x414, 0x415, 0x420, 0x421, 0x424, 0x425, 0x427,
        ):
            system_flags_write |= f.dst == isa.REGISTERS["SYSFLAGS"]
            serial_system |= f.dst == isa.REGISTERS["FSW"]
        elif op in (
            0x020, 0x022, 0x024, 0x030, 0x062, 0x070, 0x0E3, 0x0E4, 0x122, 0x1C6,
            0x223, 0x225, 0x228, 0x22F,
            0x262, 0x263, 0x264, 0x265, 0x266, 0x267, 0x26A, 0x26B,
        ):
            pass  # x87 Port-0 transport/FPROM/compare/sqrt/rem/FCMOV/FMERGE/FXCH
        elif op == 0x021:
            pass  # BSWAP
        elif op == 0x1C5:
            serial_system |= f.imm == 2  # FWAIT
        elif op == 0x031 and f.ia == isa.IA_LITERAL_S1 and f.imm == 0x1D8:
            serial_system = True  # FLDCW
        elif op == 0x032 and f.ia == isa.IA_LITERAL_S1 and f.imm in (0x100, 0x1D8):
            serial_system = True
        elif op == 0x03A:
            if f.seg in (isa.LSEG["LDTR"], isa.LSEG["TR"]):
                serial_system = True
            else:
                segment_read = True
        elif op in (0x0E0, 0x1C0, 0x1C1, 0x1C2, 0x1C3) or (op & 0xFF0) == 0x180:
            pass  # Flag bridges & SETcc
        elif (op & 0xFF0) == 0x240:
            pass  # CMOVcc
        elif op in (0x610, 0x611, 0x612, 0x613):
            pass  # AAA/AAS/DAA/DAS
        elif (op & 0xC7F) in (0x461, 0x463, 0x464, 0x466):
            muldiv = True
        elif (op & 0xC7F) in (0x42C, 0x42D, 0x42E, 0x42F, 0x46F) or op in (0x120, 0x160, 0x161):
            pass  # MUL/DIV packet extract & shift count
        elif op in (0x210, 0x250):
            pass  # Unconditional straight-line MSROM goto already traced above
        elif op in (0x203, 0x208):
            pass  # PSELECT_CPL0 / PSELECT_PM
        elif op in (0x02A, 0x03C, 0x130):
            serial_system = True
        elif (op & 0xFF0) in (0x280, 0x380) or op in (0x291, 0x292, 0x298):
            if branch_kind:
                raise ValueError(f"{compiled.form.name}: multiple architectural branches in one flow")
            branch_kind = 1 if (op & 0xFF0) in (0x280, 0x380) else 2
            conditional = (op & 0xFF0) == 0x380
        else:
            raise ValueError(f"{compiled.form.name}: unqualified ordinary Cuop {op:03X}")

    if stores != addresses or (not streaming and (len(code) > 16 or loads > 4)) or stores > 8:
        raise ValueError(
            f"{compiled.form.name}: reservation mismatch (len={len(code)}, ld={loads}, sta={addresses}, std={stores})"
        )

    ram_only = any(
        (op >= 0x800 and (op & 0xC0F) == 0x804)
        and any(
            later >= 0x800
            and ((later & 0xC0F) in (0x800, 0x801, 0x804, 0x805, 0x806, 0x80C, 0x80D, 0x811, 0x812, 0x814)
                 or later in (0x908, 0x949))
            for later in opcodes[idx + 1:]
        )
        for idx, op in enumerate(opcodes)
    )

    if streaming:
        if muldiv or branch_kind:
            raise ValueError(f"{compiled.form.name}: streaming frame cannot own mul/div or branches")
        packed = (
            (1 << 22)
            | (1 << 21)
            | (1 << 20)
            | (int(bool(stores)) << 24)
            | (min(loads, 1) << 5)
            | 1
        )
        sa = 3 if serial_system else (2 if system_flags_write else (1 if segment_read else 0))
        return FormContract(packed=packed, state_access=sa, needs_df=needs_df, ram_only_loads=ram_only)

    if serial_system:
        raise ValueError(f"{compiled.form.name}: serial/system Cuop requires sequence=frame_dynamic or microcode")
    if system_flags_write and len(code) != 1:
        raise ValueError(f"{compiled.form.name}: multi-Cuop SFLAGS write requires streaming ownership")
    if branch_kind and compiled.form.osz not in ("16", "32"):
        raise ValueError(f"{compiled.form.name}: branch form must split osz=16 vs osz=32")
    wide = bool(branch_kind and compiled.form.osz == "32")
    packed = (
        (1 << 21)
        | (len(code) & 31)
        | ((loads & 31) << 5)
        | ((stores & 31) << 10)
        | ((branch_kind & 3) << 15)
        | (int(conditional) << 17)
        | (int(wide) << 18)
        | (int(muldiv) << 19)
        | (int(system_flags_write) << 20)
    )
    sa = 2 if system_flags_write else (1 if segment_read else 0)
    return FormContract(packed=packed, state_access=sa, needs_df=needs_df, ram_only_loads=ram_only)
