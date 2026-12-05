"""Standalone clean-room RTL artifact emitter for z86.

Generates all SystemVerilog packages/tables and .mem images consumed by
rtl/ without importing or touching any vendor/stepping-619 assets.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from . import isa
from .assembler import (
    ACTION_BRANCH,
    ACTION_CHECKPOINT,
    ACTION_END,
    ACTION_EVENT,
    ACTION_FAULT,
    ACTION_GOTO,
    ACTION_LOOP,
    ACTION_NEXT,
    AssembledProgram,
    MAX_MSROM_TRIADS,
)
from .predecode import predecode_cuop_word
from .xlat import (
    CompiledForm,
    FormContract,
    IMMEDIATES,
    IMMEDIATE_FIELDS,
    KEY_BITS,
    KEY_FIELDS,
    ROUTES,
    SEQUENCES,
    cuop_stop,
    derive_contract,
)

# Opcode bit selecting byte (clear) or operand-sized (set) data context (IA-32 Vol. 2).
# 1 = opcode[0], 2 = opcode[3], 0 = none.
DATA_SIZE_BIT0 = sorted(
    [base + low for base in range(0x00, 0x40, 8) for low in range(6)]
    + list(range(0x80, 0x8C))
    + list(range(0xA0, 0xB0))
    + [0xC0, 0xC1, 0xC6, 0xC7, 0xD0, 0xD1, 0xD2, 0xD3, 0xF6, 0xF7, 0xFE, 0xFF]
    + [0x6C, 0x6D, 0x6E, 0x6F, 0xE4, 0xE5, 0xE6, 0xE7, 0xEC, 0xED, 0xEE, 0xEF]
    + [0x1B0, 0x1B1, 0x1C0, 0x1C1]
)
DATA_SIZE_BIT3 = list(range(0xB0, 0xC0))

# 72-bit Cuop template field layout (LSB -> MSB, matches isa.py & issue_pkg.sv)
TEMPLATE_FIELDS = (
    ("flow", 4),
    ("immediate", 9),
    ("ia", 5),
    ("seg", 4),
    ("u1", 1),
    ("dest", 8),
    ("src1", 8),
    ("src2", 8),
    ("u2", 9),
    ("opcode", 12),
    ("oa", 4),
)

OPERAND_KINDS = {
    "none": 0,
    "fixed": 1,
    "OPREG": 2,
    "MODREG": 3,
    "MODRM": 4,
    "EABASE": 5,
    "EAINDEX": 6,
    "literal": 7,
    "local_flags": 8,
    "data_flags": 9,
    "data_count": 10,
    "event_vector": 11,
    "arch_flags": 12,
    "df_stride": 13,
    "micro_alias": 14,
}

ALIAS_SIZES = {"fixed": 0, "W": 1, "A": 2, "D": 3}

ACTIONS = {
    "next": ACTION_NEXT,
    "end": ACTION_END,
    "goto": ACTION_GOTO,
    "branch": ACTION_BRANCH,
    "fault": ACTION_FAULT,
    "checkpoint": ACTION_CHECKPOINT,
    "event": ACTION_EVENT,
    "loop": ACTION_LOOP,
}


def _hex_lines(words: list[int], bits: int) -> str:
    width = (bits + 3) // 4
    return "".join(f"{w:0{width}X}\n" for w in (words or [0]))


def _compact_cubes(conditions: list[tuple[int, int]], total_bits: int) -> tuple[tuple[int, int], ...]:
    cubes = {(v & m, m) for v, m in conditions}
    hi_bits = total_bits - 9
    while True:
        expanded = set(cubes)
        for v, m in cubes:
            for bit in range(hi_bits):
                if (m & (1 << bit)) and ((v ^ (1 << bit), m) in cubes):
                    narrower = m & ~(1 << bit)
                    expanded.add((v & narrower, narrower))
        expanded = {
            (v, m)
            for v, m in expanded
            if not any(
                (m != om or v != ov) and ((om & m) == om) and ((v & om) == ov)
                for ov, om in expanded
            )
        }
        if expanded == cubes:
            return tuple(sorted(cubes))
        cubes = expanded


def _emit_immediate_helpers() -> list[str]:
    def bits(w):
        return "(operand32 ? 32 : 16)" if w == "W" else "(address32 ? 32 : 16)" if w == "A" else str(w)

    def field_value(w, signed, offset):
        if w in ("W", "A"):
            sel = "operand32" if w == "W" else "address32"
            return f"{sel} ? {field_value(32, signed, offset)} : {field_value(16, signed, offset)}"
        val = f"encoded_bytes[{offset} +: {w}]"
        if w == 32:
            return val
        if signed:
            return f"{{{{{32 - w}{{encoded_bytes[({offset}) + {w - 1}]}}}}, {val}}}"
        return f"{{{32 - w}'d0, {val}}}"

    payload_bits = max(
        sum(w if isinstance(w, int) else 32 for w, _ in fields)
        for fields in IMMEDIATE_FIELDS.values()
    )
    lines = [
        "    typedef struct packed {",
        "        logic valid;",
        "        logic [31:0] value;",
        "    } immediate_value_t;",
        "    function automatic logic [2:0] immediate_bytes(",
        "        input logic [2:0] kind, input logic operand32, address32);",
        "        case (kind)",
    ]
    for name, fields in IMMEDIATE_FIELDS.items():
        size = " + ".join(f"({bits(w)} / 8)" for w, _ in fields) or "0"
        lines.append(f"            IMMEDIATE_{name.upper()}: immediate_bytes = 3'({size});")
    lines += [
        "            default: immediate_bytes = 3'd0;",
        "        endcase",
        "    endfunction",
        "    function automatic immediate_value_t extract_immediate(",
        "        input logic [2:0] kind,",
        "        input logic operand32, address32, second,",
        f"        input logic [{payload_bits - 1}:0] encoded_bytes,",
        "        input logic [2:0] available_bytes);",
        "        immediate_value_t result;",
        "        result = '0;",
        "        case (kind)",
    ]
    for name, fields in IMMEDIATE_FIELDS.items():
        if not fields:
            continue
        lines += [
            f"            IMMEDIATE_{name.upper()}: begin",
            "                if (available_bytes >= immediate_bytes(kind, operand32, address32)) begin",
        ]
        prev = []
        for idx, (w, signed) in enumerate(fields):
            offset = " + ".join(bits(pw) for pw in prev) or "0"
            val = field_value(w, signed, offset)
            lines += [
                f"                    if ({'second' if idx else '!second'}) begin",
                "                        result.valid = 1'b1;",
                f"                        result.value = {val};",
                "                    end",
            ]
            prev.append(w)
        lines += ["                end", "            end"]
    lines += [
        "            default: begin end",
        "        endcase",
        "        return result;",
        "    endfunction",
    ]
    return lines


def emit_microcode_pkg(
    simple_rows: int,
    entries: dict[str, int],
    *,
    fprom_idx_pi: int = 0,
) -> str:
    """Emit standalone z86_microcode_image_pkg for rtl/."""
    lines = [
        "// Generated by microcode/tools/build.py (clean-room open-source MSROM). Do not edit.",
        "package z86_microcode_image_pkg;",
        "    localparam bit DIRECT_CUOP_IMAGE = 1;",
        "    localparam bit NATIVE_CUOP_IMAGE = 1;",
        "    localparam bit ENABLE_LEGACY_619 = 1'b0;",
        f"    localparam int MSROM_TRIADS = {MAX_MSROM_TRIADS};",
        f"    localparam int MSROM_ADDR_BITS = {(MAX_MSROM_TRIADS - 1).bit_length()};",
        "    localparam bit CUOP_CROM_USED = 1;",
        "    localparam int TEMPLATE_BITS = 72;",
    ]
    lsb = 0
    for name, width in TEMPLATE_FIELDS:
        lines.append(f"    localparam int TEMPLATE_{name.upper()}_LSB = {lsb};")
        lines.append(f"    localparam int TEMPLATE_{name.upper()}_BITS = {width};")
        lsb += width
    lines.append(f"    localparam int KEY_BITS = {KEY_BITS};")
    k_lsb = 0
    for name, width in KEY_FIELDS:
        lines.append(f"    localparam int KEY_{name.upper()}_LSB = {k_lsb};")
        lines.append(f"    localparam int KEY_{name.upper()}_BITS = {width};")
        k_lsb += width

    lines.append("    typedef struct packed {")
    for name, width in reversed(TEMPLATE_FIELDS):
        lines.append(f"        logic [{width - 1}:0] {name};")
    lines.append("    } cuop_t;")

    for name, val in ALIAS_SIZES.items():
        lines.append(f"    localparam logic [1:0] ALIAS_SIZE_{name.upper()} = 2'd{val};")
    for name, val in ROUTES.items():
        lines.append(f"    localparam logic [2:0] ROUTE_{name.upper()} = 3'd{val};")
    for name, val in ACTIONS.items():
        lines.append(f"    localparam logic [2:0] ACTION_{name.upper()} = 3'd{val};")
    for name, val in SEQUENCES.items():
        lines.append(f"    localparam logic [2:0] SEQUENCE_{name.upper()} = 3'd{val};")
    for name, val in IMMEDIATES.items():
        lines.append(f"    localparam logic [2:0] IMMEDIATE_{name.upper()} = 3'd{val};")
    for name, val in OPERAND_KINDS.items():
        lines.append(f"    localparam logic [3:0] OPERAND_KIND_{name.upper()} = 4'd{val};")

    lines += [
        "    function automatic logic [1:0] opcode_data_size_bit(input logic [8:0] opcode);",
        "        case (opcode)",
        "            " + ", ".join(f"9'h{k:03X}" for k in DATA_SIZE_BIT0) + ": return 2'd1;",
        "            " + ", ".join(f"9'h{k:03X}" for k in DATA_SIZE_BIT3) + ": return 2'd2;",
        "            default: return 2'd0;",
        "        endcase",
        "    endfunction",
    ]
    lines.extend(_emit_immediate_helpers())
    lines += [
        "    typedef struct packed {",
        "        logic buffered_stores, flags_state, dynamic, valid, serial, md, wide, conditional;",
        "        logic [1:0] branch_kind;",
        "        logic [4:0] stores, loads, count;",
        "    } frontend_contract_t;",
        "    localparam int ENTRY_BITS = 72;",
        "    typedef struct packed {",
        "        logic [71:0] template_word;",
        "    } image_entry_t;",
        f"    localparam int SIMPLE_XLAT_ROWS = {simple_rows};",
        f"    localparam logic EVENT_DELIVERY_PRESENT = 1'b{int('RM_EVENT_DELIVERY' in entries)};",
        "    localparam logic [2:0] EVENT_DELIVERY_ROUTE = ROUTE_MSROM;",
        f"    localparam logic [15:0] EVENT_DELIVERY_ROW = 16'h{entries.get('RM_EVENT_DELIVERY', 0):04x};",
        f"    localparam logic [15:0] PM_EVENT_DELIVERY_ROW = 16'h{entries.get('PM_EVENT_DELIVERY', 0):04x};",
        f"    localparam logic [15:0] DESC_ASSIST_ROW = 16'h{entries.get('DESC_ASSIST', 0):04x};",
        f"    localparam logic [15:0] REP_ASSIST_ROW = 16'h{entries.get('REP_ASSIST', 0):04x};",
        f"    localparam logic [15:0] FP_ASSIST_ROW = 16'h{entries.get('FP_ASSIST', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_QUERY_FAIL = 16'h{entries.get('UIP_SEG_QUERY_FAIL', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_OUTER_CLEAR = 16'h{entries.get('UIP_SEG_OUTER_CLEAR', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_IDT_TASK_GATE = 16'h{entries.get('UIP_SEG_IDT_TASK_GATE', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_JMP_TASK_GATE = 16'h{entries.get('UIP_SEG_JMP_TASK_GATE', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_CALL_TASK_GATE = 16'h{entries.get('UIP_SEG_CALL_TASK_GATE', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_JMP_TSS = 16'h{entries.get('UIP_SEG_JMP_TSS', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_CALL_TSS = 16'h{entries.get('UIP_SEG_CALL_TSS', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_CALL_GATE = 16'h{entries.get('UIP_SEG_CALL_GATE', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_JMP_GATE = 16'h{entries.get('UIP_SEG_JMP_GATE', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_SAME_PRIV_GATE = 16'h{entries.get('UIP_SEG_SAME_PRIV_GATE', 0):04x};",
        f"    localparam logic [15:0] UIP_SEG_OUTER_RET = 16'h{entries.get('UIP_SEG_OUTER_RET', 0):04x};",
        f"    localparam logic [8:0] FPROM_IDX_PI = 9'h{fprom_idx_pi:03x};",
        "endpackage",
        "",
    ]
    return "\n".join(lines)


def _emit_fast_predicate(
    rows: list[dict],
    *,
    simple_only: bool,
    wire_name: str,
    comment: str,
    pred_fn,
) -> list[str]:
    hi = KEY_BITS - 9
    by_opcode: dict[tuple, list[int]] = {}
    for opcode in range(512):
        conds_set: set[tuple[int, int]] = set()
        for row in rows:
            contract = row["frontend_contract"]
            pair_el = (
                row["simple"]
                and (contract & 31) == 1
                and bool(contract & (1 << 21))
                and not (contract & ((1 << 20) | (1 << 22)))
            )
            if simple_only and not pair_el:
                continue
            if not pred_fn(row, contract, pair_el):
                continue
            conds_set.update(
                (cube.value >> 9, cube.mask >> 9)
                for cube in row["cubes"]
                if (opcode & (cube.mask & 511)) == (cube.value & 511)
            )
        if conds_set:
            compacted = _compact_cubes(list(conds_set), KEY_BITS)
            by_opcode.setdefault(compacted, []).append(opcode)

    oct_decls = ", ".join(f"{wire_name}_o{g}" for g in range(8))
    out = [
        f"        logic {oct_decls}, raw_{wire_name};",
        f'        (* keep = "true" *) logic {wire_name};',
        f"        // 15L: {comment}",
    ]
    for oct_idx in range(8):
        oct_lo = oct_idx * 64
        oct_hi = oct_lo + 64
        oct_arms: list[str] = []
        for conds, opcodes in by_opcode.items():
            sub_ops = [op for op in opcodes if oct_lo <= op < oct_hi]
            if not sub_ops:
                continue
            terms = []
            for v, m in conds:
                if m == 0:
                    terms = ["1'b1"]
                    break
                terms.append(f"((facts[{KEY_BITS - 1}:9] & {hi}'h{m:X}) == {hi}'h{v:X})")
            expr = " || ".join(terms)
            oct_arms.append(
                "                "
                + ", ".join(f"6'h{op & 0x3F:02X}" for op in sub_ops)
                + f": {wire_name}_o{oct_idx} = {expr};"
            )
        if not oct_arms:
            out.append(f"        assign {wire_name}_o{oct_idx} = 1'b0;")
        else:
            out += [
                "        always_comb begin",
                f"            {wire_name}_o{oct_idx} = 1'b0;",
                "            case (facts[5:0])",
                *oct_arms,
                "                default: begin end",
                "            endcase",
                "        end",
            ]
    out += [
        "        always_comb begin",
        "            case (facts[8:6])",
        *[f"                3'd{g}: raw_{wire_name} = {wire_name}_o{g};" for g in range(7)],
        f"                default: raw_{wire_name} = {wire_name}_o7;",
        "            endcase",
        "        end",
        f"        assign {wire_name} = facts_valid && raw_{wire_name};",
    ]
    return out


def _classifier_branch(rows: list[dict], *, simple_only: bool) -> list[str]:
    payloads: list[tuple] = []
    payload_ids: dict[tuple, int] = {}
    by_opcode: dict[tuple, list[int]] = {}
    for opcode in range(512):
        grouped: dict[int, list[tuple[int, int]]] = {}
        for row in rows:
            contract = row["frontend_contract"]
            pair_el = (
                row["simple"]
                and (contract & 31) == 1
                and bool(contract & (1 << 21))
                and not (contract & ((1 << 20) | (1 << 22)))
            )
            if simple_only and not pair_el:
                continue
            conds = [
                (cube.value >> 9, cube.mask >> 9)
                for cube in row["cubes"]
                if (opcode & (cube.mask & 511)) == (cube.value & 511)
            ]
            if not conds:
                continue
            key = (
                ROUTES[row["route"]],
                row["simple_row"] if simple_only else row["row"],
                contract,
                int(row["simple"]),
                row["imm"],
                int(row["units"]),
                int(row["needs_df"]),
                int(row["ram_only_loads"]),
                row["state_access"],
                SEQUENCES[row["sequence"]],
            )
            pid = payload_ids.get(key)
            if pid is None:
                pid = len(payloads) + 1
                payload_ids[key] = pid
                payloads.append(key)
            grouped.setdefault(pid, []).extend(conds)
        if grouped:
            matches = tuple(sorted((pid, _compact_cubes(cs, KEY_BITS)) for pid, cs in grouped.items()))
            by_opcode.setdefault(matches, []).append(opcode)

    id_bits = max(1, len(payloads).bit_length())
    hi = KEY_BITS - 9
    lines: list[str] = []

    fast_specs = [
        ("fast_matched", "direct 1-bit opcode match decode (bypasses payload_id).", lambda r, c, pe: True),
        ("fast_admitted", "direct 1-bit frontend admission decode.", lambda r, c, pe: bool(c & (1 << 21))),
        (
            "fast_short_xlat",
            "direct 1-bit short XLAT1/XLAT4 non-dynamic decode.",
            lambda r, c, pe: (r["route"] in ("xlat1", "xlat4")) and not bool(c & (1 << 22)) and (c & 31) <= 4,
        ),
        (
            "fast_short_xlat_2",
            "direct 1-bit <=2-Cuop XLAT1/XLAT4 non-dynamic decode (severs contract_slow on EXPAND_LANES==2).",
            lambda r, c, pe: (r["route"] in ("xlat1", "xlat4")) and not bool(c & (1 << 22)) and (c & 31) <= 2,
        ),
        ("fast_pair_el", "direct 1-bit simple-decoder pair eligibility.", lambda r, c, pe: bool(pe)),
        (
            "fast_prim_el",
            "direct 1-bit primary-decoder pair eligibility (non-branches and quiet relative Jcc).",
            lambda r, c, pe: (
                r["route"] in ("xlat1", "xlat4")
                and 0 < (c & 31) <= 4
                and bool(c & (1 << 21))
                and (not (c & (3 << 15)) or (((c >> 15) & 3) == 1 and bool(c & (1 << 17))))
                and not (c & ((1 << 20) | (1 << 22)))
            ),
        ),
        ("fast_route_0", "direct route[0] decode.", lambda r, c, pe: bool(ROUTES[r["route"]] & 1)),
        ("fast_route_1", "direct route[1] decode.", lambda r, c, pe: bool((ROUTES[r["route"]] >> 1) & 1)),
        ("fast_route_2", "direct route[2] decode.", lambda r, c, pe: bool((ROUTES[r["route"]] >> 2) & 1)),
        ("fast_imm_0", "direct immediate_kind[0] decode.", lambda r, c, pe: bool(r["imm"] & 1)),
        ("fast_imm_1", "direct immediate_kind[1] decode.", lambda r, c, pe: bool((r["imm"] >> 1) & 1)),
        ("fast_imm_2", "direct immediate_kind[2] decode.", lambda r, c, pe: bool((r["imm"] >> 2) & 1)),
        ("fast_bkind_0", "direct branch_kind[0] decode.", lambda r, c, pe: bool((c >> 15) & 1)),
        ("fast_bkind_1", "direct branch_kind[1] decode.", lambda r, c, pe: bool((c >> 16) & 1)),
        ("fast_bcond", "direct conditional-branch decode.", lambda r, c, pe: bool((c >> 17) & 1)),
        ("fast_bwide", "direct wide-branch decode.", lambda r, c, pe: bool((c >> 18) & 1)),
        ("fast_bserial", "direct serializing contract decode.", lambda r, c, pe: bool((c >> 20) & 1)),
        ("fast_dynamic", "direct dynamic-sequence contract decode (severs serial_contexts_ram WE).", lambda r, c, pe: bool((c >> 22) & 1)),
    ]
    max_row = max((r["simple_row"] if simple_only else r["row"]) for r in rows)
    row_bits = max(1, max_row.bit_length())
    for bit in range(row_bits):
        fast_specs.append(
            (
                f"fast_row_{bit}",
                f"direct row_index[{bit}] decode (bypasses 17-LUT payload_id -> case on MSROM ADDR).",
                lambda r, c, pe, b=bit, so=simple_only: bool(((r["simple_row"] if so else r["row"]) >> b) & 1),
            )
        )
    for wname, comment, pfn in fast_specs:
        lines.extend(
            _emit_fast_predicate(
                rows,
                simple_only=simple_only,
                wire_name=wname,
                comment=comment,
                pred_fn=pfn,
            )
        )

    lines += [
        f"        logic [{id_bits - 1}:0] payload_id;",
        "        frontend_contract_t contract_slow;",
        "        logic [2:0] route_slow, imm_slow;",
        "        logic [15:0] row_slow;",
        "        // 15L: encode opcode/ModR/M/prefix facts into compact payload ID for ROM row/MAR context.",
        "        always_comb begin",
        "            payload_id = '0;",
        "            if (facts_valid) begin",
        "                case (facts[8:0])",
    ]
    for matches, opcodes in by_opcode.items():
        lines.append("                    " + ", ".join(f"9'h{op:03X}" for op in opcodes) + ": begin")
        lines.append("                        unique0 case (1'b1)")
        for pid, conds in matches:
            tests = [f"((facts[{KEY_BITS - 1}:9] & {hi}'h{m:X}) == {hi}'h{v:X})" for v, m in conds]
            lines.append(f"                            ({' || '.join(tests)}): payload_id = {id_bits}'d{pid};")
        lines += ["                        endcase", "                    end"]
    lines += [
        "                    default: begin end",
        "                endcase",
        "            end",
        "        end",
        "        // 15L: decode compact payload ID into ROM row index and slow MAR context fields;",
        "        // drive all timing-critical Stage-15 outputs from direct 3-level fast predicates.",
        "        always_comb begin",
        "            form_id = '0;",
        "            route_slow = '0;",
        "            contract_slow = '0;",
        "            row_slow = '0;",
        "            simple_eligible = 1'b0;",
        "            imm_slow = '0;",
        "            uses_muldiv = 1'b0;",
        "            needs_df = 1'b0;",
        "            ram_only_loads = 1'b0;",
        "            state_access = '0;",
        "            sequence_profile = '0;",
        "            case (payload_id)",
    ]
    for pid, key in enumerate(payloads, 1):
        (
            route,
            row_idx,
            contract,
            simple,
            imm,
            units,
            needs_df,
            ram_only,
            state_acc,
            seq,
        ) = key
        lines += [
            f"                {id_bits}'d{pid}: begin",
            f"                    form_id = 16'd{pid};",
            f"                    contract_slow = frontend_contract_t'(25'h{contract:07x});",
            f"                    route_slow = 3'd{route};",
            f"                    row_slow = 16'd{row_idx};",
            f"                    simple_eligible = 1'b{simple};",
            f"                    imm_slow = 3'd{imm};",
            f"                    uses_muldiv = 1'b{units};",
            f"                    needs_df = 1'b{needs_df};",
            f"                    ram_only_loads = 1'b{ram_only};",
            f"                    state_access = 2'd{state_acc};",
            f"                    sequence_profile = 3'd{seq};",
            "                end",
        ]
    lines += [
        "                default: begin end",
        "            endcase",
        "            matched = fast_matched;",
        "            admitted = fast_admitted;",
        "            short_xlat = fast_short_xlat;",
        "            short_xlat_2 = fast_short_xlat_2;",
        "            pair_eligible = fast_pair_el;",
        "            primary_pair_eligible = fast_prim_el;",
        "            route = {fast_route_2, fast_route_1, fast_route_0};",
        f"            row_index = {{{16 - row_bits}'d0, " + ", ".join(f"fast_row_{b}" for b in range(row_bits - 1, -1, -1)) + "};",
        "            immediate_kind = {fast_imm_2, fast_imm_1, fast_imm_0};",
        "            contract = contract_slow;",
        "            contract.valid = fast_admitted;",
        "            contract.branch_kind = {fast_bkind_1, fast_bkind_0};",
        "            contract.conditional = fast_bcond;",
        "            contract.wide = fast_bwide;",
        "            contract.serial = fast_bserial;",
        "            contract.dynamic = fast_dynamic;",
        "        end",
        "`ifndef SYNTHESIS",
        "`ifndef XILINX_SIMULATOR",
        "        always_comb begin",
        "            if (!$isunknown({facts_valid, facts})) begin",
        "                assert (matched === (payload_id != '0))",
        '                    else $fatal(1, "decode_classify fast_matched mismatch");',
        "                assert (route === route_slow && row_index === row_slow && immediate_kind === imm_slow && contract === contract_slow)",
        '                    else $fatal(1, "decode_classify fast contract/route/row/imm mismatch");',
        "                assert (short_xlat === ((route_slow inside {3'd1, 3'd2}) && !contract_slow.dynamic && contract_slow.count <= 5'd4))",
        '                    else $fatal(1, "decode_classify fast_short_xlat mismatch");',
        "                assert (short_xlat_2 === ((route_slow inside {3'd1, 3'd2}) && !contract_slow.dynamic && contract_slow.count <= 5'd2))",
        '                    else $fatal(1, "decode_classify fast_short_xlat_2 mismatch");',
        "            end",
        "        end",
        "`endif",
        "`endif",
    ]
    return lines


def emit_classifier(rows: list[dict]) -> tuple[str, str]:
    """Emit decode_classify + simple_fast_detect SystemVerilog modules (validating disjoint cubes)."""
    # Verify pairwise disjointness per opcode
    for opcode in range(512):
        matches: list[tuple[str, list[tuple[int, int]]]] = []
        for row in rows:
            conds = [
                (cube.value >> 9, cube.mask >> 9)
                for cube in row["cubes"]
                if (opcode & (cube.mask & 511)) == (cube.value & 511)
            ]
            if conds:
                matches.append((row["name"], conds))
        for i, (n1, c1) in enumerate(matches):
            for n2, c2 in matches[i + 1:]:
                if any(((v1 ^ v2) & m1 & m2) == 0 for v1, m1 in c1 for v2, m2 in c2):
                    raise ValueError(f"Overlapping classifier forms '{n1}' and '{n2}' on opcode {opcode:03X}")

    cls_lines = [
        "// Generated by microcode/tools/build.py. Do not edit.",
        "module decode_classify",
        "    import z86_microcode_image_pkg::*;",
        "#(parameter bit SIMPLE_IMAGE = 0) (",
        "    input  logic facts_valid,",
        f"    input  logic [{KEY_BITS - 1}:0] facts,",
        "    output logic matched,",
        "    output logic [15:0] form_id,",
        "    output logic [2:0] route,",
        "    output logic [15:0] row_index,",
        "    output frontend_contract_t contract,",
        "    output logic simple_eligible,",
        "    output logic pair_eligible,",
        "    output logic primary_pair_eligible,",
        "    output logic admitted,",
        "    output logic short_xlat,",
        "    output logic short_xlat_2,",
        "    output logic [2:0] immediate_kind,",
        "    output logic uses_muldiv,",
        "    output logic needs_df,",
        "    output logic ram_only_loads,",
        "    output logic [1:0] state_access,",
        "    output logic [2:0] sequence_profile",
        ");",
        "    if (SIMPLE_IMAGE) begin : gen_simple",
    ]
    cls_lines.extend(_classifier_branch(rows, simple_only=True))
    cls_lines.append("    end else begin : gen_full")
    cls_lines.extend(_classifier_branch(rows, simple_only=False))
    cls_lines.append("    end")
    cls_lines += ["endmodule", ""]

    # simple_fast_detect (US5559974 Fig. 2 block 210)
    hi = KEY_BITS - 9
    sfd_by_opcode: dict[tuple, list[int]] = {}
    for opcode in range(512):
        conds_set: set[tuple[int, int]] = set()
        for row in rows:
            contract = row["frontend_contract"]
            el = (
                row["simple"]
                and (contract & 31) == 1
                and bool(contract & (1 << 21))
                and not (contract & ((1 << 20) | (1 << 22)))
            )
            if el:
                conds_set.update(
                    (cube.value >> 9, cube.mask >> 9)
                    for cube in row["cubes"]
                    if (opcode & (cube.mask & 511)) == (cube.value & 511)
                )
        if conds_set:
            sfd_by_opcode.setdefault(_compact_cubes(list(conds_set), KEY_BITS), []).append(opcode)

    if not sfd_by_opcode:
        sfd_sv = (
            "module simple_fast_detect\n"
            f"    (input logic [{KEY_BITS - 1}:0] facts, output logic eligible);\n"
            "    assign eligible = 1'b0;\n"
            "endmodule\n"
        )
    else:
        sfd_lines = [
            "// US5559974 Fig. 2 block 210: fast one-Cuop eligibility predicate.",
            "module simple_fast_detect",
            f"    (input logic [{KEY_BITS - 1}:0] facts, output logic eligible);",
            "    // 15: fast one-Cuop eligibility decode.",
            "    always_comb begin",
            "        eligible = 1'b0;",
            "        case (facts[8:0])",
        ]
        for conds, opcodes in sfd_by_opcode.items():
            tests = [f"((facts[{KEY_BITS - 1}:9] & {hi}'h{m:X}) == {hi}'h{v:X})" for v, m in conds]
            sfd_lines.append(
                "            "
                + ", ".join(f"9'h{op:03X}" for op in opcodes)
                + ": eligible = "
                + " || ".join(tests)
                + ";"
            )
        sfd_lines += ["            default: begin end", "        endcase", "    end", "endmodule", ""]
        sfd_sv = "\n".join(sfd_lines)

    return "\n".join(cls_lines), sfd_sv


def emit_table_reader(single_rows: int, xlat_rows: int, single_base: int) -> str:
    """Emit module cuop_tables (exact BRAM bank layout matching microsequencer.sv)."""
    count = single_base + single_rows
    depth = max(1, count)
    bits = max(1, (depth - 1).bit_length())
    xlat4_depth = max(1, xlat_rows)
    xlat4_bits = max(1, (xlat4_depth - 1).bit_length())
    pow2_single = (
        single_base > 0
        and (single_base & (single_base - 1)) == 0
        and single_rows <= single_base
        and bits >= 1
    )
    if pow2_single:
        if bits == 1:
            single_expr = "1'b1"
            xlat4_expr = "1'b0"
        else:
            single_expr = f"{{1'b1, {bits - 1}'(in_row)}}"
            xlat4_expr = f"{{1'b0, {bits - 1}'(in_row)}}"
    else:
        single_expr = f"{bits}'(in_row) + {bits}'({single_base})"
        xlat4_expr = f"{bits}'(in_row)"

    msrom_depth = MAX_MSROM_TRIADS
    msrom_abits = (msrom_depth - 1).bit_length()
    msrom_hi_bit = msrom_abits + 1  # in_row[msrom_hi_bit:2]
    msrom_decls = "\n".join(
        f'    (* rom_style = "block" *) logic [71:0] msrom_rows_{i} [0:{msrom_depth - 1}];\n'
        f'    (* rom_style = "block" *) logic [71:0] msrom_pre_{i} [0:{msrom_depth - 1}];'
        for i in range(3)
    )
    xlat_decls = "\n".join(
        [
            f'    (* rom_style = "block" *) logic [71:0] xlat_rows_0 [0:{depth - 1}];\n'
            f'    (* rom_style = "block" *) logic [71:0] xlat_pre_0 [0:{depth - 1}];'
        ]
        + [
            f'    (* rom_style = "block" *) logic [71:0] xlat_rows_{i} [0:{xlat4_depth - 1}];\n'
            f'    (* rom_style = "block" *) logic [71:0] xlat_pre_{i} [0:{xlat4_depth - 1}];'
            for i in range(1, 4)
        ]
    )
    reads = "\n".join(
        [f'        $readmemh({{IMAGE_DIR,"/msrom_rows_{i}.mem"}},msrom_rows_{i});' for i in range(3)]
        + [f'        $readmemh({{IMAGE_DIR,"/msrom_pre_{i}.mem"}},msrom_pre_{i});' for i in range(3)]
        + [f'        $readmemh({{IMAGE_DIR,"/xlat_rows_{i}.mem"}},xlat_rows_{i});' for i in range(4)]
        + [f'        $readmemh({{IMAGE_DIR,"/xlat_pre_{i}.mem"}},xlat_pre_{i});' for i in range(4)]
    )
    msrom_captures = "\n".join(
        f"            msrom_lane_q[{i}] <= msrom_rows_{i}[msrom_addr_row_{i}];\n"
        f"            msrom_pre_q[{i}] <= msrom_pre_{i}[msrom_addr_pre_{i}];"
        for i in range(3)
    )
    xlat_captures = "\n".join(
        [
            "            xlat_lane_q[0] <= xlat_rows_0[xlat_address];\n"
            "            xlat_pre_q[0] <= xlat_pre_0[xlat_address];"
        ]
        + [
            f"            xlat_lane_q[{i}] <= xlat_rows_{i}[xlat4_addr];\n"
            f"            xlat_pre_q[{i}] <= xlat_pre_{i}[xlat4_addr];"
            for i in range(1, 4)
        ]
    )
    addr_decls = "\n".join(
        f"    (* max_fanout = 8 *) logic [{msrom_abits - 1}:0] msrom_addr_row_{i};\n"
        f"    (* max_fanout = 8 *) logic [{msrom_abits - 1}:0] msrom_addr_pre_{i};"
        for i in range(3)
    )
    addr_assigns = "\n".join(
        f"    assign msrom_addr_row_{i} = in_row[{msrom_hi_bit}:2];\n"
        f"    assign msrom_addr_pre_{i} = in_row[{msrom_hi_bit}:2];"
        for i in range(3)
    )
    return f"""// Generated by microcode/tools/build.py. Do not edit.
// C7 Fig.7.10: synchronous MSROM/XLAT BRAM banks before alias expansion.
module cuop_tables #(parameter string IMAGE_DIR = ".") (
    input logic clk, reset, kill, in_valid,
    output logic in_ready,
    input logic [2:0] in_route,
    input logic [15:0] in_row, in_context,
    output logic out_valid,
    input logic out_ready,
    output logic out_error,
    output logic [15:0] out_context,
    output logic [2:0] out_route,
    output logic [3:0] out_mask,
    output logic [3:0][71:0] out_words,
    output logic [3:0][71:0] out_predecode,
    output logic [19:0] out_sequence,
    output logic [15:0] out_fallthrough
);
{msrom_decls}
{xlat_decls}
    (* rom_style = "block" *) logic [71:0] msrom_predecode [0:{msrom_depth - 1}];
    (* rom_style = "block" *) logic [23:0] xlat_predecode [0:{depth - 1}];
    logic [2:0][71:0] msrom_lane_q;
    logic [2:0][71:0] msrom_pre_q;
    logic [3:0][71:0] xlat_lane_q;
    logic [3:0][71:0] xlat_pre_q;
    logic [71:0] msrom_q;
    logic [23:0] xlat_q, selected;
{addr_decls}
    (* max_fanout = 8 *) logic [{msrom_abits - 1}:0] msrom_addr_seq;
    logic [{bits - 1}:0] xlat_address;
    logic [{xlat4_bits - 1}:0] xlat4_addr;
    (* max_fanout = 16 *) logic [2:0] out_route_q;
    (* max_fanout = 16 *) logic [15:0] row_q;
    assign out_route = out_route_q;
    logic [2:0] next_slot;
    logic row_legal;
{addr_assigns}
    assign msrom_addr_seq = in_row[{msrom_hi_bit}:2];
    assign xlat4_addr = {xlat4_bits}'(in_row);
    initial begin
{reads}
        $readmemh({{IMAGE_DIR,"/msrom_predecode.mem"}},msrom_predecode);
        $readmemh({{IMAGE_DIR,"/xlat_predecode.mem"}},xlat_predecode);
    end
    // 15: choose the XLAT bank address and validate the requested native address.
    always_comb begin
        row_legal = 1'b0;
        xlat_address = {xlat4_expr};
        case (in_route)
            3'd1: begin
                row_legal = int'(in_row) < {single_rows};
                xlat_address = {single_expr};
            end
            3'd2,3'd4: begin
                row_legal = int'(in_row) < {xlat_rows};
                xlat_address = {xlat4_expr};
            end
            3'd3: row_legal = in_row[15:{msrom_hi_bit + 1}] == 0 && in_row[1:0] != 3;
            default: begin end
        endcase
    end
    assign in_ready = !reset && (!out_valid || out_ready);
    // 15 -> 16: unconditional BRAM reads (`EN = 1'b1`) sever late `out_ready` (`collection_ready`)
    // from all 16 RAMB36E2 `EN` pins; a 1-entry FF skid holds the selected row across stalls.
    always_ff @(posedge clk) begin
{msrom_captures}
{xlat_captures}
            msrom_q <= msrom_predecode[msrom_addr_seq];
            xlat_q <= xlat_predecode[xlat_address];
    end
    (* max_fanout = 20 *) logic skid_valid_q;
    (* extract_reset = "no" *) logic [3:0][71:0] skid_words_q, skid_pre_q;
    (* extract_reset = "no" *) logic [23:0]      skid_seq_q;
    logic [3:0][71:0]         bram_words, bram_pre;
    logic [23:0]              bram_seq;
    // 16: select MSROM vs XLAT bank from live BRAM outputs before skid mux.
    always_comb begin
        bram_seq = xlat_q;
        bram_words = '0;
        bram_pre = '0;
        if (out_route_q == 3'd3) begin
            case (row_q[1:0])
                0: begin bram_seq = msrom_q[23:0]; bram_words[2:0] = msrom_lane_q[2:0]; bram_pre[2:0] = msrom_pre_q[2:0]; end
                1: begin bram_seq = msrom_q[47:24]; bram_words[1:0] = msrom_lane_q[2:1]; bram_pre[1:0] = msrom_pre_q[2:1]; end
                2: begin bram_seq = msrom_q[71:48]; bram_words[0] = msrom_lane_q[2]; bram_pre[0] = msrom_pre_q[2]; end
                default: bram_seq = '0;
            endcase
        end else begin
            bram_words = xlat_lane_q;
            bram_pre = xlat_pre_q;
            if (out_route_q == 3'd1) begin
                bram_words[3:1] = '0;
                bram_pre[3:1] = '0;
            end
        end
    end
    // 16: capture selected BRAM output into 1-entry skid on first stall beat (`out_valid && !out_ready`).
    always_ff @(posedge clk) begin
        if (out_valid && !out_ready && !skid_valid_q) begin
            skid_words_q <= bram_words;
            skid_pre_q   <= bram_pre;
            skid_seq_q   <= bram_seq;
        end
    end
    // 15 -> 16: reset/kill clears ownership independently of the ROM payload.
    // T6: capture out_error/out_context/out_route_q/row_q unconditionally on `in_ready`
    // (no `in_valid` on CE, no `reset || kill` on /R in synthesis) to sever `rat_clear`
    // and `resume_matches` from the 20-replica `out_route_q` / `row_q` control pins.
    always_ff @(posedge clk) begin
        if (reset || kill) begin
            out_valid    <= 0;
            skid_valid_q <= 0;
        end else begin
            if (out_valid && !out_ready)
                skid_valid_q <= 1'b1;
            else if (out_ready)
                skid_valid_q <= 1'b0;
            if (in_ready)
                out_valid <= in_valid;
        end
    end
    always_ff @(posedge clk) begin
`ifndef SYNTHESIS
        if (reset || kill) begin
            out_error    <= 0;
            out_context  <= 0;
            out_route_q  <= 0;
            row_q        <= 0;
        end else
`endif
        if (in_ready) begin
            out_error   <= !row_legal;
            out_context <= in_context;
            out_route_q <= in_route;
            row_q       <= in_row;
        end
    end
    // 16: mux skid vs live BRAM output, align pure-word predecode.
    always_comb begin
        selected      = skid_valid_q ? skid_seq_q   : bram_seq;
        out_words     = skid_valid_q ? skid_words_q : bram_words;
        out_predecode = skid_valid_q ? skid_pre_q   : bram_pre;
        out_mask = selected[3:0];
        out_sequence = selected[23:4];
        next_slot = {{1'b0,row_q[1:0]}};
        case (out_mask)
            4'b0001: next_slot = next_slot + 3'd1;
            4'b0011: next_slot = next_slot + 3'd2;
            4'b0111: next_slot = next_slot + 3'd3;
            default: begin end
        endcase
        out_fallthrough = row_q + 16'd1;
        if (out_route_q == 3'd3)
            out_fallthrough = next_slot == 3 ? {{row_q[15:2] + 14'd1,2'b00}} : {{row_q[15:2],next_slot[1:0]}};
        if (out_error || !out_valid) begin
            out_mask = '0;
            out_sequence = '0;
        end
    end
endmodule
"""


def _pack_entry24(mask: int, action: int, target: int) -> int:
    return (1 << 23) | ((action & 7) << 20) | ((target & 0xFFFF) << 4) | (mask & 0xF)


def _checked_predecode(word: int, where: str) -> int:
    if word == 0:
        return 0
    c = isa.CuopWord.unpack(word)
    # Dynamic 400h/OA_OP|OA_DSZ and 660h/OA_OP are expanded at runtime in alias_mux (pre=0).
    if (c.opcode == 0x400 and c.oa == 6) or (c.opcode == 0x660 and c.oa == 2):
        return 0
    pre = predecode_cuop_word(word)
    valid = (pre >> 67) & 1
    fields_ok = (pre >> 66) & 1
    if not (valid and fields_ok):
        raise ValueError(
            f"Cuop failed RTL issue_pkg field check at {where}: {c} (pre={pre:#018x})"
        )
    return pre


def build_artifacts(
    program: AssembledProgram,
    forms: list[CompiledForm],
) -> dict[str, str]:
    """Build all RTL SystemVerilog and .mem artifacts from assembled MSROM + XLAT forms."""
    # 1. Populate 4096-triad MSROM banks & msrom_predecode
    msrom_rows = [[0] * MAX_MSROM_TRIADS for _ in range(3)]
    msrom_pre = [[0] * MAX_MSROM_TRIADS for _ in range(3)]
    msrom_seq = [0] * MAX_MSROM_TRIADS
    rom_by_uip: dict[int, int] = {}

    for t in program.triads:
        valid_lanes = t.mask.bit_length()
        for lane in range(3):
            w = t.words[lane]
            msrom_rows[lane][t.index] = w
            msrom_pre[lane][t.index] = _checked_predecode(w, f"MSROM triad {t.index} (uIP {t.uip + lane:#x}, labels={t.labels})")
            if lane < valid_lanes:
                rom_by_uip[t.uip + lane] = w

        # Build 3x24-bit entry predecode for slots 0, 1, 2 purely from Cuop words
        slots24 = [0, 0, 0]
        for s_slot in range(valid_lanes):
            act = ACTION_NEXT
            tgt = 0
            end_k = valid_lanes - 1
            for k in range(s_slot, valid_lanes):
                k_act, k_tgt = cuop_stop(t.words[k])
                if k_act != ACTION_NEXT:
                    end_k = k
                    act = k_act
                    tgt = k_tgt
                    break
            lcnt = end_k - s_slot + 1
            slots24[s_slot] = _pack_entry24((1 << lcnt) - 1, act, tgt)
        msrom_seq[t.index] = (slots24[2] << 48) | (slots24[1] << 24) | slots24[0]

    # Build-time invariant: every MSROM slot that can fall through (NEXT/BRANCH/LOOP)
    # MUST have a non-empty Cuop at its hardware out_fallthrough uIP.
    for t in program.triads:
        valid_lanes = t.mask.bit_length()
        for s_slot in range(valid_lanes):
            e24 = (msrom_seq[t.index] >> (24 * s_slot)) & 0xFFFFFF
            lmask = e24 & 0xF
            act = (e24 >> 20) & 0x7
            if act in (ACTION_NEXT, ACTION_BRANCH, ACTION_LOOP):
                lcnt = lmask.bit_length()
                term_op = isa.unpack_cuop(t.words[s_slot + lcnt - 1]).opcode
                if term_op in (0x290, 0x2D0):
                    continue  # Unconditional indirect micro-jump (U_JMP_INDIR) never falls through
                next_slot = s_slot + lcnt
                ft_uip = ((t.index + 1) * 4) if next_slot == 3 else (t.index * 4 + next_slot)
                if ft_uip not in rom_by_uip:
                    raise ValueError(
                        f"MSROM fallthrough into empty slot: from uIP {t.uip + s_slot:#x} "
                        f"(triad {t.index}, slot {s_slot}, labels={t.labels}, act={act}) -> {ft_uip:#x}"
                    )

    # 2. Deduplicate XLAT1, XLAT4/XLAT4_THEN_MSROM, and SIMPLE_XLAT banks & derive contracts
    xlat1_rows: list[tuple[int, int]] = []  # (word0, entry24)
    xlat1_idx: dict[tuple[int, int], int] = {}
    xlat4_rows: list[tuple[tuple[int, int, int, int], int]] = []  # ((w0..w3), entry24)
    xlat4_idx: dict[tuple[tuple[int, int, int, int], int], int] = {}
    simple_words: list[int] = [0]
    simple_idx: dict[int, int] = {0: 0}

    classifier_rows: list[dict] = []
    forms_meta: list[dict] = []

    for idx, cf in enumerate(forms, 1):
        contract: FormContract = derive_contract(cf, rom_by_uip)
        packed = contract.packed
        route = cf.form.route

        if route == "msrom":
            assert cf.entry_uip is not None
            row_index = cf.entry_uip
        elif route == "xlat1":
            w0 = cf.words[0]
            e24 = _pack_entry24(0b0001, ACTION_END, 0)
            key = (w0, e24)
            row_index = xlat1_idx.get(key)
            if row_index is None:
                row_index = len(xlat1_rows)
                xlat1_idx[key] = row_index
                xlat1_rows.append(key)
        else:
            # xlat4 or xlat4_then_msrom
            padded = tuple(cf.words + [0] * (4 - len(cf.words)))
            mask = (1 << len(cf.words)) - 1
            if route == "xlat4_then_msrom":
                assert cf.cont_uip is not None
                e24 = _pack_entry24(mask, ACTION_GOTO, cf.cont_uip)
            elif cf.form.fallthrough and cuop_stop(cf.words[-1])[0] == ACTION_BRANCH:
                b_act, b_tgt = cuop_stop(cf.words[-1])
                e24 = _pack_entry24(mask, b_act, b_tgt)
            else:
                e24 = _pack_entry24(mask, ACTION_END, 0)
            key4 = (padded, e24)
            row_index = xlat4_idx.get(key4)
            if row_index is None:
                row_index = len(xlat4_rows)
                xlat4_idx[key4] = row_index
                xlat4_rows.append(key4)

        simple = (route == "xlat1") and not (packed & ((1 << 19) | (1 << 20) | (1 << 22) | (1 << 23)))
        if simple:
            w0 = cf.words[0]
            s_row = simple_idx.get(w0)
            if s_row is None:
                s_row = len(simple_words)
                simple_idx[w0] = s_row
                simple_words.append(w0)
        else:
            s_row = 0

        classifier_rows.append(
            {
                "id": idx,
                "name": cf.form.name,
                "route": route,
                "row": row_index,
                "simple_row": s_row,
                "cubes": cf.cubes,
                "frontend_contract": packed,
                "simple": simple,
                "imm": IMMEDIATES[cf.form.imm],
                "units": bool(packed & (1 << 19)),
                "needs_df": contract.needs_df,
                "ram_only_loads": contract.ram_only_loads,
                "state_access": contract.state_access,
                "sequence": cf.form.sequence,
            }
        )
        forms_meta.append(
            {
                "name": cf.form.name,
                "route": route,
                "row": row_index,
                "simple_row": s_row,
                "sequence": cf.form.sequence,
                "contract": f"0x{packed:07x}",
                "entry_uip": cf.entry_uip,
                "cont_uip": cf.cont_uip,
            }
        )

    # 3. Assemble XLAT bank memories
    xlat4_count = max(1, len(xlat4_rows))
    single_count = max(1, len(xlat1_rows))
    pow2_base = 1 << (xlat4_count - 1).bit_length()
    single_base = pow2_base if single_count <= pow2_base and (pow2_base + single_count) <= 4096 else xlat4_count
    total_xlat0 = single_base + single_count

    xlat_lane = [[0] * total_xlat0] + [[0] * xlat4_count for _ in range(3)]
    xlat_pre = [[0] * total_xlat0] + [[0] * xlat4_count for _ in range(3)]
    xlat_seq = [0] * total_xlat0

    for i, (words4, e24) in enumerate(xlat4_rows):
        for lane in range(4):
            w = words4[lane]
            xlat_lane[lane][i] = w
            xlat_pre[lane][i] = _checked_predecode(w, f"XLAT4 row {i} lane {lane}")
        xlat_seq[i] = e24

    for i, (w0, e24) in enumerate(xlat1_rows):
        idx0 = single_base + i
        xlat_lane[0][idx0] = w0
        xlat_pre[0][idx0] = _checked_predecode(w0, f"XLAT1 row {i}")
        xlat_seq[idx0] = e24

    # 4. Emit SV & .mem artifacts
    decode_classify_sv, simple_fast_sv = emit_classifier(classifier_rows)
    artifacts: dict[str, str] = {}
    artifacts["microcode_pkg.sv"] = emit_microcode_pkg(
        len(simple_words),
        program.entries,
        fprom_idx_pi=program.fprom.symbols.get("FP_PI", 0),
    )
    artifacts["decode_classify.sv"] = decode_classify_sv + simple_fast_sv
    artifacts["microcode_tables.sv"] = emit_table_reader(single_count, xlat4_count, single_base)

    for lane in range(3):
        artifacts[f"msrom_rows_{lane}.mem"] = _hex_lines(msrom_rows[lane], 72)
        artifacts[f"msrom_pre_{lane}.mem"] = _hex_lines(msrom_pre[lane], 72)
    artifacts["msrom_predecode.mem"] = _hex_lines(msrom_seq, 72)

    for lane in range(4):
        artifacts[f"xlat_rows_{lane}.mem"] = _hex_lines(xlat_lane[lane], 72)
        artifacts[f"xlat_pre_{lane}.mem"] = _hex_lines(xlat_pre[lane], 72)
    artifacts["xlat_predecode.mem"] = _hex_lines(xlat_seq, 24)

    artifacts["simple_xlat.mem"] = _hex_lines(simple_words, 72)
    artifacts["simple_xlat_predecode.mem"] = _hex_lines(
        [predecode_cuop_word(w) if w else 0 for w in simple_words], 72
    )
    artifacts["crom.mem"] = _hex_lines(program.crom, 64)
    artifacts["fprom.mem"] = _hex_lines(list(program.fprom.words), 86)

    artifacts["native_forms.json"] = json.dumps(forms_meta, indent=2) + "\n"
    artifacts["native_coverage.json"] = json.dumps(
        {
            "forms": len(forms),
            "msrom_triads": len(program.triads),
            "xlat1_rows": len(xlat1_rows),
            "xlat4_rows": len(xlat4_rows),
            "simple_xlat_rows": len(simple_words),
            "crom_used": sum(1 for v in program.crom if v != 0) + 1,
            "fprom_used": len(program.fprom.symbols),
        },
        indent=2,
    ) + "\n"

    manifest = {
        "format": "open",
        "origin": "microcode (clean-room open-source MSROM/CROM/FPROM)",
        "entries": {k: f"0x{v:04x}" for k, v in sorted(program.entries.items())},
        "msrom_triads": len(program.triads),
        "forms": len(forms),
        "xlat1_base": single_base,
        "xlat1_rows": len(xlat1_rows),
        "xlat4_rows": len(xlat4_rows),
        "simple_xlat_rows": len(simple_words),
        "artifacts": {
            k: hashlib.sha256(v.encode()).hexdigest() for k, v in sorted(artifacts.items())
        },
    }
    artifacts["manifest.json"] = json.dumps(manifest, indent=2, sort_keys=True) + "\n"
    return artifacts


def write_artifacts(artifacts: dict[str, str], out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    for name, content in sorted(artifacts.items()):
        path = out_dir / name
        if path.exists() and path.read_text() == content:
            continue
        path.write_text(content)
