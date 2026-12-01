"""Clean-room unified XLAT + MSROM + macro parser and materializer for z86.

Parses domain-grouped unified .asm files containing:
  - .const NAME = VALUE               (64-bit CROM constants, auto-deduplicated)
  - .entry ROLE LABEL                 (hardware entry point bindings)
  - .macro NAME ... .endmacro         (parameterized reusable Cuop macros)
  - @inst <name> op=... [TAGS]        (x86 instruction entries, stackable)
  - [MS] [label: | -> label]          (explicit XLAT4 -> MSROM handoff boundary)
  - MSROM labels, Cuops, .end/.goto   (continuous MSROM routines)

Zero dependencies on any external or vendor ROM.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import re

from . import isa
from .assembler import ACTION_NEXT, OpenAssembler, ParsedInstr
from .xlat import CompiledForm, XlatForm, cuop_stop

CONSTANTS = {
    "NONE": 0, "ARITH": 1, "CF": 2, "CF_OF": 3, "ZF": 4, "OF_ZF": 5, "NO_CF": 6,
    "AF_CF": 7, "PF_ZF_CF": 8, "SF_ZF_PF": 9, "X87_CC": 10,
    "ES": 1, "CS": 2, "SS": 3, "DS": 4, "FS": 5, "GS": 6, "MACRO_SEG": 0,
    "O": 0, "NO": 1, "B": 2, "C": 2, "NAE": 2, "NB": 3, "NC": 3, "AE": 3,
    "E": 4, "Z": 4, "NE": 5, "NZ": 5, "BE": 6, "NA": 6, "NBE": 7, "A": 7,
    "S": 8, "NS": 9, "P": 10, "PE": 10, "NP": 11, "PO": 11,
    "L": 12, "NGE": 12, "NL": 13, "GE": 13, "LE": 14, "NG": 14, "NLE": 15, "G": 15,
    "CC": 16,
}

SIZE_ALIASES = {"OPSZ", "ASZ", "SASZ"}

ROUTE_TAGS = {
    "SIMPLE": "xlat1",
    "XLAT1": "xlat1",
    "XLAT4": "xlat4",
    "ENTRY": "msrom",
}

SEQUENCE_TAGS = {
    "ORDINARY": "ordinary",
    "FRAME_ATOMIC": "frame_atomic",
    "FRAME_SS_PREFIX": "frame_ss_prefix",
    "FRAME_DYNAMIC": "frame_dynamic",
    "REP": "rep",
    "ATOMIC_RMW": "atomic_rmw",
    "INTERRUPT": "interrupt",
    "MICROCODE": "microcode",
    "SERIAL": "microcode",
}


@dataclass
class MacroDef:
    name: str
    params: dict[str, tuple[str, tuple[int, ...]]] = field(default_factory=dict)
    body: list[str] = field(default_factory=list)


@dataclass
class PendingInstForm:
    form: XlatForm
    macro_uses: list[tuple[str, dict[str, str]]] = field(default_factory=list)
    inline_lines: list[str] = field(default_factory=list)
    msrom_label: str | None = None


def _strip_comment(raw: str) -> str:
    for marker in (";", "//"):
        idx = raw.find(marker)
        if idx != -1:
            raw = raw[:idx]
    return raw.strip()


def _eval_expr(expr: str, env: dict[str, int]) -> int:
    ns = dict(CONSTANTS)
    ns.update(env)
    return int(eval(expr, {"__builtins__": {}}, ns))


def _expand_conditionals(lines: list[str], env: dict[str, int]) -> list[str]:
    out: list[str] = []
    stack: list[tuple[bool, bool]] = []
    for line in lines:
        if line.startswith(".if "):
            parent = all(a and b for a, b in stack) if stack else True
            cond = bool(_eval_expr(line[4:], env)) if parent else False
            stack.append((parent, cond))
        elif line == ".else":
            parent, taken = stack.pop()
            stack.append((parent, parent and not taken))
        elif line == ".endif":
            stack.pop()
        else:
            if all(a and b for a, b in stack):
                out.append(line)
    if stack:
        raise ValueError("Unclosed .if in .macro")
    return out


def _apply_macro_mods(
    word: int,
    *,
    stack_disp: int | None = None,
    stack_stride: int | None = None,
    mem_segment: int | None = None,
    far_selector: bool = False,
    dsz_override: int | None = None,
    high_override: int | None = None,
    cc_override: int | str | None = None,
    m_imm_fold: int | None = None,
) -> tuple[int, bool]:
    """Fold macro modifiers cleanly into a 72-bit CuopWord."""
    c = isa.CuopWord.unpack(word)
    d = {
        "opcode": c.opcode, "dst": c.dst, "src1": c.src1, "src2": c.src2,
        "oa": c.oa, "ia": c.ia, "imm": c.imm, "seg": c.seg,
        "u1": c.u1, "u2": c.u2, "flow": c.flow,
    }
    used_m_imm = False

    if m_imm_fold is not None and d["ia"] == isa.IA_INST_S2 and d["imm"] == 0:
        if (d["opcode"] & 0xC7F) == 0x400 and d["src1"] == 0 and d["src2"] == 0:
            d["ia"] = isa.IA_LITERAL_S2
            d["imm"] = m_imm_fold & 0x1FF
            used_m_imm = True

    if far_selector:
        d["ia"] = isa.IA_INST2_S2
        d["imm"] = 0x008

    if dsz_override is not None:
        dsz_bits = {8: 0x080, 16: 0x100, 32: 0x200}[dsz_override]
        d["opcode"] = (d["opcode"] & ~0x380) | dsz_bits

    if high_override is not None:
        d["opcode"] = 0x161 if high_override == 16 else 0x160

    if cc_override is not None:
        if cc_override == "CC":
            d["opcode"] = d["opcode"] & ~0xF
            d["oa"] |= isa.OA_OP
        else:
            d["opcode"] = (d["opcode"] & ~0xF) | (int(cc_override) & 0xF)

    if stack_disp is not None or stack_stride is not None:
        delta = stack_disp if stack_stride is None else stack_stride
        assert delta is not None
        d["seg"] = isa.LSEG["SS"]
        d["u1"] = 0
        if delta != 0:
            d["ia"] = isa.IA_LITERAL_S1
            d["imm"] = delta & 0x1FF
        else:
            d["ia"] = isa.IA_ZERO_OFFSET
            d["imm"] = 0
        if stack_stride is not None:
            d["oa"] |= isa.OA_SCALE
            d["opcode"] |= 0x10

    if mem_segment is not None:
        if mem_segment == 0:
            d["u1"] = 1
        else:
            d["seg"] = mem_segment + 7
            d["u1"] = 0

    return isa.CuopWord(**d).pack(), used_m_imm


def expand_macro(
    name: str,
    macros: dict[str, MacroDef],
    asm: OpenAssembler,
    bindings: dict[str, str],
    labels: dict[str, int] | None = None,
    depth: int = 0,
) -> tuple[list[int], str | None]:
    """Expand a named .macro into (encoded_72b_words, optional_msrom_label)."""
    if depth > 16:
        raise ValueError(f"Recursive .macro expansion in {name}")
    if name not in macros:
        raise ValueError(f"Unknown .macro '{name}'")
    mdef = macros[name]

    supplied = dict(bindings)
    m_imm_fold: int | None = None
    if "M_IMM" in supplied:
        m_imm_fold = int(supplied.pop("M_IMM"), 0)

    env: dict[str, int] = {}
    str_env: dict[str, str] = {}
    cc_param_is_alias: dict[str, bool] = {}
    for k, v_tok in supplied.items():
        if k in SIZE_ALIASES:
            val = int(v_tok, 0)
            env[k] = val
            if k == "OPSZ":
                env["OPBYTES"] = val // 8
            continue
        if k not in mdef.params:
            raise ValueError(f"{name}: unknown parameter '{k}'")
        kind, choices = mdef.params[k]
        if kind == "condition" and v_tok == "CC":
            cc_param_is_alias[k] = True
            env[k] = 16
            str_env[k] = "CC"
        elif kind == "reg":
            str_env[k] = v_tok
        elif kind == "literal" and v_tok == "M_IMM":
            str_env[k] = "M_IMM"
        else:
            val = _eval_expr(v_tok, {})
            if choices and val not in choices:
                raise ValueError(f"{name}: {k}={val} not in {choices}")
            env[k] = val
            str_env[k] = str(val)

    for req_k in mdef.params:
        if req_k not in supplied:
            raise ValueError(f"{name}: missing required parameter '{req_k}'")

    body = _expand_conditionals(mdef.body, env)
    pending: dict[str, str] = {}
    words: list[int] = []
    msrom_label: str | None = None

    for raw_code in body:
        code = raw_code
        if code.startswith(".expand "):
            parts = code.split()
            child_name = parts[1]
            child_binds: dict[str, str] = {}
            for tok in parts[2:]:
                ck, cv = tok.split("=", 1)
                cv_sub = re.sub(r"\$\(([^)]+)\)", lambda m: str(_eval_expr(m.group(1), env)), cv)
                cv_sub = re.sub(
                    r"\$([A-Z][A-Z0-9_]*)",
                    lambda m: str_env.get(m.group(1), str(env.get(m.group(1), m.group(0)))),
                    cv_sub,
                )
                child_binds[ck] = cv_sub
            c_words, c_msrom = expand_macro(child_name, macros, asm, child_binds, labels, depth + 1)
            words.extend(c_words)
            if c_msrom is not None:
                msrom_label = c_msrom
            continue

        m_ms_arrow = re.fullmatch(r"\[MS\]\s*->\s*([A-Za-z_][A-Za-z0-9_]*)", code)
        if m_ms_arrow:
            msrom_label = m_ms_arrow.group(1)
            continue

        if code.startswith((".dsz ", ".high ", ".cc ", ".stack ", ".segment ", ".literal ")):
            dk, dv = code.split(None, 1)
            pending[dk[1:]] = dv.strip()
            continue

        def _sub_param(m: re.Match[str]) -> str:
            pk = m.group(1)
            if pk in str_env:
                return str_env[pk]
            if pk in env:
                return str(env[pk])
            raise ValueError(f"{name}: unbound macro parameter '${pk}' in '{code}'")

        code_sub = re.sub(
            r"#\$([A-Z][A-Z0-9_]*)",
            lambda m: "M_IMM" if str_env.get(m.group(1)) == "M_IMM" else "#" + _sub_param(m),
            code,
        )
        code_sub = re.sub(r"#\$\(([^)]+)\)", lambda m: "#" + str(_eval_expr(m.group(1), env)), code_sub)
        code_sub = re.sub(r"\$\(([^)]+)\)", lambda m: str(_eval_expr(m.group(1), env)), code_sub)
        code_sub = re.sub(r"\$([A-Z][A-Z0-9_]*)", _sub_param, code_sub)

        parsed = asm.parse_cuop(code_sub, source_file=f"macro:{name}")
        w = asm.encode_parsed(parsed, labels)

        stack_disp: int | None = None
        stack_stride: int | None = None
        mem_segment: int | None = None
        far_selector = False
        dsz_override: int | None = None
        high_override: int | None = None
        cc_override: int | str | None = None

        if "stack" in pending:
            st = pending["stack"]
            if st == "OPBYTES":
                stack_stride = 1
            elif st == "-OPBYTES":
                stack_stride = -1
            elif "OPBYTES" in st and "OPBYTES" not in env:
                m_st = re.fullmatch(r"([+-]?\d*)\s*\*?\s*OPBYTES", st)
                if not m_st:
                    raise ValueError(f"{name}: unsupported stack stride '{st}'")
                coef = m_st.group(1)
                stack_stride = 1 if coef in ("", "+") else (-1 if coef == "-" else int(coef))
            else:
                stack_disp = _eval_expr(st, env)
        if "segment" in pending:
            sv = pending["segment"]
            sv_sub = re.sub(r"\$([A-Z][A-Z0-9_]*)", _sub_param, sv)
            mem_segment = _eval_expr(sv_sub, env)
        if "literal" in pending:
            if pending["literal"] == "FAR_SELECTOR":
                far_selector = True
        if "dsz" in pending:
            dk = pending["dsz"]
            if dk in env:
                dsz_override = env[dk]
        if "high" in pending:
            hk = pending["high"]
            if hk in env:
                high_override = env[hk]
        if "cc" in pending:
            ck = pending["cc"]
            pk = ck[1:] if ck.startswith("$") else ck
            if pk == "CC" or cc_param_is_alias.get(pk):
                cc_override = "CC"
            elif pk in env:
                cc_override = env[pk]
            else:
                cc_override = _eval_expr(ck, env)

        w, _ = _apply_macro_mods(
            w,
            stack_disp=stack_disp,
            stack_stride=stack_stride,
            mem_segment=mem_segment,
            far_selector=far_selector,
            dsz_override=dsz_override,
            high_override=high_override,
            cc_override=cc_override,
            m_imm_fold=m_imm_fold,
        )
        pending.clear()
        words.append(w)

    return words, msrom_label


def _parse_kv_attrs(tokens: list[str], loc: str) -> dict[str, str]:
    attrs: dict[str, str] = {}
    for tok in tokens:
        if "=" not in tok:
            raise ValueError(f"{loc}: expected key=value, got '{tok}'")
        k, v = tok.split("=", 1)
        attrs[k] = v
    return attrs


def _parse_op_spec(op_spec: str, explicit_group: str | None, loc: str) -> tuple[str, int | None]:
    """Parse op=<hex>[/<mask_or_grp>][/<grp>] cleanly into (opcode_str, group_int_or_None)."""
    parts = op_spec.split("/")
    group: int | None = None
    if len(parts) == 1:
        opcode = parts[0]
    elif len(parts) == 2:
        if len(parts[1]) == 1 and parts[1] in "01234567":
            opcode = parts[0]
            group = int(parts[1])
        else:
            opcode = op_spec
    elif len(parts) == 3:
        opcode = f"{parts[0]}/{parts[1]}"
        if len(parts[2]) != 1 or parts[2] not in "01234567":
            raise ValueError(f"{loc}: invalid group in op='{op_spec}'")
        group = int(parts[2])
    else:
        raise ValueError(f"{loc}: invalid op spec '{op_spec}'")

    if explicit_group is not None and explicit_group != "none":
        eg = int(explicit_group)
        if group is not None and group != eg:
            raise ValueError(f"{loc}: conflicting group={eg} and op='{op_spec}'")
        group = eg
    return opcode, group


def _parse_inst_header(line: str, loc: str) -> tuple[XlatForm, str | None]:
    """Parse `@inst <name> op=... [attrs...] [TAGS] [-> target_label]`."""
    rest = line[len("@inst"):].strip()

    # Optional trailing `-> label`
    arrow_label: str | None = None
    m_arrow = re.search(r"\s*->\s*([A-Za-z_][A-Za-z0-9_]*)\s*$", rest)
    if m_arrow:
        arrow_label = m_arrow.group(1)
        rest = rest[: m_arrow.start()].strip()

    # Optional `[TAG1, TAG2, ...]` bracket group
    route = "xlat4"
    sequence = "ordinary"
    m_tags = re.search(r"\[([^\]]+)\]\s*$", rest)
    if m_tags:
        for raw_tag in re.split(r"[,\s]+", m_tags.group(1).strip()):
            if not raw_tag:
                continue
            tag = raw_tag.upper()
            if tag in ROUTE_TAGS:
                route = ROUTE_TAGS[tag]
            elif tag in SEQUENCE_TAGS:
                sequence = SEQUENCE_TAGS[tag]
            else:
                raise ValueError(f"{loc}: unknown @inst tag '{raw_tag}'")
        rest = rest[: m_tags.start()].strip()

    parts = rest.split()
    if len(parts) < 2:
        raise ValueError(f"{loc}: @inst requires <name> and op=<hex>: {line}")
    name = parts[0]
    attrs = _parse_kv_attrs(parts[1:], loc)

    op_spec = attrs.get("op") or attrs.get("opcode")
    if not op_spec:
        raise ValueError(f"{loc}: @inst '{name}' missing op=<hex>")
    opcode, group_val = _parse_op_spec(op_spec, attrs.get("group"), loc)
    rm_val = tuple(int(x) for x in attrs["rm"].split(",")) if "rm" in attrs else None
    if "sequence" in attrs:
        sequence = attrs["sequence"]
    entry_lbl = arrow_label or attrs.get("entry")
    if entry_lbl is not None and route != "msrom" and not m_tags:
        route = "msrom"

    xf = XlatForm(
        name=name,
        opcode=opcode,
        modrm=attrs.get("modrm", "none"),
        group=group_val,
        rm=rm_val,
        osz=attrs.get("osz", "16,32"),
        asz=attrs.get("asz", "16,32"),
        rep=attrs.get("rep", "none"),
        lock=attrs.get("lock", "no"),
        imm=attrs.get("imm", "none"),
        route=route,
        sequence=sequence,
        entry_label=entry_lbl,
    )
    return xf, entry_lbl


def parse_unified_sources(
    asm_paths: list[Path],
    asm: OpenAssembler,
) -> tuple[list[PendingInstForm], dict[str, MacroDef]]:
    """Parse all unified .asm files: register .const/.entry/.macro, @inst forms, and MSROM code."""
    macros: dict[str, MacroDef] = {}
    file_lines: list[tuple[Path, list[tuple[int, str]]]] = []

    # Pass 0: strip comments, register all .const, .entry, and .macro blocks across all files
    for path in asm_paths:
        kept: list[tuple[int, str]] = []
        cur_macro: MacroDef | None = None
        for line_no, raw in enumerate(path.read_text().splitlines(), 1):
            s = _strip_comment(raw)
            if not s:
                continue
            loc = f"{path}:{line_no}"
            if cur_macro is not None:
                if s == ".endmacro":
                    macros[cur_macro.name] = cur_macro
                    cur_macro = None
                elif s.startswith(".param "):
                    parts = s.split()
                    pname, kind = parts[1], parts[2]
                    choices: tuple[int, ...] = ()
                    if kind == "choice":
                        choices = tuple(_eval_expr(c, {}) for c in parts[3].split(","))
                    cur_macro.params[pname] = (kind, choices)
                else:
                    cur_macro.body.append(s)
                continue

            if s.startswith(".macro "):
                mname = s.split()[1]
                if mname in macros:
                    raise ValueError(f"{loc}: duplicate .macro '{mname}'")
                cur_macro = MacroDef(name=mname)
            elif s.startswith(".const "):
                asm._parse_line(s, str(path), line_no)
            elif s.startswith(".entry "):
                asm._parse_line(s, str(path), line_no)
            else:
                kept.append((line_no, s))
        if cur_macro is not None:
            raise ValueError(f"{path}: unclosed .macro '{cur_macro.name}'")
        file_lines.append((path, kept))

    # Pass 1: parse @inst blocks, [MS] handoffs, and MSROM routines in file order
    pending_forms: list[PendingInstForm] = []
    anon_ms_counter = 0

    for path, lines in file_lines:
        cur_headers: list[XlatForm] = []
        cur_entry_headers: list[XlatForm] = []
        cur_uses: list[tuple[str, dict[str, str]]] = []
        cur_inline: list[str] = []

        def flush_xlat(msrom_label: str | None = None, loc: str = str(path)) -> None:
            nonlocal cur_headers, cur_uses, cur_inline
            if not cur_headers:
                return
            if not cur_uses and not cur_inline:
                raise ValueError(f"{loc}: @inst '{cur_headers[0].name}' has empty body")
            for hdr in cur_headers:
                pending_forms.append(
                    PendingInstForm(
                        form=hdr,
                        macro_uses=list(cur_uses),
                        inline_lines=list(cur_inline),
                        msrom_label=msrom_label,
                    )
                )
            cur_headers = []
            cur_uses = []
            cur_inline = []

        for line_no, s in lines:
            loc = f"{path}:{line_no}"

            # 1. @inst header
            if s.startswith("@inst "):
                if cur_headers and (cur_uses or cur_inline):
                    flush_xlat(None, loc)
                xf, entry_lbl = _parse_inst_header(s, loc)
                if xf.route == "msrom":
                    if cur_headers:
                        raise ValueError(f"{loc}: cannot mix [ENTRY] with inline @inst '{cur_headers[0].name}'")
                    if entry_lbl is not None:
                        pending_forms.append(PendingInstForm(form=xf, msrom_label=entry_lbl))
                    else:
                        cur_entry_headers.append(xf)
                else:
                    if cur_entry_headers:
                        raise ValueError(f"{loc}: [ENTRY] '{cur_entry_headers[0].name}' missing target label")
                    cur_headers.append(xf)
                continue

            # 2. Explicit [MS] handoff boundary inside an @inst body
            if s == "[MS]" or s.startswith("[MS] "):
                if not cur_headers:
                    raise ValueError(f"{loc}: [MS] outside @inst block")
                rest = s[4:].strip()
                if rest.startswith("->"):
                    tgt = rest[2:].strip()
                    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", tgt):
                        raise ValueError(f"{loc}: invalid [MS] -> target '{tgt}'")
                    flush_xlat(tgt, loc)
                elif rest == "":
                    lbl = f"__ms_{cur_headers[0].name}_{anon_ms_counter}"
                    anon_ms_counter += 1
                    flush_xlat(lbl, loc)
                    asm.items.append(("label", lbl))
                else:
                    m_lbl = re.match(r"^([A-Za-z_][A-Za-z0-9_]*):\s*(.*)$", rest)
                    if not m_lbl:
                        raise ValueError(f"{loc}: expected `[MS]`, `[MS] label:`, or `[MS] -> label`, got '{s}'")
                    lbl = m_lbl.group(1)
                    flush_xlat(lbl, loc)
                    asm.items.append(("label", lbl))
                    tail_stmt = m_lbl.group(2).strip()
                    if tail_stmt:
                        asm._parse_line(tail_stmt, str(path), line_no)
                continue

            # 3. Macro expansion inside @inst body
            if s.startswith(".expand "):
                if not cur_headers:
                    raise ValueError(f"{loc}: .expand outside @inst block")
                parts = s.split()
                cur_uses.append((parts[1], _parse_kv_attrs(parts[2:], loc)))
                continue

            # 4. Standalone MSROM label or flow directive closes any active @inst body
            m_lbl = re.match(r"^([A-Za-z_][A-Za-z0-9_]*):\s*(.*)$", s)
            if m_lbl:
                lbl = m_lbl.group(1)
                if cur_headers:
                    flush_xlat(None, loc)
                if cur_entry_headers:
                    for eh in cur_entry_headers:
                        eh.entry_label = lbl
                        pending_forms.append(PendingInstForm(form=eh, msrom_label=lbl))
                    cur_entry_headers = []
                asm._parse_line(s, str(path), line_no)
                continue

            if s == ".end" or s.startswith(".goto "):
                if cur_headers:
                    flush_xlat(None, loc)
                if cur_entry_headers:
                    raise ValueError(f"{loc}: [ENTRY] '{cur_entry_headers[0].name}' missing target label")
                asm._parse_line(s, str(path), line_no)
                continue

            # 6. Cuop statement: goes into active @inst inline body, or into MSROM
            if cur_headers:
                cur_inline.append(s)
            elif cur_entry_headers:
                raise ValueError(f"{loc}: [ENTRY] '{cur_entry_headers[0].name}' must be followed by a label:")
            else:
                asm._parse_line(s, str(path), line_no)

        if cur_headers:
            flush_xlat(None, str(path))
        if cur_entry_headers:
            raise ValueError(f"{path}: [ENTRY] '{cur_entry_headers[0].name}' missing target label at EOF")

    return pending_forms, macros


def materialize_inst_forms(
    pending_forms: list[PendingInstForm],
    macros: dict[str, MacroDef],
    asm: OpenAssembler,
) -> tuple[list[tuple[XlatForm, list[int], str | None]], dict[tuple[int, ...], str]]:
    """Expand all @inst forms, auto-spilling >4-Cuop bodies into deduplicated MSROM tails."""
    expanded: list[tuple[XlatForm, list[int], str | None]] = []
    tail_cache: dict[tuple[int, ...], str] = {}

    for pf in pending_forms:
        xf = pf.form
        if xf.route == "msrom":
            expanded.append((xf, [], pf.msrom_label))
            continue

        words: list[int] = []
        msrom_lbl = pf.msrom_label
        for mname, mbinds in pf.macro_uses:
            m_words, m_msrom = expand_macro(mname, macros, asm, mbinds)
            words.extend(m_words)
            if m_msrom is not None:
                msrom_lbl = m_msrom
        for idx, line in enumerate(pf.inline_lines, 1):
            parsed = asm.parse_cuop(line, source_file=f"inst:{xf.name}", line_no=idx)
            words.append(asm.encode_parsed(parsed))

        if not words:
            raise ValueError(f"@inst '{xf.name}' expanded to 0 Cuops")

        # Mark BOM on lane 0
        words[0] |= isa.FLOW_BOM

        if len(words) > 4:
            if xf.route == "xlat1":
                raise ValueError(f"[SIMPLE] @inst '{xf.name}' expanded to {len(words)} Cuops (must be 1)")
            if msrom_lbl is not None:
                raise ValueError(f"@inst '{xf.name}' has >4 inline Cuops AND [MS] handoff")
            prefix = words[:4]
            tail = list(words[4:])
            tail[-1] |= isa.FLOW_EOM
            tail_key = tuple(tail)
            tail_lbl = tail_cache.get(tail_key)
            if tail_lbl is None:
                tail_lbl = f"__xlat_tail_{len(tail_cache)}"
                tail_cache[tail_key] = tail_lbl
                asm.items.append(("label", tail_lbl))
                for tw in tail:
                    c = isa.CuopWord.unpack(tw)
                    asm.items.append((
                        "instr",
                        ParsedInstr(
                            source_file=f"xlat_tail:{tail_lbl}",
                            line_no=1,
                            flow=c.flow,
                            dst=c.dst,
                            opcode=c.opcode,
                            mnemonic=f"UOP.{c.opcode:03X}",
                            src1=c.src1,
                            src2=c.src2,
                            oa=c.oa,
                            ia=c.ia,
                            imm=c.imm,
                            seg=c.seg,
                            u1=c.u1,
                            u2=c.u2,
                        ),
                    ))
            xf.route = "xlat4_then_msrom"
            xf.entry_label = tail_lbl
            expanded.append((xf, prefix, tail_lbl))
        else:
            if msrom_lbl is not None:
                if xf.route == "xlat1":
                    raise ValueError(f"[SIMPLE] @inst '{xf.name}' cannot hand off to [MS]")
                xf.route = "xlat4_then_msrom"
                xf.entry_label = msrom_lbl
            else:
                words[-1] |= isa.FLOW_EOM
                if xf.route == "xlat1" and len(words) != 1:
                    raise ValueError(f"[SIMPLE] @inst '{xf.name}' has {len(words)} Cuops (must be 1)")
            expanded.append((xf, words, msrom_lbl))

    return expanded, tail_cache


def finalize_inst_forms(
    expanded: list[tuple[XlatForm, list[int], str | None]],
    labels: dict[str, int],
) -> list[CompiledForm]:
    """Bind resolved MSROM labels into CompiledForm records after asm.link()."""
    seen: set[str] = set()
    compiled: list[CompiledForm] = []
    for xf, words, msrom_lbl in expanded:
        if xf.name in seen:
            raise ValueError(f"Duplicate @inst form '{xf.name}'")
        seen.add(xf.name)
        cubes = xf.cubes()
        entry_uip: int | None = None
        cont_uip: int | None = None
        if xf.route == "msrom":
            assert msrom_lbl is not None
            if msrom_lbl not in labels:
                raise ValueError(f"@inst '{xf.name}' references undefined MSROM label '{msrom_lbl}'")
            entry_uip = labels[msrom_lbl]
        elif xf.route == "xlat4_then_msrom":
            assert msrom_lbl is not None
            if msrom_lbl not in labels:
                raise ValueError(f"@inst '{xf.name}' references undefined [MS] target '{msrom_lbl}'")
            cont_uip = labels[msrom_lbl]
        else:
            if any(cuop_stop(w)[0] != ACTION_NEXT for w in words[:-1]):
                raise ValueError(f"@inst '{xf.name}': non-terminal stop before last inline Cuop")
        compiled.append(
            CompiledForm(
                form=xf,
                cubes=cubes,
                words=words,
                entry_uip=entry_uip,
                cont_uip=cont_uip,
            )
        )
    return compiled
