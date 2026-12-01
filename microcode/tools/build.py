#!/usr/bin/env python3
"""Clean-room builder for microcode -> z86 RTL microcode image.

Assembles all domain-grouped unified src/*.asm sources (@inst + [MS] + .macro
+ MSROM + .const + .entry), generates mathematical FPROM + deduplicated CROM,
auto-spills >4-Cuop XLAT4 bodies into deduplicated MSROM tails, predecodes
every Cuop word, checks disjoint classifier cubes, derives frontend contracts,
and emits all RTL SystemVerilog and .mem artifacts.

Zero dependencies on any external or vendor ROM.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.assembler import OpenAssembler, REQUIRED_ENTRIES  # noqa: E402
from tools.emit_rtl import build_artifacts, write_artifacts  # noqa: E402
from tools.gen_fprom import build_fprom  # noqa: E402
from tools.unified import (  # noqa: E402
    finalize_inst_forms,
    materialize_inst_forms,
    parse_unified_sources,
)


def compile_open_msrom(
    src_dir: Path | None = None,
    *,
    base_triad_offset: int = 0,
    require_entries: bool = True,
) -> tuple[dict[str, str], dict]:
    src = src_dir if src_dir is not None else (ROOT / "src")
    asm_files = sorted(src.glob("*.asm"))
    if not asm_files:
        raise ValueError(f"No .asm microcode sources found in {src}")

    fprom = build_fprom()
    asm = OpenAssembler(fprom=fprom, base_triad_offset=base_triad_offset)

    # 1. Parse all unified .asm sources (.const/.entry/.macro + @inst + [MS] + MSROM)
    pending_forms, macros = parse_unified_sources(asm_files, asm)

    # 2. Expand @inst forms (auto-spilling >4-Cuop XLAT4 tails into asm before link)
    expanded_forms, tail_cache = materialize_inst_forms(pending_forms, macros, asm)

    # 3. Link MSROM (Pass 1 + Pass 2)
    program = asm.link()
    if require_entries:
        missing = [e for e in REQUIRED_ENTRIES if e not in program.entries]
        if missing:
            raise ValueError(f"Missing required hardware .entry bindings: {missing}")

    # 4. Bind resolved MSROM labels into @inst forms
    compiled_forms = finalize_inst_forms(expanded_forms, program.labels)

    artifacts = build_artifacts(program, compiled_forms)
    stats = {
        "asm_files": len(asm_files),
        "forms": len(compiled_forms),
        "triads": len(program.triads),
        "spilled_tails": len(tail_cache),
        "crom_used": sum(1 for v in program.crom if v != 0) + 1,
        "fprom_used": len(program.fprom.symbols),
        "entries": program.entries,
    }
    return artifacts, stats


def main() -> None:
    ap = argparse.ArgumentParser(description="Build clean-room z86 open MSROM/XLAT/CROM/FPROM image.")
    ap.add_argument("--output", type=Path, required=True, help="Output directory for RTL .sv and .mem files")
    ap.add_argument("--src", type=Path, default=ROOT / "src", help="Source directory containing unified *.asm files")
    ap.add_argument("--base-offset", type=int, default=0, help="Relocation offset in triads (for uIP-invariance tests)")
    ap.add_argument("--allow-missing-entries", action="store_true", help="Allow missing hardware .entry bindings")
    ap.add_argument("--check", action="store_true", help="Verify output directory matches fresh build")
    args = ap.parse_args()

    artifacts, stats = compile_open_msrom(
        src_dir=args.src,
        base_triad_offset=args.base_offset,
        require_entries=not args.allow_missing_entries,
    )
    if args.check:
        for name, expected in sorted(artifacts.items()):
            p = args.output / name
            if not p.exists() or p.read_text() != expected:
                raise SystemExit(f"open-msrom --check failed: {p} is missing or stale")
        print(f"open-msrom --check PASS ({len(artifacts)} artifacts, forms={stats['forms']}, triads={stats['triads']})")
        return

    write_artifacts(artifacts, args.output)
    print(
        f"open-msrom: wrote {len(artifacts)} artifacts to {args.output} "
        f"(forms={stats['forms']}, triads={stats['triads']}, spilled_tails={stats['spilled_tails']}, "
        f"crom={stats['crom_used']}/512, fprom={stats['fprom_used']}/512, "
        f"base_offset={args.base_offset})"
    )


if __name__ == "__main__":
    main()
