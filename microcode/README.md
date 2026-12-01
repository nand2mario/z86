# microcode — Clean-Room Open-Source Microcode for z86

100% open-source, clean-room unified microcode (`XLAT1`/`XLAT4`/`MSROM`), integer/system constant ROM (`CROM`), floating-point constant/polynomial ROM (`FPROM`), and x86 decode tables for [`z86`](../).

See **[`MANUAL.md`](MANUAL.md)** for the complete microcode language syntax, symbolic mnemonic tables, triad packing, and hardware execution semantics.

## Clean-Room Charter

Everything in `microcode/` is authored strictly from:
1. Published Intel IA-32 Software Developer's Manuals (Volumes 1–3).
2. The standalone `z86` hardware µop execution contract ([`MANUAL.md`](MANUAL.md) and `rtl/`).

`microcode/` has **zero build, import, or runtime dependencies** on any captured vendor ROM, and enforces **zero raw numeric field encodings** across all source files.

## Layout

| Path | Purpose |
| --- | --- |
| [`MANUAL.md`](MANUAL.md) | Complete z86 microcode language syntax, symbolic mnemonic dictionary, and semantics reference |
| `tools/isa.py` | 72-bit `Cuop` bitfield packer/unpacker, opcodes, registers, `OA`/`IA`/`U2`/`LSeg`/`CREG`/`SEGBUILD`/`FP`/`FlowM` definitions |
| `tools/gen_fprom.py` | Mathematical `mpmath` generator for the `512 × 86-bit` `fprom.mem` (x87 constants + Remez minimax polynomials) with ULP accuracy verification |
| `tools/assembler.py` | Clean-room symbolic MSROM/CROM assembler (named labels, automatic triad packing, auto-allocated CROM, static checks, `--base-offset` relocation) |
| `tools/unified.py` | Unified `@inst` + `[MS]` + `.macro ... .endmacro` parser and `>4`-Cuop tail-spilling materializer |
| `tools/predecode.py` | Pure-word-content 72-bit `cuop_predecode_t` and triad sequence predecoder |
| `tools/build.py` | End-to-end builder emitting `.mem` and `.sv` artifacts for `z86` (`MICROCODE=open`) |
| `src/` | 12 domain-grouped unified `.asm` microcode files (`macros.asm`, `alu.asm`, `mov_lea.asm`, `bit_shift.asm`, `branch.asm`, `stack.asm`, `strings.asm`, `segments.asm`, `events.asm`, `task.asm`, `system.asm`, `x87.asm`) |
| `tests/` | Standalone unit tests: ISA round-trip, unified `@inst`/`[MS]`/`.macro` compiler, FPROM accuracy (`< 0.75 ULP`), and relocation invariance |

## Usage

```sh
make -C microcode test          # Run all standalone clean-room unit & accuracy tests
make -C microcode fprom-test    # Verify generated FPROM constants and transcendental ULP bounds
make -C microcode check         # Full clean-room check (tests + FPROM + clean-room symbolic audit)
make rtl-test                   # Build & test z86 RTL with open microcode
```
