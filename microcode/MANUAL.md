# z86 Microcode Language Manual

This manual specifies the syntax, symbolic mnemonics, assembly rules, and hardware execution semantics of the **z86 clean-room microcode language** (`microcode/`).

The z86 microcode toolchain compiles domain-grouped `.asm` source files into the 72-bit micro-operation (**Cuop**) tables consumed by the `z86` superscalar out-of-order CPU (`rtl/`):

- **Decoder Classification & Fast-Path Tables** (`decode_classify.sv`)
- **XLAT1 (`D1`/`D2`) & XLAT4 (`D0`) Inline Translation Tables** (`xlat_rows_{0..3}.mem`, `xlat_pre_{0..3}.mem`, `xlat_predecode.mem`)
- **MSROM Sequencer Triads** (`msrom_rows_{0..2}.mem`, `msrom_pre_{0..2}.mem`, `msrom_predecode.mem`)
- **Constant ROM (`CROM`) & Mathematical FP Constant/Polynomial ROM (`FPROM`)** (`crom.mem`, `fprom.mem`)
- **Hardware Entry-Point Vectors & Package Metadata** (`microcode_pkg.sv`, `manifest.json`)

All sources are **100% symbolic and relocatable** (verified with `--base-offset` shifting): execution semantics depend strictly on Cuop opcodes, fields, register aliases, and architectural processor state—never on microcode ROM addresses (`uIP`).

---

## 1. Source File Organization

All microcode sources live as domain-grouped unified `.asm` files under `microcode/src/`:

| File | Scope |
| --- | --- |
| `macros.asm` | Shared reusable `.macro ... .endmacro` definitions |
| `alu.asm` | Integer ALU, carry (`ADC`/`SBB`), `MUL`/`IMUL`/`DIV`/`IDIV`, BCD, `LOCK` RMW, `CMPXCHG`/`XADD` |
| `mov_lea.asm` | `MOV`, `MOVSX`/`MOVZX`, `LEA`, `XCHG`, `BSWAP`, `CMOVcc`, `SETcc`, `XLATB`, `NOP`, `CBW`/`CWD`/`CDQ` |
| `bit_shift.asm` | Shifts, rotates, `SHLD`/`SHRD`, `BT`/`BTS`/`BTR`/`BTC`, `BSF`/`BSR` |
| `branch.asm` | `JMP`, `Jcc`, `JCXZ`/`JECXZ`, `LOOP*`, near `CALL`/`RET`, `BOUND` |
| `stack.asm` | `PUSH`/`POP`, `PUSHA`/`POPA`, `PUSHF`/`POPF`, `ENTER`/`LEAVE`, flag ops, port `IN`/`OUT`/`INS`/`OUTS` |
| `strings.asm` | `MOVS`/`STOS`/`LODS`/`SCAS`/`CMPS` and clean-room `REP`/`REPE`/`REPNE` loops |
| `segments.asm` | Segment loads, far `JMP`/`CALL`/`RET`, protected-mode descriptor loads, gates, `DESC_ASSIST` |
| `events.asm` | `INT n`/`INT3`/`INTO`/`IRET`, real/protected/V86 event & exception delivery |
| `task.asm` | Hardware task switching (16-bit and 32-bit TSS save/restore) |
| `system.asm` | `MOV CRn`/`DRn`, `CPUID`, `RDTSC`/`RDPMC`/`RDMSR`/`WRMSR`, cache/TLB maintenance, `HLT`/`CLTS`/`UD2` |
| `x87.asm` | Full x87 floating-point stack, arithmetic, environment, transcendentals, and `FP_ASSIST` |

Comments begin with `;` or `//` and extend to end-of-line. Blank lines are ignored.

### Multi-Pass Compilation Order

1. **Pass 0 (Global Declarations):** `.const`, `.entry`, and `.macro ... .endmacro` definitions are collected across all `src/*.asm` files, so any file may reference any constant or macro.
2. **Pass 1 (Unified Parsing & Macro Expansion):** `@inst` blocks, inline `[MS]` handoffs, and MSROM routines are parsed; `.expand` invocations expand macros; `>4`-Cuop `[XLAT4]` blocks automatically spill lanes `4+` into deduplicated MSROM tails.
3. **Pass 2 (Triad Packing & Linking):** MSROM instructions are packed into 3-slot triads (`uIP = 4 * triad_index + slot`), labels are resolved (shifted by `--base-offset`), and 72-bit Cuop words are emitted and predecoded.
4. **Pass 3 (Verification):** Disjointness of all x86 decoder classifier cubes is checked across all 512 primary/two-byte opcodes; every emitted Cuop is validated against RTL `issue_pkg.sv` field legality rules; every fallthrough MSROM slot is checked to have a valid target.

---

## 2. Directives

### `.const NAME = VALUE`
Declares a named 64-bit integer constant in the 512-entry `CROM`. Identical 64-bit values are automatically deduplicated to the same CROM index. `ZERO64` is pre-allocated at index `0`.

```asm
.const MASK_LOW16 = 0x0000_0000_0000_FFFF
```

Referenced inside Cuops as `CROM(MASK_LOW16)`.

### `.entry ROLE LABEL`
Binds a required hardware entry point (exported into `z86_microcode_image_pkg`) to an MSROM label:

- **Core architectural entries:** `RM_EVENT_DELIVERY`, `PM_EVENT_DELIVERY`, `DESC_ASSIST`, `REP_ASSIST`, `FP_ASSIST`.
- **Segment unit dispatch vectors:** `UIP_SEG_QUERY_FAIL`, `UIP_SEG_OUTER_CLEAR`, `UIP_SEG_IDT_TASK_GATE`, `UIP_SEG_JMP_TASK_GATE`, `UIP_SEG_CALL_TASK_GATE`, `UIP_SEG_JMP_TSS`, `UIP_SEG_CALL_TSS`, `UIP_SEG_CALL_GATE`, `UIP_SEG_JMP_GATE`, `UIP_SEG_SAME_PRIV_GATE`, `UIP_SEG_OUTER_RET`.

### `.macro NAME ... .endmacro`
Defines a reusable, optionally parameterized Cuop sequence invoked inside `@inst` bodies via `.expand NAME [param=value ...]`.

Supported directives inside `.macro`:
- `.param P kind [choices]` — declares a macro parameter (`kind` is `choice`, `reg`, `literal`, or `condition`).
- `.if EXPR` / `.else` / `.endif` — compile-time conditional emission.
- `.define ALIAS text` — local text substitution (`$ALIAS`).
- `.call OTHER k=v ...` / `.expand OTHER k=v ...` — nested macro expansion.
- Next-Cuop modifiers: `.dsz`, `.high`, `.cc`, `.stack`, `.segment`, `.literal`.
- `[MS] -> label` — terminates the macro with a handoff to an MSROM label.

Parameters are substituted with `$PARAM` or arithmetic `$(EXPR)`.

### MSROM Flow Directives
- `.end` — closes the current triad with `ACTION_END`.
- `.stop` — closes the current triad as a branch boundary (`ACTION_BRANCH`), padding fallthrough if fewer than 3 lanes are filled.
- `.goto LABEL` — appends an unconditional micro-jump `U_JMP_NT(LABEL)` and closes the triad with `ACTION_GOTO`.
- `.align` — aligns the next instruction to slot `0` of a fresh triad (padding fallthrough if the current triad is partially filled).

---

## 3. Unified `@inst` and `[MS]` Syntax

Every decoded x86 instruction form is declared with `@inst`:

```asm
@inst <name> op=<hex>[/<mask>][/<grp>] [rm=<r,...>] \
      [modrm=none|reg|mem] [osz=16|32|16,32] [asz=16|32|16,32] \
      [rep=none|f2|f3|f2,f3|any] [lock=no|yes|any] \
      [imm=none|8|s8|16|W|A|W16|16_8] \
      [<TAGS>] [-> <msrom_label>]
```

### Attribute Defaults & `op=` Shorthand

| Attribute | Default | Meaning |
| --- | --- | --- |
| `op=` | *(required)* | 1-byte (`89`) or 2-byte `0F`-prefixed (`0FA2`) opcode. A 2-hex-digit suffix is an opcode bitmask (`B8/F8`, `80/FD`, `0F80/F0`); a 1-digit suffix (`0`–`7`) is the ModR/M `/reg` group (`81/0`, `D9/6`). Both may combine (`80/FD/2`). |
| `rm=` | *(any)* | Comma-separated ModR/M `r/m` values (`0`–`7`), used by fixed register-form x87/system instructions. |
| `modrm=` | `none` | `none` (no ModR/M byte), `reg` (`mod == 11b`), or `mem` (`mod != 11b`). |
| `osz=` | `16,32` | Effective operand size (`16`, `32`, or `16,32`). |
| `asz=` | `16,32` | Effective address size (`16`, `32`, or `16,32`). |
| `rep=` | `none` | Repeat prefix filter (`none`, `f2`, `f3`, `f2,f3`, `any`). |
| `lock=` | `no` | `LOCK` prefix filter (`no`, `yes`, `any`). |
| `imm=` | `none` | Immediate byte encoding: `none`, `8`, `s8`, `16`, `W` (16/32b OPSZ), `A` (16/32b ASZ), `W16` (far ptr), `16_8` (`ENTER`). |

### Bracketed Tags `[...]`

- **Decoder Route Tags:**
  - **`SIMPLE`** (`XLAT1`) — Eligible for parallel 3-wide `D1`/`D2` simple decoders. Compiler **asserts** the body expands to exactly `1` non-serial, non-branching Cuop with no `[MS]` handoff.
  - **`XLAT4`** *(default for inline bodies)* — Decoded by the `D0` 4-µop complex decoder (`1–4` inline Cuops; auto-spills if `>4` via `.expand`).
  - **`ENTRY`** (`MSROM`) — 0 inline Cuops; Entry-Point PLA jumps directly to an MSROM label (specified with `-> label` or by placing the label immediately below the `@inst` header).
- **Sequencing Profile Tags:**
  - `ORDINARY` *(default)*, `FRAME_ATOMIC`, `FRAME_SS_PREFIX`, `FRAME_DYNAMIC`, `REP`, `ATOMIC_RMW`, `INTERRUPT`, `MICROCODE` (alias `SERIAL`).

### Stacking & `[MS]` Handoff Boundaries

Multiple `@inst` lines placed consecutively share the body immediately beneath them.

An inline `@inst` body automatically receives `[BOM]` on its first Cuop and `[EOM]` on its last Cuop (if there is no `[MS]` handoff). When a routine transitions from `XLAT4` into `MSROM`, write an explicit `[MS]` marker:

1. **Inline continuous handoff (`[MS] label:` or bare `[MS]`):**
   ```asm
   @inst movs8  op=A4        [XLAT4]
   @inst movs16 op=A5 osz=16 [XLAT4]
   @inst movs32 op=A5 osz=32 [XLAT4]
       TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
       STRD.DSZ32(ZERO_VAL, TMP0)
       STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
   [MS] ms_movs_tail:
       ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
       [EOM] EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
   ```
   The 3 Cuops above `[MS]` emit into `XLAT4`; `ms_movs_tail:` and the lines below it assemble into MSROM, and `XLAT4` chains directly to `ms_movs_tail`.
2. **Shared MSROM handoff (`[MS] -> label`):**
   Emits the preceding `1–4` Cuops into `XLAT4` and hands off to a shared MSROM routine defined elsewhere.
3. **Direct MSROM entry (`[ENTRY]`):**
   ```asm
   @inst rep_movs8  op=A4 rep=f2,f3        [ENTRY, REP] -> ms_rep_movs_prefix
   @inst rep_movs16 op=A5 osz=16 rep=f2,f3 [ENTRY, REP] -> ms_rep_movs_prefix
   ```

An `@inst` block ends automatically at the next `@inst`, `[MS]`, standalone `label:`, `.macro`, `.end`/`.goto`/`.stop`/`.align`, `.endinst`, or EOF.

---

## 4. 72-Bit Cuop Syntax & Word Layout

Each micro-operation has the form:

```asm
[FLOW_MARKERS] [DST :=] MNEMONIC(arg1, arg2, modifiers...)
```

- Omitting `DST :=` defaults the destination to `SINK` (discard result).
- Positional operands fill `src1`, then `src2`.
- **Unary-in-`src2` promotion:** When a single positional operand is given to a `src2`-unary Cuop (`MOVE`, `MOVSX`, `BSWAP`, `BSF`/`BSR`, `SET_NEXT_IP`, `FMOV`, `FREADROM`, `FSQRT`, `FPNORM`, `FCVT.*`, `FNORM.*`, `FPREP.*`, `FSTD.*`, `STRD.*`, `BUS_SPECIAL`, `M_RET`, `M_CALL_INDIR`, `M_JMP_INDIR`), the assembler automatically places it in `src2` (or the `S2` immediate channel) as expected by `issue_pkg.sv`. `src1`-unary ops (`FPEXTRACT_*`, `MOVEFROMCREG`, `SYNC_CS_BASE`, `FLAG_EXTRACT`, `CMC`, `X87_CHECK`, `SIGEVENT`, `SETCC.*`) keep a single operand in `src1`.

### 72-Bit Cuop Encoding (`z86_microcode_image_pkg::cuop_t`)

| Bits | Width | Field | Role |
| --- | --- | --- | --- |
| `[71:68]` | 4 | `OA` | Operation attribute modifiers (`ASZ`, `DSZ`, `OP`, `SCALE`) |
| `[67:56]` | 12 | `Opcode` | Micro-op opcode (including size/condition/address attributes) |
| `[55:47]` | 9 | `U2` | Flag publication profile, system/event control, or x87 status/pop control |
| `[46:39]` | 8 | `Src2` | Logical source register 2 (or high 5 bits of 14-bit target `uIP`) |
| `[38:31]` | 8 | `Src1` | Logical source register 1 |
| `[30:23]` | 8 | `Dst` | Logical destination register (`0x01` = `SINK`) |
| `[22]` | 1 | `U1` | Macro segment override enable (`SEG_OVR`) |
| `[21:18]` | 4 | `Seg` | Logical segment register selector (`LSeg[3:0]`) |
| `[17:13]` | 5 | `IA` | Immediate / Constant-ROM / alias channel selector |
| `[12:4]` | 9 | `Imm` | 9-bit signed literal, CROM/FPROM index, field code, or low 9 bits of target `uIP` |
| `[3:0]` | 4 | `FlowM` | Flow boundary markers (`BOM`, `EOM`, `Fl3`) |

### Flow Markers (`[FLOW]`)

| Marker | Bit | Meaning |
| --- | --- | --- |
| `[BOM]` | `0x1` | Beginning of macro-instruction |
| `[EOM]` | `0x2` | End of macro-instruction (closes MSROM triad with `ACTION_END`) |
| `[BOM.EOM]` | `0x3` | Single-Cuop macro-instruction |
| `[Fl3]` | `0x8` | Interruptible string-loop architectural checkpoint (commits exact `ESI`/`EDI`/`ECX` on mid-`REP` IRQ or page fault) |

---

## 5. Logical Registers & Macro Aliases

### Special & Temporary Registers

| Mnemonic | Code | Width / Role |
| --- | --- | --- |
| `ZERO`, `ZERO_VAL`, `CONST` | `0x00` | Constant zero / immediate source placeholder |
| `SINK`, `NONE` | `0x01` | Discard destination (no architectural write) |
| `TMP0`–`TMP5` | `0x02`–`0x07` | 64/86-bit microcode scratch temporaries |
| `TMP6`–`TMP9`, `TMPA`/`TMP10`, `TMPB`/`TMP11` | `0x18`–`0x1D` | 64/86-bit extended scratch temporaries |
| `TMPC`, `TMPD`, `TMPE` | `0x34`–`0x36` | 32-bit integer scratch temporaries |
| `FP_TMP_OP` | `0x21` | 86-bit x87 assist operand cell |
| `TMP_AUX` | `0x23` | Auxiliary 64-bit scratch cell |

### Architectural GPRs & Size-Polymorphic Aliases

| Family | Mnemonics | Resolution |
| --- | --- | --- |
| Fixed 8-bit | `AL`, `CL`, `DL`, `BL`, `AH`, `CH`, `DH`, `BH` | Fixed 8-bit sub-registers |
| Fixed 16-bit | `AX`, `CX`, `DX`, `BX`, `SP`, `BP`, `SI`, `DI` | Fixed 16-bit sub-registers |
| Fixed 32-bit | `EAX`, `ECX`, `EDX`, `EBX`, `ESP`, `EBP`, `ESI`, `EDI` | Fixed 32-bit registers |
| Operand-size (`OPSZ`) | `EAX_OPSZ`..`EDI_OPSZ` (or `rAX`..`rDI`) | Resolves to 8/16/32-bit per macro operand size |
| Address-size (`ASZ`) | `EAX_ASZ`..`EDI_ASZ` (or `aAX`..`aDI`) | Resolves to 16/32-bit per macro address size |
| Stack-address-size (`SASZ`) | `EAX_SASZ`..`EDI_SASZ` (or `sAX`..`sDI`) | Resolves to 16/32-bit per `SS.B` bit |

### Macro & Micro Register Aliases (MAR / UAR)

| Mnemonic | Code | Meaning |
| --- | --- | --- |
| `@REG_op` / `@REG_OP` | `0xC4` | Register encoded in opcode bits `[2:0]` |
| `@REG_sss` / `@REG_RM` | `0xC8` | ModR/M `r/m` register (sized by macro operand size) |
| `REG_sss16` / `@REG_RM16` | `0x68` | ModR/M `r/m` register forced to 16-bit |
| `REG_sss32` / `@REG_RM32` | `0x78` | ModR/M `r/m` register forced to 32-bit |
| `@REG_ddd` / `@REG_REG` | `0xCC` | ModR/M `reg` field register |
| `@REG_mem` / `@REG_MEM` | `0xD0` | Effective address base (`src1`) / index (`src2`) register pair |
| `@UAR_DST`, `@UAR_SRC1`, `@UAR_SRC2`, `@UAR_FP_SRC2` | `0xF0`–`0xF2`, `0x79` | Micro-alias registers loaded via `LOADMAR`/`LOADUAR` |

### Flags, Event, System & x87 Registers

| Mnemonic | Code | Meaning |
| --- | --- | --- |
| `ArithFLAGS` / `FLAGS` | `0x25` | Integer arithmetic flags (`CF, PF, AF, ZF, SF, OF`) |
| `SystemFlags` / `SYSFLAGS` | `0x1F` | System EFLAGS (`TF, IF, DF, IOPL, NT, RF, VM, AC, VIF, VIP, ID`) |
| `FSW` | `0x1E` | x87 FPU status word (exceptions, `ES`, `SF`, `B`, `TOP`) |
| `FCC` | `0x24` | x87 condition codes (`C0, C1, C2, C3`) |
| `FP_IP_STATE` | `0x26` | Last x87 instruction pointer / opcode latch |
| `EVENT_ERRCODE` | `0x27` | Pending exception error code / event scratch |
| `MACRO_LEN` | `0x31` | Current macro-instruction length in bytes |
| `EVENT_UIP` | `0x32` | Event / descriptor-assist return or dispatch `uIP` |
| `MACRO_IP` | `0x33` | Current macro-instruction EIP |
| `SEG_FAULT_CTX` | `0x37` | Descriptor-table lookup & segment-fault context register |
| `ST0`–`ST7`, `@ST(i)` / `STi` | `0x10`–`0x17`, `0x54` | x87 stack-relative registers (`ST(0)`..`ST(7)`, ModR/M `r/m` `ST(i)`) |

---

## 6. Complete Symbolic Field Mnemonics

Raw numeric field encodings (`U2.*`, `U1.*`, `OA.*`, `CONST.*`, `IAxx.yyy`, `REG.xx`, `SEG.x`, `CREG(0x...)`) are **forbidden** in `src/*.asm`. Always use the symbolic mnemonics below.

### 6.1 Operation Modifiers (`OA`)

| Mnemonic | Bits | Meaning |
| --- | --- | --- |
| `OA_NONE` | `0x0` | No dynamic macro substitution |
| `OA_SCALE` | `0x1` | Substitute SIB index scale from macro instruction (or stack operand-byte scale) |
| `OA_OP` | `0x2` | Substitute ALU/FP/condition sub-opcode from macro instruction (`ALU.MGRP0`, `FPALU.MGRP0`, `CMOV.CC`, `SETCC.CC`, `M_JCC_REL`) |
| `OA_DSZ` | `0x4` | Substitute data size (`DSZ`) from macro operand size |
| `OA_ASZ` | `0x8` | Substitute address size (`ASZ`) from macro address size (or stack `SS.B`) |
| `OA_SCALE_ASZ` | `0x9` | `OA_SCALE | OA_ASZ` |
| `OA_DSZ_ASZ` | `0xC` | `OA_DSZ | OA_ASZ` |
| `OA_OP_DSZ` | `0x6` | `OA_OP | OA_DSZ` |
| `OA_SCALE_DSZ_ASZ` | `0xD` | `OA_SCALE | OA_DSZ | OA_ASZ` (standard ModR/M memory operand) |

### 6.2 Segments (`Seg`, `U1`) & Segment Unit Controls

| Mnemonic | Field | Meaning |
| --- | --- | --- |
| `SEG_OVR` | `U1=1` | Use macro effective data segment (`DS`/`SS` or segment-override prefix) |
| `SEG_FLAT` (`0`), `SEG_LINSEG` (`1`), `SEG_TEMP0` (`2`), `SEG_TEMP1` (`3`), `SEG_LSEG4` (`4`), `SEG_LSEG5` (`5`) | `Seg` | Internal flat, linear, temporary, and shadow segment registers |
| `SEG_GDTR` (`6`), `SEG_LDTR` (`7`), `SEG_IDTR` (`E`), `SEG_TR` (`F`) | `Seg` | System descriptor table & task segment registers |
| `SEG_ES` (`8`), `SEG_CS` (`9`), `SEG_SS` (`A`), `SEG_DS` (`B`), `SEG_FS` (`C`), `SEG_GS` (`D`) | `Seg` | Architectural x86 segment registers |
| `SEG_FIELD.<F>` | `IA_FIELD` | Field selector for `RDSEGFLD`/`WRSEGFLD`: `SEL`, `ACCESS`, `LIMIT`, `BASE`, `INIT_SEL`, `DPL`, `FP_FCS`, `FP_FDS`, `FP_DBASE` |
| `DST_SEG(LSEG)` | `IA_FIELD` | Destination logical segment for `MOVSEG(src_seg, DST_SEG(dst))` |
| `BUILD(MODE, LSEG)` | `IA_FIELD` | `SEGBUILD` build mode & destination segment (`imm = {mode[4:0], lseg[3:0]}`): `RAW`, `DATA`, `STACK`, `JMP_FAR`, `CALL_FAR`, `RETF`, `JMP_GATE_CS`, `CALL_GATE_CS`, `TSS_BACKLINK`, `TSS_AVAIL`, `IDT_GATE`, `LDTR`, `QUERY_LSL`, `QUERY_LAR`, `QUERY_VERR`, `QUERY_VERW`, `OUTER_DATA` |
| `DESC_READ` / `DESC_READ_TSS` | `IA_FIELD` | Descriptor-table 64-bit `LOAD` bound to `SEG_FAULT_CTX` (`imm=2` / `imm=3`) |
| `CS_SYNC` | `IA_LITERAL_S1` | `SYNC_CS_BASE(CS_SYNC)` synchronization token (`0x102`) |

### 6.3 Immediates, Displacements & Macro-Context Selectors (`IA`, `Imm`)

| Mnemonic | Channel | Meaning |
| --- | --- | --- |
| `#N` | `IA_LITERAL_S1` / `S2` | Inline signed 9-bit integer literal (`-256..255`) |
| `CROM(NAME)` | `IA_CROM_S1` / `S2` | 64-bit constant from `.const NAME = ...` |
| `FPROM(NAME)` | `IA_LITERAL_S2` | 86-bit x87 constant / minimax polynomial coefficient from `gen_fprom.py` |
| `OFFSET(N)` | `IA_LITERAL_S1` | Signed 9-bit stack-slot or TSS byte offset (`-256..255`, e.g. `OFFSET(-1)`, `OFFSET(0x20)`) |
| `DISP(N)` | `IA_FIELD` | Unsigned 9-bit byte displacement for fixed-offset `LOAD`/`STA`/`CHECK_MEM_WB` (e.g. `DISP(0)`, `DISP(8)`, `DISP(16)`) |
| `ZERO_OFFSET` | `IA_ZERO_OFFSET` | Explicit zero displacement for register-indirect `LOAD`/`STA` |
| `M_DISP` | `IA_ADDRESS` | Macro instruction ModR/M displacement |
| `M_IMM` | `IA_INST_S1` / `S2` | Macro instruction primary immediate |
| `M_OPSZ` | `IA_INST_S1` / `S2` | Macro operand byte width (`1`, `2`, or `4`) |
| `M_STRIDE` | `IA_STRING_CONTEXT` | Direction-flag-signed string stride (`+1/+2/+4` if `DF=0`, `-1/-2/-4` if `DF=1`) |
| `M_CS_BASE` | `IA_INST_S1` | Macro `CS` base context for `M_RET`/`M_CALL_INDIR`/`M_JMP_INDIR` |
| `M_NEXT_IP` | `IA_INST_S2` | Macro next sequential EIP (for `CALL` return-address push) |
| `M_FAR_SEL` | `IA_INST2_S2` | Macro second immediate (far `JMP`/`CALL` 16-bit selector) |
| `LOOP_DEC(N)` | `IA_MS_LOOP` | Loop-counter decrement step for `MISDECLP(LOOP_DEC(1))` |

### 6.4 Integer EFLAGS & System Control Profiles (`U2`)

| Mnemonic | Value | Flags / Effect |
| --- | --- | --- |
| `F_NONE` | `0x00` | No flag write |
| `F_SYS` | `0x08` | Non-EFLAGS / `SystemFlags` control marker |
| `F_CF` | `0x09` | Writes `CF` |
| `F_SZAPC` | `0x0A` | Writes `SF, ZF, AF, PF, CF` |
| `F_OSAP` | `0x0B` | Writes `OF, SF, AF, PF` |
| `F_ZAC` | `0x0C` | Writes `ZF, AF, CF` |
| `F_SAHF` | `0x0E` | `SAHF` writes `SF, ZF, AF, PF, CF` |
| `F_ALL` / `F_OSZAPC` | `0x0F` | Writes all 6 arithmetic flags (`OF, SF, ZF, AF, PF, CF`) |
| `F_EFLAGS` | `0x11` | `FLAG_EXTRACT` combined architectural `EFLAGS` image |
| `F_OZ` | `0x12` | Writes `OF, ZF` |
| `F_ZF` | `0x18` | Writes `ZF` |
| `F_OC` | `0x19` | Writes `OF, CF` |
| `F_OSZPC` | `0x1A` | Writes `OF, SF, ZF, PF, CF` (shifts/rotates) |
| `F_OSZAP` | `0x1B` | Writes `OF, SF, ZF, AF, PF` (`INC`/`DEC`, preserves `CF`) |
| `F_OZAC` | `0x1D` | Writes `OF, ZF, AF, CF` |
| `EVENT_FAULT` | `0x20` | `SIGEVENT` fault/trap mode |
| `F_TRANSPORT` | `0x21` | `MOVEMERGEFLGS` transports local arithmetic flags without architectural publication |

### 6.5 x87 Status/Pop Controls (`U2`), Stack Controls (`IA_ZERO`) & `X87_CHECK`

**x87 `U2` Controls:** `FP_CLR_C1` (`0x49`), `FP_CLR_C2` (`0x4A`), `FP_CMP_CC` (`0x4D`), `FP_PUB_PE` (`0x50`), `FP_PE_C1` (`0x59`), `FP_STACK_POP` (`0x80`), `FP_CMP_EF_POP` (`0x8F`), `FP_FSTA_POP` (`0xB1`), `FP_CLR_C1_POP` (`0xC9`), `FP_CMP_CC_POP` (`0xCD`), `FP_PE_C1_POP` (`0xD9`).

**x87 Stack / Compare Tags:** `FP_PUSH` (push to `ST7`, `TOP--`), `FP_PUSH_FBLD`, `FP_MARK_DST` (`FST ST(i)`), `FP_FSTP` (`FSTP ST(i)`), `FP_FREE_POP` (free `ST0` + `TOP++`), `FP_FREE_SLOT` (`FFREE ST(i)`), `FP_POP_SRC1`, `FP_POP_SRC2`, `FP_POP_MARK`, `FP_INC_TOP` (`FINCSTP`), `FP_DEC_TOP` (`FDECSTP`), `FP_CHK_ST0`, `FP_CHK_ST0_BIN`, `FP_CHK_ST7`, `FP_SYNC_ST0`, `FP_UNORDERED` (`FUCOM`), `FP_UNORDERED_POP` (`FUCOMP`).

**`X87_CHECK` Modes:** `X87_NONWAIT` (`#0`), `X87_WAITING` (`#1`), `X87_FWAIT` (`#2`).

### 6.6 Control Register Bus (`MOVEFROMCREG` / `MOVETOCREG`)

`CR_CR0`, `CR_CPL`, `CR_CR2`, `CR_CR3`, `CR_CR4`, `CR_DR0`–`CR_DR3`, `CR_DR6`, `CR_DR7`, `CR_DEBUGCTL`, `CR_ALT_DR6`, `CR_A20MASK`, `CR_TLB_FLUSH`, `CR_EVENT_COMMIT`, `CR_STEPPING`, `CR_TSC_LO`/`HI`, `CR_PMC0_LO`/`HI`, `CR_PMC1_LO`/`HI`, `CR_PERFEVTSEL0`/`1`, `CR_APIC_BASE_LO`/`HI`, `CR_BIOS_SIGN_LO`/`HI`, `CR_EBL_POWERON`, `CR_MTRRCAP`, `CR_MTRR_FIX64K_LO`/`HI`, `CR_MTRR_DEFTYPE_LO`/`HI`, `CR_MCG_CAP`, `CR_MCG_STATUS`, `CR_FP_CW`, `CR_FP_VALID_PHYS`, `CR_FP_OPCODE`, `CR_FP_DP`, `CR_FP_DP_CMD`.

---

## 7. Micro-Operation Families & Execution Ports

| Family | Key Opcodes | Execution Port(s) | Notes |
| --- | --- | --- | --- |
| **Integer ALU & Move** | `MOVE`, `MOVSX`, `ADD`, `OR`, `ADC`, `SBB`, `AND`, `SUB`, `XOR`, `ALU.MGRP0`, `BSWAP`, `SETCC.*`, `CMOV.*`, `CMOV2.*`, `INTEXTRACT.*` | `P0` / `P1` | Suffix `.OPSZ`, `.DSZ8`, `.DSZ16`, `.DSZ32`, `.DSZ64` selects operand width |
| **Shift, Rotate & Bit** | `SHL`, `SHR`, `SAR`, `ROL`, `ROR`, `RCL`, `RCR`, `SHLC`, `SHRC`, `SHLD`, `SHRD`, `BT`/`BTEST`, `BTS`, `BTR`, `BTC`, `BSF`, `BSR` | `P0` | 1-cycle barrel shifter |
| **Multiply & Divide** | `MUL`, `IMUL`, `DIV`, `IDIV`, `AAA`, `AAS`, `DAA`, `DAS` | `P0` | 4-DSP multiplier, Radix-16 divider |
| **Branches & Loops** | `M_JMP_REL`, `M_JCC_REL.*`, `M_CALL_INDIR`, `M_JMP_INDIR`, `M_RET`, `U_JMP`, `U_JMP_NT`, `U_JCC_T.*`, `U_JCC_N.*`, `U_JMP_INDIR`, `WRMSLOOPCTRFBR`, `MISJMP`, `MISDECLP` | `P1` (macro/micro-branch), Stage 15 MS (`U_JMP*`, `MISJMP`) | Conditional micro-branches evaluate `ArithFLAGS` or `PSELECT_*` predicates |
| **Memory & Address** | `LOAD`, `LOAD.LOCK`, `LOAD_SX`, `XLOAD`, `XLOAD.LOCK`, `STA`, `STA.LOCK`, `STA.ALLOC.DSZ64`, `STRD`, `LEA`, `LEA_LINEAR`, `ADDR_ADD`, `CHECK_STACK`, `CHECK_READ.*`, `CHECK_WRITE.*`, `CHECK_MEM_WB.*`, `MOB_FENCE` | `P2` (Load AGU), `P3` (Store AGU), `P4` (Store Data) | Memory opcodes support `.OPSZ/.DSZ8/.DSZ16/.DSZ32/.DSZ64`, `.ASZ16` (default 32), `.SC2/.SC4/.SC8` (default 1) |
| **Segment & System** | `RDSEGFLD`, `WRSEGFLD`, `MOVSEG`, `SEGBUILD`, `SYNC_CS_BASE`, `SYNC_SASZ`, `MOVEFROMCREG`, `MOVETOCREG`, `PSELECT_*`, `SIGEVENT`, `PORTIN.*`, `PORTOUT.*`, `BUS_SPECIAL`, `CACHE_MAINT`, `FE_SYNC`, `SET_NEXT_IP` | `P0` / `P1` / `P2` | Privilege, descriptor, paging, and event delivery |
| **x87 Floating-Point** | `FADD.*`, `FSUB.*`, `FMUL.*`, `FDIV.*`, `FSQRT`, `FMOV`, `FXCH`, `FXORS`, `FANDNOT`, `FMERGE`, `FREADROM`, `FCOMPARE`, `FCOMPARE.X87`, `FXAM`, `FEXAMINE`, `FREM.TRUNC`, `FPNORM.*`, `FCVT.FIX.*`, `FNORM.*`, `FPREP.*`, `FPEXTRACT_*`, `WUINSERT_*`, `WUMERGE_*`, `FLD.*`, `FSTA.*`, `FSTD.*`, `X87_CHECK` | `P0` (FPU pipe), `P2`/`P3`/`P4` (FP mem) | Internal 86-bit extended packet (`{hi22, mant64}`); Radix-128 `FDIV`, Radix-4 `FSQRT`, clean-room polynomial `FPROM` |

---

## 8. Triad Packing, Fault & Restart Semantics

1. **Triad alignment:** MSROM holds 3 Cuops per triad (`slot 0..2`, `uIP = 4 * triad + slot`). Hardware `.entry` targets and `[BOM]` labels automatically align to `slot 0`.
2. **Branch & loop packing:** Unconditional jumps (`U_JMP`, `U_JMP_NT`, `U_JMP_INDIR`) and `[EOM]` terminate a triad immediately. Conditional micro-branches (`U_JCC_*`) and loop controls (`MISJMP`, `MISDECLP`, `WRMSLOOPCTRFBR`) leave the triad open so fallthrough Cuops pack into the remaining slot(s) of the same triad.
3. **Zero-bubble hardware loops (`WRMSLOOPCTRFBR` / `MISJMP` / `MISDECLP`):** Load the loop iteration count with `WRMSLOOPCTRFBR(count)`, issue `MISDECLP(LOOP_DEC(1))` inside the loop body, and branch back with `MISJMP(loop_label)` so Stage 15 predicts loop iterations with zero branch bubbles.
4. **Interruptible `REP` checkpoints (`[Fl3]`):** Marking the architectural register-update boundary of a string loop with `[Fl3]` (while leaving `TMP4` untouched) causes the ROB/RRF to commit exact per-element `ESI`/`EDI`/`ECX` state upon any mid-`REP` external interrupt or page fault, allowing clean architectural restart at the exact faulting element.
5. **Wrong-path suppression & fault precision:** Speculative Cuops after a mispredicted branch or faulting load/segment check are squashed before retirement; architectural state (`RRF`, `EFLAGS`, `LSeg`, `CREG`, senior stores) updates only in program order at retirement.

---

## 9. Building & Testing

```sh
# Run microcode unit tests, FPROM < 0.75 ULP check, clean-room & symbolic-mnemonic audits
make -C microcode check

# Build default clean-room RTL microcode artifacts into .build/microcode-rtl
make microcode-rtl

# Test full uIP relocation invariance (shift every MSROM triad by +17)
python3 microcode/tools/build.py --base-offset 17 --output /tmp/z86-reloc-test
```
