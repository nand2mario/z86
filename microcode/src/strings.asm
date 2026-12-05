; z86 Unified Clean-Room Microcode — String Instructions & Clean-Room REP String Loops

@inst rep_movs8 op=A4 rep=f2,f3 [ENTRY, REP] -> ms_rep_movs_prefix
@inst rep_movs16 op=A5 osz=16 rep=f2,f3 [ENTRY, REP] -> ms_rep_movs_prefix
@inst rep_movs32 op=A5 osz=32 rep=f2,f3 [ENTRY, REP] -> ms_rep_movs_prefix
@inst rep_stos8 op=AA rep=f2,f3 [ENTRY, REP] -> ms_rep_stos_prefix
@inst rep_stos16 op=AB osz=16 rep=f2,f3 [ENTRY, REP] -> ms_rep_stos_prefix
@inst rep_stos32 op=AB osz=32 rep=f2,f3 [ENTRY, REP] -> ms_rep_stos_prefix
@inst repe_cmps8 op=A6 rep=f3 [ENTRY, REP] -> ms_repe_cmps
@inst repe_cmps16 op=A7 osz=16 rep=f3 [ENTRY, REP] -> ms_repe_cmps
@inst repe_cmps32 op=A7 osz=32 rep=f3 [ENTRY, REP] -> ms_repe_cmps
@inst repne_cmps8 op=A6 rep=f2 [ENTRY, REP] -> ms_repne_cmps
@inst repne_cmps16 op=A7 osz=16 rep=f2 [ENTRY, REP] -> ms_repne_cmps
@inst repne_cmps32 op=A7 osz=32 rep=f2 [ENTRY, REP] -> ms_repne_cmps
@inst repe_scas8 op=AE rep=f3 [ENTRY, REP] -> ms_repe_scas
@inst repe_scas16 op=AF osz=16 rep=f3 [ENTRY, REP] -> ms_repe_scas
@inst repe_scas32 op=AF osz=32 rep=f3 [ENTRY, REP] -> ms_repe_scas
@inst repne_scas8 op=AE rep=f2 [ENTRY, REP] -> ms_repne_scas
@inst repne_scas16 op=AF osz=16 rep=f2 [ENTRY, REP] -> ms_repne_scas
@inst repne_scas32 op=AF osz=32 rep=f2 [ENTRY, REP] -> ms_repne_scas
@inst rep_lods8 op=AC rep=f2,f3 [ENTRY, REP] -> ms_rep_lods_prefix
@inst rep_lods16 op=AD osz=16 rep=f2,f3 [ENTRY, REP] -> ms_rep_lods_prefix
@inst rep_lods32 op=AD osz=32 rep=f2,f3 [ENTRY, REP] -> ms_rep_lods_prefix
@inst scas8 op=AE [XLAT4]
@inst scas16 op=AF osz=16 [XLAT4]
@inst scas32 op=AF osz=32 [XLAT4]
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    SUB.DSZ?(EAX_OPSZ, TMP1, OA_DSZ, F_ALL)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)

@inst lods8 op=AC [XLAT4]
@inst lods16 op=AD osz=16 [XLAT4]
@inst lods32 op=AD osz=32 [XLAT4]
    EAX_OPSZ := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)

@inst stos8 op=AA [XLAT4]
@inst stos16 op=AB osz=16 [XLAT4]
@inst stos32 op=AB osz=32 [XLAT4]
    STRD.DSZ32(ZERO_VAL, EAX_OPSZ)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)

@inst movs8 op=A4 [XLAT4]
@inst movs16 op=A5 osz=16 [XLAT4]
@inst movs32 op=A5 osz=32 [XLAT4]
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
[MS] ms_movs_tail:

@inst cmps8 op=A6 [XLAT4]
@inst cmps16 op=A7 osz=16 [XLAT4]
@inst cmps32 op=A7 osz=32 [XLAT4]
    ; PPro 619 (rom619.asm 2346/2348): load ES:[EDI] before SEG_OVR:[ESI]
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    SUB.DSZ?(TMP0, TMP1, OA_DSZ, F_ALL)
[MS] ms_cmps_tail:
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    [EOM] EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)

; ==========================================================================
; MSROM routines (ms_strings.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Scalar & Repeated String Operations (MOVS/STOS/LODS/CMPS/SCAS/INS/OUTS)
; Authored strictly from IA-32 SDM Vol. 2 & rtl/ [Fl3] / WRMSLOOPCTRFBR contracts.
; =============================================================================

.entry REP_ASSIST rep_assist

; -----------------------------------------------------------------------------
; Non-repeated MOVS / CMPS index-advance tails (straight-line, ordinary OOO)
; -----------------------------------------------------------------------------

; -----------------------------------------------------------------------------
; REP_ASSIST fallback entry: hardware preserves MAR and copies TMP8 -> TMPE
; when CHECK_MEM_WB hits non-WB / VGA / MMIO / PCD / PWT memory.
; -----------------------------------------------------------------------------
rep_assist:
    [BOM] U_JMP_INDIR(ZERO_VAL, TMPE)

; Shared zero-count completion
ms_rep_done:
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

; -----------------------------------------------------------------------------
; REP MOVS (F2/F3 A4/A5)
; 1. Fast 32-byte WB path (Intel SDM Vol. 1 §7.3.9.3): DF=0, total >= 64B,
;    8-byte aligned linear src & dst, no unsafe forward overlap (0 < dst-src < 32),
;    WB cacheable destination (CHECK_MEM_WB.DSZ8 -> REP_ASSIST on VGA/MMIO/UC).
;    Zero-bubble WRMSLOOPCTRFBR/MISJMP/MISDECLP loop with 4x 64-bit loads +
;    4x STA.ALLOC.DSZ64 + [Fl3] TMP1 += 32 checkpoint per cache line.
; 2. Residual < 32B or ineligible cases run our zero-bubble per-element scalar loop.
; -----------------------------------------------------------------------------
ms_rep_movs_prefix:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
    TMP9 := BTEST.DSZ32(SystemFlags, #10)
    U_JCC_N.C(TMP9, ms_rep_movs_scalar)
    TMP9 := MOVE.DSZ32(M_OPSZ)
    TMP0 := SHR.DSZ32(TMP9, #1)
    TMPB := SHR.DSZ32(#64, TMP0)
    TMP6 := SUB.DSZ32(ECX_ASZ, TMPB)
    U_JCC_N.B(TMP6, ms_rep_movs_scalar)
    ; Check 8-byte alignment of linear dst (ES:EDI) and linear src (override:ESI)
    TMP6 := RDSEGFLD(SEG_FIELD.BASE, SEG_FIELD.BASE, SEG_ES)
    TMP6 := ADD.DSZ32(TMP6, EDI_ASZ)
    TMP7 := AND.DSZ32(TMP6, #7)
    U_JCC_N.NZ(TMP7, ms_rep_movs_scalar)
    TMP7 := RDSEGFLD(SEG_FIELD.BASE, SEG_FIELD.BASE, SEG_OVR)
    TMP7 := ADD.DSZ32(TMP7, ESI_ASZ)
    TMPA := AND.DSZ32(TMP7, #7)
    U_JCC_N.NZ(TMPA, ms_rep_movs_scalar)
    ; Reject unsafe forward overlap (0 < dst_lin - src_lin < 32)
    TMPA := SUB.DSZ32(TMP6, TMP7)
    U_JCC_N.Z(TMPA, ms_rep_movs_fast_ok)
    TMP6 := SUB.DSZ32(TMPA, #32)
    U_JCC_N.B(TMP6, ms_rep_movs_scalar)
ms_rep_movs_fast_ok:
    TMP8 := TRANSPORTUIP(ms_rep_movs_fast_exit)
    TMP7 := SUB.DSZ32(#5, TMP0)
    TMP2 := SHR.DSZ32(ECX_ASZ, TMP7)
    TMP2 := SUB.DSZ32(TMP2, #1)
    TMP1 := MOVE.DSZ32(#0)
    TMP3 := MOVE.DSZ32(EDI_ASZ)
    TMPB := MOVE.DSZ32(ESI_ASZ)
    WRMSLOOPCTRFBR(TMP2, TMP2)
ms_rep_movs_fast_loop:
    CHECK_MEM_WB.DSZ8(DISP(0), TMPB, SEG_OVR, OA_ASZ)
    CHECK_MEM_WB.DSZ8(DISP(24), TMPB, SEG_OVR, OA_ASZ)
    CHECK_MEM_WB.DSZ8(DISP(0), TMP3, SEG_ES, OA_ASZ)
    CHECK_MEM_WB.DSZ8(DISP(24), TMP3, SEG_ES, OA_ASZ)
    ; Interleave LOAD/STRD/STA triples so each 3-wide rename clock allocates
    ; at most 1 LB + 1 SB entry (restoring 3-wide rename vs 1-wide grouped loads).
    TMP5 := LOAD.DSZ64(DISP(0), TMPB, OA_ASZ, SEG_OVR)
    STRD.DSZ64(ZERO_VAL, TMP5)
    STA.ALLOC.DSZ64(DISP(0), TMP3, SEG_ES, OA_ASZ)
    TMP6 := LOAD.DSZ64(DISP(8), TMPB, OA_ASZ, SEG_OVR)
    STRD.DSZ64(ZERO_VAL, TMP6)
    STA.ALLOC.DSZ64(DISP(8), TMP3, SEG_ES, OA_ASZ)
    TMP7 := LOAD.DSZ64(DISP(16), TMPB, OA_ASZ, SEG_OVR)
    STRD.DSZ64(ZERO_VAL, TMP7)
    STA.ALLOC.DSZ64(DISP(16), TMP3, SEG_ES, OA_ASZ)
    TMP9 := LOAD.DSZ64(DISP(24), TMPB, OA_ASZ, SEG_OVR)
    STRD.DSZ64(ZERO_VAL, TMP9)
    STA.ALLOC.DSZ64(DISP(24), TMP3, SEG_ES, OA_ASZ)
    TMPB := ADD.DSZ32(TMPB, #32)
    TMP3 := ADD.DSZ32(TMP3, #32)
    [Fl3] TMP1 := ADD.DSZ32(TMP1, #32)
    MISJMP(ms_rep_movs_fast_exit)
    MISDECLP(LOOP_DEC(1))
    U_JMP.NT(ms_rep_movs_fast_loop)
ms_rep_movs_fast_exit:
    TMP7 := SHR.DSZ32(TMP1, TMP0)
    EDI_ASZ := ADD.DSZ32(EDI_ASZ, TMP1)
    ESI_ASZ := ADD.DSZ32(ESI_ASZ, TMP1)
    ECX_ASZ := SUB.DSZ32(ECX_ASZ, TMP7)
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.Z(TMP0, ms_rep_done)
ms_rep_movs_scalar:
    ; Zero-bubble per-element scalar loop (TMP4 untouched so [Fl3] commits
    ; exact per-element ESI/EDI/ECX state directly for IRQ/fault restarts).
    TMP2 := SUB.DSZ32(ECX_ASZ, #1)
    WRMSLOOPCTRFBR(TMP2, TMP2)
ms_rep_movs_elem:
    TMP5 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    MISJMP(ms_rep_done)
    MISDECLP(LOOP_DEC(1))
    U_JMP.NT(ms_rep_movs_elem)

; -----------------------------------------------------------------------------
; REP STOS (F2/F3 AA/AB)
; 1. Fast 32-byte WB path: DF=0, total >= 64B, 8-byte aligned linear dst,
;    WB cacheable destination (CHECK_MEM_WB -> REP_ASSIST on VGA/MMIO/UC).
; 2. Residual < 32B or ineligible cases run our zero-bubble per-element scalar loop.
; -----------------------------------------------------------------------------
ms_rep_stos_prefix:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
    TMP9 := BTEST.DSZ32(SystemFlags, #10)
    U_JCC_N.C(TMP9, ms_rep_stos_scalar)
    TMP9 := MOVE.DSZ32(M_OPSZ)
    TMP0 := SHR.DSZ32(TMP9, #1)
    TMPB := SHR.DSZ32(#64, TMP0)
    TMP6 := SUB.DSZ32(ECX_ASZ, TMPB)
    U_JCC_N.B(TMP6, ms_rep_stos_scalar)
    TMP6 := RDSEGFLD(SEG_FIELD.BASE, SEG_FIELD.BASE, SEG_ES)
    TMP6 := ADD.DSZ32(TMP6, EDI_ASZ)
    TMP7 := AND.DSZ32(TMP6, #7)
    U_JCC_N.NZ(TMP7, ms_rep_stos_scalar)
    ; Splat AL / AX / EAX into 64-bit fill pattern in TMP5
    TMP6 := SUB.DSZ32(TMP9, #2)
    U_JCC_N.B(TMP6, ms_rep_stos_splat8)
    U_JCC_N.Z(TMP6, ms_rep_stos_splat16)
    TMP6 := MOVE.DSZ32(EAX)
    U_JMP.NT(ms_rep_stos_splat64)
ms_rep_stos_splat8:
    TMP6 := AND.DSZ32(EAX, #255)
    TMP7 := SHL.DSZ32(TMP6, #8)
    TMP6 := OR.DSZ32(TMP6, TMP7)
    U_JMP.NT(ms_rep_stos_splat16_hi)
ms_rep_stos_splat16:
    TMP6 := AND.DSZ32(EAX, CROM(MASK_LO16))
ms_rep_stos_splat16_hi:
    TMP7 := SHL.DSZ32(TMP6, #16)
    TMP6 := OR.DSZ32(TMP6, TMP7)
ms_rep_stos_splat64:
    TMP5 := WUCONCAT.DSZ32(TMP6, TMP6)
    TMP8 := TRANSPORTUIP(ms_rep_stos_fast_exit)
    TMP7 := SUB.DSZ32(#5, TMP0)
    TMP2 := SHR.DSZ32(ECX_ASZ, TMP7)
    TMP2 := SUB.DSZ32(TMP2, #1)
    TMP1 := MOVE.DSZ32(#0)
    TMP3 := MOVE.DSZ32(EDI_ASZ)
    WRMSLOOPCTRFBR(TMP2, TMP2)
ms_rep_stos_fast_loop:
    CHECK_MEM_WB.DSZ8(DISP(0), TMP3, SEG_ES, OA_ASZ)
    CHECK_MEM_WB.DSZ8(DISP(24), TMP3, SEG_ES, OA_ASZ)
    STRD.DSZ64(ZERO_VAL, TMP5)
    STA.ALLOC.DSZ64(DISP(0), TMP3, SEG_ES, OA_ASZ)
    STRD.DSZ64(ZERO_VAL, TMP5)
    STA.ALLOC.DSZ64(DISP(8), TMP3, SEG_ES, OA_ASZ)
    STRD.DSZ64(ZERO_VAL, TMP5)
    STA.ALLOC.DSZ64(DISP(16), TMP3, SEG_ES, OA_ASZ)
    STRD.DSZ64(ZERO_VAL, TMP5)
    STA.ALLOC.DSZ64(DISP(24), TMP3, SEG_ES, OA_ASZ)
    TMP3 := ADD.DSZ32(TMP3, #32)
    [Fl3] TMP1 := ADD.DSZ32(TMP1, #32)
    MISJMP(ms_rep_stos_fast_exit)
    MISDECLP(LOOP_DEC(1))
    U_JMP.NT(ms_rep_stos_fast_loop)
ms_rep_stos_fast_exit:
    TMP7 := SHR.DSZ32(TMP1, TMP0)
    EDI_ASZ := ADD.DSZ32(EDI_ASZ, TMP1)
    ECX_ASZ := SUB.DSZ32(ECX_ASZ, TMP7)
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.Z(TMP0, ms_rep_done)
ms_rep_stos_scalar:
    ; Zero-bubble per-element scalar loop (TMP4 untouched so [Fl3] commits
    ; exact per-element EDI/ECX state directly for IRQ/fault restarts).
    TMP2 := SUB.DSZ32(ECX_ASZ, #1)
    WRMSLOOPCTRFBR(TMP2, TMP2)
ms_rep_stos_elem:
    STRD.DSZ32(ZERO_VAL, EAX_OPSZ)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    MISJMP(ms_rep_done)
    MISDECLP(LOOP_DEC(1))
    U_JMP.NT(ms_rep_stos_elem)

; -----------------------------------------------------------------------------
; REP LODS (F2/F3 AC/AD) — Per-element interruptible loop (TMP4 untouched!)
; -----------------------------------------------------------------------------
ms_rep_lods_prefix:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_rep_lods_loop:
    EAX_OPSZ := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP0, ms_rep_lods_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

; -----------------------------------------------------------------------------
; REPE CMPS (F3 A6/A7) & REPNE CMPS (F2 A6/A7)
; Note: Compare writes TMP2 so rrf.sv [Fl3] snapshots exact compare flags!
; -----------------------------------------------------------------------------
ms_repe_cmps:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_repe_cmps_loop:
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    TMP2 := SUB.DSZ?(TMP0, TMP1, OA_DSZ, F_ALL)
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    U_JCC_N.NZ(TMP2, ms_rep_done)
    TMP3 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP3, ms_repe_cmps_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

ms_repne_cmps:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_repne_cmps_loop:
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    TMP2 := SUB.DSZ?(TMP0, TMP1, OA_DSZ, F_ALL)
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    U_JCC_N.Z(TMP2, ms_rep_done)
    TMP3 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP3, ms_repne_cmps_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

; -----------------------------------------------------------------------------
; REPE SCAS (F3 AE/AF) & REPNE SCAS (F2 AE/AF)
; -----------------------------------------------------------------------------
ms_repe_scas:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_repe_scas_loop:
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP2 := SUB.DSZ?(EAX_OPSZ, TMP1, OA_DSZ, F_ALL)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    U_JCC_N.NZ(TMP2, ms_rep_done)
    TMP3 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP3, ms_repe_scas_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

ms_repne_scas:
    [BOM] TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_repne_scas_loop:
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP2 := SUB.DSZ?(EAX_OPSZ, TMP1, OA_DSZ, F_ALL)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    U_JCC_N.Z(TMP2, ms_rep_done)
    TMP3 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP3, ms_repne_scas_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

; -----------------------------------------------------------------------------
; REP INS (F2/F3 6C/6D) & REP OUTS (F2/F3 6E/6F)
; IA-32 Vol. 2: check PM/VM86 IOPB BEFORE zero-count test (even if ECX == 0!).
; -----------------------------------------------------------------------------
ms_rep_ins:
    [BOM] TMP1 := MOVE.DSZ16(ZERO_VAL, EDX)
    TMP0 := PSELECT_IO_BITMAP(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_rep_ins_chk_ecx)
    TMP2 := MOVE.DSZ32(M_OPSZ)
    TMP7 := TRANSPORTUIP(ms_rep_ins_chk_ecx)
    .goto ms_iopb_check
ms_rep_ins_chk_ecx:
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_rep_ins_loop:
    CHECK_WRITE.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP5 := PORTIN.OPSZ(TMP1, ZERO_VAL, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP0, ms_rep_ins_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

ms_rep_outs:
    [BOM] TMP1 := MOVE.DSZ16(ZERO_VAL, EDX)
    TMP0 := PSELECT_IO_BITMAP(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_rep_outs_chk_ecx)
    TMP2 := MOVE.DSZ32(M_OPSZ)
    TMP7 := TRANSPORTUIP(ms_rep_outs_chk_ecx)
    .goto ms_iopb_check
ms_rep_outs_chk_ecx:
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_N.Z(TMP0, ms_rep_done)
ms_rep_outs_loop:
    TMP5 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP5)
    PORTOUT.OPSZ(TMP1, ZERO_VAL, OA_DSZ)
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    [Fl3] ECX_ASZ := SUB.DSZ32(ECX_ASZ, #1)
    TMP0 := OR.DSZ32(ECX_ASZ, ECX_ASZ)
    U_JCC_T.NZ(TMP0, ms_rep_outs_loop)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)
