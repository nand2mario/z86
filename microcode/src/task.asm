; z86 Unified Clean-Room Microcode — Hardware Task Switching (16-bit & 32-bit TSS)

; ==========================================================================
; MSROM routines (ms_task.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — 16-bit & 32-bit Hardware Task Switching
; Authored strictly from IA-32 SDM Vol. 3 §6.3 & rtl/ contracts.
;
; Task-switch link mode in TMP9[1:0]:
;   0 = JMP (clear old Busy, set new Busy, no backlink, NT unchanged)
;   1 = CALL / IDT Task Gate (keep old Busy, set new Busy, write backlink, set NT=1)
;   2 = IRET NT=1 (clear old Busy, new TSS already Busy, clear old NT=0)
; TMP9[2] = 1 if IDT Task Gate (TMP4 = saved_ip, TMP6 = error-code packet, TMP9[28] = ext)
; =============================================================================

.const REG37_TASK_PRE     = 0x0010000C
.const MASK_CLEAR_BUSY    = 0xFFFFFDFF
.const MASK_SET_NT        = 0x00004000
.const MASK_CLEAR_NT      = 0xFFFFBFFF
.const MASK_CR0_TS        = 0x00000008
.const MASK_EFLAGS_VM     = 0x00020000
.const MASK_EFLAGS_32_TSK = 0x00277FD5
.const MASK_DR6_BT        = 0x00008000
.const MASK_REG37_EXT     = 0x10000000

.entry UIP_SEG_IDT_TASK_GATE  ms_task_idt_gate
.entry UIP_SEG_JMP_TASK_GATE  ms_task_jmp_gate
.entry UIP_SEG_CALL_TASK_GATE ms_task_call_gate
.entry UIP_SEG_JMP_TSS        ms_task_jmp_tss
.entry UIP_SEG_CALL_TSS       ms_task_call_tss

; -----------------------------------------------------------------------------
; Entry points (from SEGBUILD OF=1 or PM IRET NT=1)
; -----------------------------------------------------------------------------
ms_task_idt_gate:
    ; TMP7=gate_lo (selector in [31:16]), TMP4=saved_ip, TMP6=err_pkt, REG.37[28]=ext
    TMP2 := SHR.DSZ32(TMP7, #16)
    TMP0 := AND.DSZ32(SEG_FAULT_CTX, CROM(MASK_REG37_EXT))
    TMP9 := OR.DSZ32(TMP0, #5)
    TMP1 := OR.DSZ32(TMP0, CROM(REG37_TASK_PRE))
    SEG_FAULT_CTX := MOVE.DSZ32(ZERO_VAL, TMP1)
    .goto ms_task_load_avail_tss

ms_task_jmp_gate:
    TMP2 := SHR.DSZ32(TMP7, #16)
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := MOVE.DSZ32(#0)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_TASK_PRE))
    .goto ms_task_load_avail_tss

ms_task_call_gate:
    TMP2 := SHR.DSZ32(TMP7, #16)
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := MOVE.DSZ32(#1)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_TASK_PRE))
    .goto ms_task_load_avail_tss

ms_task_jmp_tss:
    ; Direct GDT TSS via JMP FAR: TMP2=sel, TMP7=desc_lo, TMP8=desc_hi already loaded
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := MOVE.DSZ32(#0)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_TASK_PRE))
    .goto ms_task_install_avail_r2

ms_task_call_tss:
    ; Direct GDT TSS via CALL FAR: TMP2=sel, TMP7=desc_lo, TMP8=desc_hi already loaded
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := MOVE.DSZ32(#1)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_TASK_PRE))
    .goto ms_task_install_avail_r2

ms_task_iret:
    ; PM IRET with NT=1: load backlink TSS selector from [SEG_TR + 0]
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := MOVE.DSZ32(#2)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_TASK_PRE))
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_TEMP0)
    TMP7 := LOAD.DSZ64(DESC_READ_TSS, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; Validate busy 16/32-bit GDT TSS and install into SEG.2 (mode 0x0A -> LSEG_2)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(TSS_BACKLINK, TEMP0))
    .goto ms_task_check_incoming_limit

ms_task_load_avail_tss:
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_TEMP0)
    TMP7 := LOAD.DSZ64(DESC_READ_TSS, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
ms_task_install_avail_r2:
    ; Validate available 16/32-bit GDT TSS and install into SEG.2 (mode 0x0B -> LSEG_2)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(TSS_AVAIL, TEMP0))

; -----------------------------------------------------------------------------
; Verify incoming TSS limit (>= 0x67 for 32-bit TSS, >= 0x2B for 16-bit TSS)
; -----------------------------------------------------------------------------
ms_task_check_incoming_limit:
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TEMP0)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, ms_task_chk_lim16)
    TMP1 := MOVE.DSZ32(#0x67)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP1, SEG_TEMP0)
    .goto ms_task_save_old
ms_task_chk_lim16:
    TMP1 := MOVE.DSZ32(#0x2B)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP1, SEG_TEMP0)

; -----------------------------------------------------------------------------
; Save outgoing task state into current SEG_TR (32-bit or 16-bit TSS)
; -----------------------------------------------------------------------------
ms_task_save_old:
    TMP5 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    ; If IRET (link mode == 2), clear NT in saved outgoing EFLAGS
    TMP0 := AND.DSZ32(TMP9, #3)
    TMP0 := SUB.DSZ32(TMP0, #2)
    U_JCC_T.NZ(TMP0, ms_task_save_dispatch)
    TMP5 := AND.DSZ32(TMP5, CROM(MASK_CLEAR_NT))

ms_task_save_dispatch:
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TR)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, ms_task_save_old16)

    ; --- Save into 32-bit outgoing TSS ---
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ32(OFFSET(0x20), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ32(OFFSET(0x24), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EAX)
    STA.DSZ32(OFFSET(0x28), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, ECX)
    STA.DSZ32(OFFSET(0x2C), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EDX)
    STA.DSZ32(OFFSET(0x30), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EBX)
    STA.DSZ32(OFFSET(0x34), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, ESP)
    STA.DSZ32(OFFSET(0x38), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EBP)
    STA.DSZ32(OFFSET(0x3C), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, ESI)
    STA.DSZ32(OFFSET(0x40), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EDI)
    STA.DSZ32(OFFSET(0x44), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_ES)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x48), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_CS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x4C), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_SS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x50), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_DS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x54), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_FS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ32(OFFSET(0x58), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_GS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ32(OFFSET(0x5C), ZERO_VAL, SEG_TR)
    .goto ms_task_update_busy

    ; --- Save into 16-bit outgoing TSS ---
ms_task_save_old16:
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16(OFFSET(0x0E), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ16(OFFSET(0x10), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EAX)
    STA.DSZ16(OFFSET(0x12), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, ECX)
    STA.DSZ16(OFFSET(0x14), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EDX)
    STA.DSZ16(OFFSET(0x16), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EBX)
    STA.DSZ16(OFFSET(0x18), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, ESP)
    STA.DSZ16(OFFSET(0x1A), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EBP)
    STA.DSZ16(OFFSET(0x1C), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, ESI)
    STA.DSZ16(OFFSET(0x1E), ZERO_VAL, SEG_TR)
    STRD.DSZ32(ZERO_VAL, EDI)
    STA.DSZ16(OFFSET(0x20), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_ES)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x22), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_CS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x24), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_SS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x26), ZERO_VAL, SEG_TR)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_DS)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(OFFSET(0x28), ZERO_VAL, SEG_TR)

; -----------------------------------------------------------------------------
; Update Busy bits in GDT & write backlink in IA-32 order:
;   1. JMP(0)/CALL(1): set Busy bit on incoming TSS (TMP2) in GDT
;   2. JMP(0)/IRET(2): clear Busy bit on outgoing TSS (TMP3) in GDT
;   3. CALL(1): write outgoing TR selector into incoming TSS backlink (+0)
; -----------------------------------------------------------------------------
ms_task_update_busy:
    TMP3 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_TR)
    TMP0 := AND.DSZ32(TMP9, #3)
    ; Step 1: If IRET (2), incoming TSS is already Busy -> skip setting new Busy
    TMP1 := SUB.DSZ32(TMP0, #2)
    U_JCC_T.Z(TMP1, ms_task_clear_old_busy)
    ; Set Busy bit (bit 9 of desc_high) on incoming TSS (TMP2) in GDT
    TMP7 := XLOAD.LOCK.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP8 := OR.DSZ32(TMP8, CROM(MASK_TSS_BUSY))
    TMP7 := WUCONCAT.DSZ32(TMP8, TMP7)
    TMP1 := AND.DSZ32(TMP2, CROM(MASK_DESC_OFF))
    STRD.DSZ64(ZERO_VAL, TMP7)
    STA.LOCK.DSZ64(ZERO_OFFSET, TMP1, SEG_GDTR)
    ; Refresh SEG.2 with Busy=1 descriptor before copying to TR
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(RAW, TEMP0))

    ; Step 2: If CALL/IDT (1), keep old Busy=1 and write backlink
    TMP1 := SUB.DSZ32(TMP0, #1)
    U_JCC_T.Z(TMP1, ms_task_write_backlink)

ms_task_clear_old_busy:
    ; JMP (0) or IRET (2): clear Busy bit (bit 9 of desc_high) on old TSS in GDT
    TMP7 := XLOAD.LOCK.DSZ64(DESC_READ, TMP3, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP8 := AND.DSZ32(TMP8, CROM(MASK_CLEAR_BUSY))
    TMP7 := WUCONCAT.DSZ32(TMP8, TMP7)
    TMP1 := AND.DSZ32(TMP3, CROM(MASK_DESC_OFF))
    STRD.DSZ64(ZERO_VAL, TMP7)
    STA.LOCK.DSZ64(ZERO_OFFSET, TMP1, SEG_GDTR)
    .goto ms_task_commit_tr

ms_task_write_backlink:
    STRD.DSZ32(ZERO_VAL, TMP3)
    STA.DSZ16(ZERO_OFFSET, ZERO_VAL, SEG_TEMP0)

; -----------------------------------------------------------------------------
; Commit TR, CR0.TS=1, CR3 (32b), EIP, EFLAGS, GPRs, then BTR REG.37 #20!
; -----------------------------------------------------------------------------
ms_task_commit_tr:
    MOVSEG(SEG_TEMP0, DST_SEG(TR))
    TMP0 := MOVEFROMCREG(CR_CR0)
    TMP0 := OR.DSZ32(TMP0, CROM(MASK_CR0_TS))
    MOVETOCREG(CR_CR0, TMP0)

    ; Branch on incoming TSS width (32-bit vs 16-bit)
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TR)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, ms_task_load_in16)

    ; --- Load incoming 32-bit TSS ---
    TMPC := MOVE.DSZ32(#1)
    ; Reload CR3 + flush DTLB (all non-global) and ITLB (cmd=8 all non-global)
    TMP0 := LOAD.DSZ32(OFFSET(0x1C), ZERO_VAL, SEG_TR)
    MOVETOCREG(CR_CR3, TMP0)
    TMP1 := MOVE.DSZ32(#4)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    CACHE_MAINT(ZERO_VAL, TMP1)
    TMP1 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_TLB_FLUSH, TMP1)
    SIGEVENT(ZERO_VAL, #204)
    ; Incoming EIP -> TMP3, stage into MACRO_IP for post-commit #TS fault IP
    TMP3 := LOAD.DSZ32(OFFSET(0x20), ZERO_VAL, SEG_TR)
    MACRO_IP := SIGEVENT(TMP3, #92, EVENT_FAULT)
    ; Incoming EFLAGS -> TMP5 (set NT=1 if CALL/IDT)
    TMP5 := LOAD.DSZ32(OFFSET(0x24), ZERO_VAL, SEG_TR)
    TMP5 := AND.DSZ32(TMP5, CROM(MASK_EFLAGS_32_TSK))
    TMP0 := AND.DSZ32(TMP9, #3)
    TMP0 := SUB.DSZ32(TMP0, #1)
    U_JCC_T.NZ(TMP0, ms_task_load_gprs32)
    TMP5 := OR.DSZ32(TMP5, CROM(MASK_SET_NT))
ms_task_load_gprs32:
    SystemFlags := MOVE.DSZ32(TMP5)
    EAX := LOAD.DSZ32(OFFSET(0x28), ZERO_VAL, SEG_TR)
    ECX := LOAD.DSZ32(OFFSET(0x2C), ZERO_VAL, SEG_TR)
    EDX := LOAD.DSZ32(OFFSET(0x30), ZERO_VAL, SEG_TR)
    EBX := LOAD.DSZ32(OFFSET(0x34), ZERO_VAL, SEG_TR)
    ESP := LOAD.DSZ32(OFFSET(0x38), ZERO_VAL, SEG_TR)
    EBP := LOAD.DSZ32(OFFSET(0x3C), ZERO_VAL, SEG_TR)
    ESI := LOAD.DSZ32(OFFSET(0x40), ZERO_VAL, SEG_TR)
    EDI := LOAD.DSZ32(OFFSET(0x44), ZERO_VAL, SEG_TR)
    ; Read incoming T-bit ([SEG_TR + 0x64][0]) into TMPD
    TMPD := LOAD.DSZ16(OFFSET(0x64), ZERO_VAL, SEG_TR)
    TMPD := AND.DSZ32(TMPD, #1)
    ; Pre-load incoming selectors (ES, CS, SS, DS, FS, GS) and CPL BEFORE task commit point
    ; so any post-commit #TS fault sees the incoming task's selectors per IA-32 Vol. 3 §7.3!
    TMP2 := LOAD.DSZ16(OFFSET(0x48), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_ES)
    TMP2 := LOAD.DSZ16(OFFSET(0x4C), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_CS)
    TMP0 := AND.DSZ32(TMP2, #3)
    MOVETOCREG(CR_CPL, TMP0)
    TMP2 := LOAD.DSZ16(OFFSET(0x50), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_SS)
    TMP2 := LOAD.DSZ16(OFFSET(0x54), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_DS)
    TMP2 := LOAD.DSZ16(OFFSET(0x58), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_FS)
    TMP2 := LOAD.DSZ16(OFFSET(0x5C), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_GS)
    ; TASK COMMIT POINT: clear bit 20 of REG.37 -> task_committed = 1!
    SEG_FAULT_CTX := BTR.DSZ32(SEG_FAULT_CTX, #20)
    ; Clear tentative VM during PM LDTR descriptor load/SEGBUILD, then restore TMP5 (which may have VM=1!)
    SystemFlags := BTR.DSZ32(SystemFlags, #17, F_SYS)
    ; Load incoming LDTR ([SEG_TR + 0x60])
    TMP2 := LOAD.DSZ16(OFFSET(0x60), ZERO_VAL, SEG_TR)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(LDTR, LDTR))
    SystemFlags := MOVE.DSZ32(TMP5)
    ; Check if incoming EFLAGS.VM == 1 (VM86 incoming task!)
    TMP0 := AND.DSZ32(TMP5, CROM(MASK_EFLAGS_VM))
    U_JCC_T.NZ(TMP0, ms_task_load_vm86_segs)
    ; Protected-mode 32-bit incoming task: validate/load SS, DS, ES, FS, GS, CS
    ; Load SS ([SEG_TR + 0x50])
    TMP2 := LOAD.DSZ16(OFFSET(0x50), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_ss32_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_ss32_build
ms_task_ss32_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_ss32_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    ; Load DS ([SEG_TR + 0x54])
    TMP2 := LOAD.DSZ16(OFFSET(0x54), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_ds32_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_ds32_build
ms_task_ds32_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_ds32_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, DS))
    ; Load ES ([SEG_TR + 0x48])
    TMP2 := LOAD.DSZ16(OFFSET(0x48), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_es32_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_es32_build
ms_task_es32_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_es32_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, ES))
    ; Load FS ([SEG_TR + 0x58])
    TMP2 := LOAD.DSZ16(OFFSET(0x58), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_fs32_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_fs32_build
ms_task_fs32_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_fs32_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, FS))
    ; Load GS ([SEG_TR + 0x5C])
    TMP2 := LOAD.DSZ16(OFFSET(0x5C), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_gs32_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_gs32_build
ms_task_gs32_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_gs32_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, GS))
    ; Load CS ([SEG_TR + 0x4C], SEGBUILD_JMP_GATE_CS -> IA04.079; task_committed enforces RPL == CPL -> #TS!)
    TMP2 := LOAD.DSZ16(OFFSET(0x4C), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_cs32_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_cs32_build
ms_task_cs32_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_cs32_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(JMP_GATE_CS, CS))
    .goto ms_task_finish

    ; --- VM86 incoming 32-bit task: load VM86 CS, SS, ES, DS, FS, GS, then CPL=3 ---
ms_task_load_vm86_segs:
    TMP2 := LOAD.DSZ16(OFFSET(0x4C), ZERO_VAL, SEG_TR)
    SEGBUILD(ZERO, TMP2, SEG_CS, BUILD(JMP_GATE_CS, CS))
    TMP2 := LOAD.DSZ16(OFFSET(0x50), ZERO_VAL, SEG_TR)
    SEGBUILD(ZERO, TMP2, SEG_SS, BUILD(STACK, SS))
    TMP2 := LOAD.DSZ16(OFFSET(0x48), ZERO_VAL, SEG_TR)
    SEGBUILD(ZERO, TMP2, SEG_ES, BUILD(DATA, ES))
    TMP2 := LOAD.DSZ16(OFFSET(0x54), ZERO_VAL, SEG_TR)
    SEGBUILD(ZERO, TMP2, SEG_DS, BUILD(DATA, DS))
    TMP2 := LOAD.DSZ16(OFFSET(0x58), ZERO_VAL, SEG_TR)
    SEGBUILD(ZERO, TMP2, SEG_FS, BUILD(DATA, FS))
    TMP2 := LOAD.DSZ16(OFFSET(0x5C), ZERO_VAL, SEG_TR)
    SEGBUILD(ZERO, TMP2, SEG_GS, BUILD(DATA, GS))
    TMP0 := MOVE.DSZ32(#3)
    MOVETOCREG(CR_CPL, TMP0)
    .goto ms_task_finish

    ; --- Load incoming 16-bit TSS ---
ms_task_load_in16:
    TMPC := MOVE.DSZ32(#0)
    TMPD := MOVE.DSZ32(#0)
    TMP3 := LOAD.DSZ16(OFFSET(0x0E), ZERO_VAL, SEG_TR)
    MACRO_IP := SIGEVENT(TMP3, #92, EVENT_FAULT)
    TMP5 := LOAD.DSZ16(OFFSET(0x10), ZERO_VAL, SEG_TR)
    TMP5 := AND.DSZ32(TMP5, CROM(MASK_EFLAGS_32_TSK))
    TMP0 := AND.DSZ32(TMP9, #3)
    TMP0 := SUB.DSZ32(TMP0, #1)
    U_JCC_T.NZ(TMP0, ms_task_load_gprs16)
    TMP5 := OR.DSZ32(TMP5, CROM(MASK_SET_NT))
ms_task_load_gprs16:
    SystemFlags := MOVE.DSZ32(TMP5)
    ; P6 16-bit TSS load sets upper 16 bits of EAX..EDI to 0xFFFF
    TMP0 := LOAD.DSZ16(OFFSET(0x12), ZERO_VAL, SEG_TR)
    EAX := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x14), ZERO_VAL, SEG_TR)
    ECX := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x16), ZERO_VAL, SEG_TR)
    EDX := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x18), ZERO_VAL, SEG_TR)
    EBX := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x1A), ZERO_VAL, SEG_TR)
    ESP := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x1C), ZERO_VAL, SEG_TR)
    EBP := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x1E), ZERO_VAL, SEG_TR)
    ESI := OR.DSZ32(TMP0, CROM(MASK_HI16))
    TMP0 := LOAD.DSZ16(OFFSET(0x20), ZERO_VAL, SEG_TR)
    EDI := OR.DSZ32(TMP0, CROM(MASK_HI16))
    ; Pre-load incoming 16-bit TSS selectors (ES, CS, SS, DS; FS=GS=0) and CPL BEFORE commit
    TMP2 := LOAD.DSZ16(OFFSET(0x22), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_ES)
    TMP2 := LOAD.DSZ16(OFFSET(0x24), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_CS)
    TMP0 := AND.DSZ32(TMP2, #3)
    MOVETOCREG(CR_CPL, TMP0)
    TMP2 := LOAD.DSZ16(OFFSET(0x26), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_SS)
    TMP2 := LOAD.DSZ16(OFFSET(0x28), ZERO_VAL, SEG_TR)
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_DS)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_FS)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_GS)
    ; TASK COMMIT POINT: clear bit 20 of REG.37 -> task_committed = 1!
    SEG_FAULT_CTX := BTR.DSZ32(SEG_FAULT_CTX, #20)
    ; Load incoming LDTR ([SEG_TR + 0x2A])
    TMP2 := LOAD.DSZ16(OFFSET(0x2A), ZERO_VAL, SEG_TR)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(LDTR, LDTR))
    ; Validate/load SS, DS, ES, CS; nullify FS, GS
    TMP2 := LOAD.DSZ16(OFFSET(0x26), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_ss16_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_ss16_build
ms_task_ss16_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_ss16_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    TMP2 := LOAD.DSZ16(OFFSET(0x28), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_ds16_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_ds16_build
ms_task_ds16_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_ds16_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, DS))
    TMP2 := LOAD.DSZ16(OFFSET(0x22), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_es16_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_es16_build
ms_task_es16_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_es16_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, ES))
    TMP2 := LOAD.DSZ16(OFFSET(0x24), ZERO_VAL, SEG_TR)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_task_cs16_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_task_cs16_build
ms_task_cs16_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_task_cs16_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(JMP_GATE_CS, CS))
    ; Nullify FS and GS for 16-bit TSS
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, FS))
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, GS))

; -----------------------------------------------------------------------------
; Finish incoming task: sync SASZ/CS, push IDT error code if any, arm T-bit #DB
; -----------------------------------------------------------------------------
ms_task_finish:
    SYNC_SASZ(ZERO, ZERO)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    ; Push error code onto incoming task's stack if IDT Task Gate with err (TMP6[5:4]!=0)
    TMP0 := AND.DSZ32(TMP6, #48)
    U_JCC_T.Z(TMP0, ms_task_check_tbit)
    TMP1 := SHR.DSZ32(TMP6, #16)
    TMP0 := OR.DSZ32(TMPC, TMPC)
    U_JCC_T.Z(TMP0, ms_task_err16)
    TMP2 := SUB.DSZ32(ESP, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMP2, SEG_SS)
    ESP := MOVE.DSZ32(ZERO_VAL, TMP2)
    .goto ms_task_check_tbit
ms_task_err16:
    TMP2 := SUB.DSZ16(ESP, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP2, SEG_SS)
    SP := MOVE.DSZ16(ZERO_VAL, TMP2)

ms_task_check_tbit:
    TMP0 := OR.DSZ32(TMPD, TMPD)
    U_JCC_T.Z(TMP0, ms_task_done)
    TMP1 := MOVE.DSZ32(CROM(MASK_DR6_BT))
    MOVETOCREG(CR_ALT_DR6, TMP1)
ms_task_done:
    SEG_FAULT_CTX := MOVE.DSZ32(#0)
    [EOM] SET_NEXT_IP(TMPB, TMP3)
