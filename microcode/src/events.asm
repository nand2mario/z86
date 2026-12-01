; z86 Unified Clean-Room Microcode — Exceptions, Interrupts, IRET & Real/Protected/V86 Event Delivery

@inst int3 op=CC rep=any [XLAT4, MICROCODE]
    TMP2 := MOVE.DSZ32(#3)
    TMP6 := MOVE.DSZ32(#0)
[MS] -> ms_int_sw_common

@inst int_imm op=CD rep=any imm=8 [ENTRY, MICROCODE] -> ms_int_imm
@inst into op=CE rep=any [XLAT4, MICROCODE]
    TMP2 := MOVE.DSZ32(#4)
    TMP6 := MOVE.DSZ32(#0)
[MS] -> ms_into_body

@inst int1 op=F1 rep=any [XLAT4, MICROCODE]
    TMP2 := MOVE.DSZ32(#1)
    TMP6 := MOVE.DSZ32(#12)
[MS] -> ms_int1_body

; ==========================================================================
; MSROM routines (ms_events.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Events, Software Interrupts, BOUND, UD2 & IRET/IRETD
; Supports Real Mode, Protected Mode (IDT Int/Trap/Task Gates, Inter-Priv TSS
; Stack Switch, Error Codes, NT=1 Task Return), and VM86 / VME Mode!
; Authored strictly from IA-32 SDM Vol. 2/3 & rtl/ execution contracts.
; =============================================================================

.const REG37_EVENT_A      = 0xA0000004
.const REG37_IRET         = 0x80040004
.const MASK_CLR_IF_TF_AC  = 0xFFFAFCFF
.const MASK_CLR_PM_EVENT  = 0xFFFCBEFF
.const MASK_CLR_IF        = 0xFFFFFDFF
.const MASK_LO16          = 0x0000FFFF
.const MASK_HI16          = 0xFFFF0000
.const MASK_RM_EFLAGS32   = 0x00247FD5
.const MASK_PM_IRET_BASE  = 0x00254DD5
.const MASK_PM_IRET_IF    = 0x00000200
.const MASK_PM_IRET_IOPL  = 0x00003000
.const MASK_PM_IRET_CPL0  = 0x00183200
.const MASK_VM86_EFLAGS32 = 0x003F7FD5
.const MASK_VIF_BIT       = 0x00080000
.const MASK_REG37_BIT20   = 0x00100000

.entry RM_EVENT_DELIVERY rm_event_delivery
.entry PM_EVENT_DELIVERY pm_event_delivery

; -----------------------------------------------------------------------------
; Hardware Real-Mode Event Delivery (interrupts, traps, faults)
; Hardware seeds: TMP2 = vector, TMP4 = saved_ip, TMP9 = RF (0x10000) or 0.
; -----------------------------------------------------------------------------
rm_event_delivery:
    [BOM] TMP0 := MOVE.DSZ32(#32)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    .goto rm_event_common

rm_event_common:
    MOVETOCREG(CR_ALT_DR6, ZERO)
    ; IVT entry at IDTR + vector * 4: single 32-bit load (low16=IP, high16=CS)
    TMP5 := SHL.DSZ32(TMP2, #2)
    TMP1 := LOAD.DSZ32(ZERO_OFFSET, TMP5, SEG_IDTR)
    TMP0 := AND.DSZ32(TMP1, CROM(MASK_LO16))
    TMP1 := SHR.DSZ32(TMP1, #16)
    ; Capture architectural EFLAGS | RF and old CS selector
    TMP3 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP3 := OR.DSZ32(TMP3, TMP9)
    TMP7 := RDSEGFLD(SEG_FIELD.SEL, SEG_CS)
    ; Push 16-bit FLAGS, CS, IP onto SS:SP (16-bit SP wrap via ESP_SASZ)
    TMP8 := SUB.DSZ16(ESP_SASZ, #2)
    STRD.DSZ32(ZERO_VAL, TMP3)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP8, SEG_SS)
    TMP8 := SUB.DSZ16(TMP8, #2)
    STRD.DSZ32(ZERO_VAL, TMP7)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP8, SEG_SS)
    TMP8 := SUB.DSZ16(TMP8, #2)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP8, SEG_SS)
    ESP_SASZ := MOVE.DSZ16(TMP8)
    ; Clear IF, TF, AC in EFLAGS (IA-32 Vol. 3 §5.12)
    TMP5 := AND.DSZ32(TMP3, CROM(MASK_CLR_IF_TF_AC))
    SystemFlags := MOVE.DSZ32(TMP5)
    ; Load real-mode CS, sync CS base, check target IP, stage next IP
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(JMP_FAR, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    SET_NEXT_IP(TMPB, TMP0)
    ; Complete control_protocol handshake & serialize via SIGEVENT(#231)
    EVENT_ERRCODE := MOVE.DSZ32(TMP4)
    MOVSEG(SEG_CS, DST_SEG(LSEG4))
    TMP5 := RDSEGFLD(SEG_FIELD.LIMIT, SEG_FIELD.LIMIT, SEG_CS)
    TMP5 := ADD.DSZ32(TMP5, #1)
    MACRO_LEN := WUCONCAT.DSZ32(TMP5, ZERO)
    TMP5 := MOVE.DSZ32(#1)
    MOVETOCREG(CR_EVENT_COMMIT, TMP5)
    SEG_FAULT_CTX := MOVE.DSZ32(#255)
    [EOM] SIGEVENT(TMP0, #231)

; -----------------------------------------------------------------------------
; Hardware Protected-Mode / VM86 Event Delivery (PM_EVENT_DELIVERY)
; Hardware seeds:
;   TMP2 = vector, TMP4 = saved_ip, TMP6 = {err16, 0x10/0x20} or 0,
;   TMP9 = eflags | (RF if fault else 0), TMPA = committed eflags (bit 17 = VM),
;   REG.37 = 0xB0000004 (bit 29=IDT, bit 28=EXT).
; -----------------------------------------------------------------------------
pm_event_delivery:
    [BOM] TMP0 := MOVE.DSZ32(#32)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    TMPD := MOVE.DSZ32(#0)
    .goto pm_idt_deliver

; Software INT in PM (skip_dpl=0 -> enforce gate DPL >= CPL)
pm_sw_int_common:
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMPA := MOVE.DSZ32(ZERO_VAL, TMP9)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_EVENT_A))
    TMPD := MOVE.DSZ32(#1)
    .goto pm_idt_deliver

; Software INT1 (F1, ICEBP) in PM (skip_dpl=0, EXT=0)
; Clears DR7.GD, DR6[12:0], DEBUGCTL[1:0], and pushed RF (IA-32 Vol. 3 / P6)
pm_sw_int1_common:
    TMP0 := MOVEFROMCREG(CR_DR7)
    TMP0 := BTR.DSZ32(TMP0, #13)
    MOVETOCREG(CR_DR7, TMP0)
    TMP0 := MOVEFROMCREG(CR_DR6)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_DR6_KEEP))
    MOVETOCREG(CR_DR6, TMP0)
    TMP0 := MOVEFROMCREG(CR_DEBUGCTL)
    TMP0 := AND.DSZ32(TMP0, #-4)
    MOVETOCREG(CR_DEBUGCTL, TMP0)
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMPA := MOVE.DSZ32(ZERO_VAL, TMP9)
    TMP9 := BTR.DSZ32(TMP9, #16)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_EVENT_A))
    TMPD := MOVE.DSZ32(#0)

; -----------------------------------------------------------------------------
; Protected-Mode IDT Gate Delivery (shared by PM_EVENT_DELIVERY & SW INT)
; Live across SEGBUILD (never use TMP7/TMP8/TMPE for live state):
;   TMP2 = vector (then target_cs_sel), TMP3 = target offset,
;   TMP4 = saved_ip, TMP5 = old_cs, TMP6 = err_pkt,
;   TMP9 = saved eflags (with RF if fault), TMPA = committed eflags (bit 17 = VM),
;   TMPC = {bit1=gate_is_int, bit0=gate_is_32}, TMPD = check_dpl (1 for SW INT)
; -----------------------------------------------------------------------------
pm_idt_deliver:
    TMP5 := SHL.DSZ32(TMP2, #3)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP5, SEG_IDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; If software INT (TMPD != 0), check gate_DPL >= eff_cpl (else #GP(vec*8 | 2))
    TMP0 := OR.DSZ32(TMPD, TMPD)
    U_JCC_T.Z(TMP0, pm_idt_validate_gate)
    TMP0 := SHR.DSZ32(TMP8, #13)
    TMP0 := AND.DSZ32(TMP0, #3)
    TMP1 := MOVEFROMCREG(CR_CPL)
    TMP0 := SUB.DSZ32(TMP0, TMP1)
    U_JCC_T.AE(TMP0, pm_idt_validate_gate)
    ; Gate DPL < CPL -> #GP(vec*8 | 2) via SIGEVENT(#65) with REG.37[29]=1
    [EOM] SIGEVENT(ZERO_VAL, #65)

pm_idt_validate_gate:
    ; Clear tentative EFLAGS.VM (bit 17) so SEGBUILD_IDT_GATE and GDT/LDT CS/SS0
    ; loads run in Protected Mode while segment_unit still enforces VM86 DPL==0
    ; via committed_vm86! (TMPA retains original EFLAGS with VM=1.)
    SystemFlags := BTR.DSZ32(SystemFlags, #17, F_SYS)
    ; SEGBUILD_IDT_GATE (mode 0x0C): OF=1 -> IDT Task Gate, OF=0 -> Int/Trap Gate
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(IDT_GATE, TEMP0))
    U_JCC_T.O(TMP0, ms_far_assist_dispatch)

    ; Extract gate flags into TMPC: bit0 = 32b (TMP8[11]), bit1 = IntGate (!TMP8[8])
    TMPC := MOVE.DSZ32(#0)
    TMP0 := AND.DSZ32(TMP8, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, pm_idt_chk_intgate)
    TMPC := OR.DSZ32(TMPC, #1)
pm_idt_chk_intgate:
    TMP0 := AND.DSZ32(TMP8, CROM(MASK_ACCESSED))
    U_JCC_T.NZ(TMP0, pm_idt_extract_target)
    TMPC := OR.DSZ32(TMPC, #2)

pm_idt_extract_target:
    ; Target CS selector -> TMP2, target offset -> TMP3
    TMP2 := SHR.DSZ32(TMP7, #16)
    TMP3 := AND.DSZ32(TMP7, CROM(MASK_LO16))
    TMP0 := AND.DSZ32(TMPC, #1)
    U_JCC_T.Z(TMP0, pm_idt_load_cs)
    TMP1 := AND.DSZ32(TMP8, CROM(MASK_HI16))
    TMP3 := OR.DSZ32(TMP3, TMP1)

pm_idt_load_cs:
    ; Clear REG.37 IDT bit (bit 29) while preserving EXT bit (bit 28) for GDT/LDT CS load
    TMP0 := AND.DSZ32(SEG_FAULT_CTX, CROM(MASK_REG37_EXT))
    SEG_FAULT_CTX := MOVE.DSZ32(ZERO_VAL, TMP0)
    ; Save old CS selector in TMP5
    TMP5 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_CS)
    ; Load target CS descriptor from GDT/LDT into (TMP8, TMP7)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, pm_idt_cs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto pm_idt_cs_build
pm_idt_cs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
pm_idt_cs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; SEGBUILD_CALL_GATE_CS (mode 0x08 -> LSEG_CS): OF=1 means same-priv, OF=0 means inter-priv
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(CALL_GATE_CS, CS))
    U_JCC_T.O(TMP0, pm_idt_same_priv)

    ; --- Inter-Privilege IDT Gate (including VM86 -> CPL0!) ---
    ; Save old_SS in TMPD (TMPD is now free!), target_cpl in TMP1 (non-const s1 reads working LSEG_CS)
    TMPD := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_SS)
    TMP1 := RDSEGFLD(TMP3, ZERO_VAL, SEG_FIELD.SELECTOR, SEG_CS)
    TMP1 := AND.DSZ32(TMP1, #3)
    ; Set REG.37 = REG37_TSS_STACK | ext_bit so TSS/SS faults raise #TS(sel|ext)
    TMP0 := AND.DSZ32(SEG_FAULT_CTX, CROM(MASK_REG37_EXT))
    TMP0 := OR.DSZ32(TMP0, CROM(REG37_TSS_STACK))
    SEG_FAULT_CTX := MOVE.DSZ32(ZERO_VAL, TMP0)
    ; Read TSS ring stack (SS_new -> TMP2, ESP_new -> TMPB)
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TR)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, pm_idt_tss16)
    TMP0 := SHL.DSZ32(TMP1, #3)
    TMP0 := ADD.DSZ32(TMP0, #4)
    TMPB := LOAD.DSZ32(ZERO_OFFSET, TMP0, SEG_TR)
    TMP0 := ADD.DSZ32(TMP0, #4)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, SEG_TR)
    .goto pm_idt_load_ss
pm_idt_tss16:
    TMP0 := SHL.DSZ32(TMP1, #2)
    TMP0 := ADD.DSZ32(TMP0, #2)
    TMPB := LOAD.DSZ16(ZERO_OFFSET, TMP0, SEG_TR)
    TMP0 := ADD.DSZ32(TMP0, #2)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, SEG_TR)

pm_idt_load_ss:
    ; Switch CPL to target_cpl before validating SS_new
    MOVETOCREG(CR_CPL, TMP1)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, pm_idt_ss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto pm_idt_ss_build
pm_idt_ss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
pm_idt_ss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    SYNC_SASZ(ZERO, ZERO)
    ; Mask TMPB to 16b if new SS.B == 0
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, pm_idt_ss_armed)
    TMPB := AND.DSZ32(TMPB, CROM(MASK_LO16))
pm_idt_ss_armed:
    ; Set REG.37 = bit20 | ext so inner-stack push limit faults raise #SS(SS_new|ext)
    TMP0 := AND.DSZ32(SEG_FAULT_CTX, CROM(MASK_REG37_EXT))
    TMP0 := OR.DSZ32(TMP0, CROM(MASK_REG37_BIT20))
    SEG_FAULT_CTX := MOVE.DSZ32(ZERO_VAL, TMP0)
    ; Check if interrupted context was VM86 Mode (TMPA[17] == 1)
    TMP0 := AND.DSZ32(TMPA, CROM(MASK_EFLAGS_VM))
    U_JCC_T.Z(TMP0, pm_idt_push_outer_ssesp)

    ; --- VM86 -> CPL0: push GS, FS, DS, ES then nullify all four ---
    TMP0 := AND.DSZ32(TMPC, #1)
    U_JCC_T.Z(TMP0, pm_idt_vm86_push16)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_GS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_FS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_DS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_ES)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    .goto pm_idt_vm86_nullify
pm_idt_vm86_push16:
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_GS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_FS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_DS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_ES)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
pm_idt_vm86_nullify:
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, ES))
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, DS))
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, FS))
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, GS))

pm_idt_push_outer_ssesp:
    ; Push old_SS (TMPD) and old_ESP (ESP) onto new inner stack SEG_SS:TMPB
    TMP0 := AND.DSZ32(TMPC, #1)
    U_JCC_T.Z(TMP0, pm_idt_inter_push16)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMPD)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, ESP)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    ; Push EFLAGS (TMP9), old_CS (TMP5), saved_IP (TMP4), optional err_code
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP9)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMP0 := AND.DSZ32(TMP6, #48)
    U_JCC_T.Z(TMP0, pm_idt_inter_commit)
    TMP1 := SHR.DSZ32(TMP6, #16)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    .goto pm_idt_inter_commit

pm_idt_inter_push16:
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMPD)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, ESP)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP9)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMP0 := AND.DSZ32(TMP6, #48)
    U_JCC_T.Z(TMP0, pm_idt_inter_commit)
    TMP1 := SHR.DSZ32(TMP6, #16)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)

pm_idt_inter_commit:
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, pm_idt_set_esp32)
    TMPB := AND.DSZ32(TMPB, CROM(MASK_LO16))
pm_idt_set_esp32:
    ESP := MOVE.DSZ32(ZERO_VAL, TMPB)
    .goto pm_idt_finish_eflags

    ; --- Same-Privilege IDT Gate (push EFLAGS, CS, IP, optional error code) ---
pm_idt_same_priv:
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, pm_idt_same_ss32)
    TMPB := AND.DSZ32(ESP, CROM(MASK_LO16))
    .goto pm_idt_same_push_sel
pm_idt_same_ss32:
    TMPB := MOVE.DSZ32(ZERO_VAL, ESP)
pm_idt_same_push_sel:
    TMP0 := AND.DSZ32(TMPC, #1)
    U_JCC_T.Z(TMP0, pm_idt_same_push16)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP9)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    TMP0 := AND.DSZ32(TMP6, #48)
    U_JCC_T.Z(TMP0, pm_idt_same_esp)
    TMP1 := SHR.DSZ32(TMP6, #16)
    TMPB := SUB.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPB, SEG_SS)
    .goto pm_idt_same_esp

pm_idt_same_push16:
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP9)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)
    TMP0 := AND.DSZ32(TMP6, #48)
    U_JCC_T.Z(TMP0, pm_idt_same_esp)
    TMP1 := SHR.DSZ32(TMP6, #16)
    TMPB := SUB.DSZ32(TMPB, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPB, SEG_SS)

pm_idt_same_esp:
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, pm_idt_same_esp32)
    SP := MOVE.DSZ16(ZERO_VAL, TMPB)
    .goto pm_idt_finish_eflags
pm_idt_same_esp32:
    ESP := MOVE.DSZ32(ZERO_VAL, TMPB)

pm_idt_finish_eflags:
    ; Clear TF, NT, RF, VM (and IF if Interrupt Gate, TMPC[1]==1)
    TMP1 := AND.DSZ32(TMP9, CROM(MASK_CLR_PM_EVENT))
    TMP0 := AND.DSZ32(TMPC, #2)
    U_JCC_T.Z(TMP0, pm_idt_write_eflags)
    TMP1 := AND.DSZ32(TMP1, CROM(MASK_CLR_IF))
pm_idt_write_eflags:
    SystemFlags := MOVE.DSZ32(TMP1)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    SEG_FAULT_CTX := MOVE.DSZ32(#0)
    [EOM] SET_NEXT_IP(TMPB, TMP3)

; -----------------------------------------------------------------------------
; UD2 (0F 0B) — Unconditional #UD (vector 6)
; -----------------------------------------------------------------------------
ms_ud2:
    [BOM.EOM] SIGEVENT(#1)

; -----------------------------------------------------------------------------
; Software Interrupts: INT3 (CC), INT imm8 (CD ib), INTO (CE), INT1 (F1)
; XLAT prefixes for int3/into/int1 set TMP2 = vector (3, 4, 1).
; -----------------------------------------------------------------------------
ms_int_imm:
    [BOM] TMP2 := MOVE.DSZ32(M_IMM)
    ; Check VM86 Mode first (INT imm8 in VM86 requires IOPL==3 or VME IR bitmap)
    TMP0 := PSELECT_VM86(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, vm86_int_imm)
    .goto ms_int_sw_common

ms_into_body:
    U_JCC_T.O(ArithFLAGS, ms_int_sw_common)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

ms_int1_body:
    TMP0 := PSELECT_RM(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_int_rm_deliver)
    .goto pm_sw_int1_common

ms_int_sw_common:
    TMP0 := PSELECT_RM(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_int_rm_deliver)
    .goto pm_sw_int_common

ms_int_rm_deliver:
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP9 := MOVE.DSZ32(#0)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_EVENT_A))
    .goto rm_event_common

; -----------------------------------------------------------------------------
; VM86 INT imm8 (CD ib) — IA-32 Vol. 3 §16.3
;   If IOPL == 3: deliver through PM IDT (normal sw INT)
;   If IOPL < 3 and CR4.VME == 0: #GP(0)
;   If IOPL < 3 and CR4.VME == 1: probe TSS interrupt-redirection bitmap!
;     - bit == 1 -> #GP(0) (trap to V86 monitor)
;     - bit == 0 -> deliver via real-mode IVT at linear 0 + vec*4 (virtualize IF/IOPL!)
; -----------------------------------------------------------------------------
vm86_int_imm:
    TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, pm_sw_int_common)
    TMP0 := PSELECT_VME(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_pm_gp0_fault)
    ; VME enabled & IOPL < 3: read IOPB base at [SEG_TR + 0x66]; IR bitmap is 32 bytes BEFORE IOPB!
    TMP1 := LOAD.DSZ16(OFFSET(0x66), ZERO_VAL, SEG_TR)
    TMP1 := SUB.DSZ32(TMP1, #32)
    TMP3 := SHR.DSZ32(TMP2, #3)
    TMP1 := ADD.DSZ32(TMP1, TMP3)
    TMP5 := LOAD.DSZ8(ZERO_OFFSET, TMP1, SEG_TR)
    TMP3 := AND.DSZ32(TMP2, #7)
    TMP5 := BTEST.DSZ32(TMP5, TMP3)
    U_JCC_T.C(TMP5, ms_pm_gp0_fault)
    ; VME Method-4/5 redirect: deliver via real-mode IVT at linear 0 + vec*4!
    TMP5 := SHL.DSZ32(TMP2, #2)
    TMP1 := LOAD.DSZ32(ZERO_OFFSET, TMP5, SEG_LINSEG)
    TMP0 := AND.DSZ32(TMP1, CROM(MASK_LO16))
    TMP1 := SHR.DSZ32(TMP1, #16)
    ; Build pushed FLAGS image: set IOPL=3, copy VIF (bit 19) -> IF (bit 9)
    TMP3 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP6 := AND.DSZ32(TMP3, CROM(MASK_CLR_IF))
    TMP6 := OR.DSZ32(TMP6, CROM(MASK_PM_IRET_IOPL))
    TMP7 := AND.DSZ32(TMP3, CROM(MASK_VIF_BIT))
    TMP7 := SHR.DSZ32(TMP7, #10)
    TMP6 := OR.DSZ32(TMP6, TMP7)
    ; Push 16-bit FLAGS_img, CS, return IP onto VM86 SS:SP
    TMP4 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP7 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_CS)
    TMP8 := SUB.DSZ16(SP, #2)
    STRD.DSZ32(ZERO_VAL, TMP6)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP8, SEG_SS)
    TMP8 := SUB.DSZ16(TMP8, #2)
    STRD.DSZ32(ZERO_VAL, TMP7)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP8, SEG_SS)
    TMP8 := SUB.DSZ16(TMP8, #2)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP8, SEG_SS)
    SP := MOVE.DSZ16(ZERO_VAL, TMP8)
    ; Clear TF, AC, and VIF (NOT real IF!) in EFLAGS
    TMP3 := BTR.DSZ32(TMP3, #8)
    TMP3 := BTR.DSZ32(TMP3, #18)
    TMP3 := BTR.DSZ32(TMP3, #19)
    SystemFlags := MOVE.DSZ32(TMP3)
    ; Install VM86 CS, sync base, set next IP
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(JMP_FAR, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    [EOM] SET_NEXT_IP(TMPB, TMP0)

; -----------------------------------------------------------------------------
; BOUND r16/r32, m16&16 / m32&32 (62 /r) — IA-32 Vol. 2
; Raises #BR (vector 5) if index < lower_bound or index > upper_bound (signed).
; -----------------------------------------------------------------------------
ms_bound:
    [BOM] TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP3 := SUB.DSZ?(@REG_ddd, TMP0, OA_DSZ)
    U_JCC_T.L(TMP3, ms_bound_fault)
    TMP1 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := ADD.DSZ32(TMP1, M_OPSZ)
    TMP2 := LOAD.OPSZ(ZERO_OFFSET, TMP1, OA_DSZ_ASZ, SEG_OVR)
    TMP3 := SUB.DSZ?(@REG_ddd, TMP2, OA_DSZ)
    U_JCC_T.G(TMP3, ms_bound_fault)
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

ms_bound_fault:
    [EOM] SIGEVENT(#5)

; -----------------------------------------------------------------------------
; IRET (CF, 16-bit) & IRETD (CF, 32-bit) — Real Mode, Protected Mode & VM86/VME
; -----------------------------------------------------------------------------
ms_interrupt_return_bits_16:
    [BOM] TMP0 := PSELECT_RM(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_iret16_rm)
    TMP0 := PSELECT_VM86(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_iret16_vm86)
    TMPC := MOVE.DSZ32(#0)
    .goto ms_iret_pm

ms_interrupt_return_bits_32:
    [BOM] TMP0 := PSELECT_RM(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_iret32_rm)
    TMP0 := PSELECT_VM86(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_iret32_vm86)
    TMPC := MOVE.DSZ32(#1)
    .goto ms_iret_pm

; --- Real-Mode IRET (16-bit) ---
ms_iret16_rm:
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_IRET))
    TMP0 := MOVE.DSZ32(#4)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    TMP0 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP1 := LOAD.DSZ16.ASZ16(OFFSET(2), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP3 := LOAD.DSZ16.ASZ16(OFFSET(4), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP4 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP4 := AND.DSZ32(TMP4, CROM(MASK_HI16))
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_LO16))
    TMP3 := OR.DSZ32(TMP3, TMP4)
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(RETF, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, #6, OA_DSZ)
    SystemFlags := MOVE.DSZ32(TMP3)
    .goto ms_iret_rm_finish

; --- Real-Mode IRETD (32-bit) ---
ms_iret32_rm:
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_IRET))
    TMP0 := MOVE.DSZ32(#4)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    TMP0 := LOAD.DSZ32.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP1 := LOAD.DSZ16.ASZ16(OFFSET(4), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP3 := LOAD.DSZ32.ASZ16(OFFSET(8), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_RM_EFLAGS32))
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(RETF, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, #12, OA_DSZ)
    SystemFlags := MOVE.DSZ32(TMP3)

ms_iret_rm_finish:
    SET_NEXT_IP(TMPB, TMP0)
    MOVSEG(SEG_CS, DST_SEG(LSEG4))
    MOVSEG(SEG_SS, DST_SEG(LSEG5))
    TMP5 := RDSEGFLD(SEG_FIELD.LIMIT, SEG_FIELD.LIMIT, SEG_CS)
    TMP5 := ADD.DSZ32(TMP5, #1)
    MACRO_LEN := WUCONCAT.DSZ32(TMP5, ZERO)
    SEG_FAULT_CTX := MOVE.DSZ32(#255)
    [EOM] SIGEVENT(TMP0, #231)

; --- VM86 IRET (16-bit) & IRETD (32-bit) ---
ms_iret32_vm86:
    ; IRETD in VM86 requires IOPL==3 (VME does NOT virtualize 32-bit IRETD!)
    TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_pm_gp0_fault)
    TMP0 := LOAD.DSZ32.ASZ16(ZERO_OFFSET, SP, SEG_SS)
    TMP1 := LOAD.DSZ16.ASZ16(OFFSET(4), SP, SEG_SS)
    TMP3 := LOAD.DSZ32.ASZ16(OFFSET(8), SP, SEG_SS)
    ; Keep VM=1, IOPL=3, VIP/VIF unchanged
    TMP4 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP4 := AND.DSZ32(TMP4, CROM(MASK_VM86_KEEP_HI))
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_VM86_IRET_MOD))
    TMP3 := OR.DSZ32(TMP3, TMP4)
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(RETF, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    SP := ADD.DSZ16(SP, #12)
    SystemFlags := MOVE.DSZ32(TMP3)
    [EOM] SET_NEXT_IP(TMPB, TMP0)

.const MASK_VM86_KEEP_HI  = 0x001A3000
.const MASK_VM86_IRET_MOD = 0x00254FD5
.const MASK_VM86_VME_MOD  = 0x00004DD5
.const MASK_VM86_VME_KEEP = 0xFFF7B200

ms_iret16_vm86:
    TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_iret16_vm86_iopl3)
    ; IOPL < 3: requires VME=1, and fails #GP(0) if TF=1 in popped FLAGS or (VIP=1 && IF=1)
    TMP0 := PSELECT_VME(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_pm_gp0_fault)
    TMP0 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, SP, SEG_SS)
    TMP1 := LOAD.DSZ16.ASZ16(OFFSET(2), SP, SEG_SS)
    TMP3 := LOAD.DSZ16.ASZ16(OFFSET(4), SP, SEG_SS)
    ; If popped TF==1 -> #GP(0)
    TMP5 := BTEST.DSZ32(TMP3, #8)
    U_JCC_T.C(TMP5, ms_pm_gp0_fault)
    ; If VIP==1 and popped IF==1 -> #GP(0)
    TMP4 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP5 := BTEST.DSZ32(TMP4, #20)
    U_JCC_T.NC(TMP5, ms_iret16_vme_ok)
    TMP5 := BTEST.DSZ32(TMP3, #9)
    U_JCC_T.C(TMP5, ms_pm_gp0_fault)
ms_iret16_vme_ok:
    ; Copy popped IF (bit 9) -> VIF (bit 19), preserve real IF/IOPL/VM/VIP/upper16
    TMP5 := AND.DSZ32(TMP3, CROM(MASK_PM_IRET_IF))
    TMP5 := SHL.DSZ32(TMP5, #10)
    TMP4 := AND.DSZ32(TMP4, CROM(MASK_VM86_VME_KEEP))
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_VM86_VME_MOD))
    TMP3 := OR.DSZ32(TMP3, TMP4)
    TMP3 := OR.DSZ32(TMP3, TMP5)
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(RETF, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    SP := ADD.DSZ16(SP, #6)
    SystemFlags := MOVE.DSZ32(TMP3)
    [EOM] SET_NEXT_IP(TMPB, TMP0)

ms_iret16_vm86_iopl3:
    TMP0 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, SP, SEG_SS)
    TMP1 := LOAD.DSZ16.ASZ16(OFFSET(2), SP, SEG_SS)
    TMP3 := LOAD.DSZ16.ASZ16(OFFSET(4), SP, SEG_SS)
    TMP4 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP4 := AND.DSZ32(TMP4, CROM(MASK_VM86_KEEP_HI))
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_LO16))
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_VM86_IRET_MOD))
    TMP3 := OR.DSZ32(TMP3, TMP4)
    SEGBUILD(ZERO, TMP1, SEG_CS, BUILD(RETF, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP0, SEG_CS)
    SP := ADD.DSZ16(SP, #6)
    SystemFlags := MOVE.DSZ32(TMP3)
    [EOM] SET_NEXT_IP(TMPB, TMP0)

; --- Protected-Mode IRET / IRETD (TMPC = 0 for 16b, 1 for 32b) ---
ms_iret_pm:
    ; Check EFLAGS.NT (bit 14): if NT==1, perform nested task return!
    TMP9 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP0 := BTEST.DSZ32(TMP9, #14)
    U_JCC_T.C(TMP0, ms_task_iret)
    ; Pop return IP/EIP -> TMP3, CS -> TMP2, EFLAGS -> TMP4
    TMP0 := OR.DSZ32(TMPC, TMPC)
    U_JCC_T.NZ(TMP0, ms_iret_pm_pop32)
    TMP3 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP2 := LOAD.DSZ16.ASZ16(OFFSET(2), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP4 := LOAD.DSZ16.ASZ16(OFFSET(4), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP0 := AND.DSZ32(TMP9, CROM(MASK_HI16))
    TMP4 := OR.DSZ32(TMP4, TMP0)
    .goto ms_iret_pm_load_cs

ms_iret_pm_pop32:
    TMP3 := LOAD.DSZ32.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP2 := LOAD.DSZ16.ASZ16(OFFSET(4), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP4 := LOAD.DSZ32.ASZ16(OFFSET(8), ESP_SASZ, SEG_SS, OA_ASZ)
    ; Check Ring-0 -> VM86 IRETD (CPL==0 && popped EFLAGS.VM==1)
    TMP0 := AND.DSZ32(TMP4, CROM(MASK_EFLAGS_VM))
    U_JCC_T.Z(TMP0, ms_iret_pm_load_cs)
    TMP0 := PSELECT_CPL0(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_iret_ring0_to_vm86)

ms_iret_pm_load_cs:
    ; Save old CPL in TMPD for EFLAGS IOPL/IF permission check
    TMPD := MOVEFROMCREG(CR_CPL)
    ; Load target CS descriptor from GDT/LDT into (TMP8, TMP7)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_iret_pm_cs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_iret_pm_cs_build
ms_iret_pm_cs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_iret_pm_cs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; SEGBUILD_RETF (mode 0x05 -> LSEG_CS): OF=1 means outer-priv return!
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(RETF, CS))
    U_JCC_T.O(TMP0, ms_iret_pm_outer)

    ; --- Same-Privilege PM IRET / IRETD ---
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    TMP0 := OR.DSZ32(TMPC, TMPC)
    U_JCC_T.NZ(TMP0, ms_iret_same_sp32)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, #6, OA_DSZ)
    .goto ms_iret_pm_apply_eflags
ms_iret_same_sp32:
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, #12, OA_DSZ)
    .goto ms_iret_pm_apply_eflags

    ; --- Outer-Privilege PM IRET / IRETD (new_cpl > old_cpl) ---
ms_iret_pm_outer:
    TMP0 := OR.DSZ32(TMPC, TMPC)
    U_JCC_T.NZ(TMP0, ms_iret_outer_pop32)
    TMP5 := LOAD.DSZ16.ASZ16(OFFSET(6), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP2 := LOAD.DSZ16.ASZ16(OFFSET(8), ESP_SASZ, SEG_SS, OA_ASZ)
    .goto ms_iret_outer_ss
ms_iret_outer_pop32:
    TMP5 := LOAD.DSZ32.ASZ16(OFFSET(12), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP2 := LOAD.DSZ16.ASZ16(OFFSET(16), ESP_SASZ, SEG_SS, OA_ASZ)

ms_iret_outer_ss:
    ; Set CPL = new_CS.RPL before validating outer SS (non-const s1 reads working LSEG_CS)
    TMP1 := RDSEGFLD(TMP3, ZERO_VAL, SEG_FIELD.SELECTOR, SEG_CS)
    TMP1 := AND.DSZ32(TMP1, #3)
    MOVETOCREG(CR_CPL, TMP1)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_iret_outer_ss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_iret_outer_ss_build
ms_iret_outer_ss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_iret_outer_ss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    SYNC_SASZ(ZERO, ZERO)
    ; Nullify ES, DS, FS, GS if DPL < new_cpl
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_ES, BUILD(OUTER_DATA, ES))
    U_JCC_T.NO(TMP0, ms_iret_outer_chk_ds)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, ES))
ms_iret_outer_chk_ds:
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_DS, BUILD(OUTER_DATA, DS))
    U_JCC_T.NO(TMP0, ms_iret_outer_chk_fs)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, DS))
ms_iret_outer_chk_fs:
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_FS, BUILD(OUTER_DATA, FS))
    U_JCC_T.NO(TMP0, ms_iret_outer_chk_gs)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, FS))
ms_iret_outer_chk_gs:
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_GS, BUILD(OUTER_DATA, GS))
    U_JCC_T.NO(TMP0, ms_iret_outer_esp)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, GS))
ms_iret_outer_esp:
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, ms_iret_outer_esp32)
    SP := MOVE.DSZ16(ZERO_VAL, TMP5)
    .goto ms_iret_pm_apply_eflags
ms_iret_outer_esp32:
    ESP := MOVE.DSZ32(ZERO_VAL, TMP5)

; Apply EFLAGS privilege masking per old CPL (TMPD) and old IOPL (TMP9[13:12])
; Base writable mask: MASK_PM_IRET_BASE (preserves VM, VIP, VIF, IOPL, IF)
ms_iret_pm_apply_eflags:
    TMP6 := MOVE.DSZ32(CROM(MASK_PM_IRET_BASE))
    ; If old_CPL == 0: IOPL, IF, VIF, and VIP are all writable!
    TMP0 := OR.DSZ32(TMPD, TMPD)
    U_JCC_T.NZ(TMP0, ms_iret_chk_old_iopl)
    TMP6 := OR.DSZ32(TMP6, CROM(MASK_PM_IRET_CPL0))
    .goto ms_iret_commit_eflags
ms_iret_chk_old_iopl:
    ; If old_CPL <= old_IOPL: IF is writable!
    TMP1 := SHR.DSZ32(TMP9, #12)
    TMP1 := AND.DSZ32(TMP1, #3)
    TMP0 := SUB.DSZ32(TMPD, TMP1)
    U_JCC_T.A(TMP0, ms_iret_commit_eflags)
    TMP6 := OR.DSZ32(TMP6, CROM(MASK_PM_IRET_IF))
ms_iret_commit_eflags:
    ; final_eflags = (old_eflags & ~mask) | (new_eflags & mask)
    TMP0 := XOR.DSZ32(TMP6, #-1)
    TMP9 := AND.DSZ32(TMP9, TMP0)
    TMP4 := AND.DSZ32(TMP4, TMP6)
    TMP4 := OR.DSZ32(TMP4, TMP9)
    SystemFlags := MOVE.DSZ32(TMP4)
    [EOM] SET_NEXT_IP(TMPB, TMP3)

; -----------------------------------------------------------------------------
; Ring-0 -> VM86 IRETD (CPL==0, OPSZ==32, popped EFLAGS.VM==1)
; Pops ESP, SS, ES, DS, FS, GS from Ring-0 stack BEFORE raising CPL=3 so
; supervisor-only Ring-0 stacks remain readable under paging!
; -----------------------------------------------------------------------------
ms_iret_ring0_to_vm86:
    ; Mask EIP to 16 bits for VM86 target
    TMP3 := AND.DSZ32(TMP3, CROM(MASK_LO16))
    ; Pop all 6 remaining dwords from Ring-0 stack (CPL still 0!)
    TMP5 := LOAD.DSZ32.ASZ16(OFFSET(12), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP6 := LOAD.DSZ16.ASZ16(OFFSET(16), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP7 := LOAD.DSZ16.ASZ16(OFFSET(20), ESP_SASZ, SEG_SS, OA_ASZ)
    TMP8 := LOAD.DSZ16.ASZ16(OFFSET(24), ESP_SASZ, SEG_SS, OA_ASZ)
    TMPA := LOAD.DSZ16.ASZ16(OFFSET(28), ESP_SASZ, SEG_SS, OA_ASZ)
    TMPD := LOAD.DSZ16.ASZ16(OFFSET(32), ESP_SASZ, SEG_SS, OA_ASZ)
    ; Set EFLAGS (with VM=1 -> tentative vm86_mode=1 for VM86 SEGBUILD!)
    TMP4 := AND.DSZ32(TMP4, CROM(MASK_VM86_EFLAGS32))
    SystemFlags := MOVE.DSZ32(TMP4)
    ; Install VM86 CS, SS, ES, DS, FS, GS FIRST (opens segment_unit owner), then set CPL=3
    SEGBUILD(ZERO, TMP2, SEG_CS, BUILD(RETF, CS))
    SEGBUILD(ZERO, TMP6, SEG_SS, BUILD(STACK, SS))
    SEGBUILD(ZERO, TMP7, SEG_ES, BUILD(DATA, ES))
    SEGBUILD(ZERO, TMP8, SEG_DS, BUILD(DATA, DS))
    SEGBUILD(ZERO, TMPA, SEG_FS, BUILD(DATA, FS))
    SEGBUILD(ZERO, TMPD, SEG_GS, BUILD(DATA, GS))
    TMP0 := MOVE.DSZ32(#3)
    MOVETOCREG(CR_CPL, TMP0)
    SYNC_SASZ(ZERO, ZERO)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    ESP := MOVE.DSZ32(ZERO_VAL, TMP5)
    [EOM] SET_NEXT_IP(TMPB, TMP3)
