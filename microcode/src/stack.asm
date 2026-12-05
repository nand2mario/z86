; z86 Unified Clean-Room Microcode — Stack, Flags, ENTER/LEAVE, PUSHA/POPA & Port I/O Microcode

@inst inc32_rm op=FF/0 modrm=reg osz=32 [SIMPLE]
@inst dec32_rm op=FF/1 modrm=reg osz=32 [SIMPLE]
@inst inc8_rm op=FE/0 modrm=reg [SIMPLE]
@inst inc16_rm op=FF/0 modrm=reg osz=16 [SIMPLE]
@inst dec8_rm op=FE/1 modrm=reg [SIMPLE]
@inst dec16_rm op=FF/1 modrm=reg osz=16 [SIMPLE]
    .expand INC_DEC_REGISTER

@inst inc32_opreg op=40/F8 osz=32 [SIMPLE]
@inst dec32_opreg op=48/F8 osz=32 [SIMPLE]
@inst inc16_opreg op=40/F8 osz=16 [SIMPLE]
@inst dec16_opreg op=48/F8 osz=16 [SIMPLE]
    .expand INC_DEC_OPCODE

@inst inc32_mem op=FF/0 modrm=mem osz=32 [XLAT4]
@inst dec32_mem op=FF/1 modrm=mem osz=32 [XLAT4]
@inst inc8_mem op=FE/0 modrm=mem [XLAT4]
@inst inc16_mem op=FF/0 modrm=mem osz=16 [XLAT4]
@inst dec8_mem op=FE/1 modrm=mem [XLAT4]
@inst dec16_mem op=FF/1 modrm=mem osz=16 [XLAT4]
    .expand INC_DEC_MEMORY

@inst pusha16 op=60 osz=16 [ENTRY, FRAME_DYNAMIC] -> ms_pusha
@inst pusha32 op=60 osz=32 [ENTRY, FRAME_DYNAMIC] -> ms_pusha
@inst popa16 op=61 osz=16 [ENTRY, FRAME_SS_PREFIX] -> ms_popa
@inst popa32 op=61 osz=32 [ENTRY, FRAME_SS_PREFIX] -> ms_popa
@inst push_reg32 op=50/F8 osz=32 [XLAT4]
@inst push_reg16 op=50/F8 osz=16 [XLAT4]
    STRD.DSZ32(ZERO_VAL, @REG_op)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst push_rm32 op=FF/6 modrm=reg osz=32 [XLAT4]
@inst push_rm16 op=FF/6 modrm=reg osz=16 [XLAT4]
    STRD.DSZ32(ZERO_VAL, @REG_sss)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst push_mem32 op=FF/6 modrm=mem osz=32 [XLAT4]
@inst push_mem16 op=FF/6 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst push_simm32 op=6A osz=32 imm=s8 [XLAT4]
@inst push_simm16 op=6A osz=16 imm=s8 [XLAT4]
    STRD.DSZ32(M_IMM)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst push_imm32 op=68 osz=32 imm=W [XLAT4]
@inst push_imm16 op=68 osz=16 imm=W [XLAT4]
    STRD.DSZ32(M_IMM)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst pop_reg32_58 op=58/FC osz=32 [XLAT4]
@inst pop_reg32_5d op=5D osz=32 [XLAT4]
@inst pop_reg32_5e op=5E/FE osz=32 [XLAT4]
@inst pop_reg16_58 op=58/FC osz=16 [XLAT4]
@inst pop_reg16_5d op=5D osz=16 [XLAT4]
@inst pop_reg16_5e op=5E/FE osz=16 [XLAT4]
    @REG_op := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst pop_sp32_8f op=8F/0 rm=4 modrm=reg osz=32 [XLAT4]
@inst pop_sp32_5c op=5C osz=32 [XLAT4]
@inst pop_sp16_8f op=8F/0 rm=4 modrm=reg osz=16 [XLAT4]
@inst pop_sp16_5c op=5C osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    ESP_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)

@inst pop_rm32_0_1_2_3 op=8F/0 rm=0,1,2,3 modrm=reg osz=32 [XLAT4]
@inst pop_rm32_5 op=8F/0 rm=5 modrm=reg osz=32 [XLAT4]
@inst pop_rm32_6_7 op=8F/0 rm=6,7 modrm=reg osz=32 [XLAT4]
@inst pop_rm16_0_1_2_3 op=8F/0 rm=0,1,2,3 modrm=reg osz=16 [XLAT4]
@inst pop_rm16_5 op=8F/0 rm=5 modrm=reg osz=16 [XLAT4]
@inst pop_rm16_6_7 op=8F/0 rm=6,7 modrm=reg osz=16 [XLAT4]
    @REG_sss := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst leave32 op=C9 osz=32 [XLAT4]
@inst leave16 op=C9 osz=16 [XLAT4]
    ESP_SASZ := MOVE.DSZ16(ZERO_VAL, EBP_SASZ, OA_DSZ)
    EBP_OPSZ := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst pop_mem32_a16 op=8F/0 modrm=mem osz=32 asz=16 [XLAT4]
@inst pop_mem16_a16 op=8F/0 modrm=mem osz=16 asz=16 [XLAT4]
@inst pop_mem32_a32_nosib op=8F/0 rm=0,1,2,3,5,6,7 modrm=mem osz=32 asz=32 [XLAT4]
@inst pop_mem16_a32_nosib op=8F/0 rm=0,1,2,3,5,6,7 modrm=mem osz=16 asz=32 [XLAT4]
    TMP0 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, TMP0)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst pop_mem32 op=8F/0 rm=4 modrm=mem osz=32 asz=32 [XLAT4, FRAME_DYNAMIC]
@inst pop_mem16 op=8F/0 rm=4 modrm=mem osz=16 asz=32 [XLAT4, FRAME_DYNAMIC]
    TMP0 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
[MS] -> ms_pop_mem_tail

@inst call_near16 op=E8 osz=16 imm=W [XLAT4]
@inst call_near32 op=E8 osz=32 imm=W [XLAT4]
    M_JMP_REL(M_FAR_SEL, M_FAR_SEL, OA_DSZ)
    STRD.DSZ32(M_NEXT_IP)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst call_reg16 op=FF/2 modrm=reg osz=16 [XLAT4]
@inst call_reg32 op=FF/2 modrm=reg osz=32 [XLAT4]
    M_CALL_INDIR(M_CS_BASE, @REG_sss)
    STRD.DSZ32(M_NEXT_IP)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

@inst call_mem16 op=FF/2 modrm=mem osz=16 [XLAT4]
@inst call_mem32 op=FF/2 modrm=mem osz=32 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(M_NEXT_IP)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
[MS] -> ms_call_mem_tail

@inst jmp_mem16 op=FF/4 modrm=mem osz=16 [XLAT4]
@inst jmp_mem32 op=FF/4 modrm=mem osz=32 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    M_JMP_INDIR(M_CS_BASE, TMP0)

@inst ret_near16 op=C3 osz=16 [XLAT4]
@inst ret_near32 op=C3 osz=32 [XLAT4]
    TMP0 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    M_RET(M_CS_BASE, TMP0)

@inst ret_imm16 op=C2 osz=16 rep=any imm=16 [XLAT4]
@inst ret_imm32 op=C2 osz=32 rep=any imm=16 [XLAT4]
    TMP0 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    TMP1 := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    M_RET(M_CS_BASE, TMP0)
    ESP_SASZ := ADD.DSZ16(TMP1, M_IMM, OA_DSZ)

@inst clc op=F8 [SIMPLE]
    .expand CLC

@inst stc op=F9 [SIMPLE]
    .expand STC

@inst cmc op=F5 [SIMPLE]
    ArithFLAGS := CMC(ArithFLAGS, ZERO_VAL, F_CF)

@inst sahf op=9E [SIMPLE]
    ArithFLAGS := SAHF(ZERO_VAL, AH, F_SAHF)

@inst lahf op=9F [SIMPLE]
    .expand LAHF

@inst rep_ins8 op=6C rep=f2,f3 [ENTRY, REP] -> ms_rep_ins
@inst rep_ins16 op=6D osz=16 rep=f2,f3 [ENTRY, REP] -> ms_rep_ins
@inst rep_ins32 op=6D osz=32 rep=f2,f3 [ENTRY, REP] -> ms_rep_ins
@inst rep_outs8 op=6E rep=f2,f3 [ENTRY, REP] -> ms_rep_outs
@inst rep_outs16 op=6F osz=16 rep=f2,f3 [ENTRY, REP] -> ms_rep_outs
@inst rep_outs32 op=6F osz=32 rep=f2,f3 [ENTRY, REP] -> ms_rep_outs
@inst ins8 op=6C [XLAT4, MICROCODE]
@inst ins16 op=6D osz=16 [XLAT4, MICROCODE]
@inst ins32 op=6D osz=32 [XLAT4, MICROCODE]
    TMP1 := MOVE.DSZ16(ZERO_VAL, EDX)
    TMP2 := MOVE.DSZ32(M_OPSZ)
[MS] -> ms_ins_body

@inst outs8 op=6E [XLAT4, MICROCODE]
@inst outs16 op=6F osz=16 [XLAT4, MICROCODE]
@inst outs32 op=6F osz=32 [XLAT4, MICROCODE]
    TMP1 := MOVE.DSZ16(ZERO_VAL, EDX)
    TMP2 := MOVE.DSZ32(M_OPSZ)
[MS] -> ms_outs_body

@inst pushf16 op=9C osz=16 [ENTRY, MICROCODE] -> ms_push_flags
@inst pushf32 op=9C osz=32 [ENTRY, MICROCODE] -> ms_push_flags
@inst popf16 op=9D osz=16 [ENTRY, MICROCODE] -> ms_pop_flags_word
@inst cli op=FA [ENTRY, MICROCODE] -> ms_cli
@inst sti op=FB [ENTRY, MICROCODE] -> ms_sti
@inst cld op=FC [XLAT4, FRAME_DYNAMIC]
    TMP5 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP5 := BTR.DSZ32(TMP5, #10)
    SystemFlags := BTR.DSZ32(SystemFlags, #10, F_SYS)
    MOVE.DSZ32(ZERO_VAL)

@inst std op=FD [XLAT4, FRAME_DYNAMIC]
    TMP5 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP5 := BTS.DSZ32(TMP5, #10)
    SystemFlags := BTS.DSZ32(SystemFlags, #10, F_SYS)
    MOVE.DSZ32(ZERO_VAL)

@inst in_imm8 op=E4 imm=8 [XLAT4, MICROCODE]
@inst in_imm16 op=E5 osz=16 imm=8 [XLAT4, MICROCODE]
@inst in_imm32 op=E5 osz=32 imm=8 [XLAT4, MICROCODE]
    TMP1 := MOVE.DSZ32(M_IMM)
    TMP2 := MOVE.DSZ32(M_OPSZ)
[MS] -> ms_in_body

@inst in_dx8 op=EC [XLAT4, MICROCODE]
@inst in_dx16 op=ED osz=16 [XLAT4, MICROCODE]
@inst in_dx32 op=ED osz=32 [XLAT4, MICROCODE]
    TMP1 := MOVE.DSZ16(ZERO_VAL, EDX)
    TMP2 := MOVE.DSZ32(M_OPSZ)
[MS] -> ms_in_body

@inst out_imm8 op=E6 imm=8 [XLAT4, MICROCODE]
@inst out_imm16 op=E7 osz=16 imm=8 [XLAT4, MICROCODE]
@inst out_imm32 op=E7 osz=32 imm=8 [XLAT4, MICROCODE]
    TMP1 := MOVE.DSZ32(M_IMM)
    TMP2 := MOVE.DSZ32(M_OPSZ)
[MS] -> ms_out_body

@inst out_dx8 op=EE [XLAT4, MICROCODE]
@inst out_dx16 op=EF osz=16 [XLAT4, MICROCODE]
@inst out_dx32 op=EF osz=32 [XLAT4, MICROCODE]
    TMP1 := MOVE.DSZ16(ZERO_VAL, EDX)
    TMP2 := MOVE.DSZ32(M_OPSZ)
[MS] -> ms_out_body

@inst salc op=D6 [XLAT4]
    .expand SALC

@inst popf32 op=9D osz=32 [ENTRY, MICROCODE] -> ms_pop_flags_dword
; ==========================================================================
; MSROM routines (ms_stack_io.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Stack, Flags & Port I/O
; Authored strictly from IA-32 SDM Vol. 2 & rtl/ execution contracts.
; =============================================================================

.const MASK_PUSHF_CLEAR_VM_RF = 0xFFFCFFFF
.const MASK_VME_POPF_KEEP     = 0xFFF7B22A
.const MASK_VME_POPF_TAKE     = 0x00004DD5
.const MASK_POPF_VM86_32      = 0x00244FD5
.const MASK_POPF_VM86_16      = 0x00004FD5
.const MASK_POPF_STD_32       = 0x00257FD5
.const MASK_POPF_STD_16       = 0x00017FD5
.const MASK_CLR_IOPL_BIT      = 0xFFFFCFFF
.const MASK_IF_BIT_IO         = 0x00000200
.const MASK_TF_BIT_IO         = 0x00000100
.const MASK_VIP_BIT_IO        = 0x00100000

; -----------------------------------------------------------------------------
; PUSHA / PUSHAD (60h) — sequence=frame_dynamic (straight-line, 8 stores)
; Saves original SP/ESP before pushing AX, CX, DX, BX, orig_SP, BP, SI, DI.
; -----------------------------------------------------------------------------
ms_pusha:
    [BOM] TMP0 := MOVE.DSZ?(ZERO_VAL, ESP_OPSZ, OA_DSZ)
    ; Pre-probe all 8 stack slots before any store so #SS/#PF faults stay atomic even on small SB (NST<8)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-2), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-3), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-4), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-5), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-6), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-7), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    CHECK_WRITE.OPSZ.ASZ16.SC2(OFFSET(-8), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, EAX_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, ECX_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-2), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, EDX_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-3), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, EBX_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-4), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ.ASZ16.SC2(OFFSET(-5), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, EBP_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-6), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, ESI_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-7), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, EDI_OPSZ)
    STA.OPSZ.ASZ16.SC2(OFFSET(-8), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    TMP1 := MOVE.DSZ32(M_OPSZ)
    TMP1 := SHL.DSZ32(TMP1, #3)
    [EOM] ESP_SASZ := SUB.DSZ16(ESP_SASZ, TMP1, OA_DSZ)

; -----------------------------------------------------------------------------
; POPA / POPAD (61h) — sequence=frame_ss_prefix (straight-line, 8 loads)
; Loads directly into EDI..EAX (discarding slot 3) before advancing ESP_SASZ,
; matching P6 / IA-32 partial-load behavior on a late #SS fault.
; -----------------------------------------------------------------------------
ms_popa:
    [BOM] EDI_OPSZ := LOAD.OPSZ.ASZ16.SC2(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ESI_OPSZ := LOAD.OPSZ.ASZ16.SC2(OFFSET(1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    EBP_OPSZ := LOAD.OPSZ.ASZ16.SC2(OFFSET(2), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    SINK := LOAD.OPSZ.ASZ16.SC2(OFFSET(3), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    EBX_OPSZ := LOAD.OPSZ.ASZ16.SC2(OFFSET(4), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    EDX_OPSZ := LOAD.OPSZ.ASZ16.SC2(OFFSET(5), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    ECX_OPSZ := LOAD.OPSZ.ASZ16.SC2(OFFSET(6), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    EAX_OPSZ := LOAD.OPSZ.ASZ16.SC2(OFFSET(7), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    TMP7 := MOVE.DSZ32(M_OPSZ)
    TMP7 := SHL.DSZ32(TMP7, #3)
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, TMP7, OA_DSZ)

; -----------------------------------------------------------------------------
; ENTER imm16, imm8 (C8 iw ib) — IA-32 Vol. 2
; field_locator.sv swaps IMMEDIATE_16_8 so M_IMM = nesting8, IA17.008 = alloc16.
; -----------------------------------------------------------------------------
ms_enter:
    [BOM] TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP1 := MOVE.DSZ32(M_FAR_SEL)
    ; Push current BP/EBP (ROB restores ESP_SASZ automatically on any fault in this macro)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, EBP_OPSZ)
    STA.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    ; FrameTemp = full 32-bit ESP (preserves ESP[31:16] when SASZ=16 and OPSZ=32)
    TMP4 := MOVE.DSZ32(ZERO_VAL, ESP)
    TMP5 := OR.DSZ32(TMP0, TMP0)
    U_JCC_T.Z(TMP5, ms_enter_finish)
    ; Nesting > 0: copy (nesting - 1) outer display pointers from [EBP_SASZ - k*OPBYTES]
    TMP6 := MOVE.DSZ32(ZERO_VAL, EBP_SASZ)
    TMP3 := SUB.DSZ32(TMP0, #1)
    U_JCC_T.Z(TMP3, ms_enter_push_frame)
ms_enter_loop:
    TMP6 := SUB.DSZ16(TMP6, M_OPSZ, OA_DSZ)
    TMP7 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, TMP6, SEG_SS, OA_DSZ_ASZ)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP7)
    STA.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    TMP3 := SUB.DSZ32(TMP3, #1)
    U_JCC_T.NZ(TMP3, ms_enter_loop)
ms_enter_push_frame:
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
ms_enter_finish:
    ; Final SP = ESP_SASZ - alloc16; probe [SS:ESP_SASZ] for #SS before EOM
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, TMP1, OA_DSZ)
    SINK := CHECK_STACK(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    [EOM] EBP_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP4, OA_DSZ)

; -----------------------------------------------------------------------------
; POP [esp+...] tail (XLAT loaded TMP0 & incremented ESP_SASZ) & CALL [mem] tail
; -----------------------------------------------------------------------------
ms_pop_mem_tail:
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_call_mem_tail:
    [EOM] M_CALL_INDIR(M_CS_BASE, TMP0)

; -----------------------------------------------------------------------------
; PUSHF / PUSHFD (9C), POPF (9D 16b), POPFD (9D 32b), CLI (FA), STI (FB)
; Full IA-32 Vol. 2/3 Real Mode, Protected Mode (CPL/IOPL/PVI) & VM86/VME.
; -----------------------------------------------------------------------------
ms_push_flags:
    [BOM] TMP0 := PSELECT_VM86(#1, ZERO_VAL)
    U_JCC_N.NZ(TMP0, ms_push_flags_vm86)
ms_push_flags_std:
    TMP0 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_PUSHF_CLEAR_VM_RF))
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    [EOM] ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

ms_push_flags_vm86:
    TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_push_flags_std)
    TMP0 := PSELECT_VME(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_pm_gp0_fault)
    ; VM86 + IOPL<3 + CR4.VME=1: 32-bit PUSHFD raises #GP(0); 16-bit PUSHF virtualizes IF=VIF, IOPL=3
    TMP1 := MOVE.DSZ32(M_OPSZ)
    TMP1 := SUB.DSZ32(TMP1, #4)
    U_JCC_N.Z(TMP1, ms_pm_gp0_fault)
    TMP0 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP1 := AND.DSZ32(TMP0, CROM(MASK_CLR_IF))
    TMP1 := OR.DSZ32(TMP1, CROM(MASK_PM_IRET_IOPL))
    TMP2 := AND.DSZ32(TMP0, CROM(MASK_VIF_BIT))
    TMP2 := SHR.DSZ32(TMP2, #10)
    TMP1 := OR.DSZ32(TMP1, TMP2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_ASZ)
    [EOM] ESP_SASZ := SUB.DSZ16(ESP_SASZ, #2, OA_DSZ)

ms_pop_flags_word:
    [BOM] TMP0 := PSELECT_VM86(#1, ZERO_VAL)
    U_JCC_N.NZ(TMP0, ms_pop_flags_word_vm86)
    TMP0 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP1 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    ; Branchless RM/PM privilege mask: clear IOPL if CPL>0, clear IF if CPL>IOPL
    TMP2 := MOVE.DSZ32(CROM(MASK_POPF_STD_16))
    TMP3 := PSELECT_CPL0(ZERO_VAL, #3)
    TMP3 := SHL.DSZ32(TMP3, #12)
    TMP4 := PSELECT_IOPL(ZERO_VAL, #1)
    TMP4 := SHL.DSZ32(TMP4, #9)
    TMP3 := OR.DSZ32(TMP3, TMP4)
    TMP3 := XOR.DSZ32(TMP3, #-1)
    TMP2 := AND.DSZ32(TMP2, TMP3)
ms_pop_flags_word_apply:
    TMP3 := XOR.DSZ32(TMP2, #-1)
    TMP1 := AND.DSZ32(TMP1, TMP3)
    TMP2 := BTR.DSZ32(TMP2, #16)
    TMP0 := AND.DSZ32(TMP0, TMP2)
    TMP0 := OR.DSZ32(TMP0, TMP1)
    TMP0 := OR.DSZ32(TMP0, #2)
    SystemFlags := OR.DSZ32(TMP0, ZERO_VAL)
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, #2, OA_DSZ)

ms_pop_flags_word_vm86:
    TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_pop_flags_word_vm86_chk_vme)
    TMP0 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP1 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP2 := MOVE.DSZ32(CROM(MASK_POPF_VM86_16))
    .goto ms_pop_flags_word_apply

ms_pop_flags_word_vm86_chk_vme:
    TMP0 := PSELECT_VME(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_pm_gp0_fault)
    ; VM86 + IOPL<3 + VME: #GP(0) if popped TF=1 or (popped IF=1 && VIP=1); else copy IF->VIF
    TMP0 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP3 := AND.DSZ32(TMP0, CROM(MASK_TF_BIT_IO))
    U_JCC_N.NZ(TMP3, ms_pm_gp0_fault)
    TMP1 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP3 := AND.DSZ32(TMP0, CROM(MASK_IF_BIT_IO))
    U_JCC_T.Z(TMP3, ms_pop_flags_word_vme_ok)
    TMP4 := AND.DSZ32(TMP1, CROM(MASK_VIP_BIT_IO))
    U_JCC_N.NZ(TMP4, ms_pm_gp0_fault)
ms_pop_flags_word_vme_ok:
    TMP1 := AND.DSZ32(TMP1, CROM(MASK_VME_POPF_KEEP))
    TMP2 := AND.DSZ32(TMP0, CROM(MASK_VME_POPF_TAKE))
    TMP3 := SHL.DSZ32(TMP3, #10)
    TMP1 := OR.DSZ32(TMP1, TMP2)
    TMP1 := OR.DSZ32(TMP1, TMP3)
    TMP1 := OR.DSZ32(TMP1, #2)
    SystemFlags := OR.DSZ32(TMP1, ZERO_VAL)
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, #2, OA_DSZ)

ms_pop_flags_dword:
    [BOM] TMP0 := PSELECT_VM86(#1, ZERO_VAL)
    U_JCC_N.NZ(TMP0, ms_pop_flags_dword_vm86)
    TMP0 := LOAD.DSZ32.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP1 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    ; Branchless RM/PM privilege mask: clear IOPL if CPL>0, clear IF if CPL>IOPL
    TMP2 := MOVE.DSZ32(CROM(MASK_POPF_STD_32))
    TMP3 := PSELECT_CPL0(ZERO_VAL, #3)
    TMP3 := SHL.DSZ32(TMP3, #12)
    TMP4 := PSELECT_IOPL(ZERO_VAL, #1)
    TMP4 := SHL.DSZ32(TMP4, #9)
    TMP3 := OR.DSZ32(TMP3, TMP4)
    TMP3 := XOR.DSZ32(TMP3, #-1)
    TMP2 := AND.DSZ32(TMP2, TMP3)
ms_pop_flags_dword_apply:
    TMP3 := XOR.DSZ32(TMP2, #-1)
    TMP1 := AND.DSZ32(TMP1, TMP3)
    TMP2 := BTR.DSZ32(TMP2, #16)
    TMP0 := AND.DSZ32(TMP0, TMP2)
    TMP0 := OR.DSZ32(TMP0, TMP1)
    TMP0 := OR.DSZ32(TMP0, #2)
    SystemFlags := OR.DSZ32(TMP0, ZERO_VAL)
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, #4, OA_DSZ)

ms_pop_flags_dword_vm86:
    TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_pm_gp0_fault)
    TMP0 := LOAD.DSZ32.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP1 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMP2 := MOVE.DSZ32(CROM(MASK_POPF_VM86_32))
    .goto ms_pop_flags_dword_apply

ms_cli:
    [BOM] TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_cli_vif)
    [EOM] SystemFlags := BTR.DSZ32(SystemFlags, #9, F_SYS)
ms_cli_vif:
    TMP0 := PSELECT_VIRTUAL_IF(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_pm_gp0_fault)
    [EOM] SystemFlags := BTR.DSZ32(SystemFlags, #19, F_SYS)

ms_sti:
    [BOM] TMP0 := PSELECT_IOPL(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_sti_vif)
    SystemFlags := BTS.DSZ32(SystemFlags, #9, F_SYS)
    TMP0 := MOVE.DSZ32(#16)
    [EOM] MOVETOCREG(CR_EVENT_COMMIT, TMP0)
ms_sti_vif:
    TMP0 := PSELECT_VIRTUAL_IF(#1, ZERO_VAL)
    U_JCC_N.Z(TMP0, ms_pm_gp0_fault)
    TMP1 := BTEST.DSZ32(SystemFlags, #20)
    U_JCC_N.C(TMP1, ms_pm_gp0_fault)
    [EOM] SystemFlags := BTS.DSZ32(SystemFlags, #19, F_SYS)

; -----------------------------------------------------------------------------
; Shared TSS I/O Permission Bitmap Check (IA-32 Vol. 1 §18.5.2)
; Inputs:  TMP1 = port16, TMP2 = opbytes (1, 2, or 4), TMP7 = return uIP
; Clobbers: TMP0, TMP3, TMP5, TMP6 (preserves TMP1, TMP2, TMP4!)
; Faults #GP(0) if non-32b TSS, limit exceeded, or any requested port bit == 1.
; -----------------------------------------------------------------------------
ms_iopb_check:
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TR)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT11))
    U_JCC_N.Z(TMP0, ms_pm_gp0_fault)
    TMP3 := LOAD.DSZ16(OFFSET(0x66), ZERO_VAL, SEG_TR)
    TMP5 := SHR.DSZ32(TMP1, #3)
    TMP3 := ADD.DSZ32(TMP3, TMP5)
    TMP5 := LOAD.DSZ16(ZERO_OFFSET, TMP3, SEG_TR)
    TMP6 := AND.DSZ32(TMP1, #7)
    TMP5 := SHR.DSZ32(TMP5, TMP6)
    TMP3 := MOVE.DSZ32(#1)
    TMP3 := SHL.DSZ32(TMP3, TMP2)
    TMP3 := SUB.DSZ32(TMP3, #1)
    TMP5 := AND.DSZ32(TMP5, TMP3)
    U_JCC_N.NZ(TMP5, ms_pm_gp0_fault)
    U_JMP_INDIR(ZERO_VAL, TMP7)

; -----------------------------------------------------------------------------
; Port I/O: IN (E4/E5/EC/ED), OUT (E6/E7/EE/EF), INS (6C/6D), OUTS (6E/6F)
; XLAT prefix supplies TMP1 = port16, TMP2 = OPBYTES.
; -----------------------------------------------------------------------------
ms_in_body:
    TMP0 := PSELECT_IO_BITMAP(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_in_exec)
    TMP7 := TRANSPORTUIP(ms_in_exec)
    .goto ms_iopb_check
ms_in_exec:
    [EOM] EAX_OPSZ := PORTIN.OPSZ(TMP1, ZERO_VAL, OA_DSZ)

ms_out_body:
    TMP0 := PSELECT_IO_BITMAP(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_out_exec)
    TMP7 := TRANSPORTUIP(ms_out_exec)
    .goto ms_iopb_check
ms_out_exec:
    STRD.DSZ32(ZERO_VAL, EAX_OPSZ)
    [EOM] PORTOUT.OPSZ(TMP1, ZERO_VAL, OA_DSZ)

ms_ins_body:
    TMP0 := PSELECT_IO_BITMAP(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_ins_exec)
    TMP7 := TRANSPORTUIP(ms_ins_exec)
    .goto ms_iopb_check
ms_ins_exec:
    CHECK_WRITE.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    TMP0 := PORTIN.OPSZ(TMP1, ZERO_VAL, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
    [EOM] EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)

ms_outs_body:
    TMP0 := PSELECT_IO_BITMAP(#1, ZERO_VAL)
    U_JCC_T.Z(TMP0, ms_outs_exec)
    TMP7 := TRANSPORTUIP(ms_outs_exec)
    .goto ms_iopb_check
ms_outs_exec:
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP0)
    PORTOUT.OPSZ(TMP1, ZERO_VAL, OA_DSZ)
    [EOM] ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
