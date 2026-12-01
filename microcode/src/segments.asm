; z86 Unified Clean-Room Microcode — Segment Loads, Far Control Transfer, PM Descriptors & Gates

@inst mov_to_es_reg op=8E/0 modrm=reg [ENTRY, MICROCODE] -> ms_mov_es_register
@inst mov_to_es_mem op=8E/0 modrm=mem [ENTRY, MICROCODE] -> ms_mov_es_memory
@inst mov_to_ss_reg op=8E/2 modrm=reg [ENTRY, MICROCODE] -> ms_mov_ss_register
@inst mov_to_ss_mem op=8E/2 modrm=mem [ENTRY, MICROCODE] -> ms_mov_ss_memory
@inst mov_to_ds_reg op=8E/3 modrm=reg [ENTRY, MICROCODE] -> ms_mov_ds_register
@inst mov_to_ds_mem op=8E/3 modrm=mem [ENTRY, MICROCODE] -> ms_mov_ds_memory
@inst mov_to_fs_reg op=8E/4 modrm=reg [ENTRY, MICROCODE] -> ms_mov_fs_register
@inst mov_to_fs_mem op=8E/4 modrm=mem [ENTRY, MICROCODE] -> ms_mov_fs_memory
@inst mov_to_gs_reg op=8E/5 modrm=reg [ENTRY, MICROCODE] -> ms_mov_gs_register
@inst mov_to_gs_mem op=8E/5 modrm=mem [ENTRY, MICROCODE] -> ms_mov_gs_memory
@inst popseg_es16 op=07 osz=16 [ENTRY, MICROCODE] -> ms_pop_es
@inst popseg_es32 op=07 osz=32 [ENTRY, MICROCODE] -> ms_pop_es
@inst popseg_ss16 op=17 osz=16 [ENTRY, MICROCODE] -> ms_pop_ss
@inst popseg_ss32 op=17 osz=32 [ENTRY, MICROCODE] -> ms_pop_ss
@inst popseg_ds16 op=1F osz=16 [ENTRY, MICROCODE] -> ms_pop_ds
@inst popseg_ds32 op=1F osz=32 [ENTRY, MICROCODE] -> ms_pop_ds
@inst popseg_fs16 op=0FA1 osz=16 [ENTRY, MICROCODE] -> ms_pop_fs
@inst popseg_fs32 op=0FA1 osz=32 [ENTRY, MICROCODE] -> ms_pop_fs
@inst popseg_gs16 op=0FA9 osz=16 [ENTRY, MICROCODE] -> ms_pop_gs
@inst popseg_gs32 op=0FA9 osz=32 [ENTRY, MICROCODE] -> ms_pop_gs
@inst les16 op=C4 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_les
@inst les32 op=C4 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_les
@inst lds16 op=C5 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_lds
@inst lds32 op=C5 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_lds
@inst lss16 op=0FB2 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_lss
@inst lss32 op=0FB2 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_lss
@inst lfs16 op=0FB4 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_lfs
@inst lfs32 op=0FB4 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_lfs
@inst lgs16 op=0FB5 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_lgs
@inst lgs32 op=0FB5 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_lgs
@inst enter16 op=C8 osz=16 imm=16_8 [ENTRY, MICROCODE] -> ms_enter
@inst enter32 op=C8 osz=32 imm=16_8 [ENTRY, MICROCODE] -> ms_enter
@inst bt16_index_mem op=0FA3 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_bt_memory_register
@inst bt32_index_mem op=0FA3 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_bt_memory_register
@inst btc16_index_mem op=0FBB modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_bit_memory_register
@inst btc32_index_mem op=0FBB modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_bit_memory_register
@inst btr16_index_mem op=0FB3 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_bit_memory_register
@inst btr32_index_mem op=0FB3 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_bit_memory_register
@inst bts16_index_mem op=0FAB modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_bit_memory_register
@inst bts32_index_mem op=0FAB modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_bit_memory_register
@inst mov_from_es_reg op=8C/0 modrm=reg [SIMPLE]
    .expand SEGMENT_READ_ES D=@REG_sss

@inst mov_from_es_mem op=8C/0 modrm=mem [XLAT4]
    .expand SEGMENT_READ_ES D=TMP0
    .expand STORE_WORD S=TMP0 BASE=@REG_mem SEGMENT=0

@inst mov_from_cs_reg op=8C/1 modrm=reg [SIMPLE]
    .expand SEGMENT_READ_CS D=@REG_sss

@inst mov_from_cs_mem op=8C/1 modrm=mem [XLAT4]
    .expand SEGMENT_READ_CS D=TMP0
    .expand STORE_WORD S=TMP0 BASE=@REG_mem SEGMENT=0

@inst mov_from_ss_reg op=8C/2 modrm=reg [SIMPLE]
    .expand SEGMENT_READ_SS D=@REG_sss

@inst mov_from_ss_mem op=8C/2 modrm=mem [XLAT4]
    .expand SEGMENT_READ_SS D=TMP0
    .expand STORE_WORD S=TMP0 BASE=@REG_mem SEGMENT=0

@inst mov_from_ds_reg op=8C/3 modrm=reg [SIMPLE]
    .expand SEGMENT_READ_DS D=@REG_sss

@inst mov_from_ds_mem op=8C/3 modrm=mem [XLAT4]
    .expand SEGMENT_READ_DS D=TMP0
    .expand STORE_WORD S=TMP0 BASE=@REG_mem SEGMENT=0

@inst mov_from_fs_reg op=8C/4 modrm=reg [SIMPLE]
    .expand SEGMENT_READ_FS D=@REG_sss

@inst mov_from_fs_mem op=8C/4 modrm=mem [XLAT4]
    .expand SEGMENT_READ_FS D=TMP0
    .expand STORE_WORD S=TMP0 BASE=@REG_mem SEGMENT=0

@inst mov_from_gs_reg op=8C/5 modrm=reg [SIMPLE]
    .expand SEGMENT_READ_GS D=@REG_sss

@inst mov_from_gs_mem op=8C/5 modrm=mem [XLAT4]
    .expand SEGMENT_READ_GS D=TMP0
    .expand STORE_WORD S=TMP0 BASE=@REG_mem SEGMENT=0

@inst pushseg_es16 op=06 osz=16 [XLAT4]
@inst pushseg_es32 op=06 osz=32 [XLAT4]
    .expand PUSH_SEGMENT SG=0

@inst pushseg_cs16 op=0E osz=16 [XLAT4]
@inst pushseg_cs32 op=0E osz=32 [XLAT4]
    .expand PUSH_SEGMENT SG=1

@inst pushseg_ss16 op=16 osz=16 [XLAT4]
@inst pushseg_ss32 op=16 osz=32 [XLAT4]
    .expand PUSH_SEGMENT SG=2

@inst pushseg_ds16 op=1E osz=16 [XLAT4]
@inst pushseg_ds32 op=1E osz=32 [XLAT4]
    .expand PUSH_SEGMENT SG=3

@inst pushseg_fs16 op=0FA0 osz=16 [XLAT4]
@inst pushseg_fs32 op=0FA0 osz=32 [XLAT4]
    .expand PUSH_SEGMENT SG=4

@inst pushseg_gs16 op=0FA8 osz=16 [XLAT4]
@inst pushseg_gs32 op=0FA8 osz=32 [XLAT4]
    .expand PUSH_SEGMENT SG=5

@inst sldt_reg op=0F00/0 modrm=reg [XLAT4, FRAME_DYNAMIC]
    .expand SEGMENT_READ_LDTR D=@REG_sss

@inst sldt_mem op=0F00/0 modrm=mem [ENTRY, MICROCODE] -> ms_sldt_memory
@inst str_reg op=0F00/1 modrm=reg [XLAT4, FRAME_DYNAMIC]
    .expand SEGMENT_READ_TR D=@REG_sss

@inst str_mem op=0F00/1 modrm=mem [ENTRY, MICROCODE] -> ms_str_memory
@inst lldt_reg op=0F00/2 modrm=reg [ENTRY, MICROCODE] -> ms_lldt_register
@inst lldt_mem op=0F00/2 modrm=mem [ENTRY, MICROCODE] -> ms_lldt_memory
@inst ltr_reg op=0F00/3 modrm=reg [ENTRY, MICROCODE] -> ms_ltr_register
@inst ltr_mem op=0F00/3 modrm=mem [ENTRY, MICROCODE] -> ms_ltr_memory
@inst verr_reg op=0F00/4 modrm=reg [ENTRY, MICROCODE] -> ms_verr_register
@inst verr_mem op=0F00/4 modrm=mem [ENTRY, MICROCODE] -> ms_verr_memory
@inst verw_reg op=0F00/5 modrm=reg [ENTRY, MICROCODE] -> ms_verw_register
@inst verw_mem op=0F00/5 modrm=mem [ENTRY, MICROCODE] -> ms_verw_memory
@inst lar16_reg op=0F02 modrm=reg osz=16 [ENTRY, MICROCODE] -> ms_lar_register
@inst lar32_reg op=0F02 modrm=reg osz=32 [ENTRY, MICROCODE] -> ms_lar_register
@inst lar16_mem op=0F02 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_lar_memory
@inst lar32_mem op=0F02 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_lar_memory
@inst lsl16_reg op=0F03 modrm=reg osz=16 [ENTRY, MICROCODE] -> ms_lsl_register
@inst lsl32_reg op=0F03 modrm=reg osz=32 [ENTRY, MICROCODE] -> ms_lsl_register
@inst lsl16_mem op=0F03 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_lsl_memory
@inst lsl32_mem op=0F03 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_lsl_memory
@inst arpl_reg op=63 modrm=reg [ENTRY, MICROCODE] -> ms_arpl_register
@inst arpl_mem op=63 modrm=mem [ENTRY, MICROCODE] -> ms_arpl_memory
@inst jmp_far_imm16 op=EA osz=16 rep=any imm=ptr [ENTRY, MICROCODE] -> ms_jmp_far_immediate
@inst jmp_far_imm32 op=EA osz=32 rep=any imm=ptr [ENTRY, MICROCODE] -> ms_jmp_far_immediate
@inst jmp_far_mem16 op=FF/5 modrm=mem osz=16 rep=any [ENTRY, MICROCODE] -> ms_jmp_far_memory
@inst jmp_far_mem32 op=FF/5 modrm=mem osz=32 rep=any [ENTRY, MICROCODE] -> ms_jmp_far_memory
@inst call_far_imm16 op=9A osz=16 rep=any imm=ptr [ENTRY, MICROCODE] -> ms_call_far_immediate
@inst call_far_imm32 op=9A osz=32 rep=any imm=ptr [ENTRY, MICROCODE] -> ms_call_far_immediate
@inst call_far_mem16 op=FF/3 modrm=mem osz=16 rep=any [ENTRY, MICROCODE] -> ms_call_far_memory
@inst call_far_mem32 op=FF/3 modrm=mem osz=32 rep=any [ENTRY, MICROCODE] -> ms_call_far_memory
@inst iret16 op=CF osz=16 rep=any [ENTRY, MICROCODE] -> ms_interrupt_return_bits_16
@inst iret32 op=CF osz=32 rep=any [ENTRY, MICROCODE] -> ms_interrupt_return_bits_32
@inst ret_far16 op=CB osz=16 rep=any [ENTRY, MICROCODE] -> ms_return_far_m_imm_0
@inst ret_far32 op=CB osz=32 rep=any [ENTRY, MICROCODE] -> ms_return_far_m_imm_0
@inst ret_far_imm16 op=CA osz=16 rep=any imm=16 [ENTRY, MICROCODE] -> ms_return_far
@inst ret_far_imm32 op=CA osz=32 rep=any imm=16 [ENTRY, MICROCODE] -> ms_return_far
; ==========================================================================
; MSROM routines (ms_segments_rm.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Segment Loads & Far Control Transfers (RM/VM86/PM)
; Authored strictly from IA-32 SDM Vol. 2/3 & rtl/segment_unit.sv.
;
; Descriptor-load convention (shared with DESC_ASSIST):
;   LOAD.ASZ32.SC1.DSZ64.0(IA04.002, TMP2, SEG_GDTR/SEG_LDTR)
;   - In RM/VM86: cancels and passes {48'd0, TMP2[15:0]} in TMP7 (TMP8=0).
;   - In PM: latches desc_lookup_sel_q = TMP2, loads {desc_hi, desc_lo} into
;     TMP7 (TMP8 = INTEXTRACT.HI32(TMP7)), then SEGBUILD(TMP8, TMP7, SEG.2, ...)
;     validates, installs, or triggers DESC_ASSIST (A=0) / gate / task assist.
; =============================================================================

; -----------------------------------------------------------------------------
; MOV Sreg, r/m16 (8E /r) — ES, DS, FS, GS, SS
; -----------------------------------------------------------------------------
ms_mov_es_register:
    [BOM] TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_install_es
ms_mov_es_memory:
    [BOM] TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
ms_install_es:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_install_es_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_install_es_build
ms_install_es_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_install_es_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    [EOM] SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, ES))

ms_mov_ds_register:
    [BOM] TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_install_ds
ms_mov_ds_memory:
    [BOM] TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
ms_install_ds:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_install_ds_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_install_ds_build
ms_install_ds_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_install_ds_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    [EOM] SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, DS))

ms_mov_fs_register:
    [BOM] TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_install_fs
ms_mov_fs_memory:
    [BOM] TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
ms_install_fs:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_install_fs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_install_fs_build
ms_install_fs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_install_fs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    [EOM] SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, FS))

ms_mov_gs_register:
    [BOM] TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_install_gs
ms_mov_gs_memory:
    [BOM] TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
ms_install_gs:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_install_gs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_install_gs_build
ms_install_gs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_install_gs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    [EOM] SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, GS))

ms_mov_ss_register:
    [BOM] TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_install_ss
ms_mov_ss_memory:
    [BOM] TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
ms_install_ss:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_install_ss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_install_ss_build
ms_install_ss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_install_ss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    SYNC_SASZ(ZERO, ZERO)
    TMP0 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; POP Sreg (07 ES, 17 SS, 1F DS, 0F A1 FS, 0F A9 GS)
; Loads selector from SS:ESP_SASZ, validates/installs segment, commits SP += OPSZ.
; -----------------------------------------------------------------------------
ms_pop_es:
    [BOM] TMP2 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_pop_es_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_pop_es_build
ms_pop_es_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_pop_es_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, ES))
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

ms_pop_ds:
    [BOM] TMP2 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_pop_ds_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_pop_ds_build
ms_pop_ds_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_pop_ds_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, DS))
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

ms_pop_fs:
    [BOM] TMP2 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_pop_fs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_pop_fs_build
ms_pop_fs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_pop_fs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, FS))
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

ms_pop_gs:
    [BOM] TMP2 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_pop_gs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_pop_gs_build
ms_pop_gs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_pop_gs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, GS))
    [EOM] ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)

ms_pop_ss:
    [BOM] TMP2 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_ASZ)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_pop_ss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_pop_ss_build
ms_pop_ss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_pop_ss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    SYNC_SASZ(ZERO, ZERO)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
    TMP0 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; LES / LDS / LFS / LGS / LSS r16/r32, m16:16 / m16:32
; Loads offset (TMP3) + selector (TMP2), validates segment, then writes @REG_ddd.
; -----------------------------------------------------------------------------
ms_les:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_les_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_les_build
ms_les_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_les_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, ES))
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP3, OA_DSZ)

ms_lds:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_lds_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_lds_build
ms_lds_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_lds_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, DS))
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP3, OA_DSZ)

ms_lfs:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_lfs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_lfs_build
ms_lfs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_lfs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, FS))
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP3, OA_DSZ)

ms_lgs:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_lgs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_lgs_build
ms_lgs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_lgs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(DATA, GS))
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP3, OA_DSZ)

ms_lss:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_lss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_lss_build
ms_lss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_lss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    SYNC_SASZ(ZERO, ZERO)
    @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP3, OA_DSZ)
    TMP0 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_EVENT_COMMIT, TMP0)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; Far Control Transfers (RM/VM86/PM): JMP FAR, CALL FAR, RETF [imm16]
; Direct code transfers complete cleanly here; Call Gates, Task Gates, TSS,
; and outer-ring RETF dispatch via SEGBUILD OF=1 -> U_JMP_INDIR(TMP0).
; -----------------------------------------------------------------------------
ms_jmp_far_immediate:
    [BOM] TMP3 := MOVE.DSZ?(M_IMM, OA_DSZ)
    TMP2 := MOVE.DSZ16(M_FAR_SEL)
    .goto ms_jmp_far_commit

ms_jmp_far_memory:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    .goto ms_jmp_far_commit

ms_jmp_far_commit:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_jmp_far_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_jmp_far_build
ms_jmp_far_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_jmp_far_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(JMP_FAR, CS))
    U_JCC_T.O(TMP0, ms_far_assist_dispatch)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    [EOM] SET_NEXT_IP(TMPB, TMP3, OA_DSZ)

ms_far_assist_dispatch:
    U_JMP_INDIR(ZERO_VAL, TMP0)

ms_call_far_immediate:
    [BOM] TMP3 := MOVE.DSZ?(M_IMM, OA_DSZ)
    TMP2 := MOVE.DSZ16(M_FAR_SEL)
    .goto ms_call_far_commit

ms_call_far_memory:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, M_OPSZ)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP0, OA_ASZ, SEG_OVR)
    .goto ms_call_far_commit

ms_call_far_commit:
    TMP4 := RDSEGFLD(SEG_FIELD.SEL, SEG_CS)
    TMP5 := ADD.DSZ32(MACRO_IP, MACRO_LEN)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_call_far_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_call_far_build
ms_call_far_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_call_far_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(CALL_FAR, CS))
    U_JCC_T.O(TMP0, ms_far_assist_dispatch)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    ; Direct far call: push old CS, then return IP/EIP
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.OPSZ.ASZ16.SC2(OFFSET(-2), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)
    TMP6 := MOVE.DSZ32(M_OPSZ)
    TMP6 := ADD.DSZ32(TMP6, TMP6)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, TMP6, OA_DSZ)
    [EOM] SET_NEXT_IP(TMPB, TMP3, OA_DSZ)

ms_return_far_m_imm_0:
    [BOM] TMPC := MOVE.DSZ32(#0)
    .goto ms_retf_common

ms_return_far:
    [BOM] TMPC := MOVE.DSZ32(M_IMM)
    .goto ms_retf_common

ms_retf_common:
    TMP3 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, ESP_SASZ, SEG_SS, OA_DSZ_ASZ)
    TMP2 := LOAD.DSZ16.ASZ16.SC2(OFFSET(1), ESP_SASZ, SEG_SS, OA_SCALE_ASZ)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_retf_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_retf_build
ms_retf_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_retf_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(RETF, CS))
    U_JCC_T.O(TMP0, ms_far_assist_dispatch)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    TMP6 := MOVE.DSZ32(M_OPSZ)
    TMP6 := ADD.DSZ32(TMP6, TMP6)
    TMP6 := ADD.DSZ32(TMP6, TMPC)
    ESP_SASZ := ADD.DSZ16(ESP_SASZ, TMP6, OA_DSZ)
    [EOM] SET_NEXT_IP(TMPB, TMP3, OA_DSZ)

; ==========================================================================
; MSROM routines (ms_seg_pm.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Protected-Mode Segmentation, Descriptor Assist,
;                         Queries (LAR/LSL/VERR/VERW/ARPL) & System Tables
; Authored strictly from IA-32 SDM Vol. 2/3 & rtl/ execution contracts.
; =============================================================================

.const MASK_DESC_OFF      = 0x0000FFF8
.const MASK_ACCESSED      = 0x00000100
.const MASK_TSS_BUSY      = 0x00000200
.const MASK_CLEAR_RPL     = 0xFFFFFFFC

.entry DESC_ASSIST        desc_assist
.entry UIP_SEG_QUERY_FAIL ms_seg_query_fail

; -----------------------------------------------------------------------------
; DESC_ASSIST (0xFD): Atomic Accessed-bit (A=1, desc_high[8]) set on GDT/LDT.
; Hardware preserves all GPRs, temps, flags, desc_lookup_sel_q, and latches the
; faulting SEGBUILD uIP in REG.32.
; Convention: every SEGBUILD that can trigger DESC_ASSIST passes (TMP8, TMP7),
; where TMP7=desc_low and TMP8=desc_high. We use only TMP7, TMP8, TMPE here.
; -----------------------------------------------------------------------------
desc_assist:
    [BOM] TMPE := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_TEMP0)
    TMP8 := BTEST.DSZ32(TMPE, #2)
    U_JCC_T.C(TMP8, desc_assist_ldt)
    TMP7 := XLOAD.LOCK.DSZ64(DESC_READ, TMPE, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP8 := OR.DSZ32(TMP8, CROM(MASK_ACCESSED))
    TMP7 := WUCONCAT.DSZ32(TMP8, TMP7)
    TMPE := AND.DSZ32(TMPE, CROM(MASK_DESC_OFF))
    STRD.DSZ64(ZERO_VAL, TMP7)
    STA.LOCK.DSZ64(ZERO_OFFSET, TMPE, SEG_GDTR)
    U_JMP_INDIR(ZERO_VAL, EVENT_UIP)

desc_assist_ldt:
    TMP7 := XLOAD.LOCK.DSZ64(DESC_READ, TMPE, SEG_LDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP8 := OR.DSZ32(TMP8, CROM(MASK_ACCESSED))
    TMP7 := WUCONCAT.DSZ32(TMP8, TMP7)
    TMPE := AND.DSZ32(TMPE, CROM(MASK_DESC_OFF))
    STRD.DSZ64(ZERO_VAL, TMP7)
    STA.LOCK.DSZ64(ZERO_OFFSET, TMPE, SEG_LDTR)
    U_JMP_INDIR(ZERO_VAL, EVENT_UIP)

; -----------------------------------------------------------------------------
; Shared PM fault helpers (#UD in RM/VM86, #GP(0) when CPL != 0)
; -----------------------------------------------------------------------------
ms_pm_ud_fault:
    [EOM] SIGEVENT(#1)

ms_pm_gp0_fault:
    [EOM] SIGEVENT(#13)

; -----------------------------------------------------------------------------
; ARPL r/m16, r16 (63 /r) — IA-32 Vol. 2
; Raises #UD in Real Mode or VM86 Mode.
; If dst[1:0] < src[1:0], sets dst[1:0] = src[1:0] and ZF=1; else ZF=0.
; -----------------------------------------------------------------------------
ms_arpl_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP0 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    TMP1 := MOVE.DSZ16(ZERO_VAL, @REG_ddd)
    TMP2 := AND.DSZ32(TMP0, #3)
    TMP3 := AND.DSZ32(TMP1, #3)
    TMP4 := SUB.DSZ32(TMP2, TMP3)
    U_JCC_T.AE(TMP4, ms_arpl_clear_zf)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_CLEAR_RPL))
    TMP0 := OR.DSZ32(TMP0, TMP3)
    REG_sss16 := MOVE.DSZ16(ZERO_VAL, TMP0)
    [EOM] SINK := OR.DSZ32(ZERO_VAL, ZERO_VAL, F_ZF)

ms_arpl_clear_zf:
    [EOM] SINK := OR.DSZ32(ZERO_VAL, #1, F_ZF)

ms_arpl_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP5 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP0 := LOAD.DSZ16(ZERO_OFFSET, TMP5, OA_ASZ, SEG_OVR)
    TMP1 := MOVE.DSZ16(ZERO_VAL, @REG_ddd)
    TMP2 := AND.DSZ32(TMP0, #3)
    TMP3 := AND.DSZ32(TMP1, #3)
    TMP4 := SUB.DSZ32(TMP2, TMP3)
    U_JCC_T.AE(TMP4, ms_arpl_clear_zf)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_CLEAR_RPL))
    TMP0 := OR.DSZ32(TMP0, TMP3)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(ZERO_OFFSET, TMP5, OA_ASZ, SEG_OVR)
    [EOM] SINK := OR.DSZ32(ZERO_VAL, ZERO_VAL, F_ZF)

; -----------------------------------------------------------------------------
; LAR (0F 02), LSL (0F 03), VERR (0F 00 /4), VERW (0F 00 /5) — IA-32 Vol. 2
; #UD in RM/VM86. Sets REG.37 := #8 so out-of-limit GDT/LDT loads cancel cleanly.
; SEGBUILD sets OF=1 on reject (clear ZF) or OF=0 on accept (set ZF, write dst).
; -----------------------------------------------------------------------------
ms_seg_query_fail:
    [EOM] SINK := OR.DSZ32(ZERO_VAL, #1, F_ZF)

ms_lar_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_lar_common

ms_lar_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_lar_common

ms_lar_common:
    SEG_FAULT_CTX := MOVE.DSZ32(#8)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_lar_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_lar_check
ms_lar_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_lar_check:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(QUERY_LAR, TEMP0))
    U_JCC_T.O(TMP0, ms_seg_query_fail)
    TMP1 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TEMP0)
    @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP1, OA_DSZ)
    [EOM] SINK := OR.DSZ32(ZERO_VAL, ZERO_VAL, F_ZF)

ms_lsl_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_lsl_common

ms_lsl_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_lsl_common

ms_lsl_common:
    SEG_FAULT_CTX := MOVE.DSZ32(#8)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_lsl_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_lsl_check
ms_lsl_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_lsl_check:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(QUERY_LSL, TEMP0))
    U_JCC_T.O(TMP0, ms_seg_query_fail)
    TMP1 := RDSEGFLD(SEG_FIELD.LIMIT, SEG_FIELD.LIMIT, SEG_TEMP0)
    @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP1, OA_DSZ)
    [EOM] SINK := OR.DSZ32(ZERO_VAL, ZERO_VAL, F_ZF)

ms_verr_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_verr_common

ms_verr_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_verr_common

ms_verr_common:
    SEG_FAULT_CTX := MOVE.DSZ32(#8)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_verr_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_verr_check
ms_verr_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_verr_check:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(QUERY_VERR, TEMP0))
    U_JCC_T.O(TMP0, ms_seg_query_fail)
    [EOM] SINK := OR.DSZ32(ZERO_VAL, ZERO_VAL, F_ZF)

ms_verw_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_verw_common

ms_verw_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_verw_common

ms_verw_common:
    SEG_FAULT_CTX := MOVE.DSZ32(#8)
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_verw_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_verw_check
ms_verw_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_verw_check:
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(QUERY_VERW, TEMP0))
    U_JCC_T.O(TMP0, ms_seg_query_fail)
    [EOM] SINK := OR.DSZ32(ZERO_VAL, ZERO_VAL, F_ZF)

; -----------------------------------------------------------------------------
; SLDT m16 (0F 00 /0) & STR m16 (0F 00 /1) — #UD in RM/VM86
; -----------------------------------------------------------------------------
ms_sldt_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_LDTR)
    STRD.DSZ32(ZERO_VAL, TMP1)
    [EOM] STA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

ms_str_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP1 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_TR)
    STRD.DSZ32(ZERO_VAL, TMP1)
    [EOM] STA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

; -----------------------------------------------------------------------------
; LLDT r/m16 (0F 00 /2) — #UD in RM/VM86, #GP(0) if CPL != 0
; -----------------------------------------------------------------------------
ms_lldt_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_gp0_fault)
    TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_lldt_common

ms_lldt_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_gp0_fault)
    TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_lldt_common

ms_lldt_common:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    [EOM] SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(LDTR, LDTR))

; -----------------------------------------------------------------------------
; LTR r/m16 (0F 00 /3) — #UD in RM/VM86, #GP(0) if CPL != 0
; Validates available 16/32-bit GDT TSS, atomically sets Busy=1, installs TR.
; -----------------------------------------------------------------------------
ms_ltr_register:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_gp0_fault)
    TMP2 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_ltr_common

ms_ltr_memory:
    [BOM] TMP0 := PSELECT_PM(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_ud_fault)
    TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    U_JCC_T.NZ(TMP0, ms_pm_gp0_fault)
    TMP2 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_ltr_common

ms_ltr_common:
    WRSEGFLD(TMP2, SEG_FIELD.SELECTOR, SEG_TEMP0)
    TMP7 := LOAD.DSZ64(DESC_READ_TSS, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; Validate available 16/32-bit GDT TSS (mode 0x0B SEGBUILD_TSS_AVAIL, dst=0)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(TSS_AVAIL, FLAT))
    ; Atomically set Busy bit (bit 9 of desc_high -> 0x200) in GDT
    TMP7 := XLOAD.LOCK.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    TMP8 := INTEXTRACT.HI32(TMP7)
    TMP8 := OR.DSZ32(TMP8, CROM(MASK_TSS_BUSY))
    TMP9 := WUCONCAT.DSZ32(TMP8, TMP7)
    TMP6 := AND.DSZ32(TMP2, CROM(MASK_DESC_OFF))
    STRD.DSZ64(ZERO_VAL, TMP9)
    STA.LOCK.DSZ64(ZERO_OFFSET, TMP6, SEG_GDTR)
    ; Install TR (mode 0x00 SEGBUILD_RAW, dst=0xF = LSEG_TR)
    [EOM] SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(RAW, TR))

; ==========================================================================
; MSROM routines (ms_gates_pm.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Protected-Mode Call Gates, Jump Gates & Outer RETF
; Authored strictly from IA-32 SDM Vol. 3 §4.8 and rtl/segment_unit.sv.
;
; Register safety across SEGBUILD (DESC_ASSIST clobbers only TMP7, TMP8, TMPE):
;   All live state across any SEGBUILD lives in TMP0..TMP6, TMP9..TMPD.
; =============================================================================

.const REG37_TSS_STACK    = 0x00410000
.const REG37_GATE_DEST_SS = 0x00180000
.const MASK_BIT11         = 0x00000800
.const MASK_BIT22         = 0x00400000
.const MASK_LO16_G        = 0x0000FFFF
.const MASK_HI16_G        = 0xFFFF0000

.entry UIP_SEG_CALL_GATE      ms_call_gate
.entry UIP_SEG_SAME_PRIV_GATE ms_same_priv_gate
.entry UIP_SEG_JMP_GATE       ms_jmp_gate
.entry UIP_SEG_OUTER_RET      ms_outer_retf
.entry UIP_SEG_OUTER_CLEAR    ms_outer_clear_stub

; Unused direct entry (we branch on OF directly via U_JCC_T.O in ms_outer_retf)
ms_outer_clear_stub:
    [EOM] SINK := MOVE.DSZ32(ZERO_VAL)

; -----------------------------------------------------------------------------
; JMP FAR through 16/32-bit Call Gate (UIP_SEG_JMP_GATE)
; Entry state from ms_jmp_far_commit: TMP7=gate_lo, TMP8=gate_hi
; -----------------------------------------------------------------------------
ms_jmp_gate:
    ; Extract target selector (gate_lo[31:16]) -> TMP2
    TMP2 := SHR.DSZ32(TMP7, #16)
    ; Extract target offset: {gate_hi[31:16], gate_lo[15:0]} if 32b gate (bit 11), else gate_lo[15:0]
    TMP3 := AND.DSZ32(TMP7, CROM(MASK_LO16_G))
    TMP0 := AND.DSZ32(TMP8, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, ms_jmp_gate_load_cs)
    TMP1 := AND.DSZ32(TMP8, CROM(MASK_HI16_G))
    TMP3 := OR.DSZ32(TMP3, TMP1)
ms_jmp_gate_load_cs:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_jmp_gate_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_jmp_gate_build
ms_jmp_gate_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_jmp_gate_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(JMP_GATE_CS, CS))
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    [EOM] SET_NEXT_IP(TMPB, TMP3)

; -----------------------------------------------------------------------------
; CALL FAR through 16/32-bit Call Gate (UIP_SEG_CALL_GATE)
; Entry state from ms_call_far_commit:
;   TMP4 = caller CS, TMP5 = return IP/EIP, TMP7 = gate_lo, TMP8 = gate_hi
; Preserves across SEGBUILD:
;   TMP3 = target offset, TMP4 = caller CS, TMP5 = return IP,
;   TMPC = gate_is_32 (0 or 1), TMPD = param_cnt (0..31)
; -----------------------------------------------------------------------------
ms_call_gate:
    TMP2 := SHR.DSZ32(TMP7, #16)
    TMPD := AND.DSZ32(TMP8, #31)
    TMP3 := AND.DSZ32(TMP7, CROM(MASK_LO16_G))
    TMPC := MOVE.DSZ32(#0)
    TMP0 := AND.DSZ32(TMP8, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, ms_call_gate_load_cs)
    TMPC := MOVE.DSZ32(#1)
    TMP1 := AND.DSZ32(TMP8, CROM(MASK_HI16_G))
    TMP3 := OR.DSZ32(TMP3, TMP1)
ms_call_gate_load_cs:
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_call_gate_cs_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_call_gate_cs_build
ms_call_gate_cs_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_call_gate_cs_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; SEGBUILD_CALL_GATE_CS (mode 0x08 -> LSEG_CS): OF=1 means same-priv gate!
    TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(CALL_GATE_CS, CS))
    U_JCC_T.O(TMP0, ms_same_priv_gate)

    ; --- Inter-privilege Call Gate (target_cpl < caller_cpl) ---
    ; Save caller_cpl in TMP9, target_cpl in TMP6 (non-const s1 reads working LSEG_CS)
    TMP9 := MOVEFROMCREG(CR_CPL)
    TMP6 := RDSEGFLD(TMP3, ZERO_VAL, SEG_FIELD.SELECTOR, SEG_CS)
    TMP6 := AND.DSZ32(TMP6, #3)
    ; Set REG.37 for TSS stack lookup (bits 22+16 -> #TS on TSS/SS failure)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_TSS_STACK))
    ; Check TR type (32-bit TSS if access[3] == bit 11 of RDSEGFLD.ACCESS)
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TR)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT11))
    U_JCC_T.Z(TMP0, ms_call_gate_tss16)
    ; 32-bit TSS: ESPn at 4 + cpl*8, SSn at 8 + cpl*8
    TMP1 := SHL.DSZ32(TMP6, #3)
    TMP1 := ADD.DSZ32(TMP1, #4)
    TMPA := LOAD.DSZ32(ZERO_OFFSET, TMP1, SEG_TR)
    TMP1 := ADD.DSZ32(TMP1, #4)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP1, SEG_TR)
    .goto ms_call_gate_load_ss
ms_call_gate_tss16:
    ; 16-bit TSS: SPn at 2 + cpl*4, SSn at 4 + cpl*4
    TMP1 := SHL.DSZ32(TMP6, #2)
    TMP1 := ADD.DSZ32(TMP1, #2)
    TMPA := LOAD.DSZ16(ZERO_OFFSET, TMP1, SEG_TR)
    TMP1 := ADD.DSZ32(TMP1, #2)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP1, SEG_TR)

ms_call_gate_load_ss:
    ; Switch CPL temporarily to target_cpl so SEGBUILD_STACK validates RPL/DPL == target_cpl
    MOVETOCREG(CR_CPL, TMP6)
    TMP0 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP0, ms_call_gate_ss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_call_gate_ss_build
ms_call_gate_ss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_call_gate_ss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    ; Build inner SS into SEG.2 (keeping caller SEG_SS intact for parameter copy!)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, TEMP0))
    ; Check inner SS.B (bit 22 of RDSEGFLD.ACCESS = access[14]): mask TMPA to 16b if B=0
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_TEMP0)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, ms_call_gate_ss_ready)
    TMPA := AND.DSZ32(TMPA, CROM(MASK_LO16_G))
ms_call_gate_ss_ready:
    ; Set REG.37 = REG37_GATE_DEST_SS (bit 19=is_gate_dest_ss, bit 20=#SS(sel) err)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_GATE_DEST_SS))
    ; Capture caller SS (TMP0) and caller ESP (TMP1)
    TMP0 := RDSEGFLD(SEG_FIELD.SELECTOR, SEG_FIELD.SELECTOR, SEG_SS)
    TMP1 := MOVE.DSZ32(ZERO_VAL, ESP)
    ; Switch CPL back to caller_cpl during caller-stack reads (so paging U/S uses caller CPL!)
    MOVETOCREG(CR_CPL, TMP9)
    ; Branch on 16-bit vs 32-bit call gate (TMPC)
    TMP2 := OR.DSZ32(TMPC, TMPC)
    U_JCC_T.NZ(TMP2, ms_call_gate_push32)

    ; --- 16-bit Call Gate inter-privilege pushes (2 bytes/slot) ---
    TMPA := SUB.DSZ32(TMPA, #2)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(ZERO_OFFSET, TMPA, SEG_TEMP0)
    TMPA := SUB.DSZ32(TMPA, #2)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPA, SEG_TEMP0)
    ; Copy param_cnt words from caller SS:[ESP_SASZ + (i-1)*2] down to inner SEG.2:TMPA
    TMP2 := OR.DSZ32(TMPD, TMPD)
    U_JCC_T.Z(TMP2, ms_call_gate_push16_csip)
    TMP7 := SHL.DSZ32(TMPD, #1)
    TMP7 := ADD.DSZ16(ESP_SASZ, TMP7, OA_DSZ)
ms_call_gate_param16_loop:
    TMP7 := SUB.DSZ16(TMP7, #2, OA_DSZ)
    TMP8 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, TMP7, SEG_SS, OA_ASZ)
    TMPA := SUB.DSZ32(TMPA, #2)
    STRD.DSZ32(ZERO_VAL, TMP8)
    STA.DSZ16(ZERO_OFFSET, TMPA, SEG_TEMP0)
    TMPD := SUB.DSZ32(TMPD, #1)
    U_JCC_T.NZ(TMPD, ms_call_gate_param16_loop)
ms_call_gate_push16_csip:
    MOVETOCREG(CR_CPL, TMP6)
    TMPA := SUB.DSZ32(TMPA, #2)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16(ZERO_OFFSET, TMPA, SEG_TEMP0)
    TMPA := SUB.DSZ32(TMPA, #2)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ16(ZERO_OFFSET, TMPA, SEG_TEMP0)
    .goto ms_call_gate_inter_commit

    ; --- 32-bit Call Gate inter-privilege pushes (4 bytes/slot) ---
ms_call_gate_push32:
    TMPA := SUB.DSZ32(TMPA, #4)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ32(ZERO_OFFSET, TMPA, SEG_TEMP0)
    TMPA := SUB.DSZ32(TMPA, #4)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPA, SEG_TEMP0)
    ; Copy param_cnt dwords from caller SS:[ESP_SASZ + (i-1)*4] down to inner SEG.2:TMPA
    TMP2 := OR.DSZ32(TMPD, TMPD)
    U_JCC_T.Z(TMP2, ms_call_gate_push32_csip)
    TMP7 := SHL.DSZ32(TMPD, #2)
    TMP7 := ADD.DSZ16(ESP_SASZ, TMP7, OA_DSZ)
ms_call_gate_param32_loop:
    TMP7 := SUB.DSZ16(TMP7, #4, OA_DSZ)
    TMP8 := LOAD.DSZ32.ASZ16(ZERO_OFFSET, TMP7, SEG_SS, OA_ASZ)
    TMPA := SUB.DSZ32(TMPA, #4)
    STRD.DSZ32(ZERO_VAL, TMP8)
    STA.DSZ32(ZERO_OFFSET, TMPA, SEG_TEMP0)
    TMPD := SUB.DSZ32(TMPD, #1)
    U_JCC_T.NZ(TMPD, ms_call_gate_param32_loop)
ms_call_gate_push32_csip:
    MOVETOCREG(CR_CPL, TMP6)
    TMPA := SUB.DSZ32(TMPA, #4)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ32(ZERO_OFFSET, TMPA, SEG_TEMP0)
    TMPA := SUB.DSZ32(TMPA, #4)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ32(ZERO_OFFSET, TMPA, SEG_TEMP0)

ms_call_gate_inter_commit:
    ; Install inner SS from SEG.2, sync SASZ & CS base, check target CS offset
    MOVSEG(SEG_TEMP0, DST_SEG(SS))
    SYNC_SASZ(ZERO, ZERO)
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    ; Update ESP (if inner SS.B==0, mask to 16 bits)
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, ms_call_gate_set_esp32)
    TMPA := AND.DSZ32(TMPA, CROM(MASK_LO16_G))
ms_call_gate_set_esp32:
    ESP := MOVE.DSZ32(ZERO_VAL, TMPA)
    SEG_FAULT_CTX := MOVE.DSZ32(#0)
    [EOM] SET_NEXT_IP(TMPB, TMP3)

; -----------------------------------------------------------------------------
; Same-Privilege Call Gate (UIP_SEG_SAME_PRIV_GATE)
; Pushes CS + return IP sized by gate_is_32 (TMPC), NOT caller OPSZ.
; -----------------------------------------------------------------------------
ms_same_priv_gate:
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    TMP0 := OR.DSZ32(TMPC, TMPC)
    U_JCC_T.NZ(TMP0, ms_same_priv_gate32)
    TMP1 := SUB.DSZ16(ESP_SASZ, #2, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP1, SEG_SS, OA_ASZ)
    TMP1 := SUB.DSZ16(TMP1, #2, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ16.ASZ16(ZERO_OFFSET, TMP1, SEG_SS, OA_ASZ)
    ESP_SASZ := MOVE.DSZ16(ZERO_VAL, TMP1, OA_DSZ)
    [EOM] SET_NEXT_IP(TMPB, TMP3)

ms_same_priv_gate32:
    TMP1 := SUB.DSZ16(ESP_SASZ, #4, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP4)
    STA.DSZ32.ASZ16(ZERO_OFFSET, TMP1, SEG_SS, OA_ASZ)
    TMP1 := SUB.DSZ16(TMP1, #4, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP5)
    STA.DSZ32.ASZ16(ZERO_OFFSET, TMP1, SEG_SS, OA_ASZ)
    ESP_SASZ := MOVE.DSZ16(ZERO_VAL, TMP1, OA_DSZ)
    [EOM] SET_NEXT_IP(TMPB, TMP3)

; -----------------------------------------------------------------------------
; Outer-Privilege RETF [imm16] (UIP_SEG_OUTER_RET)
; Entry state from ms_retf_common:
;   LSEG_CS staged with outer CS (RPL = new_cpl > old_cpl),
;   TMP3 = target IP/EIP, TMPC = imm16 pop count
; -----------------------------------------------------------------------------
ms_outer_retf:
    ; Pop outer ESP and outer SS from current inner stack at ESP + 2*OPSZ + imm16
    TMP6 := MOVE.DSZ32(M_OPSZ)
    TMP6 := ADD.DSZ32(TMP6, TMP6)
    TMP6 := ADD.DSZ32(TMP6, TMPC)
    TMP1 := ADD.DSZ16(ESP_SASZ, TMP6, OA_DSZ)
    TMP4 := LOAD.OPSZ.ASZ16(ZERO_OFFSET, TMP1, SEG_SS, OA_DSZ_ASZ)
    TMP1 := ADD.DSZ16(TMP1, M_OPSZ, OA_DSZ)
    TMP2 := LOAD.DSZ16.ASZ16(ZERO_OFFSET, TMP1, SEG_SS, OA_ASZ)
    ; Switch CPL to outer CS.RPL BEFORE validating outer SS (non-const s1 reads working LSEG_CS)
    TMP5 := RDSEGFLD(TMP3, ZERO_VAL, SEG_FIELD.SELECTOR, SEG_CS)
    TMP5 := AND.DSZ32(TMP5, #3)
    MOVETOCREG(CR_CPL, TMP5)
    ; Load outer SS descriptor from GDT/LDT and validate via SEGBUILD_STACK
    TMP6 := BTEST.DSZ32(TMP2, #2)
    U_JCC_T.C(TMP6, ms_outer_retf_ss_ldt)
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_GDTR)
    .goto ms_outer_retf_ss_build
ms_outer_retf_ss_ldt:
    TMP7 := LOAD.DSZ64(DESC_READ, TMP2, SEG_LDTR)
ms_outer_retf_ss_build:
    TMP8 := INTEXTRACT.HI32(TMP7)
    SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(STACK, SS))
    SYNC_SASZ(ZERO, ZERO)
    ; Nullify ES/DS/FS/GS if DPL < new_cpl (non-conforming) via SEGBUILD_OUTER_DATA
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_ES, BUILD(OUTER_DATA, ES))
    U_JCC_T.NO(TMP0, ms_outer_retf_chk_ds)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, ES))
ms_outer_retf_chk_ds:
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_DS, BUILD(OUTER_DATA, DS))
    U_JCC_T.NO(TMP0, ms_outer_retf_chk_fs)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, DS))
ms_outer_retf_chk_fs:
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_FS, BUILD(OUTER_DATA, FS))
    U_JCC_T.NO(TMP0, ms_outer_retf_chk_gs)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, FS))
ms_outer_retf_chk_gs:
    TMP0 := SEGBUILD(ZERO, ZERO, SEG_GS, BUILD(OUTER_DATA, GS))
    U_JCC_T.NO(TMP0, ms_outer_retf_commit)
    WRSEGFLD(ZERO, SEG_FIELD.SELECTOR, SEG_TEMP0)
    SEGBUILD(ZERO, ZERO, SEG_TEMP0, BUILD(DATA, GS))
ms_outer_retf_commit:
    TMPB := SYNC_CS_BASE(CS_SYNC, ZERO)
    SINK := ADDR_ADD(ZERO_OFFSET, TMP3, SEG_CS)
    ; Outer ESP = outer_ESP + imm16 (write 32-bit ESP if outer SS.B==1, else 16-bit SP)
    TMP0 := RDSEGFLD(SEG_FIELD.ACCESS, SEG_FIELD.ACCESS, SEG_SS)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_BIT22))
    U_JCC_T.NZ(TMP0, ms_outer_retf_esp32)
    TMP4 := ADD.DSZ16(TMP4, TMPC)
    SP := MOVE.DSZ16(ZERO_VAL, TMP4)
    [EOM] SET_NEXT_IP(TMPB, TMP3, OA_DSZ)
ms_outer_retf_esp32:
    ESP := ADD.DSZ32(TMP4, TMPC)
    [EOM] SET_NEXT_IP(TMPB, TMP3, OA_DSZ)
