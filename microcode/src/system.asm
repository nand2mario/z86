; z86 Unified Clean-Room Microcode — System Registers (CRn/DRn/MSRs), CPUID, Cache/TLB & System Control

@inst cpuid  op=0FA2 [ENTRY, MICROCODE] -> ms_cpuid
@inst rdtsc  op=0F31 [ENTRY, MICROCODE] -> ms_rdtsc
@inst rdpmc  op=0F33 [ENTRY, MICROCODE] -> ms_rdpmc
@inst invd   op=0F08 [ENTRY, MICROCODE, SERIAL] -> ms_invd
@inst wbinvd op=0F09 [ENTRY, MICROCODE, SERIAL] -> ms_wbinvd
@inst rdmsr  op=0F32 [ENTRY, MICROCODE] -> ms_rdmsr
@inst wrmsr  op=0F30 [ENTRY, MICROCODE] -> ms_wrmsr
@inst clts   op=0F06 [ENTRY, MICROCODE] -> ms_clts_prefix

@inst ud2 op=0F0B rep=any [ENTRY, MICROCODE] -> ms_ud2
@inst hlt op=F4 [XLAT4, FRAME_DYNAMIC]
    TMP0 := WUINSERT.FLAGS(#13)
    TMP1 := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMP0, TMP1)
    BUS_SPECIAL(ZERO_VAL, #2)

@inst sgdt op=0F01/0 modrm=mem [XLAT4, MICROCODE]
    TMP2 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := RDSEGFLD(SEG_FIELD.LIMIT, SEG_FIELD.LIMIT, SEG_GDTR)
    TMP0 := RDSEGFLD(SEG_FIELD.BASE, SEG_FIELD.BASE, SEG_GDTR)
[MS] -> ms_sgdt_tail

@inst sidt op=0F01/1 modrm=mem [ENTRY, MICROCODE] -> ms_sidt
@inst lgdt16 op=0F01/2 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_load_gdtr
@inst lgdt32 op=0F01/2 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_load_gdtr
@inst lidt16 op=0F01/3 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_load_idtr
@inst lidt32 op=0F01/3 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_load_idtr
@inst smsw_mem op=0F01/4 modrm=mem [ENTRY, MICROCODE] -> ms_smsw_memory
@inst smsw_reg16 op=0F01/4 modrm=reg osz=16 [XLAT4, FRAME_DYNAMIC]
    .expand SMSW_REGISTER_WORD

@inst smsw_reg32 op=0F01/4 modrm=reg osz=32 [XLAT4, FRAME_DYNAMIC]
    @REG_sss := MOVEFROMCREG(CR_CR0)

@inst lmsw_reg op=0F01/6 modrm=reg [ENTRY, MICROCODE] -> ms_lmsw_register
@inst lmsw_mem op=0F01/6 modrm=mem [ENTRY, MICROCODE] -> ms_lmsw_memory
@inst invlpg op=0F01/7 modrm=mem [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
[MS] -> ms_invlpg_tail

@inst mov_from_cr0 op=0F20/0 modrm=reg [ENTRY, MICROCODE] -> ms_mov_from_cr0
@inst mov_from_cr2 op=0F20/2 modrm=reg [ENTRY, MICROCODE] -> ms_mov_from_cr2
@inst mov_from_cr3 op=0F20/3 modrm=reg [ENTRY, MICROCODE] -> ms_mov_from_cr3
@inst mov_from_cr4 op=0F20/4 modrm=reg [ENTRY, MICROCODE] -> ms_mov_from_cr4
@inst mov_to_cr0 op=0F22/0 modrm=reg [ENTRY, MICROCODE] -> ms_mov_to_cr0
@inst mov_to_cr2 op=0F22/2 modrm=reg [ENTRY, MICROCODE] -> ms_mov_to_cr2
@inst mov_to_cr3 op=0F22/3 modrm=reg [ENTRY, MICROCODE] -> ms_mov_to_cr3
@inst mov_to_cr4 op=0F22/4 modrm=reg [ENTRY, MICROCODE] -> ms_mov_to_cr4
@inst mov_from_dr0 op=0F21/0 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#0)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr1 op=0F21/1 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr2 op=0F21/2 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#2)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr3 op=0F21/3 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#3)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr4 op=0F21/4 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#4)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr5 op=0F21/5 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#5)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr6 op=0F21/6 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#6)
[MS] -> ms_mov_from_dr_tail

@inst mov_from_dr7 op=0F21/7 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#7)
[MS] -> ms_mov_from_dr_tail

@inst mov_to_dr0 op=0F23/0 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#0)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr1 op=0F23/1 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr2 op=0F23/2 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#2)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr3 op=0F23/3 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#3)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr4 op=0F23/4 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#4)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr5 op=0F23/5 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#5)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr6 op=0F23/6 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#6)
[MS] -> ms_mov_to_dr_tail

@inst mov_to_dr7 op=0F23/7 modrm=reg [XLAT4, MICROCODE]
    TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ32(#7)
[MS] -> ms_mov_to_dr_tail

; ==========================================================================
; MSROM routines (ms_system_rm.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — System, Control/Debug Registers, CPUID, Counters, MSRs
; Authored strictly from IA-32 SDM Vol. 2/3, AP-485 & rtl/control_registers.sv.
; =============================================================================

.const CPUID_GENU        = 0x756E6547
.const CPUID_INEI        = 0x49656E69
.const CPUID_NTEL        = 0x6C65746E
.const CPUID_FEAT_EDX    = 0x0000F9BF
.const CPUID_APIC_EN     = 0x00000800
.const CPUID_LEAF2_EAX   = 0x03020101
.const MASK_24BIT        = 0x00FFFFFF
.const MASK_CR0_HIGH28   = 0xFFFFFFF0
.const MASK_CR0_LMSW     = 0x0000000F
.const MASK_CR0_VALID    = 0xE005003F
.const MASK_CR0_TLB      = 0xC0010001
.const MASK_CR4_RSVD     = 0xFFFFFE20
.const MASK_CR4_PCE      = 0x00000100
.const MASK_CR4_TSD      = 0x00000004
.const MASK_DR7_GD       = 0x00002000
.const MASK_DR6_BD       = 0x00002000
.const MASK_DR6_KEEP     = 0xFFFFE000

; -----------------------------------------------------------------------------
; CPUID (0F A2) — Intel AP-485 Pentium Pro stepping 0619h leaves 0, 1, >=2
; -----------------------------------------------------------------------------
ms_cpuid:
    [BOM] TMP0 := OR.DSZ32(EAX, EAX, F_NONE)
    U_JCC_N.Z(TMP0, ms_cpuid_leaf0)
    TMP1 := SUB.DSZ32(EAX, #1, F_NONE)
    U_JCC_T.Z(TMP1, ms_cpuid_leaf1)
    ; Leaf >= 2: cache/TLB descriptors (hardware profile via CR_CACHE_CONFIG)
    EAX := MOVE.DSZ32(CROM(CPUID_LEAF2_EAX))
    EBX := MOVE.DSZ32(#0)
    ECX := MOVE.DSZ32(#0)
    [EOM] EDX := MOVEFROMCREG(CR_CACHE_CONFIG)

ms_cpuid_leaf0:
    EAX := MOVE.DSZ32(#2)
    EBX := MOVE.DSZ32(CROM(CPUID_GENU))
    EDX := MOVE.DSZ32(CROM(CPUID_INEI))
    [EOM] ECX := MOVE.DSZ32(CROM(CPUID_NTEL))

ms_cpuid_leaf1:
    EAX := MOVEFROMCREG(CR_STEPPING)
    EBX := MOVE.DSZ32(#0)
    ECX := MOVE.DSZ32(#0)
    TMP2 := MOVEFROMCREG(CR_APIC_BASE_LO)
    TMP2 := AND.DSZ32(TMP2, CROM(CPUID_APIC_EN), F_NONE)
    TMP2 := SHR.DSZ32(TMP2, #2, F_NONE)
    [EOM] EDX := OR.DSZ32(TMP2, CROM(CPUID_FEAT_EDX), F_NONE)

; -----------------------------------------------------------------------------
; RDTSC (0F 31) — Branchless CPL0 / CR4.TSD check, then snapshot CREG 180h -> 181h
; -----------------------------------------------------------------------------
ms_rdtsc:
    [BOM] TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    TMP1 := MOVEFROMCREG(CR_CR4)
    TMP1 := SHR.DSZ32(TMP1, #2)
    TMP0 := AND.DSZ32(TMP0, TMP1, F_NONE)
    SIGEVENT(#13, TMP0)
    EAX := MOVEFROMCREG(CR_TSC_LO)
    [EOM] EDX := MOVEFROMCREG(CR_TSC_HI)

; -----------------------------------------------------------------------------
; RDPMC (0F 33) — Branchless CPL0 / CR4.PCE check, ECX in {0, 1}, read CREG 182..185h
; -----------------------------------------------------------------------------
ms_rdpmc:
    [BOM] TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    TMP1 := MOVEFROMCREG(CR_CR4)
    TMP1 := SHR.DSZ32(TMP1, #8)
    TMP1 := XOR.DSZ32(TMP1, #1)
    TMP0 := AND.DSZ32(TMP0, TMP1, F_NONE)
    SIGEVENT(#13, TMP0)
    TMP0 := OR.DSZ32(ECX, ECX)
    U_JCC_T.Z(TMP0, ms_rdpmc_0)
    TMP1 := SUB.DSZ32(ECX, #1)
    U_JCC_T.Z(TMP1, ms_rdpmc_1)
    .goto ms_sys_gp0
ms_rdpmc_0:
    EAX := MOVEFROMCREG(CR_PMC0_LO)
    [EOM] EDX := MOVEFROMCREG(CR_PMC0_HI)
ms_rdpmc_1:
    EAX := MOVEFROMCREG(CR_PMC1_LO)
    [EOM] EDX := MOVEFROMCREG(CR_PMC1_HI)

; -----------------------------------------------------------------------------
; Shared #GP(0) fault exit for privileged / invalid system operations
; -----------------------------------------------------------------------------
ms_sys_gp0:
    [EOM] SIGEVENT(#13)

; -----------------------------------------------------------------------------
; CLTS (0F 06) — CPL0 check, clear CR0.TS (bit 3)
; -----------------------------------------------------------------------------
ms_clts_prefix:
    [BOM] TMP0 := PSELECT_CPL0(ZERO_VAL, #1)
    SIGEVENT(#13, TMP0)
    TMP2 := MOVEFROMCREG(CR_CR0)
    TMP2 := BTR.DSZ32(TMP2, #3)
    MOVETOCREG(CR_CR0, TMP2)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; INVD (0F 08) & WBINVD (0F 09) — CPL0 check, drain SB via MOB_FENCE, issue
; hardware cache-maintenance command (CR_CACHE_CMD: 1=INVD, 2=WBINVD), then
; hold FE_SYNC until L1I/L1D/L2 maintenance completes.
; -----------------------------------------------------------------------------
ms_invd:
    [BOM] TMP0 := WUINSERT.FLAGS(#13)
    TMP1 := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMP0, TMP1)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    MOB_FENCE(ZERO, ZERO)
    TMP2 := MOVE.DSZ32(#1)
    MOVETOCREG(CR_CACHE_CMD, TMP2)
    [EOM] FE_SYNC(ZERO, ZERO)

ms_wbinvd:
    [BOM] TMP0 := WUINSERT.FLAGS(#13)
    TMP1 := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMP0, TMP1)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    MOB_FENCE(ZERO, ZERO)
    TMP2 := MOVE.DSZ32(#2)
    MOVETOCREG(CR_CACHE_CMD, TMP2)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; INVLPG (0F 01 /7) — XLAT already checked CPL0; compute linear addr (no limit
; check per IA-32 / E145), flush DTLB page (cmd=5) & ITLB set (CREG.154 = lin[14:12])
; -----------------------------------------------------------------------------
ms_invlpg_tail:
    TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := RDSEGFLD(SEG_FIELD.BASE, SEG_FIELD.BASE, SEG_OVR)
    TMP0 := ADD.DSZ32(TMP0, TMP1)
    TMP2 := AND.DSZ32(TMP0, CROM(MASK_PAGE_BASE))
    TMP2 := OR.DSZ32(TMP2, #5)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    CACHE_MAINT(ZERO_VAL, TMP2)
    ; Temporarily clear CR4.PGE (bit 7) so ITLB index flush also purges G=1 pages!
    TMP4 := MOVEFROMCREG(CR_CR4)
    TMP5 := BTR.DSZ32(TMP4, #7)
    MOVETOCREG(CR_CR4, TMP5)
    TMP3 := SHR.DSZ32(TMP0, #12)
    TMP3 := AND.DSZ32(TMP3, #7)
    MOVETOCREG(CR_TLB_FLUSH, TMP3)
    SIGEVENT(ZERO_VAL, #204)
    MOVETOCREG(CR_CR4, TMP4)
    [EOM] FE_SYNC(ZERO, ZERO)

.const MASK_PAGE_BASE = 0xFFFFF000

; -----------------------------------------------------------------------------
; SGDT (0F 01 /0, XLAT loaded TMP2=EA, TMP1=limit, TMP0=base) & SIDT (0F 01 /1)
; -----------------------------------------------------------------------------
ms_sidt:
    [BOM] TMP2 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := RDSEGFLD(SEG_FIELD.LIMIT, SEG_FIELD.LIMIT, SEG_IDTR)
    TMP0 := RDSEGFLD(SEG_FIELD.BASE, SEG_FIELD.BASE, SEG_IDTR)
    .goto ms_sgdt_tail

ms_sgdt_tail:
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.DSZ32(OFFSET(2), TMP2, OA_ASZ, SEG_OVR)

; -----------------------------------------------------------------------------
; LGDT (0F 01 /2) & LIDT (0F 01 /3) — CPL0 check, 16-bit osz masks base[31:24]=0
; -----------------------------------------------------------------------------
ms_load_gdtr:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP2 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := LOAD.DSZ16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMP0 := LOAD.DSZ32(OFFSET(2), TMP2, OA_ASZ, SEG_OVR)
    TMP3 := MOVE.DSZ32(M_OPSZ)
    TMP3 := SUB.DSZ32(TMP3, #2)
    U_JCC_T.NZ(TMP3, ms_lgdt_write)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_24BIT))
ms_lgdt_write:
    WRSEGFLD(TMP1, SEG_FIELD.LIMIT, SEG_GDTR)
    [EOM] WRSEGFLD(TMP0, SEG_FIELD.BASE, SEG_GDTR)

ms_load_idtr:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP2 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := LOAD.DSZ16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMP0 := LOAD.DSZ32(OFFSET(2), TMP2, OA_ASZ, SEG_OVR)
    TMP3 := MOVE.DSZ32(M_OPSZ)
    TMP3 := SUB.DSZ32(TMP3, #2)
    U_JCC_T.NZ(TMP3, ms_lidt_write)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_24BIT))
ms_lidt_write:
    WRSEGFLD(TMP1, SEG_FIELD.LIMIT, SEG_IDTR)
    [EOM] WRSEGFLD(TMP0, SEG_FIELD.BASE, SEG_IDTR)

; -----------------------------------------------------------------------------
; SMSW m16 (0F 01 /4) & LMSW r/m16 (0F 01 /6)
; Per IA-32 Vol. 2: LMSW updates CR0[3:0] only, and CANNOT clear CR0.PE once set.
; -----------------------------------------------------------------------------
ms_smsw_memory:
    [BOM] TMP0 := MOVEFROMCREG(CR_CR0)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

ms_lmsw_register:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := MOVE.DSZ16(ZERO_VAL, @REG_sss)
    .goto ms_lmsw_commit

ms_lmsw_memory:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    .goto ms_lmsw_commit

ms_lmsw_commit:
    TMP1 := MOVEFROMCREG(CR_CR0)
    TMP2 := AND.DSZ32(TMP1, #1)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_CR0_LMSW))
    TMP0 := OR.DSZ32(TMP0, TMP2)
    TMP1 := AND.DSZ32(TMP1, CROM(MASK_CR0_HIGH28))
    TMP1 := OR.DSZ32(TMP1, TMP0)
    MOVETOCREG(CR_CR0, TMP1)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; MOV r32, CRx (0F 20) & MOV CRx, r32 (0F 22)
; -----------------------------------------------------------------------------
ms_mov_from_cr0:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    [EOM] REG_sss32 := MOVEFROMCREG(CR_CR0)

ms_mov_from_cr2:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    [EOM] REG_sss32 := MOVEFROMCREG(CR_CR2)

ms_mov_from_cr3:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    [EOM] REG_sss32 := MOVEFROMCREG(CR_CR3)

ms_mov_from_cr4:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    [EOM] REG_sss32 := MOVEFROMCREG(CR_CR4)

ms_mov_to_cr0:
    [BOM] TMP1 := PSELECT_CPL0(ZERO_VAL, #1)
    SIGEVENT(#13, TMP1)
    TMP0 := MOVE.DSZ32(REG_sss32)
    ; Branchless IA-32 illegal CR0 check -> #GP(0):
    ; (1) PG=1 (bit 31) with PE=0 (bit 0)
    ; (2) NW=1 (bit 29) with CD=0 (bit 30)
    TMP1 := SHR.DSZ32(TMP0, #31)
    TMP2 := XOR.DSZ32(TMP0, #1)
    TMP1 := AND.DSZ32(TMP1, TMP2)
    TMP2 := SHR.DSZ32(TMP0, #29)
    TMP3 := SHR.DSZ32(TMP2, #1)
    TMP3 := XOR.DSZ32(TMP3, #1)
    TMP2 := AND.DSZ32(TMP2, TMP3)
    TMP1 := OR.DSZ32(TMP1, TMP2)
    TMP1 := AND.DSZ32(TMP1, #1)
    SIGEVENT(#13, TMP1)
    ; Mask to implemented CR0 bits + ET=1 (bit 4); flush TLBs only if PG/CD/WP/PE changed
    TMP4 := MOVEFROMCREG(CR_CR0)
    TMP0 := AND.DSZ32(TMP0, CROM(MASK_CR0_VALID))
    TMP0 := OR.DSZ32(TMP0, #16)
    MOVETOCREG(CR_CR0, TMP0)
    TMP4 := XOR.DSZ32(TMP4, TMP0)
    TMP4 := AND.DSZ32(TMP4, CROM(MASK_CR0_TLB))
    U_JCC_T.Z(TMP4, ms_cr0_done)
    TMP3 := MOVE.DSZ32(#4)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    CACHE_MAINT(ZERO_VAL, TMP3)
    TMP3 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_TLB_FLUSH, TMP3)
    SIGEVENT(ZERO_VAL, #204)
ms_cr0_done:
    [EOM] FE_SYNC(ZERO, ZERO)

ms_mov_to_cr2:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    MOVETOCREG(CR_CR2, REG_sss32)
    [EOM] FE_SYNC(ZERO, ZERO)

ms_mov_to_cr3:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    MOVETOCREG(CR_CR3, REG_sss32)
    TMP3 := MOVE.DSZ32(#4)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    CACHE_MAINT(ZERO_VAL, TMP3)
    TMP3 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_TLB_FLUSH, TMP3)
    SIGEVENT(ZERO_VAL, #204)
    [EOM] FE_SYNC(ZERO, ZERO)

ms_mov_to_cr4:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := AND.DSZ32(REG_sss32, CROM(MASK_CR4_RSVD))
    U_JCC_N.NZ(TMP0, ms_sys_gp0)
    MOVETOCREG(CR_CR4, REG_sss32)
    TMP3 := MOVE.DSZ32(#4)
    STRD.DSZ32(ZERO_VAL, ZERO_VAL)
    CACHE_MAINT(ZERO_VAL, TMP3)
    TMP3 := MOVE.DSZ32(#8)
    MOVETOCREG(CR_TLB_FLUSH, TMP3)
    SIGEVENT(ZERO_VAL, #204)
    [EOM] FE_SYNC(ZERO, ZERO)

; -----------------------------------------------------------------------------
; MOV r32, DRx (0F 21) & MOV DRx, r32 (0F 23)
; XLAT prefix checked CPL0 and placed DR number (0..7) in TMP0.
; Checks DR7.GD (bit 13 -> #DB with DR6.BD=1) and CR4.DE on DR4/DR5 (-> #UD).
; -----------------------------------------------------------------------------
ms_mov_from_dr_tail:
    ; Check DR4/DR5 aliasing vs CR4.DE (bit 3 -> #UD has priority over DR7.GD)
    TMP2 := SUB.DSZ32(TMP0, #4)
    U_JCC_N.Z(TMP2, ms_dr_from_45)
    TMP2 := SUB.DSZ32(TMP0, #5)
    U_JCC_N.Z(TMP2, ms_dr_from_45)
    .goto ms_dr_from_chk_gd
ms_dr_from_45:
    TMP3 := MOVEFROMCREG(CR_CR4)
    TMP3 := BTEST.DSZ32(TMP3, #3)
    U_JCC_N.C(TMP3, ms_dr_ud_fault)
    TMP0 := ADD.DSZ32(TMP0, #2)
ms_dr_from_chk_gd:
    TMP1 := MOVEFROMCREG(CR_DR7)
    TMP2 := AND.DSZ32(TMP1, CROM(MASK_DR7_GD))
    U_JCC_N.NZ(TMP2, ms_dr_gd_fault)
ms_dr_from_dispatch:
    TMP2 := SUB.DSZ32(TMP0, #6)
    U_JCC_N.Z(TMP2, ms_dr_from_6)
    TMP2 := SUB.DSZ32(TMP0, #7)
    U_JCC_N.Z(TMP2, ms_dr_from_7)
    ; DR0..DR3 live at CREG 0x043..0x046
    TMP0 := ADD.DSZ32(TMP0, #0x43)
    [EOM] REG_sss32 := MOVEFROMCREG(TMP0, ZERO_OFFSET)
ms_dr_from_6:
    [EOM] REG_sss32 := MOVEFROMCREG(CR_DR6)
ms_dr_from_7:
    [EOM] REG_sss32 := MOVEFROMCREG(CR_DR7)

ms_mov_to_dr_tail:
    TMP2 := SUB.DSZ32(TMP0, #4)
    U_JCC_N.Z(TMP2, ms_dr_to_45)
    TMP2 := SUB.DSZ32(TMP0, #5)
    U_JCC_N.Z(TMP2, ms_dr_to_45)
    .goto ms_dr_to_chk_gd
ms_dr_to_45:
    TMP3 := MOVEFROMCREG(CR_CR4)
    TMP3 := BTEST.DSZ32(TMP3, #3)
    U_JCC_N.C(TMP3, ms_dr_ud_fault)
    TMP0 := ADD.DSZ32(TMP0, #2)
ms_dr_to_chk_gd:
    TMP1 := MOVEFROMCREG(CR_DR7)
    TMP2 := AND.DSZ32(TMP1, CROM(MASK_DR7_GD))
    U_JCC_N.NZ(TMP2, ms_dr_gd_fault)
ms_dr_to_dispatch:
    TMP2 := SUB.DSZ32(TMP0, #6)
    U_JCC_N.Z(TMP2, ms_dr_to_6)
    TMP2 := SUB.DSZ32(TMP0, #7)
    U_JCC_N.Z(TMP2, ms_dr_to_7)
    TMP0 := ADD.DSZ32(TMP0, #0x43)
    MOVETOCREG(TMP0, REG_sss32, ZERO_OFFSET)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_dr_to_6:
    MOVETOCREG(CR_DR6, REG_sss32)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_dr_to_7:
    MOVETOCREG(CR_DR7, REG_sss32)
    [EOM] FE_SYNC(ZERO, ZERO)

ms_dr_gd_fault:
    ; IA-32 Vol. 3 §17.2.4: clear DR7.GD, set DR6.BD (clearing B0..B3), clear DEBUGCTL[1:0],
    ; and deliver #DB inline with saved_ip = MACRO_IP and RF=0.
    TMP1 := BTR.DSZ32(TMP1, #13)
    MOVETOCREG(CR_DR7, TMP1)
    TMP2 := MOVEFROMCREG(CR_DR6)
    TMP2 := AND.DSZ32(TMP2, CROM(MASK_DR6_KEEP))
    TMP2 := OR.DSZ32(TMP2, CROM(MASK_DR6_BD))
    MOVETOCREG(CR_DR6, TMP2)
    TMP2 := MOVEFROMCREG(CR_DEBUGCTL)
    TMP2 := AND.DSZ32(TMP2, #-4)
    MOVETOCREG(CR_DEBUGCTL, TMP2)
    TMP2 := MOVE.DSZ32(#1)
    TMP4 := MOVE.DSZ32(ZERO_VAL, MACRO_IP)
    TMP0 := PSELECT_RM(#1, ZERO_VAL)
    U_JCC_T.NZ(TMP0, ms_dr_gd_rm)
    TMP6 := MOVE.DSZ32(#0)
    TMP9 := FLAG_EXTRACT(ArithFLAGS, SystemFlags, F_EFLAGS)
    TMPA := MOVE.DSZ32(ZERO_VAL, TMP9)
    TMP9 := BTR.DSZ32(TMP9, #16)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_EVENT_A))
    TMPD := MOVE.DSZ32(#0)
    .goto pm_idt_deliver
ms_dr_gd_rm:
    TMP9 := MOVE.DSZ32(#0)
    SEG_FAULT_CTX := MOVE.DSZ32(CROM(REG37_EVENT_A))
    .goto rm_event_common

ms_dr_ud_fault:
    [EOM] SIGEVENT(#1)

; -----------------------------------------------------------------------------
; RDMSR (0F 32) & WRMSR (0F 30) — Direct architectural P6 MSR dispatch (IA-32 Vol. 4)
; -----------------------------------------------------------------------------
.const MSR_APIC_RSVD_LO  = 0x000006FF
.const MSR_APIC_RSVD_HI  = 0xFFFFFFF0
.const MSR_MTRR_DEF_LO   = 0xFFFFF3F8
.const MSR_MTRR_BASE_LO  = 0x00000FF8
.const MSR_MTRR_MASK_LO  = 0x000007FF
.const MSR_FIX_RSVD      = 0xF8F8F8F8

ms_rdmsr:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := SUB.DSZ32(ECX, #2)
    U_JCC_N.B(TMP0, ms_rdmsr_zero)
    TMP0 := SUB.DSZ32(ECX, #0x10)
    U_JCC_N.Z(TMP0, ms_rdmsr_tsc)
    TMP0 := SUB.DSZ32(ECX, #0x1B)
    U_JCC_N.Z(TMP0, ms_rdmsr_apic)
    TMP0 := SUB.DSZ32(ECX, #0x2A)
    U_JCC_N.Z(TMP0, ms_rdmsr_ebl)
    TMP0 := SUB.DSZ32(ECX, #0x8B)
    U_JCC_N.Z(TMP0, ms_rdmsr_bios_sign)
    TMP0 := SUB.DSZ32(ECX, #0xC1)
    U_JCC_N.Z(TMP0, ms_rdmsr_pmc0)
    TMP0 := SUB.DSZ32(ECX, #0xC2)
    U_JCC_N.Z(TMP0, ms_rdmsr_pmc1)
    TMP0 := SUB.DSZ32(ECX, #0xFE)
    U_JCC_N.Z(TMP0, ms_rdmsr_mtrrcap)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_179))
    U_JCC_N.Z(TMP0, ms_rdmsr_mcg_cap)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_17A))
    U_JCC_N.Z(TMP0, ms_rdmsr_mcg_stat)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_17B))
    U_JCC_N.Z(TMP0, ms_rdmsr_zero)
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_400))
    TMP2 := SUB.DSZ32(TMP1, #20)
    U_JCC_N.B(TMP2, ms_rdmsr_zero)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_186))
    U_JCC_N.Z(TMP0, ms_rdmsr_perf0)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_187))
    U_JCC_N.Z(TMP0, ms_rdmsr_perf1)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_1D9))
    U_JCC_N.Z(TMP0, ms_rdmsr_dbgctl)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_2FF))
    U_JCC_N.Z(TMP0, ms_rdmsr_mtrr_def)
    ; MTRR_PHYS 200h..20Fh -> CREG (000h..01Fh)
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_200))
    TMP2 := SUB.DSZ32(TMP1, #16)
    U_JCC_N.B(TMP2, ms_rdmsr_mtrr_phys)
    ; MTRR_FIX64K 250h -> CREG 0A0/0A1
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_250))
    U_JCC_N.Z(TMP0, ms_rdmsr_fix64k)
    ; MTRR_FIX16K 258h..259h -> CREG 0B0..0B3
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_258))
    TMP2 := SUB.DSZ32(TMP1, #2)
    U_JCC_N.B(TMP2, ms_rdmsr_fix16k)
    ; MTRR_FIX4K 268h..26Fh -> CREG 0D0..0DF
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_268))
    TMP2 := SUB.DSZ32(TMP1, #8)
    U_JCC_N.B(TMP2, ms_rdmsr_fix4k)
    .goto ms_sys_gp0

.const MSR_NUM_179 = 0x179
.const MSR_NUM_17A = 0x17A
.const MSR_NUM_17B = 0x17B
.const MSR_NUM_186 = 0x186
.const MSR_NUM_187 = 0x187
.const MSR_NUM_1D9 = 0x1D9
.const MSR_NUM_200 = 0x200
.const MSR_NUM_250 = 0x250
.const MSR_NUM_258 = 0x258
.const MSR_NUM_268 = 0x268
.const MSR_NUM_2FF = 0x2FF
.const MSR_NUM_400 = 0x400

ms_rdmsr_zero:
    EAX := MOVE.DSZ32(#0)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_tsc:
    EAX := MOVEFROMCREG(CR_TSC_LO)
    [EOM] EDX := MOVEFROMCREG(CR_TSC_HI)
ms_rdmsr_apic:
    EAX := MOVEFROMCREG(CR_APIC_BASE_LO)
    [EOM] EDX := MOVEFROMCREG(CR_APIC_BASE_HI)
ms_rdmsr_ebl:
    EAX := MOVEFROMCREG(CR_EBL_POWERON)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_bios_sign:
    EAX := MOVEFROMCREG(CR_BIOS_SIGN_LO)
    [EOM] EDX := MOVEFROMCREG(CR_BIOS_SIGN_HI)
ms_rdmsr_pmc0:
    EAX := MOVEFROMCREG(CR_PMC0_LO)
    [EOM] EDX := MOVEFROMCREG(CR_PMC0_HI)
ms_rdmsr_pmc1:
    EAX := MOVEFROMCREG(CR_PMC1_LO)
    [EOM] EDX := MOVEFROMCREG(CR_PMC1_HI)
ms_rdmsr_mtrrcap:
    EAX := MOVEFROMCREG(CR_MTRRCAP)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_mcg_cap:
    EAX := MOVEFROMCREG(CR_MCG_CAP)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_mcg_stat:
    EAX := MOVEFROMCREG(CR_MCG_STATUS)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_perf0:
    EAX := MOVEFROMCREG(CR_PERFEVTSEL0)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_perf1:
    EAX := MOVEFROMCREG(CR_PERFEVTSEL1)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_dbgctl:
    EAX := MOVEFROMCREG(CR_DEBUGCTL)
    [EOM] EDX := MOVE.DSZ32(#0)
ms_rdmsr_mtrr_def:
    EAX := MOVEFROMCREG(CR_MTRR_DEFTYPE_LO)
    [EOM] EDX := MOVEFROMCREG(CR_MTRR_DEFTYPE_HI)
ms_rdmsr_mtrr_phys:
    TMP3 := SHL.DSZ32(TMP1, #1)
    TMP4 := ADD.DSZ32(TMP3, #1)
    EAX := MOVEFROMCREG(TMP3, ZERO_OFFSET)
    [EOM] EDX := MOVEFROMCREG(TMP4, ZERO_OFFSET)
ms_rdmsr_fix64k:
    EAX := MOVEFROMCREG(CR_MTRR_FIX64K_LO)
    [EOM] EDX := MOVEFROMCREG(CR_MTRR_FIX64K_HI)
ms_rdmsr_fix16k:
    TMP3 := SHL.DSZ32(TMP1, #1)
    TMP3 := ADD.DSZ32(TMP3, #0xB0)
    TMP4 := ADD.DSZ32(TMP3, #1)
    EAX := MOVEFROMCREG(TMP3, ZERO_OFFSET)
    [EOM] EDX := MOVEFROMCREG(TMP4, ZERO_OFFSET)
ms_rdmsr_fix4k:
    TMP3 := SHL.DSZ32(TMP1, #1)
    TMP3 := ADD.DSZ32(TMP3, #0xD0)
    TMP4 := ADD.DSZ32(TMP3, #1)
    EAX := MOVEFROMCREG(TMP3, ZERO_OFFSET)
    [EOM] EDX := MOVEFROMCREG(TMP4, ZERO_OFFSET)

ms_wrmsr:
    [BOM] TMPA := WUINSERT.FLAGS(#13)
    TMPB := PSELECT_CPL0(ZERO_VAL, #193)
    SIGEVENT(TMPA, TMPB)
    TMP0 := SUB.DSZ32(ECX, #2)
    U_JCC_N.B(TMP0, ms_wrmsr_nop)
    TMP0 := SUB.DSZ32(ECX, #0x10)
    U_JCC_N.Z(TMP0, ms_wrmsr_tsc)
    TMP0 := SUB.DSZ32(ECX, #0x1B)
    U_JCC_N.Z(TMP0, ms_wrmsr_apic)
    TMP0 := SUB.DSZ32(ECX, #0x79)
    U_JCC_N.Z(TMP0, ms_wrmsr_nop)
    TMP0 := SUB.DSZ32(ECX, #0x8B)
    U_JCC_N.Z(TMP0, ms_wrmsr_bios_sign)
    TMP0 := SUB.DSZ32(ECX, #0xC1)
    U_JCC_N.Z(TMP0, ms_wrmsr_pmc0)
    TMP0 := SUB.DSZ32(ECX, #0xC2)
    U_JCC_N.Z(TMP0, ms_wrmsr_pmc1)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_17A))
    U_JCC_N.Z(TMP0, ms_wrmsr_mcg_stat)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_17B))
    U_JCC_N.Z(TMP0, ms_wrmsr_nop)
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_400))
    TMP2 := SUB.DSZ32(TMP1, #20)
    U_JCC_N.B(TMP2, ms_wrmsr_nop)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_186))
    U_JCC_N.Z(TMP0, ms_wrmsr_perf0)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_187))
    U_JCC_N.Z(TMP0, ms_wrmsr_perf1)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_1D9))
    U_JCC_N.Z(TMP0, ms_wrmsr_dbgctl)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_2FF))
    U_JCC_N.Z(TMP0, ms_wrmsr_mtrr_def)
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_200))
    TMP2 := SUB.DSZ32(TMP1, #16)
    U_JCC_N.B(TMP2, ms_wrmsr_mtrr_phys)
    TMP0 := SUB.DSZ32(ECX, CROM(MSR_NUM_250))
    U_JCC_N.Z(TMP0, ms_wrmsr_fix64k)
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_258))
    TMP2 := SUB.DSZ32(TMP1, #2)
    U_JCC_N.B(TMP2, ms_wrmsr_fix16k)
    TMP1 := SUB.DSZ32(ECX, CROM(MSR_NUM_268))
    TMP2 := SUB.DSZ32(TMP1, #8)
    U_JCC_N.B(TMP2, ms_wrmsr_fix4k)
    .goto ms_sys_gp0

ms_wrmsr_nop:
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_tsc:
    MOVETOCREG(CR_TSC_LO, EAX)
    MOVETOCREG(CR_TSC_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_apic:
    TMP3 := AND.DSZ32(EAX, CROM(MSR_APIC_RSVD_LO))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := AND.DSZ32(EDX, CROM(MSR_APIC_RSVD_HI))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    MOVETOCREG(CR_APIC_BASE_LO, EAX)
    MOVETOCREG(CR_APIC_BASE_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_bios_sign:
    MOVETOCREG(CR_BIOS_SIGN_LO, EAX)
    MOVETOCREG(CR_BIOS_SIGN_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_pmc0:
    MOVETOCREG(CR_PMC0_LO, EAX)
    MOVETOCREG(CR_PMC0_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_pmc1:
    MOVETOCREG(CR_PMC1_LO, EAX)
    MOVETOCREG(CR_PMC1_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_mcg_stat:
    MOVETOCREG(CR_MCG_STATUS, EAX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_perf0:
    MOVETOCREG(CR_PERFEVTSEL0, EAX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_perf1:
    MOVETOCREG(CR_PERFEVTSEL1, EAX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_dbgctl:
    MOVETOCREG(CR_DEBUGCTL, EAX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_mtrr_def:
    TMP3 := AND.DSZ32(EAX, CROM(MSR_MTRR_DEF_LO))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := OR.DSZ32(EDX, EDX)
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    MOVETOCREG(CR_MTRR_DEFTYPE_LO, EAX)
    MOVETOCREG(CR_MTRR_DEFTYPE_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_mtrr_phys:
    TMP3 := AND.DSZ32(EDX, CROM(MSR_APIC_RSVD_HI))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := BTEST.DSZ32(TMP1, #0)
    U_JCC_N.C(TMP3, ms_wrmsr_mtrr_phys_mask)
    TMP3 := AND.DSZ32(EAX, CROM(MSR_MTRR_BASE_LO))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    .goto ms_wrmsr_mtrr_phys_wr
ms_wrmsr_mtrr_phys_mask:
    TMP3 := AND.DSZ32(EAX, CROM(MSR_MTRR_MASK_LO))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
ms_wrmsr_mtrr_phys_wr:
    TMP3 := SHL.DSZ32(TMP1, #1)
    TMP4 := ADD.DSZ32(TMP3, #1)
    MOVETOCREG(TMP3, EAX, ZERO_OFFSET)
    MOVETOCREG(TMP4, EDX, ZERO_OFFSET)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_fix64k:
    TMP3 := AND.DSZ32(EAX, CROM(MSR_FIX_RSVD))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := AND.DSZ32(EDX, CROM(MSR_FIX_RSVD))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    MOVETOCREG(CR_MTRR_FIX64K_LO, EAX)
    MOVETOCREG(CR_MTRR_FIX64K_HI, EDX)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_fix16k:
    TMP3 := AND.DSZ32(EAX, CROM(MSR_FIX_RSVD))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := AND.DSZ32(EDX, CROM(MSR_FIX_RSVD))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := SHL.DSZ32(TMP1, #1)
    TMP3 := ADD.DSZ32(TMP3, #0xB0)
    TMP4 := ADD.DSZ32(TMP3, #1)
    MOVETOCREG(TMP3, EAX, ZERO_OFFSET)
    MOVETOCREG(TMP4, EDX, ZERO_OFFSET)
    [EOM] FE_SYNC(ZERO, ZERO)
ms_wrmsr_fix4k:
    TMP3 := AND.DSZ32(EAX, CROM(MSR_FIX_RSVD))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := AND.DSZ32(EDX, CROM(MSR_FIX_RSVD))
    U_JCC_N.NZ(TMP3, ms_sys_gp0)
    TMP3 := SHL.DSZ32(TMP1, #1)
    TMP3 := ADD.DSZ32(TMP3, #0xD0)
    TMP4 := ADD.DSZ32(TMP3, #1)
    MOVETOCREG(TMP3, EAX, ZERO_OFFSET)
    MOVETOCREG(TMP4, EDX, ZERO_OFFSET)
    [EOM] FE_SYNC(ZERO, ZERO)
