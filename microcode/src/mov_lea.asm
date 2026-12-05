; z86 Unified Clean-Room Microcode — Data Movement, LEA, Exchange, Conditional Move/Set & Sign/Zero Extension

@inst nop op=90 rep=any [SIMPLE]
    .expand NOP

@inst mov32_opreg_imm op=B8/F8 osz=32 imm=W [SIMPLE]
@inst mov8_opreg_imm op=B0/F8 imm=8 [SIMPLE]
@inst mov16_opreg_imm op=B8/F8 osz=16 imm=W [SIMPLE]
    .expand MOV_OPCODE_IMMEDIATE

@inst mov32_rm_reg op=89 modrm=reg osz=32 [SIMPLE]
@inst mov8_rm_reg op=88 modrm=reg [SIMPLE]
@inst mov16_rm_reg op=89 modrm=reg osz=16 [SIMPLE]
    .expand MOV_SSS_DDD

@inst mov32_reg_rm op=8B modrm=reg osz=32 [SIMPLE]
@inst mov8_reg_rm op=8A modrm=reg [SIMPLE]
@inst mov16_reg_rm op=8B modrm=reg osz=16 [SIMPLE]
    .expand MOV_DDD_SSS

@inst mov32_rm_imm op=C7/0 modrm=reg osz=32 imm=W [SIMPLE]
@inst mov8_rm_imm op=C6/0 modrm=reg imm=8 [SIMPLE]
@inst mov16_rm_imm op=C7/0 modrm=reg osz=16 imm=W [SIMPLE]
    .expand MOV_SSS_IMMEDIATE

@inst mov32_mem_reg op=89 modrm=mem osz=32 [XLAT4]
@inst mov8_mem_reg op=88 modrm=mem [XLAT4]
@inst mov16_mem_reg op=89 modrm=mem osz=16 [XLAT4]
    .expand MOV_MEMORY_DDD

@inst mov32_reg_mem op=8B modrm=mem osz=32 [SIMPLE]
@inst mov8_reg_mem op=8A modrm=mem [SIMPLE]
@inst mov16_reg_mem op=8B modrm=mem osz=16 [SIMPLE]
    .expand MOV_DDD_MEMORY

@inst mov32_mem_imm op=C7/0 modrm=mem osz=32 imm=W [XLAT4]
@inst mov8_mem_imm op=C6/0 modrm=mem imm=8 [XLAT4]
@inst mov16_mem_imm op=C7/0 modrm=mem osz=16 imm=W [XLAT4]
    .expand MOV_MEMORY_IMMEDIATE

@inst lea16 op=8D modrm=mem osz=16 [SIMPLE]
@inst lea32 op=8D modrm=mem osz=32 [SIMPLE]
    @REG_ddd := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst mov8_acc_moffs op=A0 imm=A [SIMPLE]
@inst mov16_acc_moffs op=A1 osz=16 imm=A [SIMPLE]
@inst mov32_acc_moffs op=A1 osz=32 imm=A [SIMPLE]
    EAX_OPSZ := LOAD.OPSZ(ZERO_VAL, M_IMM, SEG_FLAT, OA_DSZ_ASZ, SEG_OVR)

@inst mov8_moffs_acc op=A2 imm=A [XLAT4]
@inst mov16_moffs_acc op=A3 osz=16 imm=A [XLAT4]
@inst mov32_moffs_acc op=A3 osz=32 imm=A [XLAT4]
    STRD.DSZ32(ZERO_VAL, EAX_OPSZ)
    STA.OPSZ(ZERO_VAL, M_IMM, SEG_FLAT, OA_DSZ_ASZ, SEG_OVR)

@inst xchg8_reg op=86 modrm=reg [XLAT4]
@inst xchg16_reg op=87 modrm=reg osz=16 [XLAT4]
@inst xchg32_reg op=87 modrm=reg osz=32 [XLAT4]
    .expand EXCHANGE_REG

@inst cmovo16_reg op=0F40 modrm=reg osz=16 [XLAT4]
@inst cmovo32_reg op=0F40 modrm=reg osz=32 [XLAT4]
@inst cmovno16_reg op=0F41 modrm=reg osz=16 [XLAT4]
@inst cmovno32_reg op=0F41 modrm=reg osz=32 [XLAT4]
@inst cmovb16_reg op=0F42 modrm=reg osz=16 [XLAT4]
@inst cmovb32_reg op=0F42 modrm=reg osz=32 [XLAT4]
@inst cmovnb16_reg op=0F43 modrm=reg osz=16 [XLAT4]
@inst cmovnb32_reg op=0F43 modrm=reg osz=32 [XLAT4]
@inst cmovz16_reg op=0F44 modrm=reg osz=16 [XLAT4]
@inst cmovz32_reg op=0F44 modrm=reg osz=32 [XLAT4]
@inst cmovnz16_reg op=0F45 modrm=reg osz=16 [XLAT4]
@inst cmovnz32_reg op=0F45 modrm=reg osz=32 [XLAT4]
@inst cmovbe16_reg op=0F46 modrm=reg osz=16 [XLAT4]
@inst cmovbe32_reg op=0F46 modrm=reg osz=32 [XLAT4]
@inst cmovnbe16_reg op=0F47 modrm=reg osz=16 [XLAT4]
@inst cmovnbe32_reg op=0F47 modrm=reg osz=32 [XLAT4]
@inst cmovs16_reg op=0F48 modrm=reg osz=16 [XLAT4]
@inst cmovs32_reg op=0F48 modrm=reg osz=32 [XLAT4]
@inst cmovns16_reg op=0F49 modrm=reg osz=16 [XLAT4]
@inst cmovns32_reg op=0F49 modrm=reg osz=32 [XLAT4]
@inst cmovp16_reg op=0F4A modrm=reg osz=16 [XLAT4]
@inst cmovp32_reg op=0F4A modrm=reg osz=32 [XLAT4]
@inst cmovnp16_reg op=0F4B modrm=reg osz=16 [XLAT4]
@inst cmovnp32_reg op=0F4B modrm=reg osz=32 [XLAT4]
@inst cmovl16_reg op=0F4C modrm=reg osz=16 [XLAT4]
@inst cmovl32_reg op=0F4C modrm=reg osz=32 [XLAT4]
@inst cmovnl16_reg op=0F4D modrm=reg osz=16 [XLAT4]
@inst cmovnl32_reg op=0F4D modrm=reg osz=32 [XLAT4]
@inst cmovle16_reg op=0F4E modrm=reg osz=16 [XLAT4]
@inst cmovle32_reg op=0F4E modrm=reg osz=32 [XLAT4]
@inst cmovnle16_reg op=0F4F modrm=reg osz=16 [XLAT4]
@inst cmovnle32_reg op=0F4F modrm=reg osz=32 [XLAT4]
    .expand CMOV_REGISTER COND=CC

@inst cmovo16_mem op=0F40 modrm=mem osz=16 [XLAT4]
@inst cmovo32_mem op=0F40 modrm=mem osz=32 [XLAT4]
@inst cmovno16_mem op=0F41 modrm=mem osz=16 [XLAT4]
@inst cmovno32_mem op=0F41 modrm=mem osz=32 [XLAT4]
@inst cmovb16_mem op=0F42 modrm=mem osz=16 [XLAT4]
@inst cmovb32_mem op=0F42 modrm=mem osz=32 [XLAT4]
@inst cmovnb16_mem op=0F43 modrm=mem osz=16 [XLAT4]
@inst cmovnb32_mem op=0F43 modrm=mem osz=32 [XLAT4]
@inst cmovz16_mem op=0F44 modrm=mem osz=16 [XLAT4]
@inst cmovz32_mem op=0F44 modrm=mem osz=32 [XLAT4]
@inst cmovnz16_mem op=0F45 modrm=mem osz=16 [XLAT4]
@inst cmovnz32_mem op=0F45 modrm=mem osz=32 [XLAT4]
@inst cmovbe16_mem op=0F46 modrm=mem osz=16 [XLAT4]
@inst cmovbe32_mem op=0F46 modrm=mem osz=32 [XLAT4]
@inst cmovnbe16_mem op=0F47 modrm=mem osz=16 [XLAT4]
@inst cmovnbe32_mem op=0F47 modrm=mem osz=32 [XLAT4]
@inst cmovs16_mem op=0F48 modrm=mem osz=16 [XLAT4]
@inst cmovs32_mem op=0F48 modrm=mem osz=32 [XLAT4]
@inst cmovns16_mem op=0F49 modrm=mem osz=16 [XLAT4]
@inst cmovns32_mem op=0F49 modrm=mem osz=32 [XLAT4]
@inst cmovp16_mem op=0F4A modrm=mem osz=16 [XLAT4]
@inst cmovp32_mem op=0F4A modrm=mem osz=32 [XLAT4]
@inst cmovnp16_mem op=0F4B modrm=mem osz=16 [XLAT4]
@inst cmovnp32_mem op=0F4B modrm=mem osz=32 [XLAT4]
@inst cmovl16_mem op=0F4C modrm=mem osz=16 [XLAT4]
@inst cmovl32_mem op=0F4C modrm=mem osz=32 [XLAT4]
@inst cmovnl16_mem op=0F4D modrm=mem osz=16 [XLAT4]
@inst cmovnl32_mem op=0F4D modrm=mem osz=32 [XLAT4]
@inst cmovle16_mem op=0F4E modrm=mem osz=16 [XLAT4]
@inst cmovle32_mem op=0F4E modrm=mem osz=32 [XLAT4]
@inst cmovnle16_mem op=0F4F modrm=mem osz=16 [XLAT4]
@inst cmovnle32_mem op=0F4F modrm=mem osz=32 [XLAT4]
    .expand CMOV_MEMORY COND=CC

@inst xchg16_acc_91 op=91 osz=16 [XLAT4]
@inst xchg16_acc_92 op=92/FE osz=16 [XLAT4]
@inst xchg16_acc_94 op=94/FC osz=16 [XLAT4]
@inst xchg32_acc_91 op=91 osz=32 [XLAT4]
@inst xchg32_acc_92 op=92/FE osz=32 [XLAT4]
@inst xchg32_acc_94 op=94/FC osz=32 [XLAT4]
    .expand EXCHANGE_ACCUMULATOR

@inst xlat op=D7 [XLAT4]
    TMP0 := MOVE.DSZ32(ZERO_VAL, AL)
    AL := LOAD.DSZ8(TMP0, EBX_ASZ, ZERO_OFFSET, OA_ASZ, SEG_OVR)

@inst cwd32 op=99 osz=32 [SIMPLE]
@inst cwd16 op=99 osz=16 [SIMPLE]
    EDX_OPSZ := SAR.DSZ?(EAX_OPSZ, #31, OA_DSZ)

@inst cwde op=98 osz=32 [SIMPLE]
    .expand SIGN_ACCUM DWORD=1

@inst movsx16_to16_mem op=0FBF modrm=mem osz=16 [SIMPLE]
@inst movsx16_to32_mem op=0FBF modrm=mem osz=32 [SIMPLE]
    .expand MOVSX_MEMORY_WORD

@inst movsx16_to32_reg op=0FBF modrm=reg osz=32 [SIMPLE]
@inst movsx16_to16_reg op=0FBF modrm=reg osz=16 [SIMPLE]
    @REG_ddd := MOVSX.DSZ16(ZERO_VAL, @REG_sss)

@inst movsx8_to16_mem op=0FBE modrm=mem osz=16 [SIMPLE]
@inst movsx8_to32_mem op=0FBE modrm=mem osz=32 [SIMPLE]
    @REG_ddd := LOADSX8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst movsx8_to32_reg op=0FBE modrm=reg osz=32 [SIMPLE]
@inst movsx8_to16_reg op=0FBE modrm=reg osz=16 [SIMPLE]
    @REG_ddd := MOVSX.DSZ8(ZERO_VAL, @REG_sss)

@inst movzx16_to16_mem op=0FB7 modrm=mem osz=16 [SIMPLE]
@inst movzx16_to32_mem op=0FB7 modrm=mem osz=32 [SIMPLE]
    .expand MOVZX_MEMORY_WORD

@inst movzx16_to32_reg op=0FB7 modrm=reg osz=32 [SIMPLE]
@inst movzx16_to16_reg op=0FB7 modrm=reg osz=16 [SIMPLE]
    @REG_ddd := MOVE.DSZ16(ZERO_VAL, @REG_sss)

@inst movzx8_to16_mem op=0FB6 modrm=mem osz=16 [SIMPLE]
@inst movzx8_to32_mem op=0FB6 modrm=mem osz=32 [SIMPLE]
    .expand MOVZX_MEMORY_BYTE

@inst movzx8_to32_reg op=0FB6 modrm=reg osz=32 [SIMPLE]
@inst movzx8_to16_reg op=0FB6 modrm=reg osz=16 [SIMPLE]
    @REG_ddd := MOVE.DSZ8(ZERO_VAL, @REG_sss)

@inst seto_mem op=0F90 modrm=mem [XLAT4]
@inst setno_mem op=0F91 modrm=mem [XLAT4]
@inst setb_mem op=0F92 modrm=mem [XLAT4]
@inst setnb_mem op=0F93 modrm=mem [XLAT4]
@inst setz_mem op=0F94 modrm=mem [XLAT4]
@inst setnz_mem op=0F95 modrm=mem [XLAT4]
@inst setbe_mem op=0F96 modrm=mem [XLAT4]
@inst setnbe_mem op=0F97 modrm=mem [XLAT4]
@inst sets_mem op=0F98 modrm=mem [XLAT4]
@inst setns_mem op=0F99 modrm=mem [XLAT4]
@inst setp_mem op=0F9A modrm=mem [XLAT4]
@inst setnp_mem op=0F9B modrm=mem [XLAT4]
@inst setl_mem op=0F9C modrm=mem [XLAT4]
@inst setnl_mem op=0F9D modrm=mem [XLAT4]
@inst setle_mem op=0F9E modrm=mem [XLAT4]
@inst setnle_mem op=0F9F modrm=mem [XLAT4]
    TMP0 := SETCC.CC(ArithFLAGS, #1, OA_OP)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst cbw op=98 osz=16 [SIMPLE]
    .expand SIGN_ACCUM DWORD=0

@inst seto_reg op=0F90 modrm=reg [SIMPLE]
@inst setno_reg op=0F91 modrm=reg [SIMPLE]
@inst setb_reg op=0F92 modrm=reg [SIMPLE]
@inst setnb_reg op=0F93 modrm=reg [SIMPLE]
@inst setz_reg op=0F94 modrm=reg [SIMPLE]
@inst setnz_reg op=0F95 modrm=reg [SIMPLE]
@inst setbe_reg op=0F96 modrm=reg [SIMPLE]
@inst setnbe_reg op=0F97 modrm=reg [SIMPLE]
@inst sets_reg op=0F98 modrm=reg [SIMPLE]
@inst setns_reg op=0F99 modrm=reg [SIMPLE]
@inst setp_reg op=0F9A modrm=reg [SIMPLE]
@inst setnp_reg op=0F9B modrm=reg [SIMPLE]
@inst setl_reg op=0F9C modrm=reg [SIMPLE]
@inst setnl_reg op=0F9D modrm=reg [SIMPLE]
@inst setle_reg op=0F9E modrm=reg [SIMPLE]
@inst setnle_reg op=0F9F modrm=reg [SIMPLE]
    @REG_sss := SETCC.CC(ArithFLAGS, #1, OA_OP)

@inst bswap32 op=0FC8/F8 osz=32 [SIMPLE]
    .expand BSWAP_REGISTER
