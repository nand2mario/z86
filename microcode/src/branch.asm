; z86 Unified Clean-Room Microcode — Control Transfer, Branches, Loops, Near CALL/RET & BOUND

@inst bound16 op=62 modrm=mem osz=16 rep=any [ENTRY, MICROCODE] -> ms_bound
@inst bound32 op=62 modrm=mem osz=32 rep=any [ENTRY, MICROCODE] -> ms_bound

@inst jo_short32 op=70 osz=32 imm=s8 [SIMPLE]
@inst jo_near32 op=0F80 osz=32 imm=W [SIMPLE]
@inst jno_short32 op=71 osz=32 imm=s8 [SIMPLE]
@inst jno_near32 op=0F81 osz=32 imm=W [SIMPLE]
@inst jb_short32 op=72 osz=32 imm=s8 [SIMPLE]
@inst jb_near32 op=0F82 osz=32 imm=W [SIMPLE]
@inst jnb_short32 op=73 osz=32 imm=s8 [SIMPLE]
@inst jnb_near32 op=0F83 osz=32 imm=W [SIMPLE]
@inst jz_short32 op=74 osz=32 imm=s8 [SIMPLE]
@inst jz_near32 op=0F84 osz=32 imm=W [SIMPLE]
@inst jnz_short32 op=75 osz=32 imm=s8 [SIMPLE]
@inst jnz_near32 op=0F85 osz=32 imm=W [SIMPLE]
@inst jbe_short32 op=76 osz=32 imm=s8 [SIMPLE]
@inst jbe_near32 op=0F86 osz=32 imm=W [SIMPLE]
@inst jnbe_short32 op=77 osz=32 imm=s8 [SIMPLE]
@inst jnbe_near32 op=0F87 osz=32 imm=W [SIMPLE]
@inst js_short32 op=78 osz=32 imm=s8 [SIMPLE]
@inst js_near32 op=0F88 osz=32 imm=W [SIMPLE]
@inst jns_short32 op=79 osz=32 imm=s8 [SIMPLE]
@inst jns_near32 op=0F89 osz=32 imm=W [SIMPLE]
@inst jp_short32 op=7A osz=32 imm=s8 [SIMPLE]
@inst jp_near32 op=0F8A osz=32 imm=W [SIMPLE]
@inst jnp_short32 op=7B osz=32 imm=s8 [SIMPLE]
@inst jnp_near32 op=0F8B osz=32 imm=W [SIMPLE]
@inst jl_short32 op=7C osz=32 imm=s8 [SIMPLE]
@inst jl_near32 op=0F8C osz=32 imm=W [SIMPLE]
@inst jnl_short32 op=7D osz=32 imm=s8 [SIMPLE]
@inst jnl_near32 op=0F8D osz=32 imm=W [SIMPLE]
@inst jle_short32 op=7E osz=32 imm=s8 [SIMPLE]
@inst jle_near32 op=0F8E osz=32 imm=W [SIMPLE]
@inst jnle_short32 op=7F osz=32 imm=s8 [SIMPLE]
@inst jnle_near32 op=0F8F osz=32 imm=W [SIMPLE]
@inst jo_short16 op=70 osz=16 imm=s8 [SIMPLE]
@inst jo_near16 op=0F80 osz=16 imm=W [SIMPLE]
@inst jno_short16 op=71 osz=16 imm=s8 [SIMPLE]
@inst jno_near16 op=0F81 osz=16 imm=W [SIMPLE]
@inst jb_short16 op=72 osz=16 imm=s8 [SIMPLE]
@inst jb_near16 op=0F82 osz=16 imm=W [SIMPLE]
@inst jnb_short16 op=73 osz=16 imm=s8 [SIMPLE]
@inst jnb_near16 op=0F83 osz=16 imm=W [SIMPLE]
@inst jz_short16 op=74 osz=16 imm=s8 [SIMPLE]
@inst jz_near16 op=0F84 osz=16 imm=W [SIMPLE]
@inst jnz_short16 op=75 osz=16 imm=s8 [SIMPLE]
@inst jnz_near16 op=0F85 osz=16 imm=W [SIMPLE]
@inst jbe_short16 op=76 osz=16 imm=s8 [SIMPLE]
@inst jbe_near16 op=0F86 osz=16 imm=W [SIMPLE]
@inst jnbe_short16 op=77 osz=16 imm=s8 [SIMPLE]
@inst jnbe_near16 op=0F87 osz=16 imm=W [SIMPLE]
@inst js_short16 op=78 osz=16 imm=s8 [SIMPLE]
@inst js_near16 op=0F88 osz=16 imm=W [SIMPLE]
@inst jns_short16 op=79 osz=16 imm=s8 [SIMPLE]
@inst jns_near16 op=0F89 osz=16 imm=W [SIMPLE]
@inst jp_short16 op=7A osz=16 imm=s8 [SIMPLE]
@inst jp_near16 op=0F8A osz=16 imm=W [SIMPLE]
@inst jnp_short16 op=7B osz=16 imm=s8 [SIMPLE]
@inst jnp_near16 op=0F8B osz=16 imm=W [SIMPLE]
@inst jl_short16 op=7C osz=16 imm=s8 [SIMPLE]
@inst jl_near16 op=0F8C osz=16 imm=W [SIMPLE]
@inst jnl_short16 op=7D osz=16 imm=s8 [SIMPLE]
@inst jnl_near16 op=0F8D osz=16 imm=W [SIMPLE]
@inst jle_short16 op=7E osz=16 imm=s8 [SIMPLE]
@inst jle_near16 op=0F8E osz=16 imm=W [SIMPLE]
@inst jnle_short16 op=7F osz=16 imm=s8 [SIMPLE]
@inst jnle_near16 op=0F8F osz=16 imm=W [SIMPLE]
    M_JCC_REL(ArithFLAGS, M_FAR_SEL, OA_OP_DSZ)

@inst jmp_short32 op=EB osz=32 imm=s8 [SIMPLE]
@inst jmp_near32 op=E9 osz=32 imm=W [SIMPLE]
@inst jmp_short16 op=EB osz=16 imm=s8 [SIMPLE]
@inst jmp_near16 op=E9 osz=16 imm=W [SIMPLE]
    M_JMP_REL(M_FAR_SEL, M_FAR_SEL, OA_DSZ)

@inst jcxz32 op=E3 osz=32 imm=s8 [XLAT4]
@inst jcxz16 op=E3 osz=16 imm=s8 [XLAT4]
    TMP0 := SUB.DSZ32(ECX_ASZ, ZERO_VAL)
    M_JCC_REL.Z(TMP0, M_FAR_SEL, OA_DSZ)

@inst loop32 op=E2 osz=32 imm=s8 [XLAT4]
@inst loop16 op=E2 osz=16 imm=s8 [XLAT4]
    TMP0 := SUB.DSZ8(ECX_ASZ, #1, OA_DSZ)
    ECX_ASZ := MOVE.DSZ32(ZERO_VAL, TMP0)
    M_JCC_REL.NZ(TMP0, M_FAR_SEL, OA_DSZ)

@inst loope32 op=E1 osz=32 imm=s8 [XLAT4]
@inst loope16 op=E1 osz=16 imm=s8 [XLAT4]
    ECX_ASZ := SUB.DSZ8(ECX_ASZ, #1, OA_DSZ)
    TMP0 := CMOV.NZ(ArithFLAGS, ECX_ASZ)
    TMP0 := SUB.DSZ32(TMP0, ZERO_VAL)
    M_JCC_REL.NZ(TMP0, M_FAR_SEL, OA_DSZ)

@inst loopne32 op=E0 osz=32 imm=s8 [XLAT4]
@inst loopne16 op=E0 osz=16 imm=s8 [XLAT4]
    ECX_ASZ := SUB.DSZ8(ECX_ASZ, #1, OA_DSZ)
    TMP0 := CMOV.Z(ArithFLAGS, ECX_ASZ)
    TMP0 := SUB.DSZ32(TMP0, ZERO_VAL)
    M_JCC_REL.NZ(TMP0, M_FAR_SEL, OA_DSZ)

@inst jmp_reg16 op=FF/4 modrm=reg osz=16 [SIMPLE]
@inst jmp_reg32 op=FF/4 modrm=reg osz=32 [SIMPLE]
    M_JMP_INDIR(M_CS_BASE, @REG_sss)
