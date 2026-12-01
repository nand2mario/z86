; z86 Unified Clean-Room Microcode — Shifts, Rotates, Double Shifts & Bit Test/Scan Microcode

@inst rol_g0_32_cl_mem op=D3/0 modrm=mem osz=32 [XLAT4]
@inst rol_g0_8_cl_mem op=D2/0 modrm=mem [XLAT4]
@inst rol_g0_16_cl_mem op=D3/0 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ROL.DSZ?(TMP0, CL, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst rol_g0_32_cl_reg op=D3/0 modrm=reg osz=32 [SIMPLE]
@inst rol_g0_8_cl_reg op=D2/0 modrm=reg [SIMPLE]
@inst rol_g0_16_cl_reg op=D3/0 modrm=reg osz=16 [SIMPLE]
    @REG_sss := ROL.DSZ?(@REG_sss, CL, OA_DSZ, F_OC)

@inst rol_g0_32_const_mem op=D1/0 modrm=mem osz=32 [XLAT4]
@inst rol_g0_8_const_mem op=D0/0 modrm=mem [XLAT4]
@inst rol_g0_16_const_mem op=D1/0 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ROL.DSZ?(TMP0, #1, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst rol_g0_32_const_reg op=D1/0 modrm=reg osz=32 [SIMPLE]
@inst rol_g0_8_const_reg op=D0/0 modrm=reg [SIMPLE]
@inst rol_g0_16_const_reg op=D1/0 modrm=reg osz=16 [SIMPLE]
    @REG_sss := ROL.DSZ?(@REG_sss, #1, OA_DSZ, F_OC)

@inst rol_g0_32_imm_mem op=C1/0 modrm=mem osz=32 imm=8 [XLAT4]
@inst rol_g0_8_imm_mem op=C0/0 modrm=mem imm=8 [XLAT4]
@inst rol_g0_16_imm_mem op=C1/0 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ROL.DSZ?(TMP0, M_IMM, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst rol_g0_32_imm_reg op=C1/0 modrm=reg osz=32 imm=8 [SIMPLE]
@inst rol_g0_8_imm_reg op=C0/0 modrm=reg imm=8 [SIMPLE]
@inst rol_g0_16_imm_reg op=C1/0 modrm=reg osz=16 imm=8 [SIMPLE]
    @REG_sss := ROL.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_OC)

@inst ror_g1_32_cl_mem op=D3/1 modrm=mem osz=32 [XLAT4]
@inst ror_g1_8_cl_mem op=D2/1 modrm=mem [XLAT4]
@inst ror_g1_16_cl_mem op=D3/1 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ROR.DSZ?(TMP0, CL, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst ror_g1_32_cl_reg op=D3/1 modrm=reg osz=32 [SIMPLE]
@inst ror_g1_8_cl_reg op=D2/1 modrm=reg [SIMPLE]
@inst ror_g1_16_cl_reg op=D3/1 modrm=reg osz=16 [SIMPLE]
    @REG_sss := ROR.DSZ?(@REG_sss, CL, OA_DSZ, F_OC)

@inst ror_g1_32_const_mem op=D1/1 modrm=mem osz=32 [XLAT4]
@inst ror_g1_8_const_mem op=D0/1 modrm=mem [XLAT4]
@inst ror_g1_16_const_mem op=D1/1 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ROR.DSZ?(TMP0, #1, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst ror_g1_32_const_reg op=D1/1 modrm=reg osz=32 [SIMPLE]
@inst ror_g1_8_const_reg op=D0/1 modrm=reg [SIMPLE]
@inst ror_g1_16_const_reg op=D1/1 modrm=reg osz=16 [SIMPLE]
    @REG_sss := ROR.DSZ?(@REG_sss, #1, OA_DSZ, F_OC)

@inst ror_g1_32_imm_mem op=C1/1 modrm=mem osz=32 imm=8 [XLAT4]
@inst ror_g1_8_imm_mem op=C0/1 modrm=mem imm=8 [XLAT4]
@inst ror_g1_16_imm_mem op=C1/1 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ROR.DSZ?(TMP0, M_IMM, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst ror_g1_32_imm_reg op=C1/1 modrm=reg osz=32 imm=8 [SIMPLE]
@inst ror_g1_8_imm_reg op=C0/1 modrm=reg imm=8 [SIMPLE]
@inst ror_g1_16_imm_reg op=C1/1 modrm=reg osz=16 imm=8 [SIMPLE]
    @REG_sss := ROR.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_OC)

@inst sar_g7_32_cl_mem op=D3/7 modrm=mem osz=32 [XLAT4]
@inst sar_g7_8_cl_mem op=D2/7 modrm=mem [XLAT4]
@inst sar_g7_16_cl_mem op=D3/7 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SAR.DSZ?(TMP0, CL, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst sar_g7_32_cl_reg op=D3/7 modrm=reg osz=32 [SIMPLE]
@inst sar_g7_8_cl_reg op=D2/7 modrm=reg [SIMPLE]
@inst sar_g7_16_cl_reg op=D3/7 modrm=reg osz=16 [SIMPLE]
    @REG_sss := SAR.DSZ?(@REG_sss, CL, OA_DSZ, F_OSZPC)

@inst sar_g7_32_const_mem op=D1/7 modrm=mem osz=32 [XLAT4]
@inst sar_g7_8_const_mem op=D0/7 modrm=mem [XLAT4]
@inst sar_g7_16_const_mem op=D1/7 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SAR.DSZ?(TMP0, #1, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst sar_g7_32_const_reg op=D1/7 modrm=reg osz=32 [SIMPLE]
@inst sar_g7_8_const_reg op=D0/7 modrm=reg [SIMPLE]
@inst sar_g7_16_const_reg op=D1/7 modrm=reg osz=16 [SIMPLE]
    @REG_sss := SAR.DSZ?(@REG_sss, #1, OA_DSZ, F_OSZPC)

@inst sar_g7_32_imm_mem op=C1/7 modrm=mem osz=32 imm=8 [XLAT4]
@inst sar_g7_8_imm_mem op=C0/7 modrm=mem imm=8 [XLAT4]
@inst sar_g7_16_imm_mem op=C1/7 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SAR.DSZ?(TMP0, M_IMM, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst sar_g7_32_imm_reg op=C1/7 modrm=reg osz=32 imm=8 [SIMPLE]
@inst sar_g7_8_imm_reg op=C0/7 modrm=reg imm=8 [SIMPLE]
@inst sar_g7_16_imm_reg op=C1/7 modrm=reg osz=16 imm=8 [SIMPLE]
    @REG_sss := SAR.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_OSZPC)

@inst shl_g4_32_cl_mem op=D3/4 modrm=mem osz=32 [XLAT4]
@inst shl_g6_32_cl_mem op=D3/6 modrm=mem osz=32 [XLAT4]
@inst shl_g4_8_cl_mem op=D2/4 modrm=mem [XLAT4]
@inst shl_g4_16_cl_mem op=D3/4 modrm=mem osz=16 [XLAT4]
@inst shl_g6_8_cl_mem op=D2/6 modrm=mem [XLAT4]
@inst shl_g6_16_cl_mem op=D3/6 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SHL.DSZ?(TMP0, CL, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst shl_g4_32_cl_reg op=D3/4 modrm=reg osz=32 [SIMPLE]
@inst shl_g6_32_cl_reg op=D3/6 modrm=reg osz=32 [SIMPLE]
@inst shl_g4_8_cl_reg op=D2/4 modrm=reg [SIMPLE]
@inst shl_g4_16_cl_reg op=D3/4 modrm=reg osz=16 [SIMPLE]
@inst shl_g6_8_cl_reg op=D2/6 modrm=reg [SIMPLE]
@inst shl_g6_16_cl_reg op=D3/6 modrm=reg osz=16 [SIMPLE]
    @REG_sss := SHL.DSZ?(@REG_sss, CL, OA_DSZ, F_OSZPC)

@inst shl_g4_32_const_mem op=D1/4 modrm=mem osz=32 [XLAT4]
@inst shl_g6_32_const_mem op=D1/6 modrm=mem osz=32 [XLAT4]
@inst shl_g4_8_const_mem op=D0/4 modrm=mem [XLAT4]
@inst shl_g4_16_const_mem op=D1/4 modrm=mem osz=16 [XLAT4]
@inst shl_g6_8_const_mem op=D0/6 modrm=mem [XLAT4]
@inst shl_g6_16_const_mem op=D1/6 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SHL.DSZ?(TMP0, #1, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst shl_g4_32_const_reg op=D1/4 modrm=reg osz=32 [SIMPLE]
@inst shl_g6_32_const_reg op=D1/6 modrm=reg osz=32 [SIMPLE]
@inst shl_g4_8_const_reg op=D0/4 modrm=reg [SIMPLE]
@inst shl_g4_16_const_reg op=D1/4 modrm=reg osz=16 [SIMPLE]
@inst shl_g6_8_const_reg op=D0/6 modrm=reg [SIMPLE]
@inst shl_g6_16_const_reg op=D1/6 modrm=reg osz=16 [SIMPLE]
    @REG_sss := SHL.DSZ?(@REG_sss, #1, OA_DSZ, F_OSZPC)

@inst shl_g4_32_imm_mem op=C1/4 modrm=mem osz=32 imm=8 [XLAT4]
@inst shl_g6_32_imm_mem op=C1/6 modrm=mem osz=32 imm=8 [XLAT4]
@inst shl_g4_8_imm_mem op=C0/4 modrm=mem imm=8 [XLAT4]
@inst shl_g4_16_imm_mem op=C1/4 modrm=mem osz=16 imm=8 [XLAT4]
@inst shl_g6_8_imm_mem op=C0/6 modrm=mem imm=8 [XLAT4]
@inst shl_g6_16_imm_mem op=C1/6 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SHL.DSZ?(TMP0, M_IMM, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst shl_g4_32_imm_reg op=C1/4 modrm=reg osz=32 imm=8 [SIMPLE]
@inst shl_g6_32_imm_reg op=C1/6 modrm=reg osz=32 imm=8 [SIMPLE]
@inst shl_g4_8_imm_reg op=C0/4 modrm=reg imm=8 [SIMPLE]
@inst shl_g4_16_imm_reg op=C1/4 modrm=reg osz=16 imm=8 [SIMPLE]
@inst shl_g6_8_imm_reg op=C0/6 modrm=reg imm=8 [SIMPLE]
@inst shl_g6_16_imm_reg op=C1/6 modrm=reg osz=16 imm=8 [SIMPLE]
    @REG_sss := SHL.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_OSZPC)

@inst shr_g5_32_cl_mem op=D3/5 modrm=mem osz=32 [XLAT4]
@inst shr_g5_8_cl_mem op=D2/5 modrm=mem [XLAT4]
@inst shr_g5_16_cl_mem op=D3/5 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SHR.DSZ?(TMP0, CL, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst shr_g5_32_cl_reg op=D3/5 modrm=reg osz=32 [SIMPLE]
@inst shr_g5_8_cl_reg op=D2/5 modrm=reg [SIMPLE]
@inst shr_g5_16_cl_reg op=D3/5 modrm=reg osz=16 [SIMPLE]
    @REG_sss := SHR.DSZ?(@REG_sss, CL, OA_DSZ, F_OSZPC)

@inst shr_g5_32_const_mem op=D1/5 modrm=mem osz=32 [XLAT4]
@inst shr_g5_8_const_mem op=D0/5 modrm=mem [XLAT4]
@inst shr_g5_16_const_mem op=D1/5 modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SHR.DSZ?(TMP0, #1, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst shr_g5_32_const_reg op=D1/5 modrm=reg osz=32 [SIMPLE]
@inst shr_g5_8_const_reg op=D0/5 modrm=reg [SIMPLE]
@inst shr_g5_16_const_reg op=D1/5 modrm=reg osz=16 [SIMPLE]
    @REG_sss := SHR.DSZ?(@REG_sss, #1, OA_DSZ, F_OSZPC)

@inst shr_g5_32_imm_mem op=C1/5 modrm=mem osz=32 imm=8 [XLAT4]
@inst shr_g5_8_imm_mem op=C0/5 modrm=mem imm=8 [XLAT4]
@inst shr_g5_16_imm_mem op=C1/5 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SHR.DSZ?(TMP0, M_IMM, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst shr_g5_32_imm_reg op=C1/5 modrm=reg osz=32 imm=8 [SIMPLE]
@inst shr_g5_8_imm_reg op=C0/5 modrm=reg imm=8 [SIMPLE]
@inst shr_g5_16_imm_reg op=C1/5 modrm=reg osz=16 imm=8 [SIMPLE]
    @REG_sss := SHR.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_OSZPC)

@inst bt32_index_reg op=0FA3 modrm=reg osz=32 [SIMPLE]
@inst bt16_index_reg op=0FA3 modrm=reg osz=16 [SIMPLE]
    .expand BT_REGISTER_REGISTER

@inst bt32_imm_reg op=0FBA/4 modrm=reg osz=32 imm=8 [SIMPLE]
@inst bt16_imm_reg op=0FBA/4 modrm=reg osz=16 imm=8 [SIMPLE]
    .expand BT_REGISTER_IMMEDIATE

@inst bt32_imm_mem op=0FBA/4 modrm=mem osz=32 imm=8 [XLAT4]
@inst bt16_imm_mem op=0FBA/4 modrm=mem osz=16 imm=8 [XLAT4]
    .expand BT_MEMORY_IMMEDIATE

@inst btc32_index_reg op=0FBB modrm=reg osz=32 [SIMPLE]
@inst btc16_index_reg op=0FBB modrm=reg osz=16 [SIMPLE]
    .expand BTC_REGISTER_REGISTER

@inst btc32_imm_reg op=0FBA/7 modrm=reg osz=32 imm=8 [SIMPLE]
@inst btc16_imm_reg op=0FBA/7 modrm=reg osz=16 imm=8 [SIMPLE]
    .expand BTC_REGISTER_IMMEDIATE

@inst btc32_imm_mem op=0FBA/7 modrm=mem osz=32 imm=8 [XLAT4]
@inst btc16_imm_mem op=0FBA/7 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := BTC.DSZ?(TMP0, M_IMM, OA_DSZ, F_CF)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst btr32_index_reg op=0FB3 modrm=reg osz=32 [SIMPLE]
@inst btr16_index_reg op=0FB3 modrm=reg osz=16 [SIMPLE]
    .expand BTR_REGISTER_REGISTER

@inst btr32_imm_reg op=0FBA/6 modrm=reg osz=32 imm=8 [SIMPLE]
@inst btr16_imm_reg op=0FBA/6 modrm=reg osz=16 imm=8 [SIMPLE]
    .expand BTR_REGISTER_IMMEDIATE

@inst btr32_imm_mem op=0FBA/6 modrm=mem osz=32 imm=8 [XLAT4]
@inst btr16_imm_mem op=0FBA/6 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := BTR.DSZ?(TMP0, M_IMM, OA_DSZ, F_CF)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst bts32_index_reg op=0FAB modrm=reg osz=32 [SIMPLE]
@inst bts16_index_reg op=0FAB modrm=reg osz=16 [SIMPLE]
    .expand BTS_REGISTER_REGISTER

@inst bts32_imm_reg op=0FBA/5 modrm=reg osz=32 imm=8 [SIMPLE]
@inst bts16_imm_reg op=0FBA/5 modrm=reg osz=16 imm=8 [SIMPLE]
    .expand BTS_REGISTER_IMMEDIATE

@inst bts32_imm_mem op=0FBA/5 modrm=mem osz=32 imm=8 [XLAT4]
@inst bts16_imm_mem op=0FBA/5 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := BTS.DSZ?(TMP0, M_IMM, OA_DSZ, F_CF)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

@inst bsf32_reg op=0FBC modrm=reg osz=32 [XLAT4]
@inst bsf16_reg op=0FBC modrm=reg osz=16 [XLAT4]
    TMP1 := BSF(ZERO_VAL, @REG_sss, OA_DSZ, F_ZF)
    @REG_ddd := CMOV.NZ(TMP1, @REG_ddd)

@inst bsf32_mem op=0FBC modrm=mem osz=32 [XLAT4]
@inst bsf16_mem op=0FBC modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := BSF(ZERO_VAL, TMP0, OA_DSZ, F_ZF)
    @REG_ddd := CMOV.NZ(TMP1, @REG_ddd)

@inst bsr32_reg op=0FBD modrm=reg osz=32 [XLAT4]
@inst bsr16_reg op=0FBD modrm=reg osz=16 [XLAT4]
    TMP1 := BSR(ZERO_VAL, @REG_sss, OA_DSZ, F_ZF)
    @REG_ddd := CMOV.NZ(TMP1, @REG_ddd)

@inst bsr32_mem op=0FBD modrm=mem osz=32 [XLAT4]
@inst bsr16_mem op=0FBD modrm=mem osz=16 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := BSR(ZERO_VAL, TMP0, OA_DSZ, F_ZF)
    @REG_ddd := CMOV.NZ(TMP1, @REG_ddd)

@inst rcl32_cl_mem op=D3/2 modrm=mem osz=32 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
[MS] -> ms_rcl_mem

@inst rcl32_cl_reg op=D3/2 modrm=reg osz=32 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
[MS] -> ms_rcl_reg

@inst rcl32_imm_mem op=C1/2 modrm=mem osz=32 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
[MS] -> ms_rcl_mem

@inst rcl32_imm_reg op=C1/2 modrm=reg osz=32 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
[MS] -> ms_rcl_reg

@inst rcl32_one_mem op=D1/2 modrm=mem osz=32 [XLAT4]
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_rcl_mem

@inst rcl32_one_reg op=D1/2 modrm=reg osz=32 [XLAT4]
@inst rcl16_one_reg op=D1/2 modrm=reg osz=16 [XLAT4]
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    @REG_sss := SHLC.OPSZ(TMP0, #1, OA_DSZ, F_OC)

@inst rcr32_cl_mem op=D3/3 modrm=mem osz=32 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
[MS] -> ms_rcr_mem

@inst rcr32_cl_reg op=D3/3 modrm=reg osz=32 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
[MS] -> ms_rcr_reg

@inst rcr32_imm_mem op=C1/3 modrm=mem osz=32 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
[MS] -> ms_rcr_mem

@inst rcr32_imm_reg op=C1/3 modrm=reg osz=32 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
[MS] -> ms_rcr_reg

@inst rcr32_one_mem op=D1/3 modrm=mem osz=32 [XLAT4]
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_rcr_mem

@inst rcr32_one_reg op=D1/3 modrm=reg osz=32 [XLAT4]
@inst rcr16_one_reg op=D1/3 modrm=reg osz=16 [XLAT4]
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    @REG_sss := SHRC.OPSZ(TMP0, #1, OA_DSZ, F_OC)

@inst rcl8_one_reg op=D0/2 modrm=reg [XLAT4]
    .expand RCL_REGISTER_ONE OPSZ=8

@inst rcl8_one_mem op=D0/2 modrm=mem [XLAT4]
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_rcl8_mem

@inst rcl8_cl_reg op=D2/2 modrm=reg [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl8_reg

@inst rcl8_cl_mem op=D2/2 modrm=mem [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl8_mem

@inst rcl8_imm_reg op=C0/2 modrm=reg imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl8_reg

@inst rcl8_imm_mem op=C0/2 modrm=mem imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl8_mem

@inst rcl16_one_mem op=D1/2 modrm=mem osz=16 [XLAT4]
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_rcl_mem

@inst rcl16_cl_reg op=D3/2 modrm=reg osz=16 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl_reg

@inst rcl16_cl_mem op=D3/2 modrm=mem osz=16 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl_mem

@inst rcl16_imm_reg op=C1/2 modrm=reg osz=16 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl_reg

@inst rcl16_imm_mem op=C1/2 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcl_mem

@inst rcr8_one_reg op=D0/3 modrm=reg [XLAT4]
    .expand RCR_REGISTER_ONE OPSZ=8

@inst rcr8_one_mem op=D0/3 modrm=mem [XLAT4]
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_rcr8_mem

@inst rcr8_cl_reg op=D2/3 modrm=reg [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr8_reg

@inst rcr8_cl_mem op=D2/3 modrm=mem [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr8_mem

@inst rcr8_imm_reg op=C0/3 modrm=reg imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr8_reg

@inst rcr8_imm_mem op=C0/3 modrm=mem imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #9)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr8_mem

@inst rcr16_one_mem op=D1/3 modrm=mem osz=16 [XLAT4]
    TMP0 := MOVE.DSZ32(#1)
[MS] -> ms_rcr_mem

@inst rcr16_cl_reg op=D3/3 modrm=reg osz=16 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr_reg

@inst rcr16_cl_mem op=D3/3 modrm=mem osz=16 [XLAT4]
    TMP0 := AND.DSZ32(CL, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr_mem

@inst rcr16_imm_reg op=C1/3 modrm=reg osz=16 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr_reg

@inst rcr16_imm_mem op=C1/3 modrm=mem osz=16 imm=8 [XLAT4]
    TMP0 := MOVE.DSZ32(M_IMM)
    TMP0 := AND.DSZ32(TMP0, #31)
    TMP0 := DIV.DSZ8(TMP0, #17)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
[MS] -> ms_rcr_mem
