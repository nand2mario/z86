; z86 Unified Clean-Room Microcode — Integer ALU, Carry, Multiply/Divide, Decimal & LOCK Atomic Microcode

@inst adc32_mem_reg op=11 modrm=mem osz=32 [XLAT4]
@inst sbb32_mem_reg op=19 modrm=mem osz=32 [XLAT4]
@inst adc8_mem_reg op=10 modrm=mem [XLAT4]
@inst adc16_mem_reg op=11 modrm=mem osz=16 [XLAT4]
@inst sbb8_mem_reg op=18 modrm=mem [XLAT4]
@inst sbb16_mem_reg op=19 modrm=mem osz=16 [XLAT4]
    .expand CARRY_MEMORY_DDD

@inst adc_imm32_mem op=81/2 modrm=mem osz=32 imm=W [XLAT4]
@inst adc_simm32_mem op=83/2 modrm=mem osz=32 imm=s8 [XLAT4]
@inst sbb_imm32_mem op=81/3 modrm=mem osz=32 imm=W [XLAT4]
@inst sbb_simm32_mem op=83/3 modrm=mem osz=32 imm=s8 [XLAT4]
@inst adc_imm8_mem op=80/FD/2 modrm=mem imm=8 [XLAT4]
@inst adc_imm16_mem op=81/2 modrm=mem osz=16 imm=W [XLAT4]
@inst adc_simm16_mem op=83/2 modrm=mem osz=16 imm=s8 [XLAT4]
@inst sbb_imm8_mem op=80/FD/3 modrm=mem imm=8 [XLAT4]
@inst sbb_imm16_mem op=81/3 modrm=mem osz=16 imm=W [XLAT4]
@inst sbb_simm16_mem op=83/3 modrm=mem osz=16 imm=s8 [XLAT4]
    .expand CARRY_MEMORY_IMMEDIATE

@inst add32_reg_rm op=03 modrm=reg osz=32 [SIMPLE]
@inst sub32_reg_rm op=2B modrm=reg osz=32 [SIMPLE]
@inst and32_reg_rm op=23 modrm=reg osz=32 [SIMPLE]
@inst or32_reg_rm op=0B modrm=reg osz=32 [SIMPLE]
@inst xor32_reg_rm op=33 modrm=reg osz=32 [SIMPLE]
@inst add8_reg_rm op=02 modrm=reg [SIMPLE]
@inst add16_reg_rm op=03 modrm=reg osz=16 [SIMPLE]
@inst sub8_reg_rm op=2A modrm=reg [SIMPLE]
@inst sub16_reg_rm op=2B modrm=reg osz=16 [SIMPLE]
@inst and8_reg_rm op=22 modrm=reg [SIMPLE]
@inst and16_reg_rm op=23 modrm=reg osz=16 [SIMPLE]
@inst or8_reg_rm op=0A modrm=reg [SIMPLE]
@inst or16_reg_rm op=0B modrm=reg osz=16 [SIMPLE]
@inst xor8_reg_rm op=32 modrm=reg [SIMPLE]
@inst xor16_reg_rm op=33 modrm=reg osz=16 [SIMPLE]
    .expand ALU_DDD_SSS

@inst add32_rm_reg op=01 modrm=reg osz=32 [SIMPLE]
@inst sub32_rm_reg op=29 modrm=reg osz=32 [SIMPLE]
@inst and32_rm_reg op=21 modrm=reg osz=32 [SIMPLE]
@inst or32_rm_reg op=09 modrm=reg osz=32 [SIMPLE]
@inst xor32_rm_reg op=31 modrm=reg osz=32 [SIMPLE]
@inst add8_rm_reg op=00 modrm=reg [SIMPLE]
@inst add16_rm_reg op=01 modrm=reg osz=16 [SIMPLE]
@inst sub8_rm_reg op=28 modrm=reg [SIMPLE]
@inst sub16_rm_reg op=29 modrm=reg osz=16 [SIMPLE]
@inst and8_rm_reg op=20 modrm=reg [SIMPLE]
@inst and16_rm_reg op=21 modrm=reg osz=16 [SIMPLE]
@inst or8_rm_reg op=08 modrm=reg [SIMPLE]
@inst or16_rm_reg op=09 modrm=reg osz=16 [SIMPLE]
@inst xor8_rm_reg op=30 modrm=reg [SIMPLE]
@inst xor16_rm_reg op=31 modrm=reg osz=16 [SIMPLE]
    .expand ALU_SSS_DDD

@inst add32_acc_imm op=05 osz=32 imm=W [SIMPLE]
@inst sub32_acc_imm op=2D osz=32 imm=W [SIMPLE]
@inst and32_acc_imm op=25 osz=32 imm=W [SIMPLE]
@inst or32_acc_imm op=0D osz=32 imm=W [SIMPLE]
@inst xor32_acc_imm op=35 osz=32 imm=W [SIMPLE]
@inst add8_acc_imm op=04 imm=8 [SIMPLE]
@inst add16_acc_imm op=05 osz=16 imm=W [SIMPLE]
@inst sub8_acc_imm op=2C imm=8 [SIMPLE]
@inst sub16_acc_imm op=2D osz=16 imm=W [SIMPLE]
@inst and8_acc_imm op=24 imm=8 [SIMPLE]
@inst and16_acc_imm op=25 osz=16 imm=W [SIMPLE]
@inst or8_acc_imm op=0C imm=8 [SIMPLE]
@inst or16_acc_imm op=0D osz=16 imm=W [SIMPLE]
@inst xor8_acc_imm op=34 imm=8 [SIMPLE]
@inst xor16_acc_imm op=35 osz=16 imm=W [SIMPLE]
    .expand ALU_ACC_IMMEDIATE

@inst adc32_rm_reg op=11 modrm=reg osz=32 [XLAT4]
@inst sbb32_rm_reg op=19 modrm=reg osz=32 [XLAT4]
@inst adc8_rm_reg op=10 modrm=reg [XLAT4]
@inst adc16_rm_reg op=11 modrm=reg osz=16 [XLAT4]
@inst sbb8_rm_reg op=18 modrm=reg [XLAT4]
@inst sbb16_rm_reg op=19 modrm=reg osz=16 [XLAT4]
    .expand CARRY_SSS_DDD

@inst adc32_reg_rm op=13 modrm=reg osz=32 [XLAT4]
@inst sbb32_reg_rm op=1B modrm=reg osz=32 [XLAT4]
@inst adc8_reg_rm op=12 modrm=reg [XLAT4]
@inst adc16_reg_rm op=13 modrm=reg osz=16 [XLAT4]
@inst sbb8_reg_rm op=1A modrm=reg [XLAT4]
@inst sbb16_reg_rm op=1B modrm=reg osz=16 [XLAT4]
    .expand CARRY_DDD_SSS

@inst adc32_acc_imm op=15 osz=32 imm=W [XLAT4]
@inst sbb32_acc_imm op=1D osz=32 imm=W [XLAT4]
@inst adc8_acc_imm op=14 imm=8 [XLAT4]
@inst adc16_acc_imm op=15 osz=16 imm=W [XLAT4]
@inst sbb8_acc_imm op=1C imm=8 [XLAT4]
@inst sbb16_acc_imm op=1D osz=16 imm=W [XLAT4]
    .expand CARRY_ACC_IMMEDIATE

@inst add_imm32_reg op=81/0 modrm=reg osz=32 imm=W [SIMPLE]
@inst add_simm32_reg op=83/0 modrm=reg osz=32 imm=s8 [SIMPLE]
@inst sub_imm32_reg op=81/5 modrm=reg osz=32 imm=W [SIMPLE]
@inst sub_simm32_reg op=83/5 modrm=reg osz=32 imm=s8 [SIMPLE]
@inst and_imm32_reg op=81/4 modrm=reg osz=32 imm=W [SIMPLE]
@inst and_simm32_reg op=83/4 modrm=reg osz=32 imm=s8 [SIMPLE]
@inst or_imm32_reg op=81/1 modrm=reg osz=32 imm=W [SIMPLE]
@inst or_simm32_reg op=83/1 modrm=reg osz=32 imm=s8 [SIMPLE]
@inst xor_imm32_reg op=81/6 modrm=reg osz=32 imm=W [SIMPLE]
@inst xor_simm32_reg op=83/6 modrm=reg osz=32 imm=s8 [SIMPLE]
@inst add_imm8_reg op=80/FD/0 modrm=reg imm=8 [SIMPLE]
@inst add_imm16_reg op=81/0 modrm=reg osz=16 imm=W [SIMPLE]
@inst add_simm16_reg op=83/0 modrm=reg osz=16 imm=s8 [SIMPLE]
@inst sub_imm8_reg op=80/FD/5 modrm=reg imm=8 [SIMPLE]
@inst sub_imm16_reg op=81/5 modrm=reg osz=16 imm=W [SIMPLE]
@inst sub_simm16_reg op=83/5 modrm=reg osz=16 imm=s8 [SIMPLE]
@inst and_imm8_reg op=80/FD/4 modrm=reg imm=8 [SIMPLE]
@inst and_imm16_reg op=81/4 modrm=reg osz=16 imm=W [SIMPLE]
@inst and_simm16_reg op=83/4 modrm=reg osz=16 imm=s8 [SIMPLE]
@inst or_imm8_reg op=80/FD/1 modrm=reg imm=8 [SIMPLE]
@inst or_imm16_reg op=81/1 modrm=reg osz=16 imm=W [SIMPLE]
@inst or_simm16_reg op=83/1 modrm=reg osz=16 imm=s8 [SIMPLE]
@inst xor_imm8_reg op=80/FD/6 modrm=reg imm=8 [SIMPLE]
@inst xor_imm16_reg op=81/6 modrm=reg osz=16 imm=W [SIMPLE]
@inst xor_simm16_reg op=83/6 modrm=reg osz=16 imm=s8 [SIMPLE]
    .expand ALU_SSS_IMMEDIATE

@inst cmp32_acc_imm op=3D osz=32 imm=W [SIMPLE]
@inst cmp8_acc_imm op=3C imm=8 [SIMPLE]
@inst cmp16_acc_imm op=3D osz=16 imm=W [SIMPLE]
    .expand CMP_ACC_IMMEDIATE

@inst cmp_imm32_reg op=81/7 modrm=reg osz=32 imm=W [SIMPLE]
@inst cmp_simm32_reg op=83/7 modrm=reg osz=32 imm=s8 [SIMPLE]
@inst cmp_imm8_reg op=80/FD/7 modrm=reg imm=8 [SIMPLE]
@inst cmp_imm16_reg op=81/7 modrm=reg osz=16 imm=W [SIMPLE]
@inst cmp_simm16_reg op=83/7 modrm=reg osz=16 imm=s8 [SIMPLE]
    .expand CMP_SSS_IMMEDIATE

@inst cmp32_rm_reg op=39 modrm=reg osz=32 [SIMPLE]
@inst cmp8_rm_reg op=38 modrm=reg [SIMPLE]
@inst cmp16_rm_reg op=39 modrm=reg osz=16 [SIMPLE]
    .expand CMP_SSS_DDD

@inst cmp32_reg_rm op=3B modrm=reg osz=32 [SIMPLE]
@inst cmp8_reg_rm op=3A modrm=reg [SIMPLE]
@inst cmp16_reg_rm op=3B modrm=reg osz=16 [SIMPLE]
    .expand CMP_DDD_SSS

@inst test32_rm_reg op=85 modrm=reg osz=32 [SIMPLE]
@inst test8_rm_reg op=84 modrm=reg [SIMPLE]
@inst test16_rm_reg op=85 modrm=reg osz=16 [SIMPLE]
    .expand TEST_SSS_DDD

@inst test32_acc_imm op=A9 osz=32 imm=W [SIMPLE]
@inst test8_acc_imm op=A8 imm=8 [SIMPLE]
@inst test16_acc_imm op=A9 osz=16 imm=W [SIMPLE]
    .expand TEST_ACC_IMMEDIATE

@inst test_g0_imm32_reg op=F7/0 modrm=reg osz=32 imm=W [SIMPLE]
@inst test_g1_imm32_reg op=F7/1 modrm=reg osz=32 imm=W [SIMPLE]
@inst test_g0_imm8_reg op=F6/0 modrm=reg imm=8 [SIMPLE]
@inst test_g1_imm8_reg op=F6/1 modrm=reg imm=8 [SIMPLE]
@inst test_g0_imm16_reg op=F7/0 modrm=reg osz=16 imm=W [SIMPLE]
@inst test_g1_imm16_reg op=F7/1 modrm=reg osz=16 imm=W [SIMPLE]
    .expand TEST_SSS_IMMEDIATE

@inst adc_imm32_reg op=81/2 modrm=reg osz=32 imm=W [XLAT4]
@inst adc_simm32_reg op=83/2 modrm=reg osz=32 imm=s8 [XLAT4]
@inst sbb_imm32_reg op=81/3 modrm=reg osz=32 imm=W [XLAT4]
@inst sbb_simm32_reg op=83/3 modrm=reg osz=32 imm=s8 [XLAT4]
@inst adc_imm8_reg op=80/FD/2 modrm=reg imm=8 [XLAT4]
@inst adc_imm16_reg op=81/2 modrm=reg osz=16 imm=W [XLAT4]
@inst adc_simm16_reg op=83/2 modrm=reg osz=16 imm=s8 [XLAT4]
@inst sbb_imm8_reg op=80/FD/3 modrm=reg imm=8 [XLAT4]
@inst sbb_imm16_reg op=81/3 modrm=reg osz=16 imm=W [XLAT4]
@inst sbb_simm16_reg op=83/3 modrm=reg osz=16 imm=s8 [XLAT4]
    .expand CARRY_SSS_IMMEDIATE

@inst not32_rm op=F7/2 modrm=reg osz=32 [SIMPLE]
@inst not8_rm op=F6/2 modrm=reg [SIMPLE]
@inst not16_rm op=F7/2 modrm=reg osz=16 [SIMPLE]
    .expand NOT_REGISTER

@inst neg32_rm op=F7/3 modrm=reg osz=32 [SIMPLE]
@inst neg8_rm op=F6/3 modrm=reg [SIMPLE]
@inst neg16_rm op=F7/3 modrm=reg osz=16 [SIMPLE]
    .expand NEG_REGISTER

@inst add32_reg_mem op=03 modrm=mem osz=32 [XLAT4]
@inst sub32_reg_mem op=2B modrm=mem osz=32 [XLAT4]
@inst and32_reg_mem op=23 modrm=mem osz=32 [XLAT4]
@inst or32_reg_mem op=0B modrm=mem osz=32 [XLAT4]
@inst xor32_reg_mem op=33 modrm=mem osz=32 [XLAT4]
@inst add8_reg_mem op=02 modrm=mem [XLAT4]
@inst add16_reg_mem op=03 modrm=mem osz=16 [XLAT4]
@inst sub8_reg_mem op=2A modrm=mem [XLAT4]
@inst sub16_reg_mem op=2B modrm=mem osz=16 [XLAT4]
@inst and8_reg_mem op=22 modrm=mem [XLAT4]
@inst and16_reg_mem op=23 modrm=mem osz=16 [XLAT4]
@inst or8_reg_mem op=0A modrm=mem [XLAT4]
@inst or16_reg_mem op=0B modrm=mem osz=16 [XLAT4]
@inst xor8_reg_mem op=32 modrm=mem [XLAT4]
@inst xor16_reg_mem op=33 modrm=mem osz=16 [XLAT4]
    .expand ALU_DDD_MEMORY

@inst cmp32_mem_reg op=39 modrm=mem osz=32 [XLAT4]
@inst cmp8_mem_reg op=38 modrm=mem [XLAT4]
@inst cmp16_mem_reg op=39 modrm=mem osz=16 [XLAT4]
    .expand CMP_MEMORY_DDD

@inst cmp32_reg_mem op=3B modrm=mem osz=32 [XLAT4]
@inst cmp8_reg_mem op=3A modrm=mem [XLAT4]
@inst cmp16_reg_mem op=3B modrm=mem osz=16 [XLAT4]
    .expand CMP_DDD_MEMORY

@inst test32_mem_reg op=85 modrm=mem osz=32 [XLAT4]
@inst test8_mem_reg op=84 modrm=mem [XLAT4]
@inst test16_mem_reg op=85 modrm=mem osz=16 [XLAT4]
    .expand TEST_MEMORY_DDD

@inst cmp_imm32_mem op=81/7 modrm=mem osz=32 imm=W [XLAT4]
@inst cmp_simm32_mem op=83/7 modrm=mem osz=32 imm=s8 [XLAT4]
@inst cmp_imm8_mem op=80/FD/7 modrm=mem imm=8 [XLAT4]
@inst cmp_imm16_mem op=81/7 modrm=mem osz=16 imm=W [XLAT4]
@inst cmp_simm16_mem op=83/7 modrm=mem osz=16 imm=s8 [XLAT4]
    .expand CMP_MEMORY_IMMEDIATE

@inst test_g0_imm32_mem op=F7/0 modrm=mem osz=32 imm=W [XLAT4]
@inst test_g1_imm32_mem op=F7/1 modrm=mem osz=32 imm=W [XLAT4]
@inst test_g0_imm8_mem op=F6/0 modrm=mem imm=8 [XLAT4]
@inst test_g0_imm16_mem op=F7/0 modrm=mem osz=16 imm=W [XLAT4]
@inst test_g1_imm8_mem op=F6/1 modrm=mem imm=8 [XLAT4]
@inst test_g1_imm16_mem op=F7/1 modrm=mem osz=16 imm=W [XLAT4]
    .expand TEST_MEMORY_IMMEDIATE

@inst add32_mem_reg op=01 modrm=mem osz=32 [XLAT4]
@inst sub32_mem_reg op=29 modrm=mem osz=32 [XLAT4]
@inst and32_mem_reg op=21 modrm=mem osz=32 [XLAT4]
@inst or32_mem_reg op=09 modrm=mem osz=32 [XLAT4]
@inst xor32_mem_reg op=31 modrm=mem osz=32 [XLAT4]
@inst add8_mem_reg op=00 modrm=mem [XLAT4]
@inst add16_mem_reg op=01 modrm=mem osz=16 [XLAT4]
@inst sub8_mem_reg op=28 modrm=mem [XLAT4]
@inst sub16_mem_reg op=29 modrm=mem osz=16 [XLAT4]
@inst and8_mem_reg op=20 modrm=mem [XLAT4]
@inst and16_mem_reg op=21 modrm=mem osz=16 [XLAT4]
@inst or8_mem_reg op=08 modrm=mem [XLAT4]
@inst or16_mem_reg op=09 modrm=mem osz=16 [XLAT4]
@inst xor8_mem_reg op=30 modrm=mem [XLAT4]
@inst xor16_mem_reg op=31 modrm=mem osz=16 [XLAT4]
    .expand ALU_MEMORY_DDD

@inst add_imm32_mem op=81/0 modrm=mem osz=32 imm=W [XLAT4]
@inst add_simm32_mem op=83/0 modrm=mem osz=32 imm=s8 [XLAT4]
@inst sub_imm32_mem op=81/5 modrm=mem osz=32 imm=W [XLAT4]
@inst sub_simm32_mem op=83/5 modrm=mem osz=32 imm=s8 [XLAT4]
@inst and_imm32_mem op=81/4 modrm=mem osz=32 imm=W [XLAT4]
@inst and_simm32_mem op=83/4 modrm=mem osz=32 imm=s8 [XLAT4]
@inst or_imm32_mem op=81/1 modrm=mem osz=32 imm=W [XLAT4]
@inst or_simm32_mem op=83/1 modrm=mem osz=32 imm=s8 [XLAT4]
@inst xor_imm32_mem op=81/6 modrm=mem osz=32 imm=W [XLAT4]
@inst xor_simm32_mem op=83/6 modrm=mem osz=32 imm=s8 [XLAT4]
@inst add_imm8_mem op=80/FD/0 modrm=mem imm=8 [XLAT4]
@inst add_imm16_mem op=81/0 modrm=mem osz=16 imm=W [XLAT4]
@inst add_simm16_mem op=83/0 modrm=mem osz=16 imm=s8 [XLAT4]
@inst sub_imm8_mem op=80/FD/5 modrm=mem imm=8 [XLAT4]
@inst sub_imm16_mem op=81/5 modrm=mem osz=16 imm=W [XLAT4]
@inst sub_simm16_mem op=83/5 modrm=mem osz=16 imm=s8 [XLAT4]
@inst and_imm8_mem op=80/FD/4 modrm=mem imm=8 [XLAT4]
@inst and_imm16_mem op=81/4 modrm=mem osz=16 imm=W [XLAT4]
@inst and_simm16_mem op=83/4 modrm=mem osz=16 imm=s8 [XLAT4]
@inst or_imm8_mem op=80/FD/1 modrm=mem imm=8 [XLAT4]
@inst or_imm16_mem op=81/1 modrm=mem osz=16 imm=W [XLAT4]
@inst or_simm16_mem op=83/1 modrm=mem osz=16 imm=s8 [XLAT4]
@inst xor_imm8_mem op=80/FD/6 modrm=mem imm=8 [XLAT4]
@inst xor_imm16_mem op=81/6 modrm=mem osz=16 imm=W [XLAT4]
@inst xor_simm16_mem op=83/6 modrm=mem osz=16 imm=s8 [XLAT4]
    .expand ALU_MEMORY_IMMEDIATE

@inst adc32_reg_mem op=13 modrm=mem osz=32 [XLAT4]
@inst sbb32_reg_mem op=1B modrm=mem osz=32 [XLAT4]
@inst adc8_reg_mem op=12 modrm=mem [XLAT4]
@inst adc16_reg_mem op=13 modrm=mem osz=16 [XLAT4]
@inst sbb8_reg_mem op=1A modrm=mem [XLAT4]
@inst sbb16_reg_mem op=1B modrm=mem osz=16 [XLAT4]
    .expand CARRY_DDD_MEMORY

@inst not32_mem op=F7/2 modrm=mem osz=32 [XLAT4]
@inst not8_mem op=F6/2 modrm=mem [XLAT4]
@inst not16_mem op=F7/2 modrm=mem osz=16 [XLAT4]
    .expand NOT_MEMORY

@inst neg32_mem op=F7/3 modrm=mem osz=32 [XLAT4]
@inst neg8_mem op=F6/3 modrm=mem [XLAT4]
@inst neg16_mem op=F7/3 modrm=mem osz=16 [XLAT4]
    .expand NEG_MEMORY

@inst xadd_reg8 op=0FC0 modrm=reg [XLAT4]
@inst xadd_reg16 op=0FC1 modrm=reg osz=16 [XLAT4]
@inst xadd_reg32 op=0FC1 modrm=reg osz=32 [XLAT4]
    .expand XADD_REGISTER

@inst div16_mem op=F7/6 modrm=mem osz=16 [XLAT4]
    .expand DIV_FULL_MEMORY OPSZ=16

@inst div32_mem op=F7/6 modrm=mem osz=32 [XLAT4]
    .expand DIV_FULL_MEMORY OPSZ=32

@inst div16_reg op=F7/6 modrm=reg osz=16 [XLAT4]
    .expand DIV_FULL_REGISTER OPSZ=16

@inst div32_reg op=F7/6 modrm=reg osz=32 [XLAT4]
    .expand DIV_FULL_REGISTER OPSZ=32

@inst idiv16_mem op=F7/7 modrm=mem osz=16 [XLAT4]
    .expand IDIV_FULL_MEMORY OPSZ=16

@inst idiv32_mem op=F7/7 modrm=mem osz=32 [XLAT4]
    .expand IDIV_FULL_MEMORY OPSZ=32

@inst idiv16_reg op=F7/7 modrm=reg osz=16 [XLAT4]
    .expand IDIV_FULL_REGISTER OPSZ=16

@inst idiv32_reg op=F7/7 modrm=reg osz=32 [XLAT4]
    .expand IDIV_FULL_REGISTER OPSZ=32

@inst imul32_mem op=F7/5 modrm=mem osz=32 [XLAT4]
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := IMUL.DSZ32(EAX_OPSZ, TMP1, F_OC)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)

@inst imul32_reg op=F7/5 modrm=reg osz=32 [XLAT4]
    .expand IMUL_FULL_REGISTER OPSZ=32

@inst imul_imm16_mem op=69 modrm=mem osz=16 imm=W [XLAT4]
@inst imul_simm16_mem op=6B modrm=mem osz=16 imm=s8 [XLAT4]
    .expand IMUL_MEMORY_IMMEDIATE OPSZ=16

@inst imul_imm32_mem op=69 modrm=mem osz=32 imm=W [XLAT4]
@inst imul_simm32_mem op=6B modrm=mem osz=32 imm=s8 [XLAT4]
    .expand IMUL_MEMORY_IMMEDIATE OPSZ=32

@inst imul_imm16_reg op=69 modrm=reg osz=16 imm=W [SIMPLE]
@inst imul_simm16_reg op=6B modrm=reg osz=16 imm=s8 [SIMPLE]
    .expand IMUL_SSS_IMMEDIATE OPSZ=16

@inst imul_imm32_reg op=69 modrm=reg osz=32 imm=W [SIMPLE]
@inst imul_simm32_reg op=6B modrm=reg osz=32 imm=s8 [SIMPLE]
    .expand IMUL_SSS_IMMEDIATE OPSZ=32

@inst imul_two16_mem op=0FAF modrm=mem osz=16 [XLAT4]
    .expand IMUL_DDD_MEMORY OPSZ=16

@inst imul_two32_mem op=0FAF modrm=mem osz=32 [XLAT4]
    .expand IMUL_DDD_MEMORY OPSZ=32

@inst imul_two16_reg op=0FAF modrm=reg osz=16 [SIMPLE]
    .expand IMUL_DDD_SSS OPSZ=16

@inst imul_two32_reg op=0FAF modrm=reg osz=32 [SIMPLE]
    .expand IMUL_DDD_SSS OPSZ=32

@inst mul32_mem op=F7/4 modrm=mem osz=32 [XLAT4]
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := MUL.DSZ32(EAX_OPSZ, TMP1, F_OC)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)

@inst mul32_reg op=F7/4 modrm=reg osz=32 [XLAT4]
    .expand MUL_FULL_REGISTER OPSZ=32

@inst div8_reg op=F6/6 modrm=reg [XLAT4]
    .expand DIV_BYTE_REGISTER

@inst div8_mem op=F6/6 modrm=mem [XLAT4]
    .expand DIV_BYTE_MEMORY

@inst idiv8_reg op=F6/7 modrm=reg [XLAT4]
    .expand IDIV_BYTE_REGISTER

@inst idiv8_mem op=F6/7 modrm=mem [XLAT4]
    .expand IDIV_BYTE_MEMORY

@inst mul8_reg op=F6/4 modrm=reg [SIMPLE]
    .expand MUL_BYTE_REGISTER

@inst mul8_mem op=F6/4 modrm=mem [XLAT4]
    .expand MUL_BYTE_MEMORY

@inst imul8_reg op=F6/5 modrm=reg [SIMPLE]
    .expand IMUL_BYTE_REGISTER

@inst imul8_mem op=F6/5 modrm=mem [XLAT4]
    .expand IMUL_BYTE_MEMORY

@inst mul16_reg op=F7/4 modrm=reg osz=16 [XLAT4]
    .expand MUL_FULL_REGISTER OPSZ=16

@inst mul16_mem op=F7/4 modrm=mem osz=16 [XLAT4]
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := MUL.DSZ16(EAX_OPSZ, TMP1, F_OC)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI16(TMP0, ZERO_VAL)

@inst imul16_reg op=F7/5 modrm=reg osz=16 [XLAT4]
    .expand IMUL_FULL_REGISTER OPSZ=16

@inst imul16_mem op=F7/5 modrm=mem osz=16 [XLAT4]
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := IMUL.DSZ16(EAX_OPSZ, TMP1, F_OC)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI16(TMP0, ZERO_VAL)

@inst shld16_imm_reg op=0FA4 modrm=reg osz=16 imm=8 [XLAT4]
@inst shld32_imm_reg op=0FA4 modrm=reg osz=32 imm=8 [XLAT4]
    TMP2 := WUINSERT.FLAGS(@REG_sss, M_IMM)
    @REG_sss := SHLD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)

@inst shld16_imm_mem op=0FA4 modrm=mem osz=16 imm=8 [XLAT4]
@inst shld32_imm_mem op=0FA4 modrm=mem osz=32 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP2 := WUINSERT.FLAGS(TMP0, M_IMM)
    TMP0 := SHLD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
[MS] -> ms_sta_mem_tail

@inst shld16_cl_reg op=0FA5 modrm=reg osz=16 [XLAT4]
@inst shld32_cl_reg op=0FA5 modrm=reg osz=32 [XLAT4]
    TMP2 := WUINSERT.FLAGS(@REG_sss, CL)
    @REG_sss := SHLD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)

@inst shld16_cl_mem op=0FA5 modrm=mem osz=16 [XLAT4]
@inst shld32_cl_mem op=0FA5 modrm=mem osz=32 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP2 := WUINSERT.FLAGS(TMP0, CL)
    TMP0 := SHLD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
[MS] -> ms_sta_mem_tail

@inst shrd16_imm_reg op=0FAC modrm=reg osz=16 imm=8 [XLAT4]
@inst shrd32_imm_reg op=0FAC modrm=reg osz=32 imm=8 [XLAT4]
    TMP2 := WUINSERT.FLAGS(@REG_sss, M_IMM)
    @REG_sss := SHRD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)

@inst shrd16_imm_mem op=0FAC modrm=mem osz=16 imm=8 [XLAT4]
@inst shrd32_imm_mem op=0FAC modrm=mem osz=32 imm=8 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP2 := WUINSERT.FLAGS(TMP0, M_IMM)
    TMP0 := SHRD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
[MS] -> ms_sta_mem_tail

@inst shrd16_cl_reg op=0FAD modrm=reg osz=16 [XLAT4]
@inst shrd32_cl_reg op=0FAD modrm=reg osz=32 [XLAT4]
    TMP2 := WUINSERT.FLAGS(@REG_sss, CL)
    @REG_sss := SHRD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)

@inst shrd16_cl_mem op=0FAD modrm=mem osz=16 [XLAT4]
@inst shrd32_cl_mem op=0FAD modrm=mem osz=32 [XLAT4]
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP2 := WUINSERT.FLAGS(TMP0, CL)
    TMP0 := SHRD.OPSZ(TMP2, @REG_ddd, OA_DSZ, F_OSZPC)
    STRD.DSZ32(ZERO_VAL, TMP0)
[MS] -> ms_sta_mem_tail

@inst aaa op=37 rep=any [SIMPLE]
    .expand AAA

@inst aas op=3F rep=any [SIMPLE]
    .expand AAS

@inst daa op=27 rep=any [SIMPLE]
    .expand DAA

@inst das op=2F rep=any [SIMPLE]
    .expand DAS

@inst aad op=D5 rep=any imm=8 [XLAT4]
    TMP0 := MUL.DSZ8(AH, M_IMM)
    AH := MOVE.DSZ8(ZERO_VAL)
    AL := ADD.DSZ8(AL, TMP0, F_ALL)

@inst aam op=D4 rep=any imm=8 [XLAT4]
    TMP0 := DIV.DSZ8(AL, M_IMM)
    AH := MOVE.DSZ8(ZERO_VAL, TMP0)
    TMP0 := INTEXTRACT.HI32(TMP0, ZERO_VAL)
    AL := ADD.DSZ8(TMP0, ZERO_VAL, F_ALL)

@inst cmpxchg_reg8 op=0FB0 modrm=reg [ENTRY] -> ms_cmpxchg_register
@inst cmpxchg_reg16 op=0FB1 modrm=reg osz=16 [ENTRY] -> ms_cmpxchg_register
@inst cmpxchg_reg32 op=0FB1 modrm=reg osz=32 [ENTRY] -> ms_cmpxchg_register
@inst cmpxchg_mem8 op=0FB0 modrm=mem [ENTRY, MICROCODE] -> ms_cmpxchg_memory
@inst cmpxchg_mem16 op=0FB1 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_cmpxchg_memory
@inst cmpxchg_mem32 op=0FB1 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_cmpxchg_memory
@inst cmpxchg8b_mem op=0FC7/1 modrm=mem [ENTRY, MICROCODE] -> ms_cmpxchg8b_memory
@inst xadd_mem8 op=0FC0 modrm=mem [ENTRY, MICROCODE] -> ms_xadd_memory
@inst xadd_mem16 op=0FC1 modrm=mem osz=16 [ENTRY, MICROCODE] -> ms_xadd_memory
@inst xadd_mem32 op=0FC1 modrm=mem osz=32 [ENTRY, MICROCODE] -> ms_xadd_memory
@inst xchg_mem8 op=86 modrm=mem lock=any [ENTRY, MICROCODE] -> ms_exchange_memory
@inst xchg_mem16 op=87 modrm=mem osz=16 lock=any [ENTRY, MICROCODE] -> ms_exchange_memory
@inst xchg_mem32 op=87 modrm=mem osz=32 lock=any [ENTRY, MICROCODE] -> ms_exchange_memory
@inst lock_alu_add_or_mem_reg op=00/F6 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_alu_memory_ddd
@inst lock_alu_and_sub_mem_reg op=20/F6 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_alu_memory_ddd
@inst lock_alu_xor_mem_reg op=30/FE modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_alu_memory_ddd
@inst lock_carry_mem_reg op=10/F6 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_carry_memory_ddd
@inst lock_add_imm8_mem op=80/FD/0 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_or_imm8_mem op=80/FD/1 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_and_imm8_mem op=80/FD/4 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_sub_imm8_mem op=80/FD/5 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_xor_imm8_mem op=80/FD/6 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_add_immw_mem op=81/0 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_or_immw_mem op=81/1 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_and_immw_mem op=81/4 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_sub_immw_mem op=81/5 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_xor_immw_mem op=81/6 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_add_simm_mem op=83/0 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_or_simm_mem op=83/1 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_and_simm_mem op=83/4 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_sub_simm_mem op=83/5 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_xor_simm_mem op=83/6 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_alu_memory_immediate
@inst lock_adc_imm8_mem op=80/FD/2 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_carry_memory_immediate
@inst lock_sbb_imm8_mem op=80/FD/3 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_carry_memory_immediate
@inst lock_adc_immw_mem op=81/2 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_carry_memory_immediate
@inst lock_sbb_immw_mem op=81/3 modrm=mem lock=yes imm=W [ENTRY, MICROCODE] -> ms_lock_carry_memory_immediate
@inst lock_adc_simm_mem op=83/2 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_carry_memory_immediate
@inst lock_sbb_simm_mem op=83/3 modrm=mem lock=yes imm=s8 [ENTRY, MICROCODE] -> ms_lock_carry_memory_immediate
@inst lock_inc_mem op=FE/FE/0 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_inc_dec_memory
@inst lock_dec_mem op=FE/FE/1 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_inc_dec_memory
@inst lock_not_mem op=F6/FE/2 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_not_memory
@inst lock_neg_mem op=F6/FE/3 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_neg_memory
@inst lock_bts_index_mem op=0FAB modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_bit_memory_register
@inst lock_btr_index_mem op=0FB3 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_bit_memory_register
@inst lock_btc_index_mem op=0FBB modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_bit_memory_register
@inst lock_bts_imm_mem op=0FBA/5 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_bit_memory_immediate
@inst lock_btr_imm_mem op=0FBA/6 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_bit_memory_immediate
@inst lock_btc_imm_mem op=0FBA/7 modrm=mem lock=yes imm=8 [ENTRY, MICROCODE] -> ms_lock_bit_memory_immediate
@inst lock_xadd_mem op=0FC0/FE modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_xadd_memory
@inst lock_cmpxchg_mem op=0FB0/FE modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_cmpxchg_memory
@inst lock_cmpxchg8b_mem op=0FC7/1 modrm=mem lock=yes [ENTRY, MICROCODE] -> ms_lock_cmpxchg8b_memory
; ==========================================================================
; MSROM routines (ms_arith.asm)
; ==========================================================================

; =============================================================================
; Clean-Room Open MSROM — Arithmetic, Carry Rotate, Bit Memory, Exchange & LOCK
; Authored strictly from IA-32 SDM Vol. 2 & rtl/ execution contracts.
; =============================================================================

; Shared 1-Cuop memory store tail (used by SHLD/SHRD mem)
ms_sta_mem_tail:
    [EOM] STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

; -----------------------------------------------------------------------------
; RCL / RCR tails (XLAT prefix supplies reduced count in TMP0)
; Straight-line (sequence=ordinary) for full OOO performance.
; -----------------------------------------------------------------------------
ms_rcl_reg:
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    [EOM] @REG_sss := SHLC.OPSZ(TMP1, TMP0, OA_DSZ, F_OC)

ms_rcl_mem:
    TMP1 := XLOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP1, F_TRANSPORT)
    TMP1 := SHLC.OPSZ(TMP1, TMP0, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP1)
    [EOM] STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_rcr_reg:
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    [EOM] @REG_sss := SHRC.OPSZ(TMP1, TMP0, OA_DSZ, F_OC)

ms_rcr_mem:
    TMP1 := XLOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP1, F_TRANSPORT)
    TMP1 := SHRC.OPSZ(TMP1, TMP0, OA_DSZ, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP1)
    [EOM] STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_rcl8_reg:
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    [EOM] @REG_sss := SHLC.DSZ8(TMP1, TMP0, F_OC)

ms_rcl8_mem:
    TMP1 := XLOAD.DSZ8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP1, F_TRANSPORT)
    TMP1 := SHLC.DSZ8(TMP1, TMP0, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP1)
    [EOM] STA.DSZ8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

ms_rcr8_reg:
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    [EOM] @REG_sss := SHRC.DSZ8(TMP1, TMP0, F_OC)

ms_rcr8_mem:
    TMP1 := XLOAD.DSZ8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP1, F_TRANSPORT)
    TMP1 := SHRC.DSZ8(TMP1, TMP0, F_OC)
    STRD.DSZ32(ZERO_VAL, TMP1)
    [EOM] STA.DSZ8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

; -----------------------------------------------------------------------------
; BT / BTS / BTR / BTC m16/m32, r16/r32 (signed bit offset -> byte offset)
; IA-32 Vol. 2:
;   bit_offset = sign_extend(@REG_ddd)
;   word_offset = (bit_offset >> 4) * 2  [16-bit], or (bit_offset >> 5) * 4 [32-bit]
;   In general: byte_offset = (SAR(bit_offset, 3)) & ~(OPBYTES - 1)
; -----------------------------------------------------------------------------
ms_bt_memory_register:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := MOVSX.OPSZ(@REG_ddd, OA_DSZ)
    TMP2 := SAR.DSZ32(TMP1, #3)
    TMP3 := SUB.DSZ32(ZERO_VAL, M_OPSZ)
    TMP2 := AND.DSZ32(TMP2, TMP3)
    TMP0 := ADD.DSZ32(TMP0, TMP2)
    TMP4 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    [EOM] SINK := BTEST.DSZ?(TMP4, @REG_ddd, OA_DSZ, F_CF)

ms_bit_memory_register:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := MOVSX.OPSZ(@REG_ddd, OA_DSZ)
    TMP2 := SAR.DSZ32(TMP1, #3)
    TMP3 := SUB.DSZ32(ZERO_VAL, M_OPSZ)
    TMP2 := AND.DSZ32(TMP2, TMP3)
    TMP0 := ADD.DSZ32(TMP0, TMP2)
    CHECK_WRITE.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP4 := LOAD.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP4 := ALU.MGRP0(TMP4, @REG_ddd, OA_OP_DSZ, F_CF)
    STRD.DSZ32(ZERO_VAL, TMP4)
    [EOM] STA.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)

; -----------------------------------------------------------------------------
; CMPXCHG r/m, r (0F B0 / 0F B1) — IA-32 Vol. 2
; Compare EAX_OPSZ vs dst: if equal, dst := @REG_ddd (ZF=1); else EAX_OPSZ := dst (ZF=0).
; -----------------------------------------------------------------------------
ms_cmpxchg_register:
    [BOM] TMP0 := SUB.DSZ?(EAX_OPSZ, @REG_sss, OA_DSZ, F_ALL)
    TMP1 := MERGE(TMP0, @REG_ddd)
    TMP2 := MERGE(TMP0, @REG_sss)
    @REG_sss := CMOV.Z(TMP1, @REG_sss, OA_DSZ)
    [EOM] EAX_OPSZ := CMOV.NZ(TMP2, EAX_OPSZ, OA_DSZ)

ms_cmpxchg_memory:
    [BOM] TMP1 := XLOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SUB.DSZ?(EAX_OPSZ, TMP1, OA_DSZ, F_ALL)
    TMP2 := MERGE(TMP0, @REG_ddd)
    TMP3 := CMOV.Z(TMP2, TMP1, OA_DSZ)
    TMP4 := MERGE(TMP0, TMP1)
    STRD.DSZ32(ZERO_VAL, TMP3)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    [EOM] EAX_OPSZ := CMOV.NZ(TMP4, EAX_OPSZ, OA_DSZ)

; -----------------------------------------------------------------------------
; XADD m, r (0F C0 / 0F C1) & XCHG m, r (86 / 87 — implicitly LOCKed!)
; -----------------------------------------------------------------------------
ms_xadd_memory:
    [BOM] TMP0 := XLOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := ADD.DSZ?(TMP0, @REG_ddd, OA_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)

ms_exchange_memory:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, @REG_ddd)
    STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)

; -----------------------------------------------------------------------------
; LOCK-prefixed Atomic Read-Modify-Write Operations (IA-32 Vol. 2)
; All use XLOAD.LOCK + STA.LOCK (enforcing write permission & atomicity).
; -----------------------------------------------------------------------------
ms_lock_alu_memory_ddd:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, @REG_ddd, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_alu_memory_immediate:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, M_IMM, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_carry_memory_ddd:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP0, F_TRANSPORT)
    TMP0 := ALU.MGRP0(TMP1, @REG_ddd, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_carry_memory_immediate:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP0, F_TRANSPORT)
    TMP0 := ALU.MGRP0(TMP1, M_IMM, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_inc_dec_memory:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, #1, OA_OP_DSZ, F_OSZAP)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_not_memory:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := XOR.DSZ?(TMP0, #-1, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_neg_memory:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SUB.DSZ?(#0, TMP0, OA_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_bit_memory_immediate:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, M_IMM, OA_OP_DSZ, F_CF)
    STRD.DSZ32(ZERO_VAL, TMP0)
    [EOM] STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)

ms_lock_bit_memory_register:
    [BOM] TMP0 := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP1 := MOVSX.OPSZ(@REG_ddd, OA_DSZ)
    TMP2 := SAR.DSZ32(TMP1, #3)
    TMP3 := SUB.DSZ32(ZERO_VAL, M_OPSZ)
    TMP2 := AND.DSZ32(TMP2, TMP3)
    TMP0 := ADD.DSZ32(TMP0, TMP2)
    TMP4 := XLOAD.LOCK.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)
    TMP4 := ALU.MGRP0(TMP4, @REG_ddd, OA_OP_DSZ, F_CF)
    STRD.DSZ32(ZERO_VAL, TMP4)
    [EOM] STA.LOCK.OPSZ(ZERO_OFFSET, TMP0, OA_DSZ_ASZ, SEG_OVR)

ms_lock_xadd_memory:
    [BOM] TMP0 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := ADD.DSZ?(TMP0, @REG_ddd, OA_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP1)
    STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    [EOM] @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)

ms_lock_cmpxchg_memory:
    [BOM] TMP1 := XLOAD.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SUB.DSZ?(EAX_OPSZ, TMP1, OA_DSZ, F_ALL)
    TMP2 := MERGE(TMP0, @REG_ddd)
    TMP3 := CMOV.Z(TMP2, TMP1, OA_DSZ)
    TMP4 := MERGE(TMP0, TMP1)
    STRD.DSZ32(ZERO_VAL, TMP3)
    STA.LOCK.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    [EOM] EAX_OPSZ := CMOV.NZ(TMP4, EAX_OPSZ, OA_DSZ)

; -----------------------------------------------------------------------------
; CMPXCHG8B m64 (0F C7 /1, with or without LOCK) — IA-32 Vol. 2
; Compare EDX:EAX with m64:
;   equal:     ZF := 1, m64 := ECX:EBX
;   not equal: ZF := 0, EDX:EAX := m64, m64 := m64 (write cycle always issued)
; Only ZF is modified; CF/PF/AF/SF/OF are preserved. Always 64-bit regardless
; of 66h operand-size override.
; -----------------------------------------------------------------------------
ms_cmpxchg8b_memory:
    [BOM] TMP0 := XLOAD.DSZ64(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := INTEXTRACT.HI32(TMP0)
    TMP2 := XOR.DSZ32(EAX, TMP0)
    TMP3 := XOR.DSZ32(EDX, TMP1)
    TMP4 := OR.DSZ32(TMP2, TMP3, F_ZF)
    TMP5 := MERGE(TMP4, EBX)
    TMP6 := CMOV.Z(TMP5, TMP0)
    TMP5 := MERGE(TMP4, ECX)
    TMP7 := CMOV.Z(TMP5, TMP1)
    TMP6 := WUCONCAT.DSZ32(TMP7, TMP6)
    STRD.DSZ64(ZERO_VAL, TMP6)
    STA.DSZ64(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP5 := MERGE(TMP4, TMP0)
    EAX := CMOV.NZ(TMP5, EAX)
    TMP5 := MERGE(TMP4, TMP1)
    [EOM] EDX := CMOV.NZ(TMP5, EDX)

ms_lock_cmpxchg8b_memory:
    [BOM] TMP0 := XLOAD.LOCK.DSZ64(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := INTEXTRACT.HI32(TMP0)
    TMP2 := XOR.DSZ32(EAX, TMP0)
    TMP3 := XOR.DSZ32(EDX, TMP1)
    TMP4 := OR.DSZ32(TMP2, TMP3, F_ZF)
    TMP5 := MERGE(TMP4, EBX)
    TMP6 := CMOV.Z(TMP5, TMP0)
    TMP5 := MERGE(TMP4, ECX)
    TMP7 := CMOV.Z(TMP5, TMP1)
    TMP6 := WUCONCAT.DSZ32(TMP7, TMP6)
    STRD.DSZ64(ZERO_VAL, TMP6)
    STA.LOCK.DSZ64(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP5 := MERGE(TMP4, TMP0)
    EAX := CMOV.NZ(TMP5, EAX)
    TMP5 := MERGE(TMP4, TMP1)
    [EOM] EDX := CMOV.NZ(TMP5, EDX)
