; Clean-room reusable Cuop macros for z86 unified microcode.
; Invoked from @inst routines via `.expand MACRO_NAME [param=value ...]`.


.macro AAA
    AX := AAA(ArithFLAGS, AX, F_ALL)
.endmacro

.macro AAS
    AX := AAS(ArithFLAGS, AX, F_ALL)
.endmacro

.macro ALU_ACC_IMMEDIATE
    EAX_OPSZ := ALU.MGRP0(EAX_OPSZ, M_IMM, OA_OP_DSZ, F_ALL)
.endmacro

.macro ALU_DDD_MEMORY
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    @REG_ddd := ALU.MGRP0(@REG_ddd, TMP0, OA_OP_DSZ, F_ALL)
.endmacro

.macro ALU_DDD_SSS
    @REG_ddd := ALU.MGRP0(@REG_ddd, @REG_sss, OA_OP_DSZ, F_ALL)
.endmacro

.macro ALU_MEMORY_DDD
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, @REG_ddd, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro ALU_MEMORY_IMMEDIATE
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, M_IMM, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro ALU_SSS_DDD
    @REG_sss := ALU.MGRP0(@REG_sss, @REG_ddd, OA_OP_DSZ, F_ALL)
.endmacro

.macro ALU_SSS_IMMEDIATE
    @REG_sss := ALU.MGRP0(@REG_sss, M_IMM, OA_OP_DSZ, F_ALL)
.endmacro

.macro BSWAP_REGISTER
    TMP0 := MOVE.DSZ32(ZERO_VAL, @REG_op)
    @REG_op := BSWAP(ZERO_VAL, TMP0)
.endmacro

.macro BTC_REGISTER_IMMEDIATE
    @REG_sss := BTC.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_CF)
.endmacro

.macro BTC_REGISTER_REGISTER
    @REG_sss := BTC.DSZ?(@REG_sss, @REG_ddd, OA_DSZ, F_CF)
.endmacro

.macro BTR_REGISTER_IMMEDIATE
    @REG_sss := BTR.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_CF)
.endmacro

.macro BTR_REGISTER_REGISTER
    @REG_sss := BTR.DSZ?(@REG_sss, @REG_ddd, OA_DSZ, F_CF)
.endmacro

.macro BTS_REGISTER_IMMEDIATE
    @REG_sss := BTS.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_CF)
.endmacro

.macro BTS_REGISTER_REGISTER
    @REG_sss := BTS.DSZ?(@REG_sss, @REG_ddd, OA_DSZ, F_CF)
.endmacro

.macro BT_MEMORY_IMMEDIATE
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    SINK := BTEST.DSZ?(TMP0, M_IMM, OA_DSZ, F_CF)
.endmacro

.macro BT_REGISTER_IMMEDIATE
    SINK := BTEST.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_CF)
.endmacro

.macro BT_REGISTER_REGISTER
    SINK := BTEST.DSZ?(@REG_sss, @REG_ddd, OA_DSZ, F_CF)
.endmacro

.macro CARRY_ACC_IMMEDIATE
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, EAX_OPSZ, F_TRANSPORT)
    EAX_OPSZ := ALU.MGRP0(TMP0, M_IMM, OA_OP_DSZ, F_ALL)
.endmacro

.macro CARRY_DDD_MEMORY
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, @REG_ddd, F_TRANSPORT)
    @REG_ddd := ALU.MGRP0(TMP1, TMP0, OA_OP_DSZ, F_ALL)
.endmacro

.macro CARRY_DDD_SSS
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_ddd, F_TRANSPORT)
    @REG_ddd := ALU.MGRP0(TMP0, @REG_sss, OA_OP_DSZ, F_ALL)
.endmacro

.macro CARRY_MEMORY_DDD
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP0, F_TRANSPORT)
    TMP0 := ALU.MGRP0(TMP1, @REG_ddd, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro CARRY_MEMORY_IMMEDIATE
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP1 := MOVEMERGEFLGS(ArithFLAGS, TMP0, F_TRANSPORT)
    TMP0 := ALU.MGRP0(TMP1, M_IMM, OA_OP_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro CARRY_SSS_DDD
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    @REG_sss := ALU.MGRP0(TMP0, @REG_ddd, OA_OP_DSZ, F_ALL)
.endmacro

.macro CARRY_SSS_IMMEDIATE
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    @REG_sss := ALU.MGRP0(TMP0, M_IMM, OA_OP_DSZ, F_ALL)
.endmacro

.macro CLC
    ADD.DSZ32(ZERO_VAL, ZERO_VAL, F_CF)
.endmacro

.macro CMOV_MEMORY
    .param COND condition
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, TMP0, F_TRANSPORT)
    .cc COND
    @REG_ddd := CMOV.O(TMP0, @REG_ddd)
.endmacro

.macro CMOV_REGISTER
    .param COND condition
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    .cc COND
    @REG_ddd := CMOV.O(TMP0, @REG_ddd)
.endmacro

.macro CMP_ACC_IMMEDIATE
    SINK := SUB.DSZ?(EAX_OPSZ, M_IMM, OA_DSZ, F_ALL)
.endmacro

.macro CMP_DDD_MEMORY
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    SINK := SUB.DSZ?(@REG_ddd, TMP0, OA_DSZ, F_ALL)
.endmacro

.macro CMP_DDD_SSS
    SINK := SUB.DSZ?(@REG_ddd, @REG_sss, OA_DSZ, F_ALL)
.endmacro

.macro CMP_MEMORY_DDD
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    SINK := SUB.DSZ?(TMP0, @REG_ddd, OA_DSZ, F_ALL)
.endmacro

.macro CMP_MEMORY_IMMEDIATE
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    SINK := SUB.DSZ?(TMP0, M_IMM, OA_DSZ, F_ALL)
.endmacro

.macro CMP_SSS_DDD
    SINK := SUB.DSZ?(@REG_sss, @REG_ddd, OA_DSZ, F_ALL)
.endmacro

.macro CMP_SSS_IMMEDIATE
    SINK := SUB.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_ALL)
.endmacro

.macro DAA
    AL := DAA(ArithFLAGS, AL, F_ALL)
.endmacro

.macro DAS
    AL := DAS(ArithFLAGS, AL, F_ALL)
.endmacro

.macro DIV_BYTE_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := DIV.DSZ8(AX, TMP1)
    AL := MOVE.DSZ8(ZERO_VAL, TMP0)
    AH := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro DIV_BYTE_REGISTER
    TMP0 := DIV.DSZ8(AX, @REG_sss)
    AL := MOVE.DSZ8(ZERO_VAL, TMP0)
    AH := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro DIV_FULL_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    .dsz OPSZ
    TMP2 := WUCONCAT.DSZ32(EDX_OPSZ, EAX_OPSZ)
    .dsz OPSZ
    TMP0 := DIV.DSZ32(TMP2, TMP1)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro DIV_FULL_REGISTER
    .dsz OPSZ
    TMP2 := WUCONCAT.DSZ32(EDX_OPSZ, EAX_OPSZ)
    .dsz OPSZ
    TMP0 := DIV.DSZ32(TMP2, @REG_sss)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro EXCHANGE_ACCUMULATOR
    TMP0 := MOVE.DSZ?(ZERO_VAL, EAX_OPSZ, OA_DSZ)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, @REG_op, OA_DSZ)
    @REG_op := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
.endmacro

.macro EXCHANGE_REG
    TMP0 := MOVE.DSZ?(ZERO_VAL, @REG_ddd, OA_DSZ)
    @REG_ddd := MOVE.DSZ?(ZERO_VAL, @REG_sss, OA_DSZ)
    @REG_sss := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
.endmacro

.macro IDIV_BYTE_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := IDIV.DSZ8(AX, TMP1)
    AL := MOVE.DSZ8(ZERO_VAL, TMP0)
    AH := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro IDIV_BYTE_REGISTER
    TMP0 := IDIV.DSZ8(AX, @REG_sss)
    AL := MOVE.DSZ8(ZERO_VAL, TMP0)
    AH := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro IDIV_FULL_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    .dsz OPSZ
    TMP2 := WUCONCAT.DSZ32(EDX_OPSZ, EAX_OPSZ)
    .dsz OPSZ
    TMP0 := IDIV.DSZ32(TMP2, TMP1)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro IDIV_FULL_REGISTER
    .dsz OPSZ
    TMP2 := WUCONCAT.DSZ32(EDX_OPSZ, EAX_OPSZ)
    .dsz OPSZ
    TMP0 := IDIV.DSZ32(TMP2, @REG_sss)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro IMUL_BYTE_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    AX := IMUL.DSZ8(AL, TMP1, FLAGS_CF_OF)
.endmacro

.macro IMUL_BYTE_REGISTER
    AX := IMUL.DSZ8(AL, @REG_sss, FLAGS_CF_OF)
.endmacro

.macro IMUL_DDD_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    .dsz OPSZ
    @REG_ddd := IMUL.DSZ32(@REG_ddd, TMP1, FLAGS_CF_OF)
.endmacro

.macro IMUL_DDD_SSS
    .dsz OPSZ
    @REG_ddd := IMUL.DSZ32(@REG_ddd, @REG_sss, FLAGS_CF_OF)
.endmacro

.macro IMUL_FULL_REGISTER
    .dsz OPSZ
    TMP0 := IMUL.DSZ32(EAX_OPSZ, @REG_sss, FLAGS_CF_OF)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    .high OPSZ
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro IMUL_MEMORY_IMMEDIATE
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    .dsz OPSZ
    @REG_ddd := IMUL.DSZ32(TMP1, M_IMM, FLAGS_CF_OF)
.endmacro

.macro IMUL_SSS_IMMEDIATE
    .dsz OPSZ
    @REG_ddd := IMUL.DSZ32(@REG_sss, M_IMM, FLAGS_CF_OF)
.endmacro

.macro INC_DEC_MEMORY
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := ALU.MGRP0(TMP0, #1, OA_OP_DSZ, F_OSZAP)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro INC_DEC_OPCODE
    @REG_op := ALU.MGRP0(@REG_op, #1, OA_OP_DSZ, F_OSZAP)
.endmacro

.macro INC_DEC_REGISTER
    @REG_sss := ALU.MGRP0(@REG_sss, #1, OA_OP_DSZ, F_OSZAP)
.endmacro

.macro LAHF
    AH := FLAG_EXTRACT(ArithFLAGS)
.endmacro

.macro MOVSX_MEMORY_WORD
    @REG_ddd := FLD.SINT16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
.endmacro

.macro MOVZX_MEMORY_BYTE
    @REG_ddd := LOAD.DSZ8(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
.endmacro

.macro MOVZX_MEMORY_WORD
    @REG_ddd := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
.endmacro

.macro MOV_DDD_MEMORY
    @REG_ddd := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro MOV_DDD_SSS
    @REG_ddd := MOVE.DSZ?(ZERO_VAL, @REG_sss, OA_DSZ)
.endmacro

.macro MOV_MEMORY_DDD
    STRD.DSZ32(ZERO_VAL, @REG_ddd)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro MOV_MEMORY_IMMEDIATE
    STRD.DSZ32(M_IMM)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro MOV_OPCODE_IMMEDIATE
    @REG_op := MOVE.DSZ?(M_IMM, OA_DSZ)
.endmacro

.macro MOV_SSS_DDD
    @REG_sss := MOVE.DSZ?(ZERO_VAL, @REG_ddd, OA_DSZ)
.endmacro

.macro MOV_SSS_IMMEDIATE
    @REG_sss := MOVE.DSZ?(M_IMM, OA_DSZ)
.endmacro

.macro MUL_BYTE_MEMORY
    TMP1 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    AX := MUL.DSZ8(AL, TMP1, FLAGS_CF_OF)
.endmacro

.macro MUL_BYTE_REGISTER
    AX := MUL.DSZ8(AL, @REG_sss, FLAGS_CF_OF)
.endmacro

.macro MUL_FULL_REGISTER
    .dsz OPSZ
    TMP0 := MUL.DSZ32(EAX_OPSZ, @REG_sss, FLAGS_CF_OF)
    EAX_OPSZ := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    .high OPSZ
    EDX_OPSZ := INTEXTRACT.HI32(TMP0, ZERO_VAL)
.endmacro

.macro NEG_MEMORY
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := SUB.DSZ?(ZERO_VAL, TMP0, OA_DSZ, F_ALL)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro NEG_REGISTER
    @REG_sss := SUB.DSZ?(ZERO_VAL, @REG_sss, OA_DSZ, F_ALL)
.endmacro

.macro NOP
    MOVE.DSZ32(ZERO_VAL)
.endmacro

.macro NOT_MEMORY
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    TMP0 := XOR.DSZ?(TMP0, #-1, OA_DSZ)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
.endmacro

.macro NOT_REGISTER
    @REG_sss := XOR.DSZ?(@REG_sss, #-1, OA_DSZ)
.endmacro

.macro PUSH_SEGMENT
    .param SG choice 0,1,2,3,4,5
    .if SG == 0
    TMP0 := RDSEGFLD(SEG_FIELD.SEL, SEG_ES)
    .endif
    .if SG == 1
    TMP0 := RDSEGFLD(SEG_FIELD.SEL, SEG_CS)
    .endif
    .if SG == 2
    TMP0 := RDSEGFLD(SEG_FIELD.SEL, SEG_SS)
    .endif
    .if SG == 3
    TMP0 := RDSEGFLD(SEG_FIELD.SEL, SEG_DS)
    .endif
    .if SG == 4
    TMP0 := RDSEGFLD(SEG_FIELD.SEL, SEG_FS)
    .endif
    .if SG == 5
    TMP0 := RDSEGFLD(SEG_FIELD.SEL, SEG_GS)
    .endif
    STRD.DSZ32(ZERO_VAL, TMP0)
    .stack -OPBYTES
    STA.DSZ16.ASZ16(ZERO_OFFSET, ESP_SASZ, OA_ASZ, SEG_OVR)
    ESP_SASZ := SUB.DSZ16(ESP_SASZ, M_OPSZ, OA_DSZ)
.endmacro

.macro RCL_REGISTER_ONE
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    .dsz OPSZ
    @REG_sss := SHLC.DSZ32(TMP0, #1, FLAGS_CF_OF)
.endmacro

.macro RCR_REGISTER_ONE
    TMP0 := MOVEMERGEFLGS(ArithFLAGS, @REG_sss, F_TRANSPORT)
    .dsz OPSZ
    @REG_sss := SHRC.DSZ32(TMP0, #1, FLAGS_CF_OF)
.endmacro

.macro SALC
    TMP0 := MERGE(ArithFLAGS, ZERO_VAL)
    AL := CMOV.NC(TMP0, #-1)
.endmacro

.macro SEGMENT_READ_CS
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_CS)
.endmacro

.macro SEGMENT_READ_DS
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_DS)
.endmacro

.macro SEGMENT_READ_ES
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_ES)
.endmacro

.macro SEGMENT_READ_FS
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_FS)
.endmacro

.macro SEGMENT_READ_GS
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_GS)
.endmacro

.macro SEGMENT_READ_LDTR
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_LDTR)
.endmacro

.macro SEGMENT_READ_SS
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_SS)
.endmacro

.macro SEGMENT_READ_TR
    .param D reg
    $D := RDSEGFLD(SEG_FIELD.SEL, SEG_TR)
.endmacro

.macro SIGN_ACCUM
    .param DWORD bool
    .if DWORD
    EAX_OPSZ := MOVSX.DSZ16(ZERO_VAL, AX)
    .else
    EAX_OPSZ := MOVSX.DSZ8(ZERO_VAL, AL)
    .endif
.endmacro

.macro SMSW_REGISTER_WORD
    REG_sss16 := MOVEFROMCREG(CR_CR0)
.endmacro

.macro STC
    SUB.DSZ32(ZERO_VAL, #1, F_CF)
.endmacro

.macro STORE_WORD
    .param S reg
    .param BASE reg
    .param SEGMENT int
    STRD.DSZ32(ZERO_VAL, $S)
    .segment $SEGMENT
    STA.DSZ16(@REG_mem, $BASE, M_DISP, OA_SCALE_ASZ, SEG_OVR)
.endmacro

.macro TEST_ACC_IMMEDIATE
    SINK := AND.DSZ?(EAX_OPSZ, M_IMM, OA_DSZ, F_ALL)
.endmacro

.macro TEST_MEMORY_DDD
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    SINK := AND.DSZ?(TMP0, @REG_ddd, OA_DSZ, F_ALL)
.endmacro

.macro TEST_MEMORY_IMMEDIATE
    TMP0 := LOAD.OPSZ(@REG_mem, @REG_mem, M_DISP, OA_SCALE_DSZ_ASZ, SEG_OVR)
    SINK := AND.DSZ?(TMP0, M_IMM, OA_DSZ, F_ALL)
.endmacro

.macro TEST_SSS_DDD
    SINK := AND.DSZ?(@REG_sss, @REG_ddd, OA_DSZ, F_ALL)
.endmacro

.macro TEST_SSS_IMMEDIATE
    SINK := AND.DSZ?(@REG_sss, M_IMM, OA_DSZ, F_ALL)
.endmacro

.macro XADD_REGISTER
    TMP0 := MOVE.DSZ?(ZERO_VAL, @REG_sss, OA_DSZ)
    TMP1 := MOVE.DSZ?(ZERO_VAL, @REG_ddd, OA_DSZ)
    @REG_ddd := MOVE.DSZ?(ZERO_VAL, TMP0, OA_DSZ)
    @REG_sss := ADD.DSZ?(TMP0, TMP1, OA_DSZ, F_ALL)
.endmacro
