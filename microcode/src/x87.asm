; z86 Unified Clean-Room Microcode — x87 Floating-Point Stack, Arithmetic, Environment, Transcendentals & Assist

@inst fwait op=9B [XLAT4, FRAME_DYNAMIC]
    X87_CHECK(X87_FWAIT)

@inst fninit op=DB/4 rm=3 modrm=reg [XLAT4, MICROCODE]
    TMP0 := MOVE.DSZ16(#-1, F_SYS)
    TMP1 := MOVE.DSZ16(CROM(FP_RESET_CW))
    TMP2 := MOVE.DSZ8(#32)
[MS] -> ms_fninit_tail

@inst fnclex op=DB/4 rm=2 modrm=reg [XLAT4, FRAME_DYNAMIC]
    FSW := AND.DSZ16(FSW, #-256)

@inst feni_fdisi_fsetpm op=DB/4 rm=0,1,4 modrm=reg [SIMPLE]
    MOVE.DSZ8(ZERO_VAL)

@inst fldcw_mem op=D9/5 modrm=mem [XLAT4, FRAME_DYNAMIC]
    TMP0 := LOAD.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    MOVETOCREG(CR_FP_CW, TMP0)

@inst fnstcw_mem op=D9/7 modrm=mem [XLAT4, FRAME_DYNAMIC]
    TMP0 := MOVEFROMCREG(CR_FP_CW)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fnstsw_mem op=DD/7 modrm=mem [XLAT4]
    TMP0 := FMERGE(FCC, FSW)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fnstsw_ax op=DF/4 rm=0 modrm=reg [SIMPLE]
    AX := FMERGE(FCC, FSW)

@inst fincstp op=D9/6 rm=7 modrm=reg [SIMPLE]
    FMOV(FP_INC_TOP, FP_CLR_C1_POP)

@inst fdecstp op=D9/6 rm=6 modrm=reg [SIMPLE]
    FMOV(FP_DEC_TOP, FP_CLR_C1_POP)

@inst ffree op=DD/0 modrm=reg [SIMPLE]
    FMOV(FP_FREE_SLOT, @ST(i), FP_CLR_C1_POP)

@inst ffreep op=DF/0 modrm=reg [XLAT4]
    FMOV(FP_FREE_SLOT, @ST(i), FP_CLR_C1_POP)
    FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

@inst fnop op=D9/2 rm=0 modrm=reg [SIMPLE]
    FMOV(ZERO_VAL, ZERO_VAL)

@inst fld_st op=D9/0 modrm=reg [SIMPLE]
    ST7 := FMOV(FP_PUSH, @ST(i), FP_CLR_C1_POP)

@inst fst_st op=DD/2 modrm=reg [SIMPLE]
    @ST(i) := FMOV(FP_MARK_DST, ST0, FP_CLR_C1_POP)

@inst fstp_st op=DD/3 modrm=reg [SIMPLE]
@inst fstp1_st op=D9/3 modrm=reg [SIMPLE]
@inst fstp8_st op=DF/2 modrm=reg [SIMPLE]
@inst fstp9_st op=DF/3 modrm=reg [SIMPLE]
    @ST(i) := FMOV(FP_FSTP, ST0, FP_CLR_C1_POP)

@inst fxch_st op=D9/1 modrm=reg [SIMPLE]
@inst fxch4_st op=DD/1 modrm=reg [SIMPLE]
@inst fxch7_st op=DF/1 modrm=reg [SIMPLE]
    FXCH(ST0, @ST(i), FP_CLR_C1)

@inst fldz op=D9/5 rm=6 modrm=reg [SIMPLE]
    ST7 := FMOV(FP_PUSH, FP_CLR_C1_POP)

@inst fld1 op=D9/5 rm=0 modrm=reg [XLAT4]
    TMP0 := FREADROM(FPROM(FP_ONE))
    ST7 := FMOV(FP_PUSH, TMP0, FP_CLR_C1_POP)

@inst fldl2t op=D9/5 rm=1 modrm=reg [XLAT4]
    TMP0 := FREADROM(FPROM(FP_L2T), FP_CLR_C1)
    ST7 := FPNORM(FP_PUSH, TMP0, FP_STACK_POP)

@inst fldl2e op=D9/5 rm=2 modrm=reg [XLAT4]
    TMP0 := FREADROM(FPROM(FP_L2E), FP_CLR_C1)
    ST7 := FPNORM(FP_PUSH, TMP0, FP_STACK_POP)

@inst fldpi op=D9/5 rm=3 modrm=reg [XLAT4]
    TMP0 := FREADROM(FPROM(FP_PI), FP_CLR_C1)
    ST7 := FPNORM(FP_PUSH, TMP0, FP_STACK_POP)

@inst fldlg2 op=D9/5 rm=4 modrm=reg [XLAT4]
    TMP0 := FREADROM(FPROM(FP_LG2), FP_CLR_C1)
    ST7 := FPNORM(FP_PUSH, TMP0, FP_STACK_POP)

@inst fldln2 op=D9/5 rm=5 modrm=reg [XLAT4]
    TMP0 := FREADROM(FPROM(FP_LN2), FP_CLR_C1)
    ST7 := FPNORM(FP_PUSH, TMP0, FP_STACK_POP)

@inst fchs op=D9/4 rm=0 modrm=reg [XLAT4]
    TMP1 := FREADROM(FPROM(FP_NEG_ONE))
    ST0 := FXORS(ST0, TMP1, FP_CLR_C1)

@inst fabs op=D9/4 rm=1 modrm=reg [SIMPLE]
    ST0 := FXORS(ST0, ST0, FP_CLR_C1)

@inst ftst op=D9/4 rm=4 modrm=reg [SIMPLE]
    FCOMPARE.X87(ST0, ZERO_VAL, FP_CMP_CC)

@inst fsqrt op=D9/7 rm=2 modrm=reg [SIMPLE]
    ST0 := FSQRT(ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fadd_st0_sti op=D8/0 modrm=reg [SIMPLE]
    ST0 := FADD.RCPC(ST0, @ST(i), FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fmul_st0_sti op=D8/1 modrm=reg [SIMPLE]
    ST0 := FMUL.RCPC(ST0, @ST(i), FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsub_st0_sti op=D8/4 modrm=reg [SIMPLE]
    ST0 := FSUB.RCPC(ST0, @ST(i), FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsubr_st0_sti op=D8/5 modrm=reg [SIMPLE]
    ST0 := FSUB.RCPC(@ST(i), ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fdiv_st0_sti op=D8/6 modrm=reg [SIMPLE]
    ST0 := FDIV.RCPC(ST0, @ST(i), FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fdivr_st0_sti op=D8/7 modrm=reg [SIMPLE]
    ST0 := FDIV.RCPC(@ST(i), ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fadd_sti_st0 op=DC/0 modrm=reg [SIMPLE]
    @ST(i) := FADD.RCPC(@ST(i), ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fmul_sti_st0 op=DC/1 modrm=reg [SIMPLE]
    @ST(i) := FMUL.RCPC(@ST(i), ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsubr_sti_st0 op=DC/4 modrm=reg [SIMPLE]
    @ST(i) := FSUB.RCPC(ST0, @ST(i), FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsub_sti_st0 op=DC/5 modrm=reg [SIMPLE]
    @ST(i) := FSUB.RCPC(@ST(i), ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fdivr_sti_st0 op=DC/6 modrm=reg [SIMPLE]
    @ST(i) := FDIV.RCPC(ST0, @ST(i), FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fdiv_sti_st0 op=DC/7 modrm=reg [SIMPLE]
    @ST(i) := FDIV.RCPC(@ST(i), ST0, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst faddp_sti_st0 op=DE/0 modrm=reg [SIMPLE]
    @ST(i) := FADD.RCPC(@ST(i), ST0, FP_POP_SRC2, FP_PE_C1_POP)

@inst fmulp_sti_st0 op=DE/1 modrm=reg [SIMPLE]
    @ST(i) := FMUL.RCPC(@ST(i), ST0, FP_POP_SRC2, FP_PE_C1_POP)

@inst fsubrp_sti_st0 op=DE/4 modrm=reg [SIMPLE]
    @ST(i) := FSUB.RCPC(ST0, @ST(i), FP_POP_SRC1, FP_PE_C1_POP)

@inst fsubp_sti_st0 op=DE/5 modrm=reg [SIMPLE]
    @ST(i) := FSUB.RCPC(@ST(i), ST0, FP_POP_SRC2, FP_PE_C1_POP)

@inst fdivrp_sti_st0 op=DE/6 modrm=reg [SIMPLE]
    @ST(i) := FDIV.RCPC(ST0, @ST(i), FP_POP_SRC1, FP_PE_C1_POP)

@inst fdivp_sti_st0 op=DE/7 modrm=reg [SIMPLE]
    @ST(i) := FDIV.RCPC(@ST(i), ST0, FP_POP_SRC2, FP_PE_C1_POP)

@inst fadd_m32 op=D8/0 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FADD.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fmul_m32 op=D8/1 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FMUL.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsub_m32 op=D8/4 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FSUB.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsubr_m32 op=D8/5 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FSUB.RCPC(TMP2, ST0, FP_CHK_ST0, FP_PE_C1_POP)

@inst fdiv_m32 op=D8/6 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FDIV.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fdivr_m32 op=D8/7 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FDIV.RCPC(TMP2, ST0, FP_CHK_ST0, FP_PE_C1_POP)

@inst fadd_m64 op=DC/0 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FADD.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fmul_m64 op=DC/1 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FMUL.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsub_m64 op=DC/4 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FSUB.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fsubr_m64 op=DC/5 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FSUB.RCPC(TMP2, ST0, FP_CHK_ST0, FP_PE_C1_POP)

@inst fdiv_m64 op=DC/6 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FDIV.RCPC(ST0, TMP2, FP_CHK_ST0_BIN, FP_PE_C1_POP)

@inst fdivr_m64 op=DC/7 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    ST0 := FDIV.RCPC(TMP2, ST0, FP_CHK_ST0, FP_PE_C1_POP)

@inst fcom_st op=D8/2 modrm=reg [SIMPLE]
@inst fcom2_st op=DC/2 modrm=reg [SIMPLE]
    FCOMPARE.X87(ST0, @ST(i), FP_CMP_CC)

@inst fcomp_st op=D8/3 modrm=reg [SIMPLE]
@inst fcomp3_st op=DC/3 modrm=reg [SIMPLE]
@inst fcomp5_st op=DE/2 modrm=reg [SIMPLE]
    FCOMPARE.X87(ST0, @ST(i), FP_POP_SRC1, FP_CMP_CC_POP)

@inst fcom_m32 op=D8/2 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    FCOMPARE.X87(ST0, TMP2, FP_CMP_CC)

@inst fcom_m64 op=DC/2 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    FCOMPARE.X87(ST0, TMP2, FP_CMP_CC)

@inst fcomp_m32 op=D8/3 modrm=mem [XLAT4]
    TMP2 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    FCOMPARE.X87(ST0, TMP2, FP_POP_SRC1, FP_CMP_CC_POP)

@inst fcomp_m64 op=DC/3 modrm=mem [XLAT4]
    TMP2 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    FCOMPARE.X87(ST0, TMP2, FP_POP_SRC1, FP_CMP_CC_POP)

@inst fcompp op=DE/3 rm=1 modrm=reg [XLAT4]
    FCOMPARE.X87(ST0, ST1, FP_POP_SRC1, FP_CMP_CC_POP)
    FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

@inst fucom_st op=DD/4 modrm=reg [SIMPLE]
    FCOMPARE.X87(ST0, @ST(i), FP_UNORDERED, FP_CMP_CC)

@inst fucomp_st op=DD/5 modrm=reg [SIMPLE]
    FCOMPARE.X87(ST0, @ST(i), FP_UNORDERED_POP, FP_CMP_CC_POP)

@inst fucompp op=DA/5 rm=1 modrm=reg [XLAT4]
    FCOMPARE.X87(ST0, ST1, FP_UNORDERED_POP, FP_CMP_CC_POP)
    FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

@inst fcomi_st op=DB/6 modrm=reg [SIMPLE]
    FCOMPARE(ST0, @ST(i), FLAGS_ALL)

@inst fcomip_st op=DF/6 modrm=reg [SIMPLE]
    FCOMPARE(ST0, @ST(i), FP_POP_SRC1, FP_CMP_EF_POP)

@inst fucomi_st op=DB/5 modrm=reg [SIMPLE]
    FCOMPARE(ST0, @ST(i), FP_UNORDERED, FLAGS_ALL)

@inst fucomip_st op=DF/5 modrm=reg [SIMPLE]
    FCOMPARE(ST0, @ST(i), FP_UNORDERED_POP, FP_CMP_EF_POP)

@inst fcmovb op=DA/0 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.C(TMP0, ST0)

@inst fcmove op=DA/1 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.Z(TMP0, ST0)

@inst fcmovbe op=DA/2 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.BE(TMP0, ST0)

@inst fcmovu op=DA/3 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.P(TMP0, ST0)

@inst fcmovnb op=DB/0 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.NC(TMP0, ST0)

@inst fcmovne op=DB/1 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.NZ(TMP0, ST0)

@inst fcmovnbe op=DB/2 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.NBE(TMP0, ST0)

@inst fcmovnu op=DB/3 modrm=reg [XLAT4]
    TMP0 := MERGE(ArithFLAGS, @ST(i))
    ST0 := CMOV2.NP(TMP0, ST0)

@inst fld_m32 op=D9/0 modrm=mem [SIMPLE]
    ST7 := FLD.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR, FP_CLR_C1_POP)

@inst fld_m64 op=DD/0 modrm=mem [SIMPLE]
    ST7 := FLD.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR, FP_CLR_C1_POP)

@inst fst_m32 op=D9/2 modrm=mem [XLAT4]
    FSTD.REAL32(ZERO_VAL, ST0, FP_PE_C1)
    FSTA.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fst_m64 op=DD/2 modrm=mem [XLAT4]
    FSTD.REAL64(ZERO_VAL, ST0, FP_PE_C1)
    FSTA.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fstp_m32 op=D9/3 modrm=mem [XLAT4]
    FSTD.REAL32(FP_FREE_POP, ST0, FP_PE_C1_POP)
    FSTA.REAL32.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fstp_m64 op=DD/3 modrm=mem [XLAT4]
    FSTD.REAL64(FP_FREE_POP, ST0, FP_PE_C1_POP)
    FSTA.REAL64.FDP(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fiadd_m16 op=DE/0 modrm=mem [XLAT4]
@inst fimul_m16 op=DE/1 modrm=mem [XLAT4]
@inst fisub_m16 op=DE/4 modrm=mem [XLAT4]
@inst fidiv_m16 op=DE/6 modrm=mem [XLAT4]
    TMP2 := FLD.SINT16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_fiop_tail

@inst fisubr_m16 op=DE/5 modrm=mem [XLAT4]
@inst fidivr_m16 op=DE/7 modrm=mem [XLAT4]
    TMP2 := FLD.SINT16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_fiopr_tail

@inst fiadd_m32 op=DA/0 modrm=mem [XLAT4]
@inst fimul_m32 op=DA/1 modrm=mem [XLAT4]
@inst fisub_m32 op=DA/4 modrm=mem [XLAT4]
@inst fidiv_m32 op=DA/6 modrm=mem [XLAT4]
    TMP2 := FLD.RAW32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_fiop_tail

@inst fisubr_m32 op=DA/5 modrm=mem [XLAT4]
@inst fidivr_m32 op=DA/7 modrm=mem [XLAT4]
    TMP2 := FLD.RAW32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_fiopr_tail

@inst ficom_m16 op=DE/2 modrm=mem [XLAT4]
    TMP2 := FLD.SINT16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_ficom_tail

@inst ficomp_m16 op=DE/3 modrm=mem [XLAT4]
    TMP2 := FLD.SINT16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_ficomp_tail

@inst ficom_m32 op=DA/2 modrm=mem [XLAT4]
    TMP2 := FLD.RAW32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_ficom_tail

@inst ficomp_m32 op=DA/3 modrm=mem [XLAT4]
    TMP2 := FLD.RAW32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP1 := FREADROM(FPROM(FP_ZERO))
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
[MS] -> ms_x87_ficomp_tail

@inst fild_m16 op=DF/0 modrm=mem [XLAT4]
    TMP2 := FLD.SINT16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP0 := FPREP.SINT16(ZERO_VAL, TMP2)
    ST7 := FNORM.SINT16(FP_PUSH, TMP0, FP_CLR_C1_POP)

@inst fild_m32 op=DB/0 modrm=mem [XLAT4]
    TMP2 := FLD.RAW32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP0 := FPREP.SINT32(ZERO_VAL, TMP2)
    ST7 := FNORM.SINT32(FP_PUSH, TMP0, FP_CLR_C1_POP)

@inst fild_m64 op=DF/5 modrm=mem [XLAT4]
    TMP2 := FLD.RAW64(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)
    TMP0 := FPREP.SINT64(ZERO_VAL, TMP2)
    ST7 := FNORM.SINT64(FP_PUSH, TMP0, FP_CLR_C1_POP)

@inst fist_m16 op=DF/2 modrm=mem [XLAT4]
    TMP1 := FCVT.FIX.RC16(ZERO_VAL, ST0, FP_PE_C1)
    FSTD.MANT64(ZERO_VAL, TMP1)
    FSTA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fist_m32 op=DB/2 modrm=mem [XLAT4]
    TMP1 := FCVT.FIX.RC32(ZERO_VAL, ST0, FP_PE_C1)
    FSTD.MANT64(ZERO_VAL, TMP1)
    FSTA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fistp_m16 op=DF/3 modrm=mem [XLAT4]
    TMP1 := FCVT.FIX.RC16(ZERO_VAL, ST0, FP_PE_C1)
    FSTD.MANT64(ST0, TMP1, FP_POP_SRC1, FP_STACK_POP)
    FSTA.DSZ16(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fistp_m32 op=DB/3 modrm=mem [XLAT4]
    TMP1 := FCVT.FIX.RC32(ZERO_VAL, ST0, FP_PE_C1)
    FSTD.MANT64(ST0, TMP1, FP_POP_SRC1, FP_STACK_POP)
    FSTA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fistp_m64 op=DF/7 modrm=mem [XLAT4]
    TMP1 := FCVT.FIX.RC(ZERO_VAL, ST0, FP_PE_C1)
    FSTD.MANT64(ST0, TMP1, FP_POP_SRC1, FP_STACK_POP)
    FSTA.DSZ64(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ, SEG_OVR)

@inst fld_m80 op=DB/5 modrm=mem [ENTRY] -> ms_fld_m80
@inst fstp_m80 op=DB/7 modrm=mem [ENTRY] -> ms_fstp_m80
@inst fbld_m80 op=DF/4 modrm=mem [XLAT4, MICROCODE]
    TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
[MS] -> ms_fbld_tail

@inst fbstp_m80 op=DF/6 modrm=mem [XLAT4, MICROCODE]
    TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
[MS] -> ms_fbstp_tail

@inst fnstenv_mem op=D9/6 modrm=mem [XLAT4, MICROCODE]
    TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
[MS] -> ms_fnstenv_tail

@inst fnsave_mem op=DD/6 modrm=mem [XLAT4, MICROCODE]
    TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
[MS] -> ms_fnsave_tail

@inst fldenv_mem op=D9/4 modrm=mem [XLAT4, MICROCODE]
    TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
[MS] -> ms_fldenv_tail

@inst frstor_mem op=DD/4 modrm=mem [XLAT4, MICROCODE]
    TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
[MS] -> ms_frstor_tail

@inst fxam op=D9/4 rm=5 modrm=reg [SIMPLE]
    FXAM(ZERO_VAL, ST0)

@inst fprem op=D9/7 rm=0 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
    TMP1 := FMOV(ZERO_VAL, ST1)
[MS] -> ms_fprem_tail

@inst fprem1 op=D9/6 rm=5 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
    TMP1 := FMOV(ZERO_VAL, ST1)
[MS] -> ms_fprem1_tail

@inst fscale op=D9/7 rm=5 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
    TMP1 := FMOV(ZERO_VAL, ST1)
[MS] -> ms_fscale_tail

@inst fxtract op=D9/6 rm=4 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_fxtract_tail

@inst frndint op=D9/7 rm=4 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_frndint_tail

@inst f2xm1 op=D9/6 rm=0 modrm=reg [XLAT4, MICROCODE]
    FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_f2xm1_tail

@inst fyl2x op=D9/6 rm=1 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
    TMP1 := FMOV(ZERO_VAL, ST1)
[MS] -> ms_fyl2x_tail

@inst fptan op=D9/6 rm=2 modrm=reg [XLAT4, MICROCODE]
    FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_fptan_tail

@inst fpatan op=D9/6 rm=3 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
    TMP1 := FMOV(ZERO_VAL, ST1)
[MS] -> ms_fpatan_tail

@inst fyl2xp1 op=D9/7 rm=1 modrm=reg [XLAT4, MICROCODE]
    TMP0 := FMOV(ZERO_VAL, ST0, FP_CLR_C1)
    TMP1 := FMOV(ZERO_VAL, ST1)
[MS] -> ms_fyl2xp1_tail

@inst fsincos op=D9/7 rm=3 modrm=reg [XLAT4, MICROCODE]
    FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_fsincos_tail

@inst fsin op=D9/7 rm=6 modrm=reg [XLAT4, MICROCODE]
    FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_fsin_tail

@inst fcos op=D9/7 rm=7 modrm=reg [XLAT4, MICROCODE]
    FMOV(ZERO_VAL, ST0, FP_CLR_C1)
[MS] -> ms_fcos_tail

; ==========================================================================
; MSROM routines (ms_x87_env.asm)
; ==========================================================================

; =============================================================================
; Clean-room x87 Control, Environment, Extended-80 & BCD MSROM Flows
; =============================================================================
; Implements:
;   - ms_fninit_tail    : FNINIT (DB E3)
;   - ms_fld_m80        : FLD m80real (DB /5)
;   - ms_fstp_m80       : FSTP m80real (DB /7)
;   - ms_fnstenv_tail   : FNSTENV (D9 /6)
;   - ms_fnsave_tail    : FNSAVE (DD /6)
;   - ms_fldenv_tail    : FLDENV (D9 /4)
;   - ms_frstor_tail    : FRSTOR (DD /4)
;   - ms_fbld_tail      : FBLD m80bcd (DF /4)
;   - ms_fbstp_tail     : FBSTP m80bcd (DF /6)
;
; Written strictly from IA-32 Vol. 1/2 x87 architecture and z86 RTL contracts.

.const FP_RESET_CW        = 0x037F
.const FP_MASK_FFFF       = 0x0000FFFF
.const FP_MASK_FFFF0000   = 0xFFFF0000
.const FP_MASK_07FF       = 0x000007FF
.const FP_CONST_1E9       = 1000000000
.const FP_BCD_INDEF_HI32  = 0xC0000000
.const FP_BCD_EXP_LIMIT   = 0x0001003C   ; bias 0xFFFF + 61 (2^61 > 10^18, < 2^63)

; -----------------------------------------------------------------------------
; FNINIT (DB E3) — entered from xlat_x87.asm with TMP0=0xFFFF, TMP1=0x037F, TMP2=32
; -----------------------------------------------------------------------------
ms_fninit_tail:
    MOVETOCREG(CR_FP_VALID_PHYS, TMP0)
    MOVETOCREG(CR_FP_CW, TMP1)
    FP_IP_STATE := WUCONCAT.DSZ32(ZERO, ZERO)
    WRSEGFLD(ZERO, SEG_FIELD.FP_FCS, SEG_LINSEG)
    WRSEGFLD(ZERO, SEG_FIELD.FP_FDS, SEG_LINSEG)
    MOVETOCREG(CR_FP_OPCODE, ZERO)
    MOVETOCREG(CR_FP_DP_CMD, TMP2)
    [EOM] FSW := MOVE.DSZ16(ZERO, ZERO)

; -----------------------------------------------------------------------------
; FLD m80real (DB /5) — direct microcode entry
; -----------------------------------------------------------------------------
ms_fld_m80:
    [BOM] TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP2 := ADD.DSZ32(TMPB, #8)
    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    SET_FP_DP(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    [EOM] ST7 := WUMERGE.SIGNEXP17(TMP1, TMP0, FP_PUSH, FP_CLR_C1_POP)

; -----------------------------------------------------------------------------
; FSTP m80real (DB /7) — direct microcode entry
; -----------------------------------------------------------------------------
ms_fstp_m80:
    [BOM] TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP2 := ADD.DSZ32(TMPB, #8)
    TMP3 := ADD.DSZ32(TMPB, #9)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMP3, OA_ASZ, SEG_OVR)
    FSTD.MANT64(ZERO, ST0)
    FSTA.MANT64(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    FSTD.SEXPT16(FP_FREE_POP, ST0, FP_CLR_C1_POP)
    [EOM] FSTA.SEXPT16.FDP(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)

; -----------------------------------------------------------------------------
; FNSTENV (D9 /6) and FNSAVE (DD /6) — entered with TMPB = EA
; -----------------------------------------------------------------------------
ms_fnstenv_tail:
    TMPC := MOVE.DSZ32(ZERO, ZERO)
    U_JMP_NT(ms_env_store_common)

ms_fnsave_tail:
    TMPC := MOVE.DSZ32(ZERO, #1)

ms_env_store_common:
    ; Compute slot_bytes (TMP7 = 2 or 4) and env_bytes (TMP8 = 14 or 28) from macro OPSZ
    TMP6 := SUB.DSZ?(ZERO, #1, OA_DSZ)
    TMP6 := SHR.DSZ32(TMP6, #16)
    TMP7 := AND.DSZ32(TMP6, #2)
    TMP7 := ADD.DSZ32(TMP7, #2)
    TMP8 := ADD.DSZ32(TMP7, TMP7)
    TMP8 := ADD.DSZ32(TMP8, TMP7)
    TMP8 := ADD.DSZ32(TMP8, TMP8)
    TMP8 := ADD.DSZ32(TMP8, TMP7)

    ; Probe first and last byte for cross-page #PF atomicity
    TMP9 := SUB.DSZ32(TMP8, #1)
    U_JCC_T.Z(TMPC, ms_env_store_probe)
    TMP9 := ADD.DSZ32(TMP9, #80)
ms_env_store_probe:
    TMP9 := ADD.DSZ32(TMPB, TMP9)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMP9, OA_ASZ, SEG_OVR)

    ; Reconstruct 16-bit FTW in TMP4 from physical occupancy (CREG 0x1A3) + ST0..ST7
    TMP1 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP1, #11)
    TMP2 := AND.DSZ32(TMP2, #7)             ; TOP
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)       ; 8-bit physical occupancy
    TMP5 := SHL.DSZ32(TMP3, #8)
    TMP3 := OR.DSZ32(TMP3, TMP5)
    TMP3 := SHR.DSZ32(TMP3, TMP2)           ; bit i = occ[(TOP + i) & 7]
    TMP4 := MOVE.DSZ32(ZERO, ZERO)

    TMP5 := FCALCTW(TMP3, ST0)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST1)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST2)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST3)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST4)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST5)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST6)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP3 := SHR.DSZ32(TMP3, #1)

    TMP5 := FCALCTW(TMP3, ST7)
    TMP5 := SHL.DSZ32(TMP5, #6)
    TMP4 := SHR.DSZ32(TMP4, #2)
    TMP4 := OR.DSZ32(TMP4, TMP5)

    ; Rotate 16-bit logical FTW left by 2*TOP -> physical FTW
    TMP2 := ADD.DSZ32(TMP2, TMP2)
    TMP5 := SHL.DSZ32(TMP4, TMP2)
    TMP4 := SHR.DSZ32(TMP5, #16)
    TMP4 := OR.DSZ32(TMP4, TMP5)
    TMP4 := AND.DSZ32(TMP4, CROM(FP_MASK_FFFF))

    ; Store slots 0..2: FCW, FSW, FTW (upper 16b = 0xFFFF in 32-bit mode)
    TMPA := MOVE.DSZ32(ZERO, TMPB)
    TMP0 := MOVEFROMCREG(CR_FP_CW)
    TMP0 := OR.DSZ32(TMP0, CROM(FP_MASK_FFFF0000))
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP1 := OR.DSZ32(TMP1, CROM(FP_MASK_FFFF0000))
    STRD.DSZ32(ZERO, TMP1)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP4 := OR.DSZ32(TMP4, CROM(FP_MASK_FFFF0000))
    STRD.DSZ32(ZERO, TMP4)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    ; Branch on Protected Mode (0) vs Real/VM86 (1)
    TMP0 := PSELECT_PM(ZERO, #1)
    U_JCC_N.NZ(TMP0, ms_env_store_rm)

    ; Protected Mode slots 3..6: FIP, (FOP<<16)|FCS, FDP, 0xFFFF0000|FDS
    TMP0 := INTEXTRACT.HI32(FP_IP_STATE, ZERO)
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP0 := MOVEFROMCREG(CR_FP_OPCODE)
    TMP0 := AND.DSZ32(TMP0, CROM(FP_MASK_07FF))
    TMP0 := SHL.DSZ32(TMP0, #16)
    TMP1 := RDSEGFLD(SEG_FIELD.FP_FCS, SEG_FIELD.FP_FCS, SEG_LINSEG)
    TMP0 := OR.DSZ32(TMP0, TMP1)
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP0 := MOVEFROMCREG(CR_FP_DP)
    TMP1 := RDSEGFLD(SEG_FIELD.FP_DBASE, SEG_FIELD.FP_DBASE, SEG_LINSEG)
    TMP0 := SUB.DSZ32(TMP0, TMP1)
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP0 := RDSEGFLD(SEG_FIELD.FP_FDS, SEG_FIELD.FP_FDS, SEG_LINSEG)
    TMP0 := OR.DSZ32(TMP0, CROM(FP_MASK_FFFF0000))
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)
    U_JMP_NT(ms_env_store_after_slots)

ms_env_store_rm:
    ; Real / VM86 slots 3..6 using 20/32-bit linear IP and linear DP
    TMP0 := RDSEGFLD(SEG_FIELD.FP_FCS, SEG_FIELD.FP_FCS, SEG_LINSEG)
    TMP0 := SHL.DSZ32(TMP0, #4)
    TMP1 := INTEXTRACT.HI32(FP_IP_STATE, ZERO)
    TMP2 := ADD.DSZ32(TMP0, TMP1)           ; lin_ip
    TMP0 := AND.DSZ32(TMP2, CROM(FP_MASK_FFFF))
    TMP0 := OR.DSZ32(TMP0, CROM(FP_MASK_FFFF0000))
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP0 := SHR.DSZ32(TMP2, #16)
    TMP0 := SHL.DSZ32(TMP0, #12)
    TMP1 := MOVEFROMCREG(CR_FP_OPCODE)
    TMP1 := AND.DSZ32(TMP1, CROM(FP_MASK_07FF))
    TMP0 := OR.DSZ32(TMP0, TMP1)
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP2 := MOVEFROMCREG(CR_FP_DP)       ; lin_dp
    TMP0 := AND.DSZ32(TMP2, CROM(FP_MASK_FFFF))
    TMP0 := OR.DSZ32(TMP0, CROM(FP_MASK_FFFF0000))
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

    TMP0 := SHR.DSZ32(TMP2, #16)
    TMP0 := SHL.DSZ32(TMP0, #12)
    STRD.DSZ32(ZERO, TMP0)
    STA.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, TMP7)

ms_env_store_after_slots:
    U_JCC_T.NZ(TMPC, ms_fnsave_regs)
    ; FNSTENV: mask all 6 exception bits in FCW
    TMP0 := MOVEFROMCREG(CR_FP_CW)
    TMP0 := OR.DSZ32(TMP0, #0x3F)
    MOVETOCREG(CR_FP_CW, TMP0)
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

ms_fnsave_regs:
    ; FNSAVE: store ST0..ST7 at TMPA (= TMPB + env_bytes) then FNINIT
    FSTD.MANT64(ZERO, ST0)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST0)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST1)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST1)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST2)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST2)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST3)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST3)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST4)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST4)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST5)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST5)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST6)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST6)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #10)

    FSTD.MANT64(ZERO, ST7)
    FSTA.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMP2 := ADD.DSZ32(TMPA, #8)
    FSTD.SEXPT16(ZERO, ST7)
    FSTA.SEXPT16(ZERO_OFFSET, TMP2, OA_ASZ, SEG_OVR)

    ; Reset FPU state via ms_fninit_tail
    TMP0 := MOVE.DSZ16(#-1, F_SYS)
    TMP1 := MOVE.DSZ16(CROM(FP_RESET_CW))
    TMP2 := MOVE.DSZ8(#32)
    U_JMP_NT(ms_fninit_tail)

; -----------------------------------------------------------------------------
; FLDENV (D9 /4) and FRSTOR (DD /4) — entered with TMPB = EA
; -----------------------------------------------------------------------------
ms_fldenv_tail:
    TMPC := MOVE.DSZ32(ZERO, ZERO)
    U_JMP_NT(ms_env_load_common)

ms_frstor_tail:
    TMPC := MOVE.DSZ32(ZERO, #1)

ms_env_load_common:
    ; Compute slot_bytes (TMP7 = 2 or 4) and env_bytes (TMP8 = 14 or 28)
    TMP6 := SUB.DSZ?(ZERO, #1, OA_DSZ)
    TMP6 := SHR.DSZ32(TMP6, #16)
    TMP7 := AND.DSZ32(TMP6, #2)
    TMP7 := ADD.DSZ32(TMP7, #2)
    TMP8 := ADD.DSZ32(TMP7, TMP7)
    TMP8 := ADD.DSZ32(TMP8, TMP7)
    TMP8 := ADD.DSZ32(TMP8, TMP8)
    TMP8 := ADD.DSZ32(TMP8, TMP7)

    ; Probe first and last byte before mutating FPU state
    TMP9 := SUB.DSZ32(TMP8, #1)
    U_JCC_T.Z(TMPC, ms_env_load_probe)
    TMP9 := ADD.DSZ32(TMP9, #80)
ms_env_load_probe:
    TMP9 := ADD.DSZ32(TMPB, TMP9)
    CHECK_READ.DSZ8(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    CHECK_READ.DSZ8(ZERO_OFFSET, TMP9, OA_ASZ, SEG_OVR)

    ; Load 7 environment slots into TMP0..TMP5, TMP9
    TMPA := MOVE.DSZ32(ZERO, TMPB)
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FCW
    TMPA := ADD.DSZ32(TMPA, TMP7)
    TMP1 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FSW
    TMPA := ADD.DSZ32(TMPA, TMP7)
    TMP2 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FTW
    TMPA := ADD.DSZ32(TMPA, TMP7)
    TMP3 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FIP / ip_lo
    TMPA := ADD.DSZ32(TMPA, TMP7)
    TMP4 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FOP|FCS / ip_hi|FOP
    TMPA := ADD.DSZ32(TMPA, TMP7)
    TMP5 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FDP / dp_lo
    TMPA := ADD.DSZ32(TMPA, TMP7)
    TMP9 := LOAD.OPSZ(ZERO_OFFSET, TMPA, OA_DSZ_ASZ, SEG_OVR)  ; FDS / dp_hi
    TMPA := ADD.DSZ32(TMPA, TMP7)

    ; For FRSTOR, reset RfRAT to identity before writing ST0..ST7
    U_JCC_T.Z(TMPC, ms_env_load_cw_sw)
    TMPD := MOVE.DSZ16(#-1, F_SYS)
    MOVETOCREG(CR_FP_VALID_PHYS, TMPD)

ms_env_load_cw_sw:
    ; Write FCW before FSW so FSW normalizes ES/B against new FCW and updates TOP
    MOVETOCREG(CR_FP_CW, TMP0)
    FSW := MOVE.DSZ16(ZERO, TMP1)

    ; Branch on Protected Mode (0) vs Real/VM86 (1)
    TMPD := PSELECT_PM(ZERO, #1)
    U_JCC_N.NZ(TMPD, ms_env_load_rm)

    ; Protected Mode pointers
    FP_IP_STATE := WUCONCAT.DSZ32(TMP3, ZERO)
    TMPD := AND.DSZ32(TMP4, CROM(FP_MASK_FFFF))
    WRSEGFLD(TMPD, SEG_FIELD.FP_FCS, SEG_LINSEG)
    TMPD := SHR.DSZ32(TMP4, #16)
    TMPD := AND.DSZ32(TMPD, CROM(FP_MASK_07FF))
    MOVETOCREG(CR_FP_OPCODE, TMPD)
    MOVETOCREG(CR_FP_DP, TMP5)
    WRSEGFLD(ZERO, SEG_FIELD.FP_DBASE, SEG_LINSEG)
    TMPD := AND.DSZ32(TMP9, CROM(FP_MASK_FFFF))
    WRSEGFLD(TMPD, SEG_FIELD.FP_FDS, SEG_LINSEG)
    U_JMP_NT(ms_env_load_after_ptrs)

ms_env_load_rm:
    ; Real / VM86 pointers
    TMPD := SHR.DSZ32(TMP4, #12)
    TMPD := SHL.DSZ32(TMPD, #16)
    TMP3 := AND.DSZ32(TMP3, CROM(FP_MASK_FFFF))
    TMPD := OR.DSZ32(TMPD, TMP3)
    FP_IP_STATE := WUCONCAT.DSZ32(TMPD, ZERO)
    WRSEGFLD(ZERO, SEG_FIELD.FP_FCS, SEG_LINSEG)
    TMPD := AND.DSZ32(TMP4, CROM(FP_MASK_07FF))
    MOVETOCREG(CR_FP_OPCODE, TMPD)
    TMPD := SHR.DSZ32(TMP9, #12)
    TMPD := SHL.DSZ32(TMPD, #16)
    TMP5 := AND.DSZ32(TMP5, CROM(FP_MASK_FFFF))
    TMPD := OR.DSZ32(TMPD, TMP5)
    MOVETOCREG(CR_FP_DP, TMPD)
    WRSEGFLD(ZERO, SEG_FIELD.FP_DBASE, SEG_LINSEG)
    WRSEGFLD(ZERO, SEG_FIELD.FP_FDS, SEG_LINSEG)

ms_env_load_after_ptrs:
    U_JCC_T.Z(TMPC, ms_env_load_ftw)

    ; FRSTOR: load ST0..ST7 from TMPA (= TMPB + env_bytes)
    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST0 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST1 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST2 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST3 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST4 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST5 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST6 := WUMERGE.SIGNEXP17(TMP1, TMP0)
    TMPA := ADD.DSZ32(TMPA, #10)

    TMP0 := FLD.MANT64(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPD := ADD.DSZ32(TMPA, #8)
    TMP1 := FLD.SEXPT16(ZERO_OFFSET, TMPD, OA_ASZ, SEG_OVR)
    ST7 := WUMERGE.SIGNEXP17(TMP1, TMP0)

ms_env_load_ftw:
    ; Write FTW LAST so ST0..ST7 writes never override empty tags
    MOVETOCREG(CR_FP_VALID_PHYS, TMP2)
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; -----------------------------------------------------------------------------
; FBLD m80bcd (DF /4) — entered with TMPB = EA
; -----------------------------------------------------------------------------
ms_fbld_tail:
    TMP3 := ADD.DSZ32(TMPB, #9)
    CHECK_READ.DSZ8(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    CHECK_READ.DSZ8(ZERO_OFFSET, TMP3, OA_ASZ, SEG_OVR)
    TMP0 := LOAD.DSZ32(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    TMP3 := ADD.DSZ32(TMPB, #4)
    TMP1 := LOAD.DSZ32(ZERO_OFFSET, TMP3, OA_ASZ, SEG_OVR)
    TMP3 := ADD.DSZ32(TMPB, #8)
    TMP2 := LOAD.DSZ16(ZERO_OFFSET, TMP3, OA_ASZ, SEG_OVR)
    SET_FP_DP(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)

    ; Top 9 digits (d17..d9) into TMP3 (max 999,999,999 < 2^30)
    TMP3 := SHR.DSZ32(TMP2, #4)
    TMP3 := AND.DSZ32(TMP3, #0xF)           ; d17
    TMP4 := SHL.DSZ32(TMP3, #3)
    TMP3 := ADD.DSZ32(TMP3, TMP3)
    TMP3 := ADD.DSZ32(TMP3, TMP4)           ; d17 * 10
    TMP4 := AND.DSZ32(TMP2, #0xF)           ; d16
    TMP3 := ADD.DSZ32(TMP3, TMP4)           ; d17*10 + d16

    TMP5 := MOVE.DSZ32(ZERO, TMP1)          ; d15..d8
    TMP6 := MOVE.DSZ32(ZERO, #7)            ; 7 nibbles: d15..d9
ms_fbld_hi_loop:
    TMP4 := SHL.DSZ32(TMP3, #3)
    TMP3 := ADD.DSZ32(TMP3, TMP3)
    TMP3 := ADD.DSZ32(TMP3, TMP4)           ; TMP3 *= 10
    TMP4 := SHR.DSZ32(TMP5, #28)
    TMP3 := ADD.DSZ32(TMP3, TMP4)
    TMP5 := SHL.DSZ32(TMP5, #4)
    TMP6 := SUB.DSZ32(TMP6, #1)
    U_JCC_T.NZ(TMP6, ms_fbld_hi_loop)

    ; Bottom 9 digits (d8..d0) into TMP4 (d8 = TMP1[3:0], d7..d0 = TMP0)
    TMP4 := AND.DSZ32(TMP1, #0xF)
    TMP5 := MOVE.DSZ32(ZERO, TMP0)
    TMP6 := MOVE.DSZ32(ZERO, #8)
ms_fbld_lo_loop:
    TMP7 := SHL.DSZ32(TMP4, #3)
    TMP4 := ADD.DSZ32(TMP4, TMP4)
    TMP4 := ADD.DSZ32(TMP4, TMP7)           ; TMP4 *= 10
    TMP7 := SHR.DSZ32(TMP5, #28)
    TMP4 := ADD.DSZ32(TMP4, TMP7)
    TMP5 := SHL.DSZ32(TMP5, #4)
    TMP6 := SUB.DSZ32(TMP6, #1)
    U_JCC_T.NZ(TMP6, ms_fbld_lo_loop)

    ; Combine exact FP value: hi9 * 10^9 + lo9 (exact < 2^60), attach sign bit
    TMP5 := FPREP.SINT32(ZERO, TMP3)
    TMP5 := FNORM.SINT32(ZERO, TMP5)
    TMP6 := FPREP.SINT32(ZERO, TMP4)
    TMP6 := FNORM.SINT32(ZERO, TMP6)
    TMP7 := FREADROM(FPROM(FP_1E9))
    TMP5 := FMUL.TRUNC67(TMP5, TMP7)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)
    TMP8 := SHR.DSZ32(TMP2, #15)
    TMP5 := WUINSERT.SIGN(TMP5, TMP8)
    [EOM] ST7 := FMOV(FP_PUSH_FBLD, TMP5, FP_CLR_C1_POP)

; -----------------------------------------------------------------------------
; FBSTP m80bcd (DF /6) — entered with TMPB = EA
; -----------------------------------------------------------------------------
ms_fbstp_tail:
    TMP3 := ADD.DSZ32(TMPB, #9)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMP3, OA_ASZ, SEG_OVR)

    ; Check ST0 occupancy (#IS stack underflow)
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP3 := SHR.DSZ32(TMP3, TMP2)
    TMP3 := AND.DSZ32(TMP3, #1)
    U_JCC_T.Z(TMP3, ms_fbstp_is_empty)

    TMP0 := FMOV(ZERO, ST0)
    TMP9 := FPEXTRACT_SIGN(TMP0, ZERO)
    TMP1 := FPORDATATYPE(TMP0, TMP0)
    TMP2 := AND.DSZ32(TMP1, #0x1B)          ; Inf | Unnorm | SNaN | QNaN
    U_JCC_T.NZ(TMP2, ms_fbstp_indef)
    TMP2 := AND.DSZ32(TMP1, #0x04)          ; Zero (+0 or -0)
    U_JCC_T.NZ(TMP2, ms_fbstp_zero)

    ; Guard exponent < 2^61 so FCVT.FIX.RC never triggers 0D55 assist
    TMP2 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP3 := SUB.DSZ32(TMP2, CROM(FP_BCD_EXP_LIMIT))
    U_JCC_T.AE(TMP3, ms_fbstp_indef)

    ; Round under FCW.RC to signed 64-bit integer + capture C1/PE local flags
    TMP3 := FCVT.FIX.RC(ZERO, TMP0)
    TMPC := FPEXTRACT_FLAGS(TMP3, ZERO)
    TMP4 := INTEXTRACT.UP32(TMP3, ZERO)     ; signed_q64[63:32]
    TMP5 := INTEXTRACT.HI32(TMP3, ZERO)
    TMP6 := SHR.DSZ32(TMP3, #3)
    TMP5 := SHL.DSZ32(TMP5, #29)
    TMP5 := OR.DSZ32(TMP5, TMP6)            ; signed_q64[31:0]

    ; Take 64-bit absolute value if negative (TMP4[31] == 1)
    TMP6 := SHR.DSZ32(TMP4, #31)
    U_JCC_T.Z(TMP6, ms_fbstp_pos)
    TMP5 := SUB.DSZ32(ZERO, TMP5)
    TMP4 := XOR.DSZ32(TMP4, #-1)
    U_JCC_T.NZ(TMP5, ms_fbstp_pos)
    TMP4 := ADD.DSZ32(TMP4, #1)
ms_fbstp_pos:
    ; Exact 64b / 10^9 via 32-step restoring shift-subtract (TMP4 < 2^29 < 10^9 -> no overflow).
    ; Result: TMP6 = top9 (mag / 10^9), TMP4 = bot9 (mag % 10^9).
    TMP6 := MOVE.DSZ32(ZERO, ZERO)          ; quotient = top9
    TMP8 := MOVE.DSZ32(ZERO, #32)
ms_fbstp_div1e9_loop:
    TMP7 := SHR.DSZ32(TMP5, #31)            ; carry bit from lo[31]
    TMP4 := SHL.DSZ32(TMP4, #1)
    TMP4 := OR.DSZ32(TMP4, TMP7)
    TMP5 := SHL.DSZ32(TMP5, #1)
    TMP6 := SHL.DSZ32(TMP6, #1)
    TMP7 := SUB.DSZ32(TMP4, CROM(FP_CONST_1E9))
    U_JCC_T.B(TMP7, ms_fbstp_div1e9_next)
    TMP4 := MOVE.DSZ32(ZERO, TMP7)
    TMP6 := OR.DSZ32(TMP6, #1)
ms_fbstp_div1e9_next:
    TMP8 := SUB.DSZ32(TMP8, #1)
    U_JCC_T.NZ(TMP8, ms_fbstp_div1e9_loop)

    ; Range check: mag >= 10^18 iff top9 (TMP6) >= 10^9
    TMP7 := SUB.DSZ32(TMP6, CROM(FP_CONST_1E9))
    U_JCC_T.AE(TMP7, ms_fbstp_indef)

    ; Pack 9 BCD bytes (digits 0..17) from cur=TMP4 (bot9) then TMP6 (top9) using
    ; Hacker's Delight exact unsigned divu10 (zero U_DIV / U_MUL).
    TMPA := MOVE.DSZ32(ZERO, TMPB)
    TMP8 := MOVE.DSZ32(ZERO, ZERO)          ; byte index 0..8
ms_fbstp_byte_loop:
    ; Low nibble d0 = TMP4 % 10, TMP4 /= 10
    TMP5 := SHR.DSZ32(TMP4, #1)
    TMP7 := SHR.DSZ32(TMP4, #2)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP7 := SHR.DSZ32(TMP5, #4)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP7 := SHR.DSZ32(TMP5, #8)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP7 := SHR.DSZ32(TMP5, #16)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP5 := SHR.DSZ32(TMP5, #3)             ; q = TMP5
    TMP7 := SHL.DSZ32(TMP5, #2)
    TMP7 := ADD.DSZ32(TMP7, TMP5)
    TMP7 := ADD.DSZ32(TMP7, TMP7)           ; 10*q
    TMP7 := SUB.DSZ32(TMP4, TMP7)           ; r = n - 10*q
    TMP4 := MOVE.DSZ32(ZERO, TMP5)          ; cur = q
    TMP5 := SUB.DSZ32(TMP7, #10)
    U_JCC_T.B(TMP5, ms_fbstp_d0_ok)
    TMP4 := ADD.DSZ32(TMP4, #1)
    TMP7 := MOVE.DSZ32(ZERO, TMP5)
ms_fbstp_d0_ok:
    TMPD := MOVE.DSZ32(ZERO, TMP7)          ; save d0 in TMPD

    ; Between digit 8 and digit 9 (byte_idx == 4), switch cur from bot9 to top9 (TMP6)
    TMP5 := SUB.DSZ32(TMP8, #4)
    U_JCC_T.NZ(TMP5, ms_fbstp_hi_nibble)
    TMP4 := MOVE.DSZ32(ZERO, TMP6)

ms_fbstp_hi_nibble:
    ; High nibble d1 = TMP4 % 10, TMP4 /= 10
    TMP5 := SHR.DSZ32(TMP4, #1)
    TMP7 := SHR.DSZ32(TMP4, #2)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP7 := SHR.DSZ32(TMP5, #4)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP7 := SHR.DSZ32(TMP5, #8)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP7 := SHR.DSZ32(TMP5, #16)
    TMP5 := ADD.DSZ32(TMP5, TMP7)
    TMP5 := SHR.DSZ32(TMP5, #3)
    TMP7 := SHL.DSZ32(TMP5, #2)
    TMP7 := ADD.DSZ32(TMP7, TMP5)
    TMP7 := ADD.DSZ32(TMP7, TMP7)
    TMP7 := SUB.DSZ32(TMP4, TMP7)
    TMP4 := MOVE.DSZ32(ZERO, TMP5)
    TMP5 := SUB.DSZ32(TMP7, #10)
    U_JCC_T.B(TMP5, ms_fbstp_d1_ok)
    TMP4 := ADD.DSZ32(TMP4, #1)
    TMP7 := MOVE.DSZ32(ZERO, TMP5)
ms_fbstp_d1_ok:
    TMP7 := SHL.DSZ32(TMP7, #4)
    TMPD := OR.DSZ32(TMPD, TMP7)
    STRD.DSZ32(ZERO, TMPD)
    STA.DSZ8(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPA, #1)
    TMP8 := ADD.DSZ32(TMP8, #1)
    TMP5 := SUB.DSZ32(TMP8, #9)
    U_JCC_T.B(TMP5, ms_fbstp_byte_loop)

    ; Byte 9: sign byte (0x80 if negative else 0x00)
    TMP5 := SHL.DSZ32(TMP9, #7)
    STRD.DSZ32(ZERO, TMP5)
    STA.DSZ8(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    SET_FP_DP(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    SINK := WUINSERT.FLAGS(ZERO, TMPC, FP_PE_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fbstp_zero:
    STRD.DSZ32(ZERO, ZERO)
    STA.DSZ32(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPB, #4)
    STRD.DSZ32(ZERO, ZERO)
    STA.DSZ32(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPB, #8)
    TMP5 := SHL.DSZ32(TMP9, #15)
    STRD.DSZ32(ZERO, TMP5)
    STA.DSZ16(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    SET_FP_DP(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fbstp_is_empty:
    FSW := OR.DSZ16(FSW, #0x41)             ; IE | SF
    U_JMP_NT(ms_fbstp_indef_check)

ms_fbstp_indef:
    FSW := OR.DSZ16(FSW, #0x01)             ; IE

ms_fbstp_indef_check:
    SET_FP_DP(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C1) ; clear C1
    TMP0 := MOVEFROMCREG(CR_FP_CW)
    TMP0 := AND.DSZ32(TMP0, #1)             ; FCW.IM
    U_JCC_T.Z(TMP0, ms_fbstp_unmasked)
    ; Masked: store BCD indefinite 00..00 C0 FF FF and pop ST0
    STRD.DSZ32(ZERO, ZERO)
    STA.DSZ32(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPB, #4)
    TMP1 := MOVE.DSZ32(ZERO, CROM(FP_BCD_INDEF_HI32))
    STRD.DSZ32(ZERO, TMP1)
    STA.DSZ32(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    TMPA := ADD.DSZ32(TMPB, #8)
    TMP1 := MOVE.DSZ16(#-1, F_SYS)
    STRD.DSZ32(ZERO, TMP1)
    STA.DSZ16(ZERO_OFFSET, TMPA, OA_ASZ, SEG_OVR)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fbstp_unmasked:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; ==========================================================================
; MSROM routines (ms_x87_arith.asm)
; ==========================================================================

; =============================================================================
; Clean-room x87 Integer-Memory Arithmetic, Compare & Rounding/Scaling MSROM
; =============================================================================
; Implements:
;   - ms_x87_fiop_tail   : FIADD / FIMUL / FISUB / FIDIV m16/m32
;   - ms_x87_fiopr_tail  : FISUBR / FIDIVR m16/m32
;   - ms_x87_ficom_tail  : FICOM m16/m32
;   - ms_x87_ficomp_tail : FICOMP m16/m32
;   - ms_frndint_tail    : FRNDINT (D9 FC)
;   - ms_fxtract_tail    : FXTRACT (D9 F4)
;   - ms_fscale_tail     : FSCALE (D9 FD)
;   - ms_fprem_tail      : FPREM (D9 F8)
;   - ms_fprem1_tail     : FPREM1 (D9 F5)
;
; Written strictly from IA-32 Vol. 1/2 x87 architecture and z86 RTL contracts.

.const FP_EXP_BIAS        = 0x0000FFFF
.const FP_EXP_EXT_MIN     = 0x0000C001
.const FP_EXP_2POW63      = 0x0001003E   ; bias 0xFFFF + 63
.const FP_EXP_2POW18      = 0x00010011   ; bias 0xFFFF + 18
.const FP_EXP_MAX_INT     = 0x0001FFFE   ; guaranteed overflow for FPNORM.RC64
.const FP_SCALE_CLAMP     = 40000        ; > 32768 -> guaranteed #O or #U

; -----------------------------------------------------------------------------
; FIADD / FIMUL / FISUB / FIDIV / FISUBR / FIDIVR / FICOM / FICOMP (straight-line)
; Entered from xlat_x87.asm with TMP1=FP_ZERO, TMP0=FPREP.SINT32(mem_int)
; -----------------------------------------------------------------------------
ms_x87_fiop_tail:
    TMP0 := FNORM.SINT32(TMP1, TMP0)
    [EOM] ST0 := FPALU.MGRP0(ST0, TMP0, FP_CHK_ST0_BIN, OA_OP, FP_PE_C1_POP)

ms_x87_fiopr_tail:
    TMP0 := FNORM.SINT32(TMP1, TMP0)
    [EOM] ST0 := FPALU.MGRP0(TMP0, ST0, FP_CHK_ST0, OA_OP, FP_PE_C1_POP)

ms_x87_ficom_tail:
    TMP0 := FNORM.SINT32(TMP1, TMP0)
    [EOM] FCOMPARE.X87(ST0, TMP0, FP_CMP_CC)

ms_x87_ficomp_tail:
    TMP0 := FNORM.SINT32(TMP1, TMP0)
    [EOM] FCOMPARE.X87(ST0, TMP0, FP_POP_SRC1, FP_CMP_CC_POP)

; -----------------------------------------------------------------------------
; FRNDINT (D9 FC) — entered with TMP0 = ST0 (env_reg + C1 cleared in XLAT)
; -----------------------------------------------------------------------------
ms_frndint_tail:
    ; Check ST0 occupancy (#IS)
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP3 := SHR.DSZ32(TMP3, TMP2)
    TMP3 := AND.DSZ32(TMP3, #1)
    U_JCC_T.Z(TMP3, ms_frndint_empty)

    TMP1 := FPORDATATYPE(TMP0, TMP0)
    ; Unnormal -> #IA
    TMP2 := AND.DSZ32(TMP1, #0x08)
    U_JCC_T.NZ(TMP2, ms_frndint_ia)
    ; NaN (0x01 QNaN, 0x03 SNaN) -> quiet via FPNORM.RC64
    TMP2 := AND.DSZ32(TMP1, #0x01)
    U_JCC_T.NZ(TMP2, ms_frndint_nan)
    ; Zero (0x04) or Inf (0x10) -> unchanged
    TMP2 := AND.DSZ32(TMP1, #0x14)
    U_JCC_T.NZ(TMP2, ms_frndint_done)
    ; Denormal (0x20): check unmasked #DE before modifying ST0
    TMP2 := AND.DSZ32(TMP1, #0x20)
    U_JCC_T.Z(TMP2, ms_frndint_normal)
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x02)          ; FCW.DM
    U_JCC_T.Z(TMP3, ms_frndint_done)
    U_JMP_NT(ms_frndint_round)

ms_frndint_normal:
    ; If |x| >= 2^63 (exp17 >= 0x1003E), already an exact integer
    TMP2 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP3 := SUB.DSZ32(TMP2, CROM(FP_EXP_2POW63))
    U_JCC_T.AE(TMP3, ms_frndint_done)

ms_frndint_round:
    ; For |x| < 2^63: magic = copysign(2^63, x); (x + magic) under FCW.RC has ULP = 1.0,
    ; yielding exact rounded integer + exact PE/C1! Subtracting magic cancels exactly.
    TMP2 := FREADROM(FPROM(FP_TWO_POW_63))
    TMP2 := WUMERGE.SIGN(TMP0, TMP2)
    TMP3 := FADD.RC64(TMP0, TMP2, FP_PE_C1)    ; publishes PE + C1 under FCW.RC
    TMP3 := FSUB.RC64(TMP3, TMP2)
    TMP3 := WUMERGE.SIGN(TMP0, TMP3)        ; preserve sign of +/-0.0
    [EOM] ST0 := FMOV(ZERO, TMP3)

ms_frndint_nan:
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP0, FP_PE_C1)

ms_frndint_empty:
    FSW := OR.DSZ16(FSW, #0x41)             ; IE | SF
    U_JMP_NT(ms_frndint_ia_masked)

ms_frndint_ia:
    FSW := OR.DSZ16(FSW, #0x01)             ; IE
ms_frndint_ia_masked:
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x01)
    U_JCC_T.Z(TMP3, ms_frndint_done)
    TMP2 := FREADROM(FPROM(FP_QNAN_IND))
    [EOM] ST0 := FMOV(ZERO, TMP2)

ms_frndint_done:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; -----------------------------------------------------------------------------
; FXTRACT (D9 F4) — entered with TMP0 = ST0
; Result: ST1 = unbiased exponent (FP), ST0 = significand in [1.0, 2.0) w/ sign
; -----------------------------------------------------------------------------
ms_fxtract_tail:
    ; Check ST0 occupancy (underflow) and ST7 occupancy (overflow)
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)             ; TOP
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_fxtract_is_uf)
    TMP5 := SUB.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)             ; (TOP - 1) & 7 = ST7
    TMP4 := SHR.DSZ32(TMP3, TMP5)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.NZ(TMP4, ms_fxtract_is_of)

    TMP1 := FPORDATATYPE(TMP0, TMP0)
    TMP2 := AND.DSZ32(TMP1, #0x08)          ; Unnormal -> #IA
    U_JCC_T.NZ(TMP2, ms_fxtract_ia)
    TMP2 := AND.DSZ32(TMP1, #0x01)          ; NaN
    U_JCC_T.NZ(TMP2, ms_fxtract_nan)
    TMP2 := AND.DSZ32(TMP1, #0x04)          ; Zero -> ST1=-Inf, ST0=+/-0, ZE=1
    U_JCC_T.NZ(TMP2, ms_fxtract_zero)
    TMP2 := AND.DSZ32(TMP1, #0x10)          ; Inf -> ST1=+Inf, ST0=+/-Inf
    U_JCC_T.NZ(TMP2, ms_fxtract_inf)
    TMP2 := AND.DSZ32(TMP1, #0x20)          ; Denormal -> #DE then normalize
    U_JCC_T.Z(TMP2, ms_fxtract_norm)

    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x02)
    U_JCC_T.Z(TMP3, ms_fxtract_exit)
    ; Seed exp17 = FP_EXP_EXT_MIN (0x0C001) and normalize significand onto bit 66
    TMP4 := MOVE.DSZ32(ZERO, CROM(FP_EXP_EXT_MIN))
    TMP0 := WUINSERT.EXP17(TMP0, TMP4)
    TMP0 := FNORM.SIGEXP(ZERO, TMP0)

ms_fxtract_norm:
    TMP2 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP2 := SUB.DSZ32(TMP2, CROM(FP_EXP_BIAS)) ; signed unbiased exponent
    TMP3 := FPREP.SINT32(ZERO, TMP2)
    TMP3 := FNORM.SINT32(ZERO, TMP3)
    TMP4 := MOVE.DSZ32(ZERO, CROM(FP_EXP_BIAS))
    TMP5 := WUINSERT.EXP17(TMP0, TMP4)      ; significand in [1.0, 2.0)
    ST0 := FMOV(ZERO, TMP3)
    [EOM] ST7 := FMOV(FP_PUSH, TMP5, FP_CLR_C1_POP)

ms_fxtract_zero:
    FSW := OR.DSZ16(FSW, #0x04)             ; ZE=1
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x04)          ; FCW.ZM
    U_JCC_T.Z(TMP3, ms_fxtract_exit)
    TMP4 := FREADROM(FPROM(FP_NEG_INF))
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP0, FP_CLR_C1_POP)

ms_fxtract_inf:
    TMP4 := FREADROM(FPROM(FP_POS_INF))
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP0, FP_CLR_C1_POP)

ms_fxtract_nan:
    TMP2 := AND.DSZ32(TMP1, #0x02)          ; SNaN bit
    U_JCC_T.Z(TMP2, ms_fxtract_qnan)
    FSW := OR.DSZ16(FSW, #0x01)             ; IE=1
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x01)
    U_JCC_T.Z(TMP3, ms_fxtract_exit)
ms_fxtract_qnan:
    TMP4 := FPNORM.RC64(ZERO, TMP0)
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP4, FP_CLR_C1_POP)

ms_fxtract_is_uf:
    FSW := OR.DSZ16(FSW, #0x41)             ; IE | SF, C1=0
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x01)
    U_JCC_T.Z(TMP3, ms_fxtract_exit)
    TMP4 := FREADROM(FPROM(FP_QNAN_IND))
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP4, FP_CLR_C1_POP)

ms_fxtract_is_of:
    FSW := OR.DSZ16(FSW, #0x41)             ; IE | SF, C1=1
    SINK := WUINSERT.FLAGS(ZERO, #2, FP_CLR_C1)
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x01)
    U_JCC_T.Z(TMP3, ms_fxtract_exit)
    TMP4 := FREADROM(FPROM(FP_QNAN_IND))
    [EOM] ST7 := FMOV(FP_PUSH, TMP4)

ms_fxtract_ia:
    FSW := OR.DSZ16(FSW, #0x01)
    TMP3 := MOVEFROMCREG(CR_FP_CW)
    TMP3 := AND.DSZ32(TMP3, #0x01)
    U_JCC_T.Z(TMP3, ms_fxtract_exit)
    TMP4 := FREADROM(FPROM(FP_QNAN_IND))
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP4, FP_CLR_C1_POP)

ms_fxtract_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; -----------------------------------------------------------------------------
; FSCALE (D9 FD) — entered with TMP0 = ST0 (x), TMP1 = ST1 (scale y)
; Result: ST0 := ST0 * 2^trunc(ST1)
; -----------------------------------------------------------------------------
ms_fscale_tail:
    ; Check ST0 and ST1 occupancy
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)             ; TOP
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_fscale_is)
    TMP5 := ADD.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)
    TMP4 := SHR.DSZ32(TMP3, TMP5)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_fscale_is)

    TMP2 := FPORDATATYPE(TMP0, TMP0)        ; class(x)
    TMP3 := FPORDATATYPE(TMP1, TMP1)        ; class(y)
    TMP4 := OR.DSZ32(TMP2, TMP3)
    ; Unnormal or NaN in either operand -> delegate to FADD.RC64 NaN/IA rules
    TMP5 := AND.DSZ32(TMP4, #0x09)          ; Unnorm (0x08) | NaN (0x01)
    U_JCC_T.NZ(TMP5, ms_fscale_nan_ia)

    ; Zero x
    TMP5 := AND.DSZ32(TMP2, #0x04)
    U_JCC_T.NZ(TMP5, ms_fscale_x_zero)
    ; Inf x
    TMP5 := AND.DSZ32(TMP2, #0x10)
    U_JCC_T.NZ(TMP5, ms_fscale_x_inf)
    ; Inf y (with finite nonzero x)
    TMP5 := AND.DSZ32(TMP3, #0x10)
    U_JCC_T.NZ(TMP5, ms_fscale_y_inf)

    ; Denormal check on x or y
    TMP5 := AND.DSZ32(TMP4, #0x20)
    U_JCC_T.Z(TMP5, ms_fscale_finite)
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x02)
    U_JCC_T.Z(TMP6, ms_fscale_exit)
    ; Normalize denormal x if needed
    TMP5 := AND.DSZ32(TMP2, #0x20)
    U_JCC_T.Z(TMP5, ms_fscale_finite)
    TMP6 := MOVE.DSZ32(ZERO, CROM(FP_EXP_EXT_MIN))
    TMP0 := WUINSERT.EXP17(TMP0, TMP6)
    TMP0 := FNORM.SIGEXP(ZERO, TMP0)

ms_fscale_finite:
    ; Extract truncated integer scale n = trunc(y) into TMP6 (clamped to +/-40000)
    TMP5 := AND.DSZ32(TMP3, #0x24)          ; y is zero or denorm -> |y| < 1 -> n = 0
    U_JCC_T.NZ(TMP5, ms_fscale_scale0)
    TMP5 := FPEXTRACT_EXP17(TMP1, ZERO)
    TMP6 := SUB.DSZ32(TMP5, CROM(FP_EXP_BIAS))
    U_JCC_T.B(TMP6, ms_fscale_scale0)       ; exp1 < bias -> |y| < 1 -> n = 0
    TMP6 := SUB.DSZ32(TMP5, CROM(FP_EXP_2POW18))
    U_JCC_T.AE(TMP6, ms_fscale_huge_y)      ; |y| >= 2^18 -> clamp to +/-40000

    ; |y| in [1, 2^18): FCVT.FIX.TRUNC yields exact signed integer in M68[66:3]
    TMP7 := FCVT.FIX.TRUNC(ZERO, TMP1)
    TMP8 := INTEXTRACT.HI32(TMP7, ZERO)
    TMP6 := SHR.DSZ32(TMP7, #3)
    TMP8 := SHL.DSZ32(TMP8, #29)
    TMP6 := OR.DSZ32(TMP6, TMP8)            ; signed 32-bit n = trunc(y)
    U_JMP_NT(ms_fscale_apply)

ms_fscale_scale0:
    TMP6 := MOVE.DSZ32(ZERO, ZERO)
    U_JMP_NT(ms_fscale_apply)

ms_fscale_huge_y:
    TMP6 := MOVE.DSZ32(ZERO, CROM(FP_SCALE_CLAMP))
    TMP7 := FPEXTRACT_SIGN(TMP1, ZERO)
    TMP7 := AND.DSZ32(TMP7, #1)
    U_JCC_T.Z(TMP7, ms_fscale_apply)
    TMP6 := SUB.DSZ32(ZERO, TMP6)

ms_fscale_apply:
    ; new_exp = exp17(x) + n, clamped into [1, 0x1FFFE] for FPNORM.RC64
    TMP5 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP5 := ADD.DSZ32(TMP5, TMP6)
    ; Check negative/zero (bit 31 set or == 0)
    TMP7 := SHR.DSZ32(TMP5, #31)
    U_JCC_T.NZ(TMP7, ms_fscale_clamp_lo)
    U_JCC_T.Z(TMP5, ms_fscale_clamp_lo)
    TMP7 := SUB.DSZ32(TMP5, CROM(FP_EXP_MAX_INT))
    U_JCC_T.BE(TMP7, ms_fscale_pack)
    TMP5 := MOVE.DSZ32(ZERO, CROM(FP_EXP_MAX_INT))
    U_JMP_NT(ms_fscale_pack)

ms_fscale_clamp_lo:
    TMP5 := MOVE.DSZ32(ZERO, #1)

ms_fscale_pack:
    TMP0 := WUINSERT.EXP17(TMP0, TMP5)
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP0, FP_PE_C1)

ms_fscale_x_zero:
    ; x=+/-0, y=+Inf -> #IA; otherwise return +/-0 (preserving sign of x)
    TMP5 := AND.DSZ32(TMP3, #0x10)
    U_JCC_T.Z(TMP5, ms_fscale_exit)
    TMP6 := FPEXTRACT_SIGN(TMP1, ZERO)
    TMP6 := AND.DSZ32(TMP6, #1)
    U_JCC_T.NZ(TMP6, ms_fscale_exit)        ; y = -Inf -> +/-0 unchanged
    U_JMP_NT(ms_fscale_ia)

ms_fscale_x_inf:
    ; x=+/-Inf, y=-Inf -> #IA; otherwise return +/-Inf unchanged
    TMP5 := AND.DSZ32(TMP3, #0x10)
    U_JCC_T.Z(TMP5, ms_fscale_exit)
    TMP6 := FPEXTRACT_SIGN(TMP1, ZERO)
    TMP6 := AND.DSZ32(TMP6, #1)
    U_JCC_T.Z(TMP6, ms_fscale_exit)         ; y = +Inf -> +/-Inf unchanged
    U_JMP_NT(ms_fscale_ia)

ms_fscale_y_inf:
    ; Finite nonzero x with y = +/-Inf: +Inf -> copysign(Inf, x), -Inf -> copysign(0, x)
    TMP6 := FPEXTRACT_SIGN(TMP1, ZERO)
    TMP6 := AND.DSZ32(TMP6, #1)
    U_JCC_T.NZ(TMP6, ms_fscale_ret_zero)
    TMP7 := FREADROM(FPROM(FP_POS_INF))
    TMP7 := WUMERGE.SIGN(TMP0, TMP7)
    [EOM] ST0 := FMOV(ZERO, TMP7)
ms_fscale_ret_zero:
    TMP7 := FREADROM(FPROM(FP_ZERO))
    TMP7 := WUMERGE.SIGN(TMP0, TMP7)
    [EOM] ST0 := FMOV(ZERO, TMP7)

ms_fscale_nan_ia:
    [EOM] ST0 := FADD.RC64(TMP0, TMP1, FP_PE_C1)

ms_fscale_is:
    FSW := OR.DSZ16(FSW, #0x41)
    U_JMP_NT(ms_fscale_ia_check)
ms_fscale_ia:
    FSW := OR.DSZ16(FSW, #0x01)
ms_fscale_ia_check:
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x01)
    U_JCC_T.Z(TMP6, ms_fscale_exit)
    TMP7 := FREADROM(FPROM(FP_QNAN_IND))
    [EOM] ST0 := FMOV(ZERO, TMP7)

ms_fscale_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; -----------------------------------------------------------------------------
; FPREM (D9 F8) and FPREM1 (D9 F5) — entered with TMP0 = ST0 (a), TMP1 = ST1 (b)
; -----------------------------------------------------------------------------
ms_fprem_tail:
    TMPC := MOVE.DSZ32(ZERO, ZERO)          ; 0 = FPREM (truncate)
    U_JMP_NT(ms_fprem_common)

ms_fprem1_tail:
    TMPC := MOVE.DSZ32(ZERO, #1)            ; 1 = FPREM1 (IEEE round-to-nearest-even)

ms_fprem_common:
    ; Check ST0 and ST1 occupancy
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_fprem_is)
    TMP5 := ADD.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)
    TMP4 := SHR.DSZ32(TMP3, TMP5)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_fprem_is)

    TMP2 := FPORDATATYPE(TMP0, TMP0)        ; class(a)
    TMP3 := FPORDATATYPE(TMP1, TMP1)        ; class(b)
    TMP4 := OR.DSZ32(TMP2, TMP3)
    ; Unnormal or NaN -> FADD.RC64 NaN/IA rules + clear C2
    TMP5 := AND.DSZ32(TMP4, #0x09)
    U_JCC_T.NZ(TMP5, ms_fprem_nan_ia)
    ; a == Inf or b == Zero -> #IA
    TMP5 := AND.DSZ32(TMP2, #0x10)
    U_JCC_T.NZ(TMP5, ms_fprem_ia)
    TMP5 := AND.DSZ32(TMP3, #0x04)
    U_JCC_T.NZ(TMP5, ms_fprem_ia)
    ; a == Zero or b == Inf -> ST0 unchanged, FCC = 0
    TMP5 := AND.DSZ32(TMP2, #0x04)
    U_JCC_T.NZ(TMP5, ms_fprem_trivial)
    TMP5 := AND.DSZ32(TMP3, #0x10)
    U_JCC_T.NZ(TMP5, ms_fprem_trivial)

    ; Denormal check on a or b
    TMP5 := AND.DSZ32(TMP4, #0x20)
    U_JCC_T.Z(TMP5, ms_fprem_norm_ready)
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x02)
    U_JCC_T.Z(TMP6, ms_fprem_exit)
    TMP5 := AND.DSZ32(TMP2, #0x20)
    U_JCC_T.Z(TMP5, ms_fprem_norm_b)
    TMP6 := MOVE.DSZ32(ZERO, CROM(FP_EXP_EXT_MIN))
    TMP0 := WUINSERT.EXP17(TMP0, TMP6)
    TMP0 := FNORM.SIGEXP(ZERO, TMP0)
ms_fprem_norm_b:
    TMP5 := AND.DSZ32(TMP3, #0x20)
    U_JCC_T.Z(TMP5, ms_fprem_norm_ready)
    TMP6 := MOVE.DSZ32(ZERO, CROM(FP_EXP_EXT_MIN))
    TMP1 := WUINSERT.EXP17(TMP1, TMP6)
    TMP1 := FNORM.SIGEXP(ZERO, TMP1)

ms_fprem_norm_ready:
    ; Compute signed exponent difference diff = ea - eb
    TMP4 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP5 := FPEXTRACT_EXP17(TMP1, ZERO)
    TMP6 := SUB.DSZ32(TMP4, TMP5)           ; diff (signed)
    TMP7 := FREM.TRUNC(TMP0, TMP1)          ; <= 64 radix-2 steps; local_flags = rem_q6
    TMP8 := FPEXTRACT_FLAGS(TMP7, ZERO)     ; low 6 bits of quotient magnitude Q
    TMP7 := FPNORM.RC64(ZERO, TMP7)         ; normalize remainder (exact)

    ; Check if diff >= 64 (signed: diff >= 0 and diff >= 64) -> incomplete reduction (C2=1)
    TMP9 := SHR.DSZ32(TMP6, #31)
    U_JCC_T.NZ(TMP9, ms_fprem_complete)     ; diff < 0 -> complete
    TMP9 := SUB.DSZ32(TMP6, #64)
    U_JCC_T.B(TMP9, ms_fprem_complete)      ; 0 <= diff < 64 -> complete

    ; Incomplete reduction: store partial remainder, set C2=1 (C3=C1=C0=0)
    ST0 := FMOV(ZERO, TMP7)
    [EOM] SINK := WUINSERT.FLAGS(ZERO, #4, FP_CMP_CC)

ms_fprem_complete:
    U_JCC_T.Z(TMPC, ms_fprem_finish)

    ; FPREM1: if |rem| > |b|/2, or (|rem| == |b|/2 and Q is odd), adjust rem = rem - sign(a)*|b|, Q++
    TMP2 := FXORS(TMP7, TMP7)               ; |rem|
    TMP3 := FXORS(TMP1, TMP1)               ; |b|
    TMP4 := FREADROM(FPROM(FP_HALF))
    TMP4 := FMUL.TRUNC67(TMP3, TMP4)        ; |b| / 2
    TMP5 := FCOMPARE.X87(TMP2, TMP4)        ; internal compare (no arch FCC write)
    TMP5 := FPEXTRACT_FLAGS(TMP5, ZERO)     ; bit0=C0 (<), bit3=C3 (==)
    TMP6 := AND.DSZ32(TMP5, #1)
    U_JCC_T.NZ(TMP6, ms_fprem_finish)       ; |rem| < |b|/2 -> no adjustment
    TMP6 := AND.DSZ32(TMP5, #8)
    U_JCC_T.Z(TMP6, ms_fprem1_adjust)       ; |rem| > |b|/2 -> adjust
    ; |rem| == |b|/2: adjust only if Q is odd (TMP8 & 1 != 0)
    TMP6 := AND.DSZ32(TMP8, #1)
    U_JCC_T.Z(TMP6, ms_fprem_finish)

ms_fprem1_adjust:
    TMP8 := ADD.DSZ32(TMP8, #1)             ; Q++
    TMP7 := FSUB.RC64(TMP3, TMP2)           ; |b| - |rem|
    TMP6 := FPEXTRACT_SIGN(TMP0, ZERO)      ; sign(a)
    TMP6 := XOR.DSZ32(TMP6, #1)             ; flipped sign
    TMP7 := WUINSERT.SIGN(TMP7, TMP6)

ms_fprem_finish:
    ; Pack Q[2:0] into FCC = {C3=Q1, C2=0, C1=Q0, C0=Q2}
    TMP2 := SHR.DSZ32(TMP8, #2)
    TMP2 := AND.DSZ32(TMP2, #1)             ; C0 = Q2
    TMP3 := AND.DSZ32(TMP8, #1)
    TMP3 := SHL.DSZ32(TMP3, #1)             ; C1 = Q0
    TMP4 := AND.DSZ32(TMP8, #2)
    TMP4 := SHL.DSZ32(TMP4, #2)             ; C3 = Q1 << 3
    TMP2 := OR.DSZ32(TMP2, TMP3)
    TMP2 := OR.DSZ32(TMP2, TMP4)
    ST0 := FMOV(ZERO, TMP7)
    [EOM] SINK := WUINSERT.FLAGS(ZERO, TMP2, FP_CMP_CC)

ms_fprem_trivial:
    [EOM] SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CMP_CC)

ms_fprem_nan_ia:
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2) ; clear C2
    [EOM] ST0 := FADD.RC64(TMP0, TMP1, FP_PE_C1)

ms_fprem_is:
    FSW := OR.DSZ16(FSW, #0x41)
    U_JMP_NT(ms_fprem_ia_check)
ms_fprem_ia:
    FSW := OR.DSZ16(FSW, #0x01)
ms_fprem_ia_check:
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2) ; clear C2
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x01)
    U_JCC_T.Z(TMP6, ms_fprem_exit)
    TMP7 := FREADROM(FPROM(FP_QNAN_IND))
    [EOM] ST0 := FMOV(ZERO, TMP7)

ms_fprem_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; ==========================================================================
; MSROM routines (ms_x87_trans.asm)
; ==========================================================================

; =============================================================================
; Clean-room x87 Transcendental MSROM Flows (All 8 IA-32 Transcendentals)
; =============================================================================
; Implements:
;   - ms_fsin_tail     : FSIN (D9 FE)
;   - ms_fcos_tail     : FCOS (D9 FF)
;   - ms_fsincos_tail  : FSINCOS (D9 FB)
;   - ms_fptan_tail    : FPTAN (D9 F2)
;   - ms_f2xm1_tail    : F2XM1 (D9 F0)
;   - ms_fyl2x_tail    : FYL2X (D9 F1)
;   - ms_fyl2xp1_tail  : FYL2XP1 (D9 F9)
;   - ms_fpatan_tail   : FPATAN (D9 F3)
;
; Algorithms: 3-part Cody-Waite range reduction + 67-bit Chebyshev/Horner
; polynomials backed by microcode/tools/gen_fprom.py (< 0.75 ULP across
; all 8 transcendentals, well within IA-32 Vol. 1 §8.3.10 <= 1.0 ULP).
; Zero 619 dependencies; zero FPLOOKUP.

.const FP_EXP_2POWM33     = 0x0000FFDE   ; bias 0xFFFF - 33

; =============================================================================
; 1. Unified Trig Entry Points: FSIN (0), FCOS (1), FSINCOS (2), FPTAN (3)
; =============================================================================
ms_fsin_tail:
    TMPC := MOVE.DSZ32(ZERO, ZERO)
    U_JMP_NT(ms_trig_common)

ms_fcos_tail:
    TMPC := MOVE.DSZ32(ZERO, #1)
    U_JMP_NT(ms_trig_common)

ms_fsincos_tail:
    TMPC := MOVE.DSZ32(ZERO, #2)
    U_JMP_NT(ms_trig_common)

ms_fptan_tail:
    TMPC := MOVE.DSZ32(ZERO, #3)

ms_trig_common:
    ; Check ST0 occupancy (#IS underflow)
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)             ; TOP
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_N.Z(TMP4, ms_trig_is_uf)

    TMP0 := FMOV(ZERO, ST0)
    TMP1 := FPORDATATYPE(TMP0, TMP0)
    ; Single fast-path check for any special class (NaN 0x01 | Zero 0x04 | Unnorm 0x08 | Inf 0x10 | Denorm 0x20)
    TMP4 := AND.DSZ32(TMP1, #0x3D)
    U_JCC_N.NZ(TMP4, ms_trig_special)

ms_trig_check_range:
    ; Check |x| >= 2^63 -> set C2=1, leave ST0 untouched
    TMP4 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP5 := SUB.DSZ32(TMP4, CROM(FP_EXP_2POW63))
    U_JCC_N.AE(TMP5, ms_trig_out_of_range)

    ; For FSINCOS/FPTAN (TMPC >= 2), check ST7 empty before mutating ST0
    TMP5 := SUB.DSZ32(TMPC, #2)
    U_JCC_T.B(TMP5, ms_trig_reduce_check)
    TMP5 := SUB.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)
    TMP6 := SHR.DSZ32(TMP3, TMP5)
    TMP6 := AND.DSZ32(TMP6, #1)
    U_JCC_N.NZ(TMP6, ms_trig_is_of)

ms_trig_reduce_check:
    ; Tiny normal |x| < 2^-33 -> r = x, q = 0 directly (skip range reduction)
    TMP5 := SUB.DSZ32(TMP4, CROM(FP_EXP_2POWM33))
    U_JCC_T.AE(TMP5, ms_trig_cody_waite)
    TMPD := MOVE.DSZ32(ZERO, ZERO)          ; q = 0
    TMP2 := FMOV(ZERO, TMP0)                ; r = x
    U_JMP_NT(ms_trig_eval_polys)

ms_trig_special:
    ; Unnormal or Inf -> #IA
    TMP4 := AND.DSZ32(TMP1, #0x18)          ; Inf (0x10) | Unnorm (0x08)
    U_JCC_T.NZ(TMP4, ms_trig_ia)
    ; NaN -> quiet NaN (C2=0)
    TMP4 := AND.DSZ32(TMP1, #0x01)
    U_JCC_T.NZ(TMP4, ms_trig_nan)
    ; Zero (+/-0.0) -> exact special case
    TMP4 := AND.DSZ32(TMP1, #0x04)
    U_JCC_T.NZ(TMP4, ms_trig_zero)
    ; Denormal -> #DE; for tiny |x| < 2^-16382: sin(x)~x, cos(x)~1, tan(x)~x
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP5 := MOVEFROMCREG(CR_FP_CW)
    TMP5 := AND.DSZ32(TMP5, #0x02)
    U_JCC_T.Z(TMP5, ms_trig_exit)
    ; Check ST7 free for FSINCOS/FPTAN
    TMP5 := SUB.DSZ32(TMPC, #2)
    U_JCC_T.B(TMP5, ms_trig_denorm_go)
    TMP5 := SUB.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)
    TMP4 := SHR.DSZ32(TMP3, TMP5)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.NZ(TMP4, ms_trig_is_of)
ms_trig_denorm_go:
    ; Treat denormal as tiny r = x, q = 0
    TMPD := MOVE.DSZ32(ZERO, ZERO)
    TMP4 := FMOV(ZERO, TMP0)                ; sin_core ~ x
    TMP5 := FREADROM(FPROM(FP_ONE))         ; cos_core ~ 1.0
    U_JMP_NT(ms_trig_reconstruct)

ms_trig_cody_waite:
    ; n = round_rne(x * 2/pi) independent of FCW.RC via FADD.RNE64 with copysign(2^63, n_f)
    TMP1 := FREADROM(FPROM(FP_TWO_OVER_PI))
    TMP1 := FMUL.RNE64(TMP0, TMP1)          ; n_f
    TMP2 := FREADROM(FPROM(FP_TWO_POW_63))
    TMP2 := WUMERGE.SIGN(TMP1, TMP2)        ; magic = copysign(2^63, n_f)
    TMP3 := FADD.RNE64(TMP1, TMP2)          ; magic + round_rne(n_f)
    ; Branchless q = (sign(n_f) ? -(|n|&3) : (|n|&3)) & 3 from TMP3.data[4:3]
    TMPD := SHR.DSZ32(TMP3, #3)
    TMPD := AND.DSZ32(TMPD, #3)             ; q_mag = |n| & 3
    TMP4 := FPEXTRACT_SIGN(TMP1, ZERO)
    TMP4 := AND.DSZ32(TMP4, #1)
    TMP4 := SUB.DSZ32(ZERO, TMP4)           ; -1 if negative, 0 if positive
    TMPD := XOR.DSZ32(TMPD, TMP4)
    TMPD := SUB.DSZ32(TMPD, TMP4)
    TMPD := AND.DSZ32(TMPD, #3)             ; q in 0..3
    TMP3 := FSUB.RNE64(TMP3, TMP2)          ; nf = exact FP integer n
    ; 3-part Cody-Waite: r = ((x - nf*pi2_hi) - nf*pi2_mid) - nf*pi2_lo
    TMP4 := FREADROM(FPROM(FP_PI2_HI))
    TMP4 := FMUL.TRUNC67(TMP3, TMP4)
    TMP2 := FSUB.TRUNC67(TMP0, TMP4)
    TMP4 := FREADROM(FPROM(FP_PI2_MID))
    TMP4 := FMUL.TRUNC67(TMP3, TMP4)
    TMP2 := FSUB.TRUNC67(TMP2, TMP4)
    TMP4 := FREADROM(FPROM(FP_PI2_LO))
    TMP4 := FMUL.TRUNC67(TMP3, TMP4)
    TMP2 := FSUB.TRUNC67(TMP2, TMP4)        ; TMP2 = r in [-pi/4, pi/4]

ms_trig_eval_polys:
    ; TMP2 = r, TMPD = quadrant q (0..3), TMPC = op (0=SIN, 1=COS, 2=SINCOS, 3=TAN)
    TMP3 := FMUL.TRUNC67(TMP2, TMP2)        ; r2 = r * r
    TMP8 := FMUL.TRUNC67(TMP3, TMP3)        ; r4 = r2 * r2
    ; Fast single-poly path for FSIN (0) and FCOS (1): eff_q = (q + TMPC) & 3
    ; eff_q[0]=0 -> sin_core only; eff_q[0]=1 -> cos_core only; eff_q[1] -> negate!
    TMP5 := SUB.DSZ32(TMPC, #2)
    U_JCC_N.AE(TMP5, ms_trig_eval_both)
    TMPD := ADD.DSZ32(TMPD, TMPC)
    TMPD := AND.DSZ32(TMPD, #3)
    TMP5 := AND.DSZ32(TMPD, #1)
    U_JCC_N.NZ(TMP5, ms_trig_single_cos)

    ; Single-poly 2-way Horner sin_core(r) in r4 (4.5-step critical path)
    TMP6 := FREADROM(FPROM(FP_SIN_C19))
    TMP9 := FREADROM(FPROM(FP_SIN_C17))
    TMP7 := FREADROM(FPROM(FP_SIN_C15))
    TMPA := FREADROM(FPROM(FP_SIN_C13))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_SIN_C11))
    TMPA := FREADROM(FPROM(FP_SIN_C9))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_SIN_C7))
    TMPA := FREADROM(FPROM(FP_SIN_C5))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_SIN_C3))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP3)        ; r2 * Po
    TMP6 := FADD.TRUNC67(TMP6, TMP7)        ; Pe
    TMP7 := FMUL.TRUNC67(TMP2, TMP3)        ; r^3
    TMP6 := FADD.TRUNC67(TMP6, TMP9)        ; Pe + r2 * Po
    TMP6 := FMUL.TRUNC67(TMP7, TMP6)
    TMP4 := FADD.TRUNC67(TMP2, TMP6)        ; sin_core(r)
    .goto ms_trig_single_finish

ms_trig_single_cos:
    ; Single-poly 2-way Horner cos_core(r) in r4 (4.5-step critical path)
    TMP6 := FREADROM(FPROM(FP_COS_C18))
    TMP9 := FREADROM(FPROM(FP_COS_C16))
    TMP7 := FREADROM(FPROM(FP_COS_C14))
    TMPA := FREADROM(FPROM(FP_COS_C12))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_COS_C10))
    TMPA := FREADROM(FPROM(FP_COS_C8))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_COS_C6))
    TMPA := FREADROM(FPROM(FP_COS_C4))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_COS_C2))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP3)        ; r2 * Po
    TMP6 := FADD.TRUNC67(TMP6, TMP7)        ; Pe
    TMP7 := FREADROM(FPROM(FP_ONE))
    TMP6 := FADD.TRUNC67(TMP6, TMP9)        ; Pe + r2 * Po
    TMP6 := FMUL.TRUNC67(TMP3, TMP6)
    TMP4 := FADD.TRUNC67(TMP7, TMP6)        ; cos_core(r)

ms_trig_single_finish:
    ; Branchless sign flip from eff_q[1] via FXORS with (+/-0.0)
    TMP5 := SHR.DSZ32(TMPD, #1)
    TMP5 := AND.DSZ32(TMP5, #1)
    TMP8 := FREADROM(FPROM(FP_ZERO))
    TMP8 := WUINSERT.SIGN(TMP8, TMP5)
    TMP4 := FXORS(TMP4, TMP8)
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2)
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP4, FP_PE_C1)

ms_trig_eval_both:
    ; FSINCOS (2) and FPTAN (3): interleaved 2-way Horner for sin_core (TMP4) and cos_core (TMP5)
    TMP6 := FREADROM(FPROM(FP_SIN_C19))
    TMP9 := FREADROM(FPROM(FP_SIN_C17))
    TMP7 := FREADROM(FPROM(FP_SIN_C15))
    TMPA := FREADROM(FPROM(FP_SIN_C13))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_SIN_C11))
    TMPA := FREADROM(FPROM(FP_SIN_C9))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_SIN_C7))
    TMPA := FREADROM(FPROM(FP_SIN_C5))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_SIN_C3))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP3)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP7 := FMUL.TRUNC67(TMP2, TMP3)        ; r^3
    TMP6 := FADD.TRUNC67(TMP6, TMP9)
    TMP6 := FMUL.TRUNC67(TMP7, TMP6)
    TMP4 := FADD.TRUNC67(TMP2, TMP6)        ; TMP4 = sin_core(r)

    TMP6 := FREADROM(FPROM(FP_COS_C18))
    TMP9 := FREADROM(FPROM(FP_COS_C16))
    TMP7 := FREADROM(FPROM(FP_COS_C14))
    TMPA := FREADROM(FPROM(FP_COS_C12))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_COS_C10))
    TMPA := FREADROM(FPROM(FP_COS_C8))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_COS_C6))
    TMPA := FREADROM(FPROM(FP_COS_C4))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_COS_C2))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP3)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP7 := FREADROM(FPROM(FP_ONE))
    TMP6 := FADD.TRUNC67(TMP6, TMP9)
    TMP6 := FMUL.TRUNC67(TMP3, TMP6)
    TMP5 := FADD.TRUNC67(TMP7, TMP6)        ; TMP5 = cos_core(r)

ms_trig_reconstruct:
    ; Quadrant mapping from TMP4 = sin_core(r), TMP5 = cos_core(r), TMPD = q (0..3):
    ;   q=0: sin = +s, cos = +c
    ;   q=1: sin = +c, cos = -s
    ;   q=2: sin = -s, cos = -c
    ;   q=3: sin = -c, cos = +s
    TMP8 := FREADROM(FPROM(FP_NEG_ONE))     ; sign flip mask for FXORS
    U_JCC_T.Z(TMPD, ms_trig_quad_ready)
    TMP6 := SUB.DSZ32(TMPD, #1)
    U_JCC_T.Z(TMP6, ms_trig_q1)
    TMP6 := SUB.DSZ32(TMPD, #2)
    U_JCC_T.Z(TMP6, ms_trig_q2)
    ; q == 3: sin = -c, cos = +s
    TMP6 := FXORS(TMP5, TMP8)               ; -c
    TMP5 := FMOV(ZERO, TMP4)                ; +s
    TMP4 := FMOV(ZERO, TMP6)                ; -c
    U_JMP_NT(ms_trig_quad_ready)
ms_trig_q1:
    ; q == 1: sin = +c, cos = -s
    TMP6 := FXORS(TMP4, TMP8)               ; -s
    TMP4 := FMOV(ZERO, TMP5)                ; +c
    TMP5 := FMOV(ZERO, TMP6)                ; -s
    U_JMP_NT(ms_trig_quad_ready)
ms_trig_q2:
    ; q == 2: sin = -s, cos = -c
    TMP4 := FXORS(TMP4, TMP8)               ; -s
    TMP5 := FXORS(TMP5, TMP8)               ; -c

ms_trig_quad_ready:
    ; Now TMP4 = sin(x), TMP5 = cos(x)
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2) ; clear C2=0
    U_JCC_N.Z(TMPC, ms_trig_ret_sin)
    TMP6 := SUB.DSZ32(TMPC, #1)
    U_JCC_N.Z(TMP6, ms_trig_ret_cos)
    TMP6 := SUB.DSZ32(TMPC, #2)
    U_JCC_N.Z(TMP6, ms_trig_ret_sincos)
    ; FPTAN: tan(x) = sin(x) / cos(x), push +1.0
    TMP4 := FDIV.TRUNC67(TMP4, TMP5)
    ST0 := FPNORM.RC64(ZERO, TMP4, FP_PE_C1)
    TMP7 := FREADROM(FPROM(FP_ONE))
    [EOM] ST7 := FMOV(FP_PUSH, TMP7)

ms_trig_ret_sin:
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP4, FP_PE_C1)

ms_trig_ret_cos:
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP5, FP_PE_C1)

ms_trig_ret_sincos:
    ST0 := FPNORM.RC64(ZERO, TMP4, FP_PE_C1)
    [EOM] ST7 := FPNORM.RC64(FP_PUSH, TMP5, FP_PE_C1_POP)

ms_trig_zero:
    ; Exact +/-0.0 handling: C2=0, PE=0
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2)
    U_JCC_T.Z(TMPC, ms_trig_exit)           ; FSIN(+/-0) = +/-0 unchanged
    TMP6 := SUB.DSZ32(TMPC, #1)
    U_JCC_T.Z(TMP6, ms_trig_zero_cos)
    ; FSINCOS(+/-0) and FPTAN(+/-0): ST0 stays +/-0 (becomes ST1), push +1.0 onto ST7
    TMP7 := FREADROM(FPROM(FP_ONE))
    [EOM] ST7 := FMOV(FP_PUSH, TMP7, FP_CLR_C1_POP)
ms_trig_zero_cos:
    TMP7 := FREADROM(FPROM(FP_ONE))
    [EOM] ST0 := FMOV(ZERO, TMP7)

ms_trig_out_of_range:
    ; |x| >= 2^63: set C2=1, leave ST0 untouched
    [EOM] SINK := WUINSERT.FLAGS(ZERO, #4, FP_CLR_C2)

ms_trig_nan:
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2)
    TMP4 := AND.DSZ32(TMP1, #0x02)          ; SNaN?
    U_JCC_T.Z(TMP4, ms_trig_qnan_out)
    FSW := OR.DSZ16(FSW, #0x01)
    TMP5 := MOVEFROMCREG(CR_FP_CW)
    TMP5 := AND.DSZ32(TMP5, #0x01)
    U_JCC_T.Z(TMP5, ms_trig_exit)
ms_trig_qnan_out:
    TMP4 := FPNORM.RC64(ZERO, TMP0)
    TMP5 := SUB.DSZ32(TMPC, #2)
    U_JCC_T.B(TMP5, ms_trig_qnan_single)
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP4, FP_CLR_C1_POP)
ms_trig_qnan_single:
    [EOM] ST0 := FMOV(ZERO, TMP4)

ms_trig_is_uf:
    FSW := OR.DSZ16(FSW, #0x41)
    U_JMP_NT(ms_trig_ia_finish)
ms_trig_is_of:
    FSW := OR.DSZ16(FSW, #0x41)
    SINK := WUINSERT.FLAGS(ZERO, #2, FP_CLR_C1) ; C1=1 on overflow
    TMP5 := MOVEFROMCREG(CR_FP_CW)
    TMP5 := AND.DSZ32(TMP5, #0x01)
    U_JCC_T.Z(TMP5, ms_trig_exit)
    TMP4 := FREADROM(FPROM(FP_QNAN_IND))
    [EOM] ST7 := FMOV(FP_PUSH, TMP4)

ms_trig_ia:
    FSW := OR.DSZ16(FSW, #0x01)
ms_trig_ia_finish:
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C2)
    TMP5 := MOVEFROMCREG(CR_FP_CW)
    TMP5 := AND.DSZ32(TMP5, #0x01)
    U_JCC_T.Z(TMP5, ms_trig_exit)
    TMP4 := FREADROM(FPROM(FP_QNAN_IND))
    TMP5 := SUB.DSZ32(TMPC, #2)
    U_JCC_T.B(TMP5, ms_trig_ia_single)
    ST0 := FMOV(ZERO, TMP4)
    [EOM] ST7 := FMOV(FP_PUSH, TMP4, FP_CLR_C1_POP)
ms_trig_ia_single:
    [EOM] ST0 := FMOV(ZERO, TMP4)

ms_trig_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; =============================================================================
; 2. F2XM1 (D9 F0) — ST0 := 2^ST0 - 1 on [-1.0, +1.0]
; =============================================================================
ms_f2xm1_tail:
    ; Check ST0 occupied
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_N.Z(TMP4, ms_f2xm1_is)

    TMP0 := FMOV(ZERO, ST0)
    TMP1 := FPORDATATYPE(TMP0, TMP0)
    ; Single fast-path check for any special class (NaN/Zero/Unnorm/Inf/Denorm)
    TMP4 := AND.DSZ32(TMP1, #0x3D)
    U_JCC_N.NZ(TMP4, ms_f2xm1_special)

ms_f2xm1_normal:
    ; Fast-path |x| <= 0.5 directly (skips +/-1.0 endpoint checks for interior inputs!)
    TMP2 := FXORS(TMP0, TMP0)               ; |x|
    TMP3 := FREADROM(FPROM(FP_HALF))
    TMP4 := FCOMPARE.X87(TMP2, TMP3)
    TMP4 := FPEXTRACT_FLAGS(TMP4, ZERO)
    TMP5 := AND.DSZ32(TMP4, #9)             ; C0 (<) | C3 (==)
    U_JCC_T.NZ(TMP5, ms_f2xm1_direct)
    ; |x| > 0.5: check exact endpoints x == +1.0 -> +1.0, x == -1.0 -> -0.5
    TMP4 := FREADROM(FPROM(FP_ONE))
    TMP5 := FCOMPARE.X87(TMP2, TMP4)
    TMP5 := FPEXTRACT_FLAGS(TMP5, ZERO)
    TMP5 := AND.DSZ32(TMP5, #8)             ; |x| == 1.0?
    U_JCC_T.NZ(TMP5, ms_f2xm1_unit)
    TMPC := MOVE.DSZ32(ZERO, #1)            ; doubled = 1
    TMP2 := FMUL.TRUNC67(TMP0, TMP3)        ; u = x * 0.5
    U_JMP_NT(ms_f2xm1_horner)

ms_f2xm1_unit:
    TMP4 := FPEXTRACT_SIGN(TMP0, ZERO)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_f2xm1_exit)          ; +1.0 -> +1.0
    TMP2 := FREADROM(FPROM(FP_NEG_HALF))    ; -1.0 -> -0.5
    [EOM] ST0 := FMOV(ZERO, TMP2)

ms_f2xm1_special:
    TMP4 := AND.DSZ32(TMP1, #0x08)          ; Unnorm -> #IA
    U_JCC_T.NZ(TMP4, ms_f2xm1_ia)
    TMP4 := AND.DSZ32(TMP1, #0x01)          ; NaN
    U_JCC_T.NZ(TMP4, ms_f2xm1_nan)
    TMP4 := AND.DSZ32(TMP1, #0x04)          ; +/-0.0 -> +/-0.0 exact
    U_JCC_T.NZ(TMP4, ms_f2xm1_exit)
    TMP4 := AND.DSZ32(TMP1, #0x10)          ; +/-Inf
    U_JCC_T.NZ(TMP4, ms_f2xm1_inf)
    ; Denormal
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP5 := MOVEFROMCREG(CR_FP_CW)
    TMP5 := AND.DSZ32(TMP5, #0x02)
    U_JCC_T.Z(TMP5, ms_f2xm1_exit)
    TMP2 := FREADROM(FPROM(FP_LN2_67))
    [EOM] ST0 := FMUL.RC64(TMP0, TMP2, FP_PE_C1)

ms_f2xm1_direct:
    TMPC := MOVE.DSZ32(ZERO, ZERO)          ; doubled = 0
    TMP2 := FMOV(ZERO, TMP0)                ; u = x

ms_f2xm1_horner:
    ; Interleaved 2-way Horner in u2 for degree-18 Chebyshev 2^u - 1 on [-0.5, 0.5]
    ; Pe(u2) = C17..C1 (odd C indices), Po(u2) = C18..C2 (even C indices)
    ; y = u * (Pe(u2) + u * Po(u2))
    TMP3 := FMUL.TRUNC67(TMP2, TMP2)        ; u2
    TMP4 := FREADROM(FPROM(FP_EXP2M1_C17))
    TMP6 := FREADROM(FPROM(FP_EXP2M1_C18))
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C15))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C16))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C13))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C14))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C11))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C12))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C9))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C10))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C7))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C8))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C5))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C6))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C3))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C4))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP5 := FREADROM(FPROM(FP_EXP2M1_C1))
    TMP7 := FREADROM(FPROM(FP_EXP2M1_C2))
    TMP4 := FMUL.TRUNC67(TMP4, TMP3)
    TMP6 := FMUL.TRUNC67(TMP6, TMP3)
    TMP4 := FADD.TRUNC67(TMP4, TMP5)        ; Pe
    TMP6 := FADD.TRUNC67(TMP6, TMP7)        ; Po
    TMP6 := FMUL.TRUNC67(TMP6, TMP2)        ; u * Po
    TMP4 := FADD.TRUNC67(TMP4, TMP6)        ; Pe + u * Po
    TMP4 := FMUL.TRUNC67(TMP4, TMP2)        ; y = 2^u - 1

    U_JCC_T.Z(TMPC, ms_f2xm1_pack)
    TMP5 := FREADROM(FPROM(FP_TWO))
    TMP5 := FADD.TRUNC67(TMP5, TMP4)
    TMP4 := FMUL.TRUNC67(TMP5, TMP4)        ; (2 + y) * y = 2^(2u) - 1

ms_f2xm1_pack:
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP4, FP_PE_C1)

ms_f2xm1_inf:
    TMP4 := FPEXTRACT_SIGN(TMP0, ZERO)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_T.Z(TMP4, ms_f2xm1_exit)          ; +Inf -> +Inf
    TMP2 := FREADROM(FPROM(FP_NEG_ONE))     ; -Inf -> -1.0
    [EOM] ST0 := FMOV(ZERO, TMP2)

ms_f2xm1_nan:
    [EOM] ST0 := FPNORM.RC64(ZERO, TMP0, FP_PE_C1)

ms_f2xm1_is:
    FSW := OR.DSZ16(FSW, #0x41)
    U_JMP_NT(ms_f2xm1_ia_chk)
ms_f2xm1_ia:
    FSW := OR.DSZ16(FSW, #0x01)
ms_f2xm1_ia_chk:
    TMP5 := MOVEFROMCREG(CR_FP_CW)
    TMP5 := AND.DSZ32(TMP5, #0x01)
    U_JCC_T.Z(TMP5, ms_f2xm1_exit)
    TMP4 := FREADROM(FPROM(FP_QNAN_IND))
    [EOM] ST0 := FMOV(ZERO, TMP4)

ms_f2xm1_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; =============================================================================
; 3. FYL2X (D9 F1) and FYL2XP1 (D9 F9) — ST1 := ST1 * log2(ST0 [or 1+ST0]), pop
; Entered with TMP0 = ST0 (x), TMP1 = ST1 (y)
; =============================================================================
ms_fyl2x_tail:
    TMPC := MOVE.DSZ32(ZERO, ZERO)          ; 0 = FYL2X
    U_JMP_NT(ms_fyl2_common)

ms_fyl2xp1_tail:
    TMPC := MOVE.DSZ32(ZERO, #1)            ; 1 = FYL2XP1

ms_fyl2_common:
    ; Check both ST0 and ST1 occupancy in 1 U_JCC_N
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP5 := ADD.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)
    TMP6 := SHR.DSZ32(TMP3, TMP5)
    TMP4 := AND.DSZ32(TMP4, TMP6)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_N.Z(TMP4, ms_fyl2_is)

    TMP2 := FPORDATATYPE(TMP0, TMP0)        ; class(x)
    TMP3 := FPORDATATYPE(TMP1, TMP1)        ; class(y)
    TMP4 := OR.DSZ32(TMP2, TMP3)
    ; Single fast-path check for any special class (NaN/Zero/Unnorm/Inf/Denorm)
    TMP5 := AND.DSZ32(TMP4, #0x3D)
    U_JCC_N.NZ(TMP5, ms_fyl2_special)

    U_JCC_N.NZ(TMPC, ms_fyl2xp1_fast)
    ; FYL2X finite normal x: only check x < 0 -> #IA
    TMP5 := FPEXTRACT_SIGN(TMP0, ZERO)
    TMP5 := AND.DSZ32(TMP5, #1)
    U_JCC_N.NZ(TMP5, ms_fyl2_ia)
    .goto ms_fyl2x_check_y

ms_fyl2xp1_fast:
    TMP2 := FMOV(ZERO, TMP0)                ; u = x
    TMP3 := FREADROM(FPROM(FP_ZERO))        ; e = 0.0
    .goto ms_fyl2_eval_log2

ms_fyl2_special:
    ; Unnorm or NaN -> FADD.RC64 NaN/IA rules + pop
    TMP5 := AND.DSZ32(TMP4, #0x09)
    U_JCC_T.NZ(TMP5, ms_fyl2_nan_ia)

    U_JCC_T.NZ(TMPC, ms_fyl2xp1_entry)

    ; --- FYL2X special cases ---
    ; x == +/-0.0
    TMP5 := AND.DSZ32(TMP2, #0x04)
    U_JCC_T.NZ(TMP5, ms_fyl2x_x_zero)
    ; x < 0 (negative nonzero) -> #IA
    TMP5 := FPEXTRACT_SIGN(TMP0, ZERO)
    TMP5 := AND.DSZ32(TMP5, #1)
    U_JCC_T.NZ(TMP5, ms_fyl2_ia)
    ; x == +Inf
    TMP5 := AND.DSZ32(TMP2, #0x10)
    U_JCC_T.NZ(TMP5, ms_fyl2x_x_inf)
    ; Denormal check on x or y
    TMP5 := AND.DSZ32(TMP4, #0x20)
    U_JCC_T.Z(TMP5, ms_fyl2x_check_y)
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x02)
    U_JCC_T.Z(TMP6, ms_fyl2_exit)
    TMP5 := AND.DSZ32(TMP2, #0x20)
    U_JCC_T.Z(TMP5, ms_fyl2x_check_y)
    TMP6 := MOVE.DSZ32(ZERO, CROM(FP_EXP_EXT_MIN))
    TMP0 := WUINSERT.EXP17(TMP0, TMP6)
    TMP0 := FNORM.SIGEXP(ZERO, TMP0)

ms_fyl2x_check_y:
    ; Extract exponent e = exp17(x) - 0xFFFF and significand f in [1.0, 2.0)
    TMP6 := FPEXTRACT_EXP17(TMP0, ZERO)
    TMP6 := SUB.DSZ32(TMP6, CROM(FP_EXP_BIAS)) ; signed e
    TMP7 := MOVE.DSZ32(ZERO, CROM(FP_EXP_BIAS))
    TMP4 := WUINSERT.EXP17(TMP0, TMP7)      ; f in [1.0, 2.0)
    ; If f > sqrt(2), halve f -> [sqrt(0.5), 1.0) and increment e
    TMP5 := FREADROM(FPROM(FP_SQRT2))
    TMP7 := FCOMPARE.X87(TMP4, TMP5)
    TMP7 := FPEXTRACT_FLAGS(TMP7, ZERO)
    TMP8 := AND.DSZ32(TMP7, #9)             ; C0 (<) | C3 (==)
    U_JCC_T.NZ(TMP8, ms_fyl2x_make_u)
    TMP5 := FREADROM(FPROM(FP_HALF))
    TMP4 := FMUL.TRUNC67(TMP4, TMP5)
    TMP6 := ADD.DSZ32(TMP6, #1)

ms_fyl2x_make_u:
    TMP5 := FREADROM(FPROM(FP_ONE))
    TMP2 := FSUB.TRUNC67(TMP4, TMP5)        ; u = f - 1 in [sqrt(0.5)-1, sqrt(2)-1]
    TMP3 := FPREP.SINT32(ZERO, TMP6)
    TMP3 := FNORM.SINT32(ZERO, TMP3)        ; TMP3 = float(e)
    U_JMP_NT(ms_fyl2_eval_log2)

ms_fyl2xp1_entry:
    ; --- FYL2XP1 special cases ---
    ; Denormal check
    TMP5 := AND.DSZ32(TMP4, #0x20)
    U_JCC_T.Z(TMP5, ms_fyl2xp1_go)
    FSW := OR.DSZ16(FSW, #0x02)
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x02)
    U_JCC_T.Z(TMP6, ms_fyl2_exit)
ms_fyl2xp1_go:
    ; x == +/-0.0 -> y * (+/-0.0)
    TMP5 := AND.DSZ32(TMP2, #0x04)
    U_JCC_T.NZ(TMP5, ms_fyl2xp1_x_zero)
    TMP2 := FMOV(ZERO, TMP0)                ; u = x
    TMP3 := FREADROM(FPROM(FP_ZERO))        ; e = 0.0

ms_fyl2_eval_log2:
    ; Shared log2(1 + u) via z = u / (2 + u), interleaved 2-way Horner in z4 (C27..C1)
    ; Inputs: TMP2 = u, TMP3 = float(e), TMP1 = y
    TMP4 := FREADROM(FPROM(FP_TWO))
    TMP4 := FADD.TRUNC67(TMP4, TMP2)        ; 2 + u
    TMP4 := FDIV.TRUNC67(TMP2, TMP4)        ; z = u / (2 + u)
    TMP5 := FMUL.TRUNC67(TMP4, TMP4)        ; z2 = z * z
    TMP8 := FMUL.TRUNC67(TMP5, TMP5)        ; z4 = z2 * z2

    ; Pe(z4) = C25, C21, C17, C13, C9, C5, C1 (TMP6); Po(z4) = C27, C23, C19, C15, C11, C7, C3 (TMP9)
    TMP6 := FREADROM(FPROM(FP_LOG2Z_C25))
    TMP9 := FREADROM(FPROM(FP_LOG2Z_C27))
    TMP7 := FREADROM(FPROM(FP_LOG2Z_C21))
    TMPA := FREADROM(FPROM(FP_LOG2Z_C23))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_LOG2Z_C17))
    TMPA := FREADROM(FPROM(FP_LOG2Z_C19))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_LOG2Z_C13))
    TMPA := FREADROM(FPROM(FP_LOG2Z_C15))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_LOG2Z_C9))
    TMPA := FREADROM(FPROM(FP_LOG2Z_C11))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_LOG2Z_C5))
    TMPA := FREADROM(FPROM(FP_LOG2Z_C7))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)
    TMP9 := FADD.TRUNC67(TMP9, TMPA)
    TMP7 := FREADROM(FPROM(FP_LOG2Z_C1))
    TMPA := FREADROM(FPROM(FP_LOG2Z_C3))
    TMP6 := FMUL.TRUNC67(TMP6, TMP8)
    TMP9 := FMUL.TRUNC67(TMP9, TMP8)
    TMP6 := FADD.TRUNC67(TMP6, TMP7)        ; Pe
    TMP9 := FADD.TRUNC67(TMP9, TMPA)        ; Po
    TMP9 := FMUL.TRUNC67(TMP9, TMP5)        ; z2 * Po
    TMP6 := FADD.TRUNC67(TMP6, TMP9)        ; Pe + z2 * Po
    TMP6 := FMUL.TRUNC67(TMP4, TMP6)        ; log2(1 + u)
    TMP6 := FADD.TRUNC67(TMP3, TMP6)        ; e + log2(1 + u)

    ; Multiply by y (handles y=0, y=+/-Inf, overflow/underflow/PE/C1 under FCW.RC!)
    ST1 := FMUL.RC64(TMP1, TMP6, FP_PE_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fyl2xp1_x_zero:
    ST1 := FMUL.RC64(TMP1, TMP0, FP_PE_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fyl2x_x_zero:
    ; y == 0 -> #IA; else #ZE and -copysign(Inf, y)
    TMP5 := AND.DSZ32(TMP3, #0x04)
    U_JCC_T.NZ(TMP5, ms_fyl2_ia)
    FSW := OR.DSZ16(FSW, #0x04)             ; ZE=1
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x04)
    U_JCC_T.Z(TMP6, ms_fyl2_exit)
    TMP6 := FPEXTRACT_SIGN(TMP1, ZERO)
    TMP6 := XOR.DSZ32(TMP6, #1)
    TMP7 := FREADROM(FPROM(FP_POS_INF))
    TMP7 := WUINSERT.SIGN(TMP7, TMP6)
    ST1 := FMOV(ZERO, TMP7)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fyl2x_x_inf:
    ; y == 0 -> #IA; else copysign(Inf, y)
    TMP5 := AND.DSZ32(TMP3, #0x04)
    U_JCC_T.NZ(TMP5, ms_fyl2_ia)
    TMP7 := FREADROM(FPROM(FP_POS_INF))
    TMP7 := WUMERGE.SIGN(TMP1, TMP7)
    ST1 := FMOV(ZERO, TMP7)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fyl2_nan_ia:
    ST1 := FADD.RC64(TMP0, TMP1, FP_PE_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fyl2_is:
    FSW := OR.DSZ16(FSW, #0x41)
    U_JMP_NT(ms_fyl2_ia_chk)
ms_fyl2_ia:
    FSW := OR.DSZ16(FSW, #0x01)
ms_fyl2_ia_chk:
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x01)
    U_JCC_T.Z(TMP6, ms_fyl2_exit)
    TMP7 := FREADROM(FPROM(FP_QNAN_IND))
    ST1 := FMOV(ZERO, TMP7)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fyl2_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; =============================================================================
; 4. FPATAN (D9 F3) — ST1 := atan2(ST1, ST0), pop ST0
; Entered with TMP0 = ST0 (x), TMP1 = ST1 (y)
; =============================================================================
ms_fpatan_tail:
    ; Check both ST0 and ST1 occupancy in 1 U_JCC_N
    TMP2 := FMERGE(FCC, FSW)
    TMP2 := SHR.DSZ32(TMP2, #11)
    TMP2 := AND.DSZ32(TMP2, #7)
    TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)
    TMP4 := SHR.DSZ32(TMP3, TMP2)
    TMP5 := ADD.DSZ32(TMP2, #1)
    TMP5 := AND.DSZ32(TMP5, #7)
    TMP6 := SHR.DSZ32(TMP3, TMP5)
    TMP4 := AND.DSZ32(TMP4, TMP6)
    TMP4 := AND.DSZ32(TMP4, #1)
    U_JCC_N.Z(TMP4, ms_fpatan_is)

    TMP8 := FPEXTRACT_SIGN(TMP0, ZERO)      ; sx
    TMP8 := AND.DSZ32(TMP8, #1)
    TMP9 := FPEXTRACT_SIGN(TMP1, ZERO)      ; sy
    TMP2 := FPORDATATYPE(TMP0, TMP0)        ; class(x)
    TMP3 := FPORDATATYPE(TMP1, TMP1)        ; class(y)
    TMP4 := OR.DSZ32(TMP2, TMP3)
    ; Single fast-path check for any special class (NaN/Zero/Unnorm/Inf/Denorm)
    TMP5 := AND.DSZ32(TMP4, #0x3D)
    U_JCC_N.NZ(TMP5, ms_fpatan_special)
    .goto ms_fpatan_finite

ms_fpatan_special:
    ; Unnorm or NaN -> FADD.RC64 NaN/IA rules + pop
    TMP5 := AND.DSZ32(TMP4, #0x09)
    U_JCC_T.NZ(TMP5, ms_fpatan_nan_ia)

    ; Zero/Inf special table:
    ;   y == 0           -> (sx ? pi : 0) with sign sy
    ;   x == 0 (y != 0)  -> (pi/2) with sign sy
    ;   y == Inf, x==Inf -> (sx ? 3pi/4 : pi/4) with sign sy
    ;   y == Inf         -> (pi/2) with sign sy
    ;   x == Inf         -> (sx ? pi : 0) with sign sy
    TMP5 := AND.DSZ32(TMP3, #0x04)          ; y == 0?
    U_JCC_T.NZ(TMP5, ms_fpatan_ret_0_or_pi)
    TMP5 := AND.DSZ32(TMP2, #0x04)          ; x == 0?
    U_JCC_T.NZ(TMP5, ms_fpatan_ret_pi2)
    TMP5 := AND.DSZ32(TMP3, #0x10)          ; y == Inf?
    U_JCC_T.NZ(TMP5, ms_fpatan_y_inf)
    TMP5 := AND.DSZ32(TMP2, #0x10)          ; x == Inf?
    U_JCC_T.NZ(TMP5, ms_fpatan_ret_0_or_pi)

    ; Denormal check on finite nonzero x or y
    FSW := OR.DSZ16(FSW, #0x02)             ; DE=1
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x02)
    U_JCC_T.Z(TMP6, ms_fpatan_exit)

ms_fpatan_finite:
    ; u = |y| / |x| (> 0)
    TMP2 := FXORS(TMP1, TMP1)               ; |y|
    TMP3 := FXORS(TMP0, TMP0)               ; |x|
    TMP4 := FDIV.TRUNC67(TMP2, TMP3)        ; u = |y| / |x|

    ; 3-region reduction into [0, tan(pi/8)]:
    ;   Region 0 (u <= tan(pi/8)):  z = u,             base = 0,    neg = 0
    ;   Region 1 (u <= tan(3pi/8)): z = (u-1)/(u+1),   base = pi/4, neg = 0
    ;   Region 2 (u >  tan(3pi/8)): z = 1/u,           base = pi/2, neg = 1
    TMP5 := FREADROM(FPROM(FP_TAN_PI_8))
    TMP6 := FCOMPARE.X87(TMP4, TMP5)
    TMP6 := FPEXTRACT_FLAGS(TMP6, ZERO)
    TMP7 := AND.DSZ32(TMP6, #9)             ; u <= tan(pi/8)
    U_JCC_T.NZ(TMP7, ms_fpatan_reg0)

    TMP5 := FREADROM(FPROM(FP_TAN_3PI_8))
    TMP6 := FCOMPARE.X87(TMP4, TMP5)
    TMP6 := FPEXTRACT_FLAGS(TMP6, ZERO)
    TMP7 := AND.DSZ32(TMP6, #9)             ; u <= tan(3pi/8)
    U_JCC_T.NZ(TMP7, ms_fpatan_reg1)

    ; Region 2: z = 1/u, base = pi/2, neg = 1
    TMP5 := FREADROM(FPROM(FP_ONE))
    TMP2 := FDIV.TRUNC67(TMP5, TMP4)        ; z = 1 / u
    TMP3 := FREADROM(FPROM(FP_PI_OVER_2))   ; base = pi/2
    TMPC := MOVE.DSZ32(ZERO, #1)            ; neg = 1
    U_JMP_NT(ms_fpatan_horner)

ms_fpatan_reg0:
    TMP2 := FMOV(ZERO, TMP4)                ; z = u
    TMP3 := FREADROM(FPROM(FP_ZERO))        ; base = 0
    TMPC := MOVE.DSZ32(ZERO, ZERO)          ; neg = 0
    U_JMP_NT(ms_fpatan_horner)

ms_fpatan_reg1:
    TMP5 := FREADROM(FPROM(FP_ONE))
    TMP6 := FSUB.TRUNC67(TMP4, TMP5)        ; u - 1
    TMP7 := FADD.TRUNC67(TMP4, TMP5)        ; u + 1
    TMP2 := FDIV.TRUNC67(TMP6, TMP7)        ; z = (u - 1) / (u + 1)
    TMP3 := FREADROM(FPROM(FP_PI_OVER_4))   ; base = pi/4
    TMPC := MOVE.DSZ32(ZERO, ZERO)          ; neg = 0

ms_fpatan_horner:
    ; Interleaved 2-way Horner in z4 for degree-29 odd Chebyshev atan(z) = z + z^3 * P(z^2)
    ; Pe(z4) = C27..C3 (TMP5); Po(z4) = C29..C5 (TMP7); preserves TMP2, TMP3, TMP8, TMP9, TMPC
    TMP4 := FMUL.TRUNC67(TMP2, TMP2)        ; z2
    TMPA := FMUL.TRUNC67(TMP4, TMP4)        ; z4
    TMP5 := FREADROM(FPROM(FP_ATAN_C27))
    TMP7 := FREADROM(FPROM(FP_ATAN_C29))
    TMP6 := FREADROM(FPROM(FP_ATAN_C23))
    TMPB := FREADROM(FPROM(FP_ATAN_C25))
    TMP5 := FMUL.TRUNC67(TMP5, TMPA)
    TMP7 := FMUL.TRUNC67(TMP7, TMPA)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)
    TMP7 := FADD.TRUNC67(TMP7, TMPB)
    TMP6 := FREADROM(FPROM(FP_ATAN_C19))
    TMPB := FREADROM(FPROM(FP_ATAN_C21))
    TMP5 := FMUL.TRUNC67(TMP5, TMPA)
    TMP7 := FMUL.TRUNC67(TMP7, TMPA)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)
    TMP7 := FADD.TRUNC67(TMP7, TMPB)
    TMP6 := FREADROM(FPROM(FP_ATAN_C15))
    TMPB := FREADROM(FPROM(FP_ATAN_C17))
    TMP5 := FMUL.TRUNC67(TMP5, TMPA)
    TMP7 := FMUL.TRUNC67(TMP7, TMPA)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)
    TMP7 := FADD.TRUNC67(TMP7, TMPB)
    TMP6 := FREADROM(FPROM(FP_ATAN_C11))
    TMPB := FREADROM(FPROM(FP_ATAN_C13))
    TMP5 := FMUL.TRUNC67(TMP5, TMPA)
    TMP7 := FMUL.TRUNC67(TMP7, TMPA)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)
    TMP7 := FADD.TRUNC67(TMP7, TMPB)
    TMP6 := FREADROM(FPROM(FP_ATAN_C7))
    TMPB := FREADROM(FPROM(FP_ATAN_C9))
    TMP5 := FMUL.TRUNC67(TMP5, TMPA)
    TMP7 := FMUL.TRUNC67(TMP7, TMPA)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)
    TMP7 := FADD.TRUNC67(TMP7, TMPB)
    TMP6 := FREADROM(FPROM(FP_ATAN_C3))
    TMPB := FREADROM(FPROM(FP_ATAN_C5))
    TMP5 := FMUL.TRUNC67(TMP5, TMPA)
    TMP7 := FMUL.TRUNC67(TMP7, TMPA)
    TMP5 := FADD.TRUNC67(TMP5, TMP6)        ; Pe
    TMP7 := FADD.TRUNC67(TMP7, TMPB)        ; Po
    TMP7 := FMUL.TRUNC67(TMP7, TMP4)        ; z2 * Po
    TMP6 := FMUL.TRUNC67(TMP2, TMP4)        ; z^3
    TMP5 := FADD.TRUNC67(TMP5, TMP7)        ; Pe + z2 * Po
    TMP5 := FMUL.TRUNC67(TMP6, TMP5)
    TMP5 := FADD.TRUNC67(TMP2, TMP5)        ; poly = atan(z)

    U_JCC_N.NZ(TMPC, ms_fpatan_sub_base)
    TMP5 := FADD.TRUNC67(TMP3, TMP5)        ; a = base + poly
    U_JMP_NT(ms_fpatan_quad)
ms_fpatan_sub_base:
    TMP5 := FSUB.TRUNC67(TMP3, TMP5)        ; a = base - poly

ms_fpatan_quad:
    U_JCC_T.Z(TMP8, ms_fpatan_sign)         ; sx == 0 -> done
    TMP6 := FREADROM(FPROM(FP_PI_67))
    TMP5 := FSUB.TRUNC67(TMP6, TMP5)        ; pi - a

ms_fpatan_sign:
    TMP5 := WUINSERT.SIGN(TMP5, TMP9)       ; attach sign(y)
    ST1 := FPNORM.RC64(ZERO, TMP5, FP_PE_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fpatan_y_inf:
    TMP5 := AND.DSZ32(TMP2, #0x10)          ; x == Inf too?
    U_JCC_T.Z(TMP5, ms_fpatan_ret_pi2)
    U_JCC_T.NZ(TMP8, ms_fpatan_ret_3pi4)
    TMP5 := FREADROM(FPROM(FP_PI_OVER_4))
    U_JMP_NT(ms_fpatan_sign)
ms_fpatan_ret_3pi4:
    TMP5 := FREADROM(FPROM(FP_THREE_PI_OVER_4))
    U_JMP_NT(ms_fpatan_sign)

ms_fpatan_ret_pi2:
    TMP5 := FREADROM(FPROM(FP_PI_OVER_2))
    U_JMP_NT(ms_fpatan_sign)

ms_fpatan_ret_0_or_pi:
    U_JCC_T.NZ(TMP8, ms_fpatan_ret_pi)
    TMP5 := FREADROM(FPROM(FP_ZERO))
    TMP5 := WUINSERT.SIGN(TMP5, TMP9)
    ST1 := FMOV(ZERO, TMP5)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)
ms_fpatan_ret_pi:
    TMP5 := FREADROM(FPROM(FP_PI_67))
    U_JMP_NT(ms_fpatan_sign)

ms_fpatan_nan_ia:
    ST1 := FADD.RC64(TMP0, TMP1, FP_PE_C1)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fpatan_is:
    FSW := OR.DSZ16(FSW, #0x41)
    TMP6 := MOVEFROMCREG(CR_FP_CW)
    TMP6 := AND.DSZ32(TMP6, #0x01)
    U_JCC_T.Z(TMP6, ms_fpatan_exit)
    TMP7 := FREADROM(FPROM(FP_QNAN_IND))
    ST1 := FMOV(ZERO, TMP7)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fpatan_exit:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)

; ==========================================================================
; MSROM routines (ms_x87_assist.asm)
; ==========================================================================

; =============================================================================
; Clean-room x87 Floating-Point Assist Handler (FP_ASSIST)
; =============================================================================
; Hardware (rob.sv:1701-1708, rrf.sv:330-345) preserves ST0..ST7 and seeds:
;   REG.21[31:0]  = {fop11[6], 6'd0, fop11[10:8], 1'b0, (&fop11[7:6]), fop11[5:0], 14'h0195}
;   REG.21.exp17  = assist cause code:
;                     0x00E00 = #IS stack underflow (ST0 empty)
;                     0x00C40 = #IA FCVT.FIX range overflow / NaN / Inf / unnormal
;   REG.23        = faulting uop result packet
;
; Dispatches strictly by REG.21 bit fields (ZERO FPLOOKUP / ZERO 619 ROM addresses).

.entry FP_ASSIST fp_assist

.const FP_ASSIST_BIT9     = 0x00000200   ; 0x00E00 (#IS) vs 0x00C40 (#IA)
.const FP_ASSIST_BIT17    = 0x00020000   ; fop11[3]: pop flag (FISTP vs FIST)
.const FP_ASSIST_BIT19    = 0x00080000   ; fop11[5]: 64-bit FISTP (DF /7)
.const FP_ASSIST_BIT24    = 0x01000000   ; fop11[10]: DF (16b/64b) vs DB (32b)
.const FP_INT16_INDEF     = 0x00008000
.const FP_INT32_INDEF     = 0x80000000

fp_assist:
    [BOM] TMPB := LEA.DSZ32(@REG_mem, @REG_mem, M_DISP, OA_SCALE_ASZ)
    TMP0 := FPEXTRACT_EXP17(FP_TMP_OP, ZERO)
    TMP1 := AND.DSZ32(TMP0, CROM(FP_ASSIST_BIT9))
    U_JCC_T.NZ(TMP1, ms_fp_assist_is)
    FSW := OR.DSZ16(FSW, #0x01)             ; #IA (IE=1)
    U_JMP_NT(ms_fp_assist_env)

ms_fp_assist_is:
    FSW := OR.DSZ16(FSW, #0x41)             ; #IS (IE=1, SF=1)

ms_fp_assist_env:
    SET_FP_DP(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    SINK := WUINSERT.FLAGS(ZERO, ZERO, FP_CLR_C1) ; clear C1 + update FIP/FCS/FOP
    TMP2 := MOVEFROMCREG(CR_FP_CW)
    TMP2 := AND.DSZ32(TMP2, #0x01)          ; FCW.IM
    U_JCC_T.Z(TMP2, ms_fp_assist_unmasked)

    ; Masked response: store integer indefinite (0x8000 / 0x80000000 / 0x80000000_00000000)
    ; and pop ST0 if fop11[3] (REG.21[17]) is set.
    TMP3 := MOVE.DSZ32(ZERO, FP_TMP_OP)
    TMP4 := AND.DSZ32(TMP3, CROM(FP_ASSIST_BIT19))
    U_JCC_T.NZ(TMP4, ms_fp_assist_fistp64)
    TMP4 := AND.DSZ32(TMP3, CROM(FP_ASSIST_BIT24))
    U_JCC_T.Z(TMP4, ms_fp_assist_fist32)

    ; 16-bit FIST / FISTP m16 (DF /2 or DF /3)
    TMP5 := MOVE.DSZ32(ZERO, CROM(FP_INT16_INDEF))
    STRD.DSZ32(ZERO, TMP5)
    STA.DSZ16(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    U_JMP_NT(ms_fp_assist_maybe_pop)

ms_fp_assist_fist32:
    ; 32-bit FIST / FISTP m32 (DB /2 or DB /3)
    TMP5 := MOVE.DSZ32(ZERO, CROM(FP_INT32_INDEF))
    STRD.DSZ32(ZERO, TMP5)
    STA.DSZ32(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    U_JMP_NT(ms_fp_assist_maybe_pop)

ms_fp_assist_fistp64:
    ; 64-bit FISTP m64 (DF /7) — probe both ends for cross-page atomicity
    TMP6 := ADD.DSZ32(TMPB, #7)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    CHECK_WRITE.DSZ8(ZERO_OFFSET, TMP6, OA_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO, ZERO)
    STA.DSZ32(ZERO_OFFSET, TMPB, OA_ASZ, SEG_OVR)
    TMP6 := ADD.DSZ32(TMPB, #4)
    TMP5 := MOVE.DSZ32(ZERO, CROM(FP_INT32_INDEF))
    STRD.DSZ32(ZERO, TMP5)
    STA.DSZ32(ZERO_OFFSET, TMP6, OA_ASZ, SEG_OVR)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fp_assist_maybe_pop:
    TMP4 := AND.DSZ32(TMP3, CROM(FP_ASSIST_BIT17))
    U_JCC_T.Z(TMP4, ms_fp_assist_unmasked)
    [EOM] FMOV(FP_FREE_POP, ST0, FP_STACK_POP)

ms_fp_assist_unmasked:
    [EOM] SINK := MOVE.DSZ32(ZERO, ZERO)
