// z86 12-bit Cuop opcode encodings, cuop_predecode_t mode enums,
// and x87 stack/FCC control byte constants.
//
// Synced with microcode/tools/isa.py and microcode/tools/predecode.py.
// A name identifies raw encoding bits only; OA/IA/U2/flow guards remain
// enforced explicitly by issue_pkg.sv and microcode/tools/predecode.py.
package z86_uop_pkg;
    import z86_pkg::*;

    // -------------------------------------------------------------------------
    // 12-bit Cuop family masks & namespace boundaries
    // -------------------------------------------------------------------------
    localparam logic [11:0] Z86_OP_NS_ARITH       = 12'h400, // 400h..7FFh sized integer/FP/STRD
                            Z86_OP_NS_MEM         = 12'h800, // 800h..FFFh memory/LEA/IO/checks
                            Z86_OP_MASK_DSZ       = 12'hc7f, // strips Opcode[9:7] DSZ/precision bits
                            Z86_OP_MASK_MEM       = 12'hc0f, // strips Opcode[9:4] DSZ/ASZ/scale bits
                            Z86_OP_MASK_COND      = 12'hff0; // strips Opcode[3:0] condition code

    // -------------------------------------------------------------------------
    // 000h..3FFh: Control, packet, flag, predicate, segment, FP & branch Cuops
    // -------------------------------------------------------------------------
    localparam logic [11:0] Z86_OP_MS_ENTRY           = 12'h000,
                            Z86_OP_MISJMP             = 12'h010,
                            Z86_OP_FMOV               = 12'h020,
                            Z86_OP_BSWAP              = 12'h021,
                            Z86_OP_FMERGE             = 12'h022,
                            Z86_OP_FXORS              = 12'h024,
                            Z86_OP_FCALCTW            = 12'h025,
                            Z86_OP_FANDNOT            = 12'h028,
                            Z86_OP_FPORDATATYPE       = 12'h029,
                            Z86_OP_SIGEVENT           = 12'h02a,
                            Z86_OP_FREADROM           = 12'h030,
                            Z86_OP_MOVETOCREG         = 12'h031,
                            Z86_OP_MOVEFROMCREG       = 12'h032,
                            Z86_OP_WRSEGFLD           = 12'h033,
                            Z86_OP_SYNC_CS_BASE       = 12'h034,
                            Z86_OP_FPOPCLASS          = 12'h035,
                            Z86_OP_FPLOOKUP           = 12'h036,
                            Z86_OP_MOVSEG             = 12'h038,
                            Z86_OP_RDSEGFLD           = 12'h03a,
                            Z86_OP_SEGBUILD           = 12'h03c,
                            Z86_OP_MISDECLP           = 12'h040,
                            Z86_OP_FPEXTRACT_FLAGS    = 12'h060,
                            Z86_OP_FPEXTRACT_EXP17    = 12'h061,
                            Z86_OP_FPEXTRACT_DTYPE    = 12'h062,
                            Z86_OP_FPEXTRACT_SEM2     = 12'h063,
                            Z86_OP_FPEXTRACT_SIGN     = 12'h064,
                            Z86_OP_FPEXTRACT_FRAC5    = 12'h065,
                            Z86_OP_FPEXTRACT_SEM4     = 12'h066,
                            Z86_OP_FXCH               = 12'h070,
                            Z86_OP_TRANSPORTUIP       = 12'h090,
                            Z86_OP_U_JMP_NT_093       = 12'h093,
                            Z86_OP_FCENTER_FRAC4      = 12'h0a0,
                            Z86_OP_FCENTER_FRAC2      = 12'h0a1,
                            Z86_OP_FCENTER_FRAC5      = 12'h0a5,
                            Z86_OP_CHECK_INST_BP      = 12'h0b0,
                            Z86_OP_PMH_LOAD_LOCK_PTE  = 12'h0b6,
                            Z86_OP_PMH_LOAD_LOCK_PDE  = 12'h0b9,
                            Z86_OP_WRMSLOOPCTRFBR     = 12'h0d1,
                            Z86_OP_LOADUAR            = 12'h0d2,
                            Z86_OP_FE_SYNC            = 12'h0d4,
                            Z86_OP_SET_NEXT_IP        = 12'h0d8,
                            Z86_OP_MERGE              = 12'h0e0,
                            Z86_OP_WUMERGE_SIGNEXP17  = 12'h0e3,
                            Z86_OP_WUMERGE_SIGN       = 12'h0e4,
                            Z86_OP_WUINSERT_FLAGS     = 12'h120,
                            Z86_OP_WUINSERT_EXP17     = 12'h121,
                            Z86_OP_WUINSERT_DTYPE     = 12'h122,
                            Z86_OP_WUINSERT_SIGN      = 12'h124,
                            Z86_OP_BUS_SPECIAL        = 12'h130,
                            Z86_OP_CACHE_MAINT        = 12'h131,
                            Z86_OP_MOB_FENCE          = 12'h134,
                            Z86_OP_PMH_STORE_PTE      = 12'h135,
                            Z86_OP_PMH_STORE_PDE      = 12'h136,
                            Z86_OP_INTEXTRACT_HI32    = 12'h160,
                            Z86_OP_INTEXTRACT_HI16    = 12'h161,
                            Z86_OP_INTEXTRACT_UP32    = 12'h162,
                            Z86_OP_BASE_SETCC         = 12'h180,
                            Z86_OP_FLAG_EXTRACT       = 12'h1c0,
                            Z86_OP_MOVEMERGEFLGS      = 12'h1c1,
                            // Authored XLAT-only helper encodings (not recovered MSROM words).
                            Z86_OP_XLAT_SAHF          = 12'h1c2,
                            Z86_OP_XLAT_CMC           = 12'h1c3,
                            Z86_OP_XLAT_X87_CHECK     = 12'h1c5,
                            Z86_OP_XLAT_FXAM          = 12'h1c6,
                            Z86_OP_LOADMAR_FP         = 12'h1c8,
                            Z86_OP_LOADMAR            = 12'h1c9,
                            Z86_OP_SYNC_SASZ          = 12'h1ca,
                            Z86_OP_PSELECT_VM_NO_VME  = 12'h200,
                            Z86_OP_PSELECT_VM86       = 12'h201,
                            Z86_OP_PSELECT_IOPL       = 12'h202,
                            Z86_OP_PSELECT_CPL0       = 12'h203,
                            Z86_OP_PSELECT_VME        = 12'h204,
                            Z86_OP_PSELECT_VIRTUAL_IF = 12'h205,
                            Z86_OP_PSELECT_IO_BITMAP  = 12'h207,
                            Z86_OP_PSELECT_PM         = 12'h208,
                            Z86_OP_PSELECT_RM         = 12'h209,
                            Z86_OP_PSELECT_VIRQ_MODE  = 12'h20a,
                            Z86_OP_U_JMP              = 12'h210,
                            Z86_OP_FMOV_CHK_SPEC      = 12'h220,
                            Z86_OP_FADD_MANT          = 12'h221,
                            Z86_OP_FCOMPARE_X87       = 12'h223,
                            Z86_OP_FSQRT              = 12'h225,
                            Z86_OP_FEXAMINE           = 12'h226,
                            Z86_OP_FNORM_SIGEXP       = 12'h227,
                            Z86_OP_FREM_TRUNC         = 12'h228,
                            Z86_OP_FSHR_EXP17_JAM     = 12'h229,
                            Z86_OP_FSHR_EXP17         = 12'h22a,
                            Z86_OP_FSHL_EXP17         = 12'h22b,
                            Z86_OP_FMUL_MANT36_PART   = 12'h22c,
                            Z86_OP_FSUB_MANT          = 12'h22d,
                            Z86_OP_FCOMPARE           = 12'h22f,
                            Z86_OP_BASE_CMOV          = 12'h240,
                            Z86_OP_U_JMP_NT           = 12'h250,
                            Z86_OP_CMOV2_C            = 12'h262,
                            Z86_OP_CMOV2_NC           = 12'h263,
                            Z86_OP_CMOV2_Z            = 12'h264,
                            Z86_OP_CMOV2_NZ           = 12'h265,
                            Z86_OP_CMOV2_BE           = 12'h266,
                            Z86_OP_CMOV2_NBE          = 12'h267,
                            Z86_OP_CMOV2_P            = 12'h26a,
                            Z86_OP_CMOV2_NP           = 12'h26b,
                            Z86_OP_BASE_M_JMP_REL     = 12'h280,
                            Z86_OP_U_JMP_INDIR        = 12'h290,
                            Z86_OP_M_RET              = 12'h291,
                            Z86_OP_M_CALL_INDIR       = 12'h292,
                            Z86_OP_M_JMP_INDIR        = 12'h298,
                            Z86_OP_U_JMP_INDIR_N      = 12'h2d0,
                            Z86_OP_BASE_U_JCC_T       = 12'h310,
                            Z86_OP_U_JCC_T_Z          = 12'h314,
                            Z86_OP_U_JCC_T_NZ         = 12'h315,
                            Z86_OP_BASE_U_JCC_N       = 12'h350,
                            Z86_OP_BASE_M_JCC_REL     = 12'h380,
                            Z86_OP_M_JCC_REL_NZ       = 12'h385,
                            Z86_OP_BASE_U_JCC_INDIR_T = 12'h390;

    // -------------------------------------------------------------------------
    // 400h..7FFh: Sized integer, shift, bit, mul/div, STRD & x87 FP families
    // Masked base opcodes (after `& Z86_OP_MASK_DSZ`)
    // -------------------------------------------------------------------------
    localparam logic [11:0] Z86_OP_BASE_MOVE          = 12'h400,
                            Z86_OP_BASE_MOVSX         = 12'h402,
                            Z86_OP_BASE_BT            = 12'h404,
                            Z86_OP_BASE_BTS           = 12'h405,
                            Z86_OP_BASE_BTR           = 12'h406,
                            Z86_OP_BASE_BTC           = 12'h407,
                            Z86_OP_BASE_ADD           = 12'h408,
                            Z86_OP_BASE_OR            = 12'h409,
                            Z86_OP_BASE_ADC           = 12'h40a,
                            Z86_OP_BASE_SBB           = 12'h40b,
                            Z86_OP_BASE_AND           = 12'h40c,
                            Z86_OP_BASE_SUB           = 12'h40d,
                            Z86_OP_BASE_XOR           = 12'h40e,
                            Z86_OP_BASE_AAA           = 12'h410,
                            Z86_OP_BASE_AAS           = 12'h411,
                            Z86_OP_BASE_DAA           = 12'h412,
                            Z86_OP_BASE_DAS           = 12'h413,
                            Z86_OP_BASE_BSF           = 12'h414,
                            Z86_OP_BASE_BSR           = 12'h415,
                            Z86_OP_BASE_ROL           = 12'h420,
                            Z86_OP_BASE_ROR           = 12'h421,
                            Z86_OP_BASE_RCL           = 12'h422,
                            Z86_OP_BASE_RCR           = 12'h423,
                            Z86_OP_BASE_SHL           = 12'h424,
                            Z86_OP_BASE_SHR           = 12'h425,
                            Z86_OP_BASE_SAR           = 12'h427,
                            Z86_OP_BASE_SHLC          = 12'h42c,
                            Z86_OP_BASE_SHRC          = 12'h42d,
                            Z86_OP_BASE_SHLD          = 12'h42e,
                            Z86_OP_BASE_SHRD          = 12'h42f,
                            Z86_OP_BASE_STRD          = 12'h430,
                            Z86_OP_BASE_FSTD_RAW      = 12'h432,
                            Z86_OP_BASE_FSTD          = 12'h433,
                            Z86_OP_BASE_SUB_NZ        = 12'h441,
                            Z86_OP_BASE_FADD_FIX      = 12'h460,
                            Z86_OP_BASE_MUL           = 12'h461,
                            Z86_OP_BASE_IMUL          = 12'h463,
                            Z86_OP_BASE_DIV           = 12'h464,
                            Z86_OP_BASE_FNORM_SINT    = 12'h465,
                            Z86_OP_BASE_IDIV          = 12'h466,
                            Z86_OP_BASE_FCVT_FIX      = 12'h467,
                            Z86_OP_BASE_FADD          = 12'h468,
                            Z86_OP_BASE_FMUL          = 12'h469,
                            Z86_OP_BASE_FPNORM_A      = 12'h46a,
                            Z86_OP_BASE_FPNORM_B      = 12'h46b,
                            Z86_OP_BASE_FSUB          = 12'h46c,
                            Z86_OP_BASE_FPREP_SINT    = 12'h46d,
                            Z86_OP_BASE_FDIV          = 12'h46e,
                            Z86_OP_BASE_WUCONCAT      = 12'h46f;

    // Concrete sized 400h..7FFh opcodes
    localparam logic [11:0] Z86_OP_MOVE_DSZ_OPSZ      = 12'h400,
                            Z86_OP_FSTD_REAL64_RAW    = 12'h432,
                            Z86_OP_FSTD_REAL64        = 12'h433,
                            Z86_OP_FNORM_SINT         = 12'h465,
                            Z86_OP_FADD_RCPC          = 12'h468,
                            Z86_OP_FSUB_RCPC          = 12'h46c,
                            Z86_OP_MUL_DSZ8           = 12'h4e1,
                            Z86_OP_IMUL_DSZ8          = 12'h4e3,
                            Z86_OP_DIV_DSZ8           = 12'h4e4,
                            Z86_OP_IDIV_DSZ8          = 12'h4e6,
                            Z86_OP_FCVT_FIX_TRUNC     = 12'h4e7,
                            Z86_OP_MOVE_DSZ16         = 12'h500,
                            Z86_OP_OR_DSZ16           = 12'h509,
                            Z86_OP_AND_DSZ16          = 12'h50c,
                            Z86_OP_FSTD_DSZ16         = 12'h533,
                            Z86_OP_MUL_DSZ16          = 12'h561,
                            Z86_OP_IMUL_DSZ16         = 12'h563,
                            Z86_OP_DIV_DSZ16          = 12'h564,
                            Z86_OP_FNORM_SINT16       = 12'h565,
                            Z86_OP_IDIV_DSZ16         = 12'h566,
                            Z86_OP_FCVT_FIX_RC16      = 12'h567,
                            Z86_OP_FPREP_SINT16       = 12'h56d,
                            Z86_OP_FSTD_SEXPT16       = 12'h5b3,
                            Z86_OP_MOVE_DSZ32         = 12'h600,
                            Z86_OP_BTS_DSZ32          = 12'h605,
                            Z86_OP_BTR_DSZ32          = 12'h606,
                            Z86_OP_OR_DSZ32           = 12'h609,
                            Z86_OP_AND_DSZ32          = 12'h60c,
                            Z86_OP_AAA                = 12'h610,
                            Z86_OP_AAS                = 12'h611,
                            Z86_OP_DAA                = 12'h612,
                            Z86_OP_DAS                = 12'h613,
                            Z86_OP_STRD               = 12'h630,
                            Z86_OP_FSTD_DSZ32         = 12'h633,
                            Z86_OP_SUB_NZ_DSZ32       = 12'h641,
                            Z86_OP_FPALU_MGRP0        = 12'h660, // OA_OP alias; OA0 = FADD_FIX_RC24
                            Z86_OP_FADD_FIX_RC24      = 12'h660,
                            Z86_OP_MUL_DSZ32          = 12'h661,
                            Z86_OP_IMUL_DSZ32         = 12'h663,
                            Z86_OP_DIV_DSZ32          = 12'h664,
                            Z86_OP_FNORM_SINT32       = 12'h665,
                            Z86_OP_IDIV_DSZ32         = 12'h666,
                            Z86_OP_FCVT_FIX_RC32      = 12'h667,
                            Z86_OP_FMUL_RCPC          = 12'h669,
                            Z86_OP_FPNORM_RC24        = 12'h66a,
                            Z86_OP_FPREP_SINT32       = 12'h66d,
                            Z86_OP_FDIV_RCPC          = 12'h66e,
                            Z86_OP_WUCONCAT_DSZ32     = 12'h66f,
                            Z86_OP_FSTD_REAL32_RAW    = 12'h6b2,
                            Z86_OP_FSTD_REAL32        = 12'h6b3,
                            Z86_OP_FADD_FIX_RCPC      = 12'h6e0,
                            Z86_OP_FSTD_DSZ64         = 12'h733,
                            Z86_OP_FADD_FIX_RC53      = 12'h760,
                            Z86_OP_FNORM_SINT64       = 12'h765,
                            Z86_OP_FCVT_FIX_RC        = 12'h767,
                            Z86_OP_FMUL_RNE64         = 12'h769,
                            Z86_OP_FPNORM_RC53        = 12'h76a,
                            Z86_OP_FPREP_SINT64       = 12'h76d,
                            Z86_OP_FSTD_MANT64        = 12'h7b3,
                            Z86_OP_FADD_FIX_RC64      = 12'h7e0,
                            Z86_OP_FMUL_RC64          = 12'h7e9,
                            Z86_OP_FPNORM_RC64        = 12'h7ea,
                            Z86_OP_FPNORM             = 12'h7eb;

    // -------------------------------------------------------------------------
    // 800h..FFFh: Memory, FP memory, LEA, I/O & address-check Cuops
    // -------------------------------------------------------------------------
    localparam logic [11:0] Z86_OP_BASE_STA           = 12'h800,
                            Z86_OP_BASE_STA_LOCK      = 12'h801,
                            Z86_OP_BASE_LOAD          = 12'h804,
                            Z86_OP_BASE_LOAD_LOCK     = 12'h805,
                            Z86_OP_BASE_LOAD_SX       = 12'h806,
                            Z86_OP_BASE_XLOAD         = 12'h80c,
                            Z86_OP_BASE_XLOAD_LOCK    = 12'h80d,
                            Z86_OP_BASE_LEA           = 12'hc00,
                            Z86_OP_BASE_STA_NZ        = 12'hc44,
                            Z86_OP_BASE_LOAD_NZ       = 12'hc48;

    localparam logic [11:0] Z86_OP_FSTA_REAL64_FDP    = 12'h842,
                            Z86_OP_FSTA_REAL64        = 12'h843,
                            Z86_OP_FLD_REAL64_FDP     = 12'h848,
                            Z86_OP_FLD_REAL64         = 12'h849,
                            Z86_OP_FSTA_DSZ16         = 12'h942,
                            Z86_OP_FSTA_RAW16         = 12'h943,
                            Z86_OP_FLD_SINT16         = 12'h949,
                            Z86_OP_FSTA_SEXPT16_FDP   = 12'h9c2,
                            Z86_OP_FSTA_SEXPT16       = 12'h9c3,
                            Z86_OP_FLD_SEXPT16        = 12'h9c9,
                            Z86_OP_FSTA_DSZ32         = 12'ha42,
                            Z86_OP_FSTA_RAW32         = 12'ha43,
                            Z86_OP_FLD_RAW32          = 12'ha49,
                            Z86_OP_FSTA_REAL32_FDP    = 12'hac2,
                            Z86_OP_FSTA_REAL32        = 12'hac3,
                            Z86_OP_FLD_REAL32_FDP     = 12'hac8,
                            Z86_OP_FLD_REAL32         = 12'hac9,
                            Z86_OP_FSTA_DSZ64         = 12'hb42,
                            Z86_OP_FSTA_RAW64         = 12'hb43,
                            Z86_OP_FLD_RAW64          = 12'hb49,
                            Z86_OP_FSTA_MANT64        = 12'hbc3,
                            Z86_OP_FLD_MANT64         = 12'hbc9,
                            Z86_OP_PORTOUT_DSZ_OPSZ   = 12'hc03,
                            Z86_OP_PORTIN_DSZ_OPSZ    = 12'hc05,
                            Z86_OP_CHECK_STACK        = 12'hc0b,
                            Z86_OP_CHECK_STACK_SC2    = 12'hc1b,
                            Z86_OP_CHECK_WRITE_OPSZ   = 12'hc4b,
                            Z86_OP_PORTOUT_DSZ8       = 12'hc83,
                            Z86_OP_PORTIN_DSZ8        = 12'hc85,
                            Z86_OP_CC1                = 12'hcc1,
                            Z86_OP_CHECK_READ_DSZ8    = 12'hcc9,
                            Z86_OP_CHECK_WRITE_DSZ8   = 12'hccb,
                            Z86_OP_SET_FP_DP          = 12'hccc,
                            Z86_OP_CHECK_MEM_WB_DSZ8  = 12'hccd,
                            Z86_OP_PORTOUT_DSZ16      = 12'hd03,
                            Z86_OP_PORTIN_DSZ16       = 12'hd05,
                            Z86_OP_CHECK_WRITE_DSZ16  = 12'hd4b,
                            Z86_OP_PORTOUT_DSZ32      = 12'he03,
                            Z86_OP_PORTIN_DSZ32       = 12'he05,
                            Z86_OP_LEA_LINEAR         = 12'he41,
                            Z86_OP_CHECK_WRITE_DSZ64  = 12'hf0b,
                            Z86_OP_STA_ALLOC_DSZ64    = 12'hf46;

    // -------------------------------------------------------------------------
    // cuop_predecode_t field mode enums (synced with microcode/tools/predecode.py)
    // -------------------------------------------------------------------------
    localparam logic [2:0] PRE_SZ_FIXED0     = 3'd0,
                           PRE_SZ_FIXED1     = 3'd1,
                           PRE_SZ_FIXED2     = 3'd2,
                           PRE_SZ_FIXED3     = 3'd3,
                           PRE_SZ_MACRO_OPSZ = 3'd4,
                           PRE_SZ_MACRO_ASZ  = 3'd5,
                           PRE_SZ_MACRO_SASZ = 3'd6;

    localparam logic [2:0] PRE_ESZ_OPSIZE  = 3'd0,
                           PRE_ESZ_FIXED0  = 3'd1,
                           PRE_ESZ_FIXED1  = 3'd2,
                           PRE_ESZ_FIXED2  = 3'd3,
                           PRE_ESZ_FIXED3  = 3'd4,
                           PRE_ESZ_CC1_ASZ = 3'd5;

    localparam logic [2:0] PRE_OPA_S1      = 3'd0,
                           PRE_OPA_S2      = 3'd1,
                           PRE_OPA_IMM0    = 3'd2,
                           PRE_OPA_IMM_NZ  = 3'd3,
                           PRE_OPA_IMM1    = 3'd4,
                           PRE_OPA_CS_BASE = 3'd5,
                           PRE_OPA_REL     = 3'd6;

    localparam logic [2:0] PRE_OPB_S2      = 3'd0,
                           PRE_OPB_S1      = 3'd1,
                           PRE_OPB_IMM0    = 3'd2,
                           PRE_OPB_IMM_NZ  = 3'd3,
                           PRE_OPB_IMM1    = 3'd4,
                           PRE_OPB_REG37   = 3'd5,
                           PRE_OPB_REL     = 3'd6;

    localparam logic [4:0] PRE_IMM_NONE            = 5'd0,
                           PRE_IMM_S1_RAW_SEXT     = 5'd1,
                           PRE_IMM_S2_RAW_SEXT     = 5'd2,
                           PRE_IMM_DISP_RAW_SEXT   = 5'd3,
                           PRE_IMM_DISP_ALIAS      = 5'd4,
                           PRE_IMM_S1_CROM         = 5'd5,
                           PRE_IMM_S2_CROM         = 5'd6,
                           PRE_IMM_S1_ALIAS_IMM    = 5'd7,
                           PRE_IMM_S2_ALIAS_IMM    = 5'd8,
                           PRE_IMM_S1_ALIAS_IMM2   = 5'd9,
                           PRE_IMM_S2_ALIAS_IMM2   = 5'd10,
                           PRE_IMM_S1_OP_BYTES     = 5'd11,
                           PRE_IMM_S2_OP_BYTES     = 5'd12,
                           PRE_IMM_S2_NEXT_IP      = 5'd13,
                           PRE_IMM_S2_REL_IP       = 5'd14,
                           PRE_IMM_DISP_STRING_SLOT = 5'd15,
                           PRE_IMM_DISP_STRING_CTX = 5'd16,
                           PRE_IMM_OP_RAW_ZEXT     = 5'd17,
                           PRE_IMM_OP_IA_IMM       = 5'd18,
                           PRE_IMM_OP_UIP_TARGET   = 5'd19,
                           PRE_IMM_OP_CS_BASE      = 5'd20,
                           PRE_IMM_OP_CONST1       = 5'd21,
                           PRE_IMM_DISP_SEG        = 5'd22,
                           PRE_IMM_S1_CS_BASE      = 5'd23,
                           PRE_IMM_DISP_FP_CTRL    = 5'd24,
                           PRE_IMM_DISP_FP_CTRL_ENV = 5'd25,
                           PRE_IMM_DISP_FP_CHECK   = 5'd26,
                           PRE_IMM_DISP_FP_PIPE    = 5'd27;

    // -------------------------------------------------------------------------
    // Macro aliases, UAR views, Stage 15->16 decode metadata, and BAC packets
    // (US5559974 Fig. 5; US5721855 Fig. 11a).
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic operand32;
        logic stack32;
        logic data_size_valid;
        logic [1:0] data_size;
        logic [2:0] string_bytes;
        logic [1:0] alu_alias_family;
        logic [2:0] alu_group;
        logic [3:0] condition;
        logic [2:0] opreg;
        logic opreg_valid;
        logic [2:0] modreg, modrm;
        logic modrm_valid;
        logic modrm_register;
        logic modrm_size_valid;
        logic [1:0] modrm_size;
        logic [31:0] immediate;
        logic immediate_valid;
        logic [15:0] immediate_second;
        logic immediate_second_valid;
        logic ram_only_loads;
        logic [31:0] relative_ip;
        logic [31:0] next_ip;
        logic [31:0] cs_base;
        address_t address;
        logic base_present, index_present;
        logic [2:0] base, index, segment;
    } macro_alias_t;

    typedef struct packed {
        logic valid;
        logic [2:0][7:0] selector;
        logic [2:0][3:0] role;
        logic [2:0][5:0] qualifier;
    } micro_alias_t;

    typedef struct packed {
        logic valid;
        logic [2:0] usable;
        logic [2:0][15:0] operand;
        logic [2:0][1:0] size_alias;
    } micro_alias_view_t;

    typedef struct packed {
        logic [31:0] pc, target, prediction_target;
        logic prediction_taken;
        logic [4:0] count, length, stores, loads;
        logic serial, md, flags_state, branch, conditional, dynamic, fault_prefix, interrupt_flow;
        logic buffered_stores;
        logic [1:0] rep_compare;
        logic [2:0] string_bytes;
        logic string_source, addr32;
        logic [1:0] branch_type;
        logic [4:0] rsb_used;
        logic [10:0] train_ghr, restore_ghr;
        logic [10:0] fop11;
        logic [1:0] x87_gate;
    } decode_metadata_t;

    typedef struct packed {
        logic [31:0] pc, payload, prediction_target;
        logic [4:0] length;
        logic [1:0] kind, token;
        logic lane2;
        logic conditional, serial, wide, operand32, near_call, near_ret;
        logic prediction_enabled, prediction_hit, prediction_taken, rsb_spec_applied;
        logic fast_spec_valid, fast_early_take, fast_cond;
    } bac_request_t;

    typedef struct packed {
        logic [31:0] pc, target, relative_ip, prediction_target;
        logic prediction_taken;
        logic [4:0] rsb_used;
        logic [1:0] token;
        logic lane2;
    } bac_result_t;

    function automatic macro_info_t decode_macro_header(input decode_metadata_t metadata);
        macro_info_t header;
        header = '0;
        header.pc = metadata.pc;
        header.count = metadata.count;
        header.length = metadata.length;
        header.stores = metadata.stores;
        header.loads = metadata.loads;
        header.serial = metadata.serial;
        header.fault_prefix = metadata.fault_prefix;
        header.streaming = metadata.dynamic;
        header.buffered_stores = metadata.buffered_stores;
        header.rep_compare = metadata.rep_compare;
        header.string_bytes = metadata.string_bytes;
        header.string_source = metadata.string_source;
        header.addr32 = metadata.addr32;
        header.md = metadata.md;
        header.flags_state = metadata.flags_state;
        header.branch = metadata.branch;
        header.conditional = metadata.conditional;
        header.branch_type = metadata.branch_type;
        header.rsb_used = metadata.rsb_used;
        header.train_ghr = metadata.train_ghr;
        header.restore_ghr = metadata.restore_ghr;
        header.direct_target = metadata.target;
        header.predicted_taken = metadata.prediction_taken;
        header.predicted_target = metadata.prediction_target;
        header.fop11 = metadata.fop11;
        header.x87_gate = metadata.x87_gate;
        return header;
    endfunction

    // -------------------------------------------------------------------------
    // 619 x87 stack-control immediate[7:0], U2[7:0] & Stage-16L RAT/fRAT predecode
    // -------------------------------------------------------------------------
    localparam logic [7:0] FP_IMM_POP_MARK   = 8'h11,
                           FP_IMM_PUSH       = 8'h12,
                           FP_IMM_MARK_DST   = 8'h14,
                           FP_IMM_PUSH_FBLD  = 8'h1a,
                           FP_IMM_CHK_ST0    = 8'h24,
                           FP_IMM_INC_TOP    = 8'h31,
                           FP_IMM_DEC_TOP    = 8'h32,
                           FP_IMM_CHK_ST7    = 8'h3c,
                           FP_IMM_POP_SRC1   = 8'h79,
                           FP_IMM_FSTP       = 8'h91,
                           FP_IMM_FREE_POP   = 8'hb1,
                           FP_IMM_FREE_SLOT  = 8'hb4,
                           FP_IMM_POP_SRC2   = 8'hb9,
                           FP_IMM_SYNC_0F4   = 8'hf4;

    localparam logic [7:0] FP_U2_CMP_EF      = 8'h0f,
                           FP_U2_CLEAR_C1    = 8'h49,
                           FP_U2_CMP_X87     = 8'h4d,
                           FP_U2_PUB_PE      = 8'h50,
                           FP_U2_PUB_PE_C1   = 8'h59,
                           FP_U2_CMP_EF_POP  = 8'h8f,
                           FP_U2_FSTA_POP    = 8'hb1,
                           FP_U2_CLEAR_C1_P  = 8'hc9,
                           FP_U2_CMP_X87_P   = 8'hcd,
                           FP_U2_PUB_PE_C1_P = 8'hd9;

    localparam logic [1:0] FP_FCC_WR_NONE    = 2'd0,
                           FP_FCC_WR_CLR_C1  = 2'd1,
                           FP_FCC_WR_C1_WB   = 2'd2,
                           FP_FCC_WR_ALL4_WB = 2'd3;

    typedef struct packed {
        flag_mask_t guaranteed_fmask;
        logic       z24_imm;
        logic       z16_imm;
        logic       z8_mid_imm;
        logic       z8_lo_imm;
        logic       merge_b_base;
        logic       merge_b_cs_dep;
        logic       merge_a_ok;
        logic       merge_ld_b_ok;
        logic       same_reg_zero;
        logic       zext_from8;
        logic       zext_from16;
        logic       zext_pw;
        logic       ld_rrf_uop;
    } rat_int_predec_t;

    typedef struct packed {
        fp_retire_op_t op;
        logic [1:0]    fcc_write;
        logic [3:0]    fcc_wr_mask;
        logic          env_reg;
        logic          env_mem;
        logic          a_stk;
        logic          b_stk;
        logic          d_stk;
        logic          slot_a_is_a;
        logic          slot_a_is_b;
        logic          slot_b_is_b;
        logic          chk_src_b;
        logic          chk_dst_occ;
        logic          chk_st0_empty;
        logic          chk_fxch;
        logic          pipe_arith_src;
        logic          pipe_pop_guard;
        logic          is_merge;
        logic          is_check_wait;
        logic          is_cmp_x87;
    } fp_rat_dec_t;

    typedef struct packed {
        rat_int_predec_t int_dec;
        fp_rat_dec_t     fp_dec;
    } rat_predec_t;

    function automatic logic is_zext_partial_writer_uop(input uop_t u);
        return (u.kind == U_LD    && (u.op inside {LD_READ, LD_RMW, LD_RAM_ONLY})) ||
               (u.kind == U_ALU   && !(u.op inside {ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS, ALU_SUB_NZ})) ||
               (u.kind == U_MOV   && (u.op == 5'd0)) ||
               (u.kind == U_FP    && (u.op == FP_OP_MERGE)) ||
               (u.kind == U_SHIFT) ||
               (u.kind == U_SET);
    endfunction

    function automatic rat_int_predec_t compute_rat_int_predec(input uop_t u);
        rat_int_predec_t r;
        extraction_t dl_p;
        logic gpr_partial, gpr_partial_b0, ld_plain;
        logic imm_ok, a_is_zero, a_is_pay, b_is_zero, b_is_pay;
        logic imm_mov_zero, imm_mov_pay, imm_and_zero, imm_and_pay;
        logic imm_shr_hi24, imm_shr_hi16;
        logic imm_hi16_z, imm_mid8_z, imm_lo8_z, imm_hi24_z;
        dl_p           = written_lane(u);
        gpr_partial    = (u.dest != 8'(NONE)) && (u.dest < 8'd8) && (dl_p.size < 2'd2);
        gpr_partial_b0 = gpr_partial && u.b.imm && (u.b.selector == 8'(LITERAL_ZERO));
        ld_plain       = (u.kind == U_LD) && (u.op inside {LD_READ, LD_RMW, LD_RAM_ONLY}) && !u.address_counted;
        imm_ok       = !u.immediate_rom;
        a_is_zero    = (u.a.selector == LITERAL_ZERO);
        a_is_pay     = (u.a.selector == LITERAL_PAYLOAD);
        b_is_zero    = (u.b.selector == LITERAL_ZERO);
        b_is_pay     = (u.b.selector == LITERAL_PAYLOAD);
        imm_hi16_z   = (u.immediate[31:16] == 16'd0);
        imm_mid8_z   = (u.immediate[15:8]  == 8'd0);
        imm_lo8_z    = (u.immediate[7:0]   == 8'd0);
        imm_hi24_z   = imm_hi16_z && imm_mid8_z;
        imm_mov_zero = (u.kind == U_MOV) && (u.op == 5'd0) && u.a.imm && imm_ok && a_is_zero;
        imm_mov_pay  = (u.kind == U_MOV) && (u.op == 5'd0) && u.a.imm && imm_ok && a_is_pay;
        imm_and_zero = (u.kind == U_ALU) && (u.op == ALU_AND) && u.b.imm && imm_ok && b_is_zero;
        imm_and_pay  = (u.kind == U_ALU) && (u.op == ALU_AND) && u.b.imm && imm_ok && b_is_pay;
        imm_shr_hi24 = (u.kind == U_SHIFT) && (u.op == 5'd5) && u.b.imm && imm_ok &&
                       b_is_pay && (u.immediate[4:3] == 2'b11);
        imm_shr_hi16 = (u.kind == U_SHIFT) && (u.op == 5'd5) && u.b.imm && imm_ok &&
                       b_is_pay && u.immediate[4];
        r.guaranteed_fmask = guaranteed_flags(u);
        r.z24_imm          = imm_mov_zero || imm_and_zero || imm_shr_hi24 ||
                             ((imm_mov_pay || imm_and_pay) && imm_hi24_z);
        r.z16_imm          = imm_mov_zero || imm_and_zero || imm_shr_hi16 ||
                             ((imm_mov_pay || imm_and_pay) && imm_hi16_z);
        r.z8_mid_imm       = imm_mov_zero || imm_and_zero ||
                             (imm_mov_pay && imm_mid8_z) || (imm_and_pay && imm_hi24_z);
        r.z8_lo_imm        = imm_mov_zero || (imm_mov_pay && imm_lo8_z);
        r.merge_b_base     = gpr_partial_b0 &&
            ((u.kind == U_MOV && u.op == 5'd0) ||
             (u.kind == U_SET) ||
             (u.kind == U_SEXT) ||
             (ld_plain && (dl_p.size == 2'd0)));
        r.merge_b_cs_dep   = gpr_partial_b0 && ld_plain && (dl_p.size == 2'd1);
        r.merge_a_ok       = gpr_partial &&
            !u.a.imm && (u.a.selector == u.dest) &&
            ((!dl_p.high8 &&
              ((u.kind == U_ALU &&
                !(u.op inside {ALU_AAA, ALU_AAS, ALU_DAA, ALU_DAS, ALU_SUB_NZ}) &&
                !(u.flags_local && u.flags_read)) ||
               (u.kind == U_SHIFT))) ||
             (ld_plain && u.a.size == 2'd2 && !u.a.high8));
        r.merge_ld_b_ok    = gpr_partial &&
            !u.b.imm && (u.b.selector == u.dest) &&
            u.b.size == 2'd2 && !u.b.high8 && ld_plain;
        r.same_reg_zero    = (u.kind == U_ALU) && (u.op inside {ALU_XOR, ALU_SUBT}) &&
            !u.a.imm && !u.b.imm && (u.a.selector == u.b.selector) &&
            (u.a.size == u.b.size) && (u.a.high8 == u.b.high8);
        r.zext_from8       = ((u.kind == U_MOV && u.op == 5'd0 && u.dest_size_override && u.size == 2'd0) ||
                              (u.kind == U_LD && u.op == LD_ZX8));
        r.zext_from16      = ((u.kind == U_MOV && u.op == 5'd0 && u.dest_size_override && u.size == 2'd1) ||
                              (u.kind == U_LD && u.op == LD_ZX16));
        r.zext_pw          = is_zext_partial_writer_uop(u);
        r.ld_rrf_uop       = ld_plain;
        return r;
    endfunction

    function automatic fp_rat_dec_t decode_fp_rat_uop(input uop_t u);
        fp_rat_dec_t d;
        logic [7:0] fp_imm8, fp_u2;
        logic [3:0] fcc_m;
        fp_imm8 = u.immediate[7:0];
        fp_u2   = u.immediate[15:8];
        fcc_m   = 4'd0;
        d       = '0;
        d.a_stk = !u.a.imm && is_fp_stack_reg(u.a.selector);
        d.b_stk = !u.b.imm && is_fp_stack_reg(u.b.selector);
        d.d_stk = is_fp_stack_reg(u.dest);

        if (u.kind == U_FP) begin
            d.fcc_write = (fp_u2 == FP_U2_CLEAR_C1 || fp_u2 == FP_U2_CLEAR_C1_P) ? FP_FCC_WR_CLR_C1 : FP_FCC_WR_NONE;
            d.env_reg   = (u.op != FP_OP_FSW_AND) && u.immediate[16];
            d.env_mem   = (u.op != FP_OP_FSW_AND) && u.immediate[17];
            if (d.fcc_write != FP_FCC_WR_NONE) d.fcc_wr_mask = 4'b0010;
            case (u.op)
                FP_OP_MOV: begin
                    case (fp_imm8)
                        FP_IMM_PUSH, FP_IMM_PUSH_FBLD: begin
                            d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_MARK_DST: begin
                            d.op = FP_RET_MARK_DST; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_POP_MARK: begin
                            d.op = FP_RET_POP_MARK; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_FSTP: begin
                            d.op = FP_RET_FSTP; d.chk_src_b = 1'b1;
                        end
                        FP_IMM_FREE_POP:  d.op = FP_RET_FREE_POP;
                        FP_IMM_FREE_SLOT: begin d.op = FP_RET_FREE_SLOT; d.slot_a_is_b = 1'b1; end
                        FP_IMM_INC_TOP:   d.op = FP_RET_INC_TOP;
                        FP_IMM_DEC_TOP:   d.op = FP_RET_DEC_TOP;
                        FP_IMM_CHK_ST0:   d.chk_st0_empty = 1'b1;
                        FP_IMM_CHK_ST7:   d.chk_dst_occ = d.d_stk;
                        default: ;
                    endcase
                end
                FP_OP_FXCH: begin
                    if (fp_imm8 == FP_IMM_SYNC_0F4) begin
                        d.op = FP_RET_SYNC_0F4;
                    end else begin
                        d.op = FP_RET_FXCH;
                        d.slot_b_is_b = 1'b1;
                        d.chk_fxch = d.env_reg;
                    end
                end
                FP_OP_CHECK:     d.is_check_wait = (u.immediate[1:0] != 2'd0);
                FP_OP_MERGE:     d.is_merge = 1'b1;
                FP_OP_FCC_CLEAR: begin
                    fcc_m         = (u.aux.fp.fcc_mask == 4'd0 && !u.aux.fp.pub_pe) ? 4'b1111 : u.aux.fp.fcc_mask;
                    d.env_reg     = u.aux.fp.env_reg;
                    d.op          = FP_RET_FCC_CLEAR;
                    d.fcc_write   = (fcc_m == 4'b1111) ? FP_FCC_WR_ALL4_WB :
                                    (fcc_m != 4'd0 ? FP_FCC_WR_C1_WB : FP_FCC_WR_NONE);
                    d.fcc_wr_mask = fcc_m;
                end
                FP_OP_FSW_AND: begin
                    d.op = FP_RET_FSW_AND; d.fcc_write = FP_FCC_WR_C1_WB; d.fcc_wr_mask = 4'b0010;
                end
                FP_OP_FSW_WRITE: begin
                    d.op = FP_RET_FSW_WRITE; d.fcc_write = FP_FCC_WR_ALL4_WB; d.fcc_wr_mask = 4'b1111;
                end
                FP_OP_FIP_WRITE: d.op = FP_RET_FIP_WRITE;
                FP_OP_TOP_RESET: d.op = FP_RET_TOP_RESET;
                FP_OP_EXAMINE: begin
                    if (u.immediate[18] || u.immediate[19]) begin
                        d.fcc_write = FP_FCC_WR_ALL4_WB; d.fcc_wr_mask = 4'b1111;
                    end
                end
                FP_OP_MERGE_SE: begin
                    if (fp_imm8 == FP_IMM_PUSH && d.d_stk) begin
                        d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1;
                    end
                end
                FP_OP_INSERT_SUB: begin
                    if (fp_imm8 == FP_IMM_DEC_TOP && fp_u2[7]) d.op = FP_RET_DEC_TOP;
                    else if (d.d_stk)                          d.op = FP_RET_MARK_DST;
                end
                default: begin
                    if (d.d_stk) d.op = FP_RET_MARK_DST;
                end
            endcase
        end else if (u.kind == U_FP_PIPE) begin
            d.env_reg        = u.immediate[16];
            d.env_mem        = u.immediate[17];
            d.pipe_arith_src = (u.op inside {FP_PIPE_ADD, FP_PIPE_SUB, FP_PIPE_MUL, FP_PIPE_DIV,
                                             FP_PIPE_SQRT, FP_PIPE_CMP_X87, FP_PIPE_CMP_EF});
            d.is_cmp_x87     = (u.op == FP_PIPE_CMP_X87);
            if (u.op == FP_PIPE_CMP_X87 && (fp_u2 inside {FP_U2_CMP_X87, FP_U2_CMP_X87_P})) begin
                d.fcc_write = FP_FCC_WR_ALL4_WB; d.fcc_wr_mask = 4'b1111;
            end else if (fp_u2 inside {FP_U2_CLEAR_C1, FP_U2_PUB_PE_C1, FP_U2_CLEAR_C1_P, FP_U2_PUB_PE_C1_P,
                                       FP_U2_PUB_PE, FP_U2_CMP_EF_POP, FP_U2_CMP_EF}) begin
                d.fcc_write = FP_FCC_WR_C1_WB; d.fcc_wr_mask = 4'b0010;
            end
            if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_PUSH && d.d_stk) begin
                d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1;
            end else if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_DEC_TOP && d.d_stk) begin
                d.op = FP_RET_DEC_TOP;
            end else if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_POP_SRC1 && fp_u2[7]) begin
                d.op = d.d_stk ? FP_RET_FSTP : FP_RET_FREE_POP;
                d.slot_a_is_a = 1'b1;
                d.pipe_pop_guard = 1'b1;
            end else if (u.op != FP_PIPE_READROM && fp_imm8 == FP_IMM_POP_SRC2 && fp_u2[7]) begin
                d.op = FP_RET_FSTP;
                d.slot_a_is_b = 1'b1;
                d.pipe_pop_guard = 1'b1;
            end else if (d.d_stk) begin
                d.op = FP_RET_MARK_DST;
                d.pipe_pop_guard = 1'b1;
            end
        end else if (u.kind == U_LD && (u.op inside {LD_FP_REAL32, LD_FP_REAL64, LD_FP_MANT64, LD_FP_SEXPT16, LD_FP_SINT16, LD_FP_RAW32, LD_FP_RAW64})) begin
            d.env_mem = u.high8;
            if (u.op inside {LD_FP_REAL32, LD_FP_REAL64}) begin
                d.fcc_write   = d.d_stk ? FP_FCC_WR_CLR_C1 : FP_FCC_WR_C1_WB;
                d.fcc_wr_mask = 4'b0010;
                if (d.d_stk) begin
                    d.op = FP_RET_PUSH; d.chk_dst_occ = 1'b1;
                end
            end else if (u.op == LD_FP_SEXPT16 && u.aux.ld.sexpt_clr_c1) begin
                d.fcc_write = FP_FCC_WR_CLR_C1; d.fcc_wr_mask = 4'b0010;
            end
        end else if (u.kind == U_STA && (u.high8 || u.aux.sta.fp_inc_top)) begin
            d.env_mem = u.high8;
            if (u.aux.sta.fp_inc_top) d.op = FP_RET_INC_TOP;
        end else if (u.kind == U_CHECK_ADDR && u.op == CHECK_SET_FP_DP) begin
            d.env_reg = 1'b1; d.env_mem = 1'b1;
        end else if (u.kind == U_STD && u.op[4]) begin
            if (u.high8) begin
                d.fcc_write = FP_FCC_WR_C1_WB; d.fcc_wr_mask = 4'b0010;
            end else if (fp_u2 inside {FP_U2_CLEAR_C1, FP_U2_CLEAR_C1_P}) begin
                d.fcc_write = FP_FCC_WR_CLR_C1; d.fcc_wr_mask = 4'b0010;
            end
            if ((fp_imm8 == FP_IMM_FREE_POP || fp_imm8 == FP_IMM_POP_SRC1) && fp_u2[7])
                d.op = FP_RET_FREE_POP;
            else if (fp_imm8 == FP_IMM_FREE_SLOT && fp_u2[7])
                d.op = FP_RET_FREE_SLOT;
        end else if (u.kind == U_SELECT && d.d_stk) begin
            d.env_reg = 1'b1;
        end
        return d;
    endfunction

endpackage
