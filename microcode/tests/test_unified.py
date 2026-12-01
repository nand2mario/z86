"""Unit tests for the unified @inst + [MS] + .macro microcode parser and symbolic mnemonics."""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools import isa
from tools.assembler import OpenAssembler
from tools.build import compile_open_msrom
from tools.unified import finalize_inst_forms, materialize_inst_forms, parse_unified_sources


class TestUnifiedMicrocode(unittest.TestCase):
    def test_inst_simple_xlat4_ms_entry_and_macros(self) -> None:
        src = """
.const ONE64 = 0x1
.macro INC_REG
    @REG_op := ADD.OPSZ(@REG_op, #1, OA_DSZ, F_OSZAP)
.endmacro

@inst inc_r32 op=40/F8 osz=32 [SIMPLE]
    .expand INC_REG

@inst movs8 op=A4 [XLAT4]
    TMP0 := LOAD.OPSZ(ZERO_OFFSET, ESI_ASZ, OA_DSZ_ASZ, SEG_OVR)
    STRD.DSZ32(ZERO_VAL, TMP0)
    STA.OPSZ(ZERO_OFFSET, EDI_ASZ, SEG_ES, OA_DSZ_ASZ)
[MS] ms_movs_tail:
    ESI_ASZ := ADDR_ADD(M_STRIDE, ESI_ASZ, SEG_LINSEG, OA_ASZ)
    [EOM] EDI_ASZ := ADDR_ADD(M_STRIDE, EDI_ASZ, SEG_LINSEG, OA_ASZ)

@inst rep_movs8 op=A4 rep=f2,f3 [ENTRY, REP]
ms_rep_movs:
    [EOM] MOVE.DSZ8(ZERO_VAL)
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "sample.asm"
            p.write_text(src)
            asm = OpenAssembler()
            pending, macros = parse_unified_sources([p], asm)
            expanded, _ = materialize_inst_forms(pending, macros, asm)
            prog = asm.link()
            compiled = finalize_inst_forms(expanded, prog.labels)

        by_name = {cf.form.name: cf for cf in compiled}
        self.assertEqual(by_name["inc_r32"].form.route, "xlat1")
        self.assertEqual(len(by_name["inc_r32"].words), 1)
        w0 = isa.unpack_cuop(by_name["inc_r32"].words[0])
        self.assertEqual(w0.flow, isa.FLOW_BOM_EOM)
        self.assertEqual(w0.u2, isa.FLAG_PROFILES["F_OSZAP"])

        self.assertEqual(by_name["movs8"].form.route, "xlat4_then_msrom")
        self.assertEqual(len(by_name["movs8"].words), 3)
        self.assertEqual(by_name["movs8"].cont_uip, prog.labels["ms_movs_tail"])

        self.assertEqual(by_name["rep_movs8"].form.route, "msrom")
        self.assertEqual(by_name["rep_movs8"].form.sequence, "rep")
        self.assertEqual(by_name["rep_movs8"].entry_uip, prog.labels["ms_rep_movs"])

    def test_symbolic_field_mnemonics(self) -> None:
        asm = OpenAssembler()
        w_sb = isa.unpack_cuop(
            asm.encode_parsed(asm.parse_cuop("TMP0 := SEGBUILD(TMP8, TMP7, SEG_TEMP0, BUILD(IDT_GATE, TEMP0))"))
        )
        self.assertEqual(w_sb.ia, isa.IA_FIELD)
        self.assertEqual(w_sb.imm, 0x0C2)
        self.assertEqual(w_sb.seg, isa.LSEG["TEMP0"])

        w_fp = isa.unpack_cuop(
            asm.encode_parsed(asm.parse_cuop("ST7 := FMOV(@ST(i), FP_PUSH, FP_CLR_C1_POP)"))
        )
        self.assertEqual(w_fp.ia, isa.IA_ZERO)
        self.assertEqual(w_fp.imm, 0x012)
        self.assertEqual(w_fp.u2, 0xC9)
        self.assertEqual(w_fp.src2, isa.REGISTERS["@ST(i)"])

        w_off = isa.unpack_cuop(
            asm.encode_parsed(asm.parse_cuop("STA.OPSZ.ASZ16.SC2(OFFSET(-1), ESP_SASZ, SEG_SS, OA_SCALE_DSZ_ASZ)"))
        )
        self.assertEqual(w_off.ia, isa.IA_LITERAL_S1)
        self.assertEqual(w_off.imm, 0x1FF)
        self.assertEqual(w_off.oa, 0xD)

        w_cr = isa.unpack_cuop(
            asm.encode_parsed(asm.parse_cuop("TMP3 := MOVEFROMCREG(CR_FP_VALID_PHYS)"))
        )
        self.assertEqual(w_cr.ia, isa.IA_LITERAL_S1)
        self.assertEqual(w_cr.imm, 0x1A3)

    def test_simple_rejects_multi_uop_or_ms_handoff(self) -> None:
        bad_src = """
@inst bad op=90 [SIMPLE]
    TMP0 := MOVE.DSZ32(EAX)
    EAX := MOVE.DSZ32(TMP0)
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.asm"
            p.write_text(bad_src)
            asm = OpenAssembler()
            pending, macros = parse_unified_sources([p], asm)
            with self.assertRaises(ValueError):
                materialize_inst_forms(pending, macros, asm)

    def test_full_build_and_relocation_offset(self) -> None:
        _, s0 = compile_open_msrom(base_triad_offset=0)
        _, s17 = compile_open_msrom(base_triad_offset=17)
        self.assertEqual(s0["forms"], s17["forms"])
        self.assertEqual(s0["triads"], s17["triads"])
        for role, uip0 in s0["entries"].items():
            self.assertEqual(s17["entries"][role], uip0 + 17 * 4)


if __name__ == "__main__":
    unittest.main()
