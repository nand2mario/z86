"""Tests for clean-room symbolic MSROM/CROM assembler and relocation invariance."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import isa
from tools.assembler import ACTION_BRANCH, ACTION_END, ACTION_GOTO, ACTION_NEXT, OpenAssembler

SAMPLE_ASM = """
.const MASK_LOW16 = 0x0000FFFF
.const MASK_DUP   = 0x0000FFFF
.entry RM_EVENT_DELIVERY rm_entry
.entry PM_EVENT_DELIVERY pm_entry

rm_entry:
    [BOM] TMP0 := MOVE.DSZ32(MACRO_IP)
    TMP1 := AND.DSZ32(TMP0, CROM(MASK_LOW16), F_ALL)
    U_JCC_T.Z(pm_entry)

pm_entry:
    TMP2 := FREADROM(FPROM(FP_PI))
    [EOM] SET_NEXT_IP(TMP1)
"""


class TestAssembler(unittest.TestCase):
    def test_symbolic_assembly_and_crom_dedup(self) -> None:
        asm = OpenAssembler()
        asm.parse_source(SAMPLE_ASM)
        prog = asm.link()

        self.assertEqual(len(prog.triads), 2)
        self.assertEqual(prog.labels["rm_entry"], 0)
        self.assertEqual(prog.labels["pm_entry"], 4)
        self.assertEqual(prog.entries["RM_EVENT_DELIVERY"], 0)
        self.assertEqual(prog.entries["PM_EVENT_DELIVERY"], 4)

        # CROM deduplication: MASK_LOW16 and MASK_DUP share slot 1
        self.assertEqual(prog.crom_symbols["MASK_LOW16"], prog.crom_symbols["MASK_DUP"])
        slot = prog.crom_symbols["MASK_LOW16"]
        self.assertEqual(prog.crom[slot], 0x0000FFFF)

        # Check triad 0: 3 lanes, ends in microbranch to pm_entry (uIP 4)
        t0 = prog.triads[0]
        self.assertEqual(t0.mask, 0b111)
        self.assertEqual(t0.action, ACTION_BRANCH)
        self.assertEqual(t0.target, 4)

        # Check lane 1 uses IA_CROM_S2 and slot
        w1 = isa.CuopWord.unpack(t0.words[1])
        self.assertEqual(w1.ia, isa.IA_CROM_S2)
        self.assertEqual(w1.imm, slot)
        self.assertEqual(w1.u2, isa.FLAG_PROFILES["F_ALL"])

        # Check triad 1: FREADROM resolves FP_PI index, ends with ACTION_END via [EOM]
        t1 = prog.triads[1]
        self.assertEqual(t1.mask, 0b011)
        self.assertEqual(t1.action, ACTION_END)
        w_fp = isa.CuopWord.unpack(t1.words[0])
        self.assertEqual(w_fp.opcode, isa.OPCODES["FREADROM"])
        self.assertEqual(w_fp.imm, prog.fprom.symbols["FP_PI"])

    def test_relocation_shifts_all_addresses_cleanly(self) -> None:
        asm0 = OpenAssembler(base_triad_offset=0)
        asm0.parse_source(SAMPLE_ASM)
        p0 = asm0.link()

        offset = 37
        asm1 = OpenAssembler(base_triad_offset=offset)
        asm1.parse_source(SAMPLE_ASM)
        p1 = asm1.link()

        self.assertEqual(len(p0.triads), len(p1.triads))
        for t0, t1 in zip(p0.triads, p1.triads):
            self.assertEqual(t1.index, t0.index + offset)
            self.assertEqual(t1.uip, t0.uip + offset * 4)
            if t0.target:
                self.assertEqual(t1.target, t0.target + offset * 4)
        # Verify U_JCC_T.Z packed {src2[4:0], imm[8:0]} shifted by offset * 4 with IA_INST_S2
        w_br0 = isa.CuopWord.unpack(p0.triads[0].words[2])
        w_br1 = isa.CuopWord.unpack(p1.triads[0].words[2])
        self.assertEqual(w_br0.ia, isa.IA_INST_S2)
        self.assertEqual(w_br1.ia, isa.IA_INST_S2)
        tgt0 = ((w_br0.src2 & 0x1F) << 9) | w_br0.imm
        tgt1 = ((w_br1.src2 & 0x1F) << 9) | w_br1.imm
        self.assertEqual(tgt0, 4)
        self.assertEqual(tgt1, (offset + 1) * 4)
        # Non-branch words are bit-for-bit identical under relocation!
        self.assertEqual(p1.triads[0].words[:2], p0.triads[0].words[:2])
        self.assertEqual(p1.triads[1].words, p0.triads[1].words)
        self.assertEqual(p1.entries["RM_EVENT_DELIVERY"], offset * 4)
        self.assertEqual(p1.entries["PM_EVENT_DELIVERY"], (offset + 1) * 4)

    def test_goto_and_auto_triad_split(self) -> None:
        src = """
        start:
            TMP0 := MOVE.DSZ32(#1)
            TMP1 := MOVE.DSZ32(#2)
            TMP2 := MOVE.DSZ32(#3)
            TMP3 := MOVE.DSZ32(#4)
            .goto done
        done:
            [EOM] MOVE.DSZ8(ZERO)
        """
        asm = OpenAssembler()
        asm.parse_source(src)
        prog = asm.link()
        self.assertEqual(len(prog.triads), 3)
        self.assertEqual(prog.triads[0].action, ACTION_NEXT)
        self.assertEqual(prog.triads[1].action, ACTION_GOTO)
        self.assertEqual(prog.triads[1].target, prog.labels["done"])
        self.assertEqual(prog.triads[2].action, ACTION_END)

    def test_undefined_symbol_rejected(self) -> None:
        asm = OpenAssembler()
        asm.parse_source("foo:\n  TMP0 := ADD.DSZ32(TMP1, CROM(NO_SUCH_CONST))\n  .end\n")
        with self.assertRaises(ValueError):
            asm.link()


if __name__ == "__main__":
    unittest.main()
