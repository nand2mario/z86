"""Tests for clean-room 72-bit Cuop ISA encoder/decoder and RTL alignment."""
from pathlib import Path
import re
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import isa


class TestIsa(unittest.TestCase):
    def test_cuop_pack_unpack_roundtrip(self) -> None:
        w = isa.CuopWord(
            opcode=isa.resolve_opcode("ADD.DSZ32"),
            dst=isa.REGISTERS["EAX"],
            src1=isa.REGISTERS["EBX"],
            src2=isa.REGISTERS["ECX"],
            oa=isa.OA_DSZ,
            ia=isa.IA_ZERO,
            imm=0x155,
            seg=isa.LSEG["DS"],
            u1=1,
            u2=isa.FLAG_PROFILES["F_ALL"],
            flow=isa.FLOW_BOM_EOM,
        )
        packed = w.pack()
        self.assertTrue(0 <= packed < (1 << 72))
        self.assertEqual(isa.CuopWord.unpack(packed), w)

    def test_memory_opcode_encoding(self) -> None:
        # LOAD.DSZ32.ASZ32.SC4: base 0x804 | DSZ32(0x200) | ASZ32(0x40) | SC4(0x20) = 0xA64
        self.assertEqual(isa.resolve_opcode("LOAD.DSZ32.ASZ32.SC4"), 0xA64)
        # STA.LOCK.DSZ16.ASZ16.SC1: base 0x801 | DSZ16(0x100) | ASZ16(0) | SC1(0) = 0x901
        self.assertEqual(isa.resolve_opcode("STA.LOCK.DSZ16.ASZ16.SC1"), 0x901)
        # LEA.DSZ32.ASZ32.SC8: base 0xC00 | DSZ32(0x200) | ASZ32(0x40) | SC8(0x30) = 0xE70
        self.assertEqual(isa.resolve_opcode("LEA.DSZ32.ASZ32.SC8"), 0xE70)

    def test_opcodes_match_rtl_cuop_opcodes_pkg(self) -> None:
        """Cross-check key opcodes directly against rtl/issue/z86_uop_pkg.sv."""
        rtl_pkg = Path(__file__).resolve().parents[2] / "rtl/issue/z86_uop_pkg.sv"
        text = rtl_pkg.read_text()
        rtl_defs = {
            m.group(1): int(m.group(2), 16)
            for m in re.finditer(r"Z86_OP_([A-Z0-9_]+)\s*=\s*12'h([0-9a-fA-F]+)", text)
        }
        checks = {
            "MS_ENTRY": "MS_ENTRY",
            "MISJMP": "MISJMP",
            "FMOV": "FMOV",
            "SIGEVENT": "SIGEVENT",
            "FREADROM": "FREADROM",
            "MOVETOCREG": "MOVETOCREG",
            "MOVEFROMCREG": "MOVEFROMCREG",
            "WRSEGFLD": "WRSEGFLD",
            "RDSEGFLD": "RDSEGFLD",
            "SEGBUILD": "SEGBUILD",
            "LOADMAR": "LOADMAR",
            "LOADUAR": "LOADUAR",
            "SET_NEXT_IP": "SET_NEXT_IP",
            "U_JMP": "U_JMP",
            "FSQRT": "FSQRT",
            "FADD.RCPC": "FADD_RCPC",
            "FMUL.RCPC": "FMUL_RCPC",
            "FDIV.RCPC": "FDIV_RCPC",
            "STA.ALLOC.DSZ64": "STA_ALLOC_DSZ64",
        }
        for open_name, rtl_name in checks.items():
            self.assertIn(rtl_name, rtl_defs)
            self.assertEqual(
                isa.resolve_opcode(open_name),
                rtl_defs[rtl_name],
                f"Opcode mismatch for {open_name} vs Z86_OP_{rtl_name}",
            )


if __name__ == "__main__":
    unittest.main()
