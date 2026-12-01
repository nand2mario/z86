"""Tests for clean-room mathematical FPROM generator and 86-bit packet format."""
from pathlib import Path
import sys
import unittest

import mpmath as mp

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import gen_fprom


class TestFprom(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.table = gen_fprom.build_fprom()

    def test_table_dimensions_and_widths(self) -> None:
        self.assertEqual(len(self.table.words), 512)
        for w in self.table.words:
            self.assertTrue(0 <= w < (1 << 86))

    def test_packet86_roundtrip_and_architectural_constants(self) -> None:
        # +1.0: sign=0, exp17=0xFFFF, dtype=0b0100 (J=1), data=0
        one = self.table.words[self.table.symbols["FP_ONE"]]
        self.assertEqual(one, (0xFFFF << 68) | (0x4 << 64))
        # -1.0: sign=1, exp17=0xFFFF, dtype=0b0100, data=0
        neg_one = self.table.words[self.table.symbols["FP_NEG_ONE"]]
        self.assertEqual(neg_one, (1 << 85) | (0xFFFF << 68) | (0x4 << 64))
        # QNaN Indefinite matches fp_pkg.sv:41-42
        ind = self.table.words[self.table.symbols["FP_QNAN_IND"]]
        self.assertEqual(ind, (1 << 85) | (0x1FFFF << 68) | (0x6 << 64))
        # Full 67-bit FLDPI: rounds to 0x4000_C90FDAA22168C235 (RN) and ...C234 (RZ/RD)
        pi_pkt = self.table.words[self.table.symbols["FP_PI"]]
        self.assertEqual((pi_pkt >> 68) & 0x1FFFF, 0x10000)  # exp = +1 -> 0xFFFF + 1
        m64 = (((pi_pkt >> 64) & 0x7) << 61) | ((pi_pkt & ((1 << 64) - 1)) >> 3)
        self.assertEqual(m64, 0xC90FDAA22168C234)
        self.assertEqual(pi_pkt & 0x7, 6)  # guard bits = 0b110 -> RN rounds up to ...C235

    def test_transcendental_accuracy_under_0_75_ulp(self) -> None:
        worst = gen_fprom.verify_fprom(self.table, samples=400)
        for fn, ulp in worst.items():
            self.assertLess(ulp, 0.75, f"{fn} exceeded 0.75 ULP: {ulp}")


if __name__ == "__main__":
    unittest.main()
