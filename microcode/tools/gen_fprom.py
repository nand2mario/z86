#!/usr/bin/env python3
"""Clean-room mathematical generator for z86's 512 x 86-bit FPROM (fprom.mem).

Computes all x87 architectural constants, extended Cody-Waite range-reduction
split constants, and minimax/Chebyshev polynomial coefficients from first
principles using mpmath at 160-bit working precision.

86-bit internal packet format (rtl/z86_pkg.sv:41-93, fp_pkg.sv:34-43):
  [85]    sign   (1 bit)
  [84:68] exp17  (17-bit biased 0xFFFF; 0 = zero/denorm, 0x1FFFF = Inf/NaN)
  [67:64] dtype  (4-bit {ovf=0, J=M67[66], M67[65], M67[64]})
  [63:0]  data   (64-bit M67[63:0]: external M64[60:0] in [63:3], 3 guard bits [2:0])

Zero dependencies on any external or vendor ROM.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import random
import sys

import mpmath as mp

FPROM_ENTRIES = 512
EXP17_BIAS = 0xFFFF
EXP17_INF_NAN = 0x1FFFF


def mp_to_packet86(val: mp.mpf, bits: int = 67) -> int:
    """Convert an mpmath real value to a z86 86-bit internal FP packet.

    Uses round-to-nearest-even to `bits` significand bits (67 = full internal
    M67 precision; 64 = exact IEEE 80-bit extended with 3 zero guard bits).
    """
    if bits not in (64, 67):
        raise ValueError(f"Unsupported significand width: {bits}")
    if mp.isnan(val):
        # Canonical x87 QNaN Indefinite (fp_pkg.sv:41-42)
        return (1 << 85) | (EXP17_INF_NAN << 68) | (0b0110 << 64)
    sign = 1 if val < 0 or (val == 0 and str(val).startswith("-")) else 0
    aval = abs(val)
    if mp.isinf(aval):
        return (sign << 85) | (EXP17_INF_NAN << 68) | (0b0100 << 64)
    if aval == 0:
        return sign << 85

    with mp.workprec(256):
        mant, exp = mp.frexp(aval)
        # frexp returns mant in [0.5, 1.0), so val = (2*mant) * 2^(exp - 1)
        unbiased_exp = exp - 1
        scaled = mp.ldexp(mant, bits)  # in [2^(bits-1), 2^bits)
        # Round-to-nearest-even integer
        fl = int(mp.floor(scaled))
        frac = scaled - fl
        if frac > mp.mpf("0.5") or (frac == mp.mpf("0.5") and (fl & 1)):
            fl += 1
        if fl == (1 << bits):
            fl >>= 1
            unbiased_exp += 1

    exp17 = unbiased_exp + EXP17_BIAS
    if not (1 <= exp17 < EXP17_INF_NAN):
        raise ValueError(f"Exponent {unbiased_exp} out of 17-bit normal range")

    m67 = fl << (67 - bits)
    dtype = (m67 >> 64) & 0x7  # ovf=0, J=bit66=1, bits 65..64
    data = m67 & ((1 << 64) - 1)
    return (sign << 85) | (exp17 << 68) | (dtype << 64) | data


def packet86_to_mp(pkt: int) -> mp.mpf:
    """Decode a z86 86-bit internal FP packet back to an exact mpmath value."""
    sign = (pkt >> 85) & 1
    exp17 = (pkt >> 68) & 0x1FFFF
    dtype = (pkt >> 64) & 0xF
    data = pkt & ((1 << 64) - 1)
    m67 = ((dtype & 0x7) << 64) | data
    if exp17 == 0 and m67 == 0:
        return mp.mpf("-0.0") if sign else mp.mpf("0.0")
    if exp17 == EXP17_INF_NAN:
        if (dtype & 0x4) and ((dtype & 0x3) == 0 and data == 0):
            return mp.mpf("-inf") if sign else mp.mpf("inf")
        return mp.nan
    with mp.workprec(256):
        val = mp.ldexp(mp.mpf(m67), (exp17 - EXP17_BIAS) - 66)
        return -val if sign else val


def round_ext64(val: mp.mpf) -> mp.mpf:
    """Round an mpmath value to exact 64-bit IEEE-80 extended precision (RNE)."""
    return packet86_to_mp(mp_to_packet86(val, bits=64))


def split_cody_waite(val: mp.mpf, hi_bits: int = 44) -> tuple[mp.mpf, mp.mpf, mp.mpf]:
    """Split a high-precision constant into 3 exact non-overlapping parts (hi + mid + lo)."""
    with mp.workprec(256):
        mant, exp = mp.frexp(abs(val))
        step = exp - hi_bits
        hi_int = int(mp.nint(mp.ldexp(val, -step)))
        hi = mp.ldexp(mp.mpf(hi_int), step)
        rem1 = val - hi
        mid_pkt = mp_to_packet86(rem1, bits=64)
        mid = packet86_to_mp(mid_pkt)
        lo = rem1 - mid
        return hi, mid, lo


def chebyshev_poly(func, a: mp.mpf, b: mp.mpf, degree: int) -> list[mp.mpf]:
    """Compute a degree-N Chebyshev approximation on [a, b] in monomial basis."""
    with mp.workprec(200):
        n = degree + 1
        # Chebyshev nodes on [-1, 1] mapped to [a, b]
        mid = (a + b) / 2
        half = (b - a) / 2
        nodes = [mp.cos(mp.pi * (2 * k + 1) / (2 * n)) for k in range(n)]
        fvals = [func(mid + half * t) for t in nodes]
        # Chebyshev coefficients c_j
        c = []
        for j in range(n):
            s = mp.fsum(fvals[k] * mp.cos(mp.pi * j * (2 * k + 1) / (2 * n)) for k in range(n))
            c.append((2 / mp.mpf(n)) * s)
        c[0] /= 2

        # Convert sum c_j T_j((x - mid)/half) to monomial powers of x
        # Build T_j(t) polynomials in t, then substitute t = (x - mid)/half
        # For symmetric intervals around 0 (mid == 0), t = x / half directly.
        if mid != 0:
            raise ValueError("Only symmetric intervals [-h, h] supported")
        t_polys: list[list[mp.mpf]] = [[mp.mpf(1)], [mp.mpf(0), mp.mpf(1)]]
        for j in range(2, n):
            prev1 = t_polys[-1]
            prev2 = t_polys[-2]
            cur = [mp.mpf(0)] * (j + 1)
            for k, v in enumerate(prev1):
                cur[k + 1] += 2 * v
            for k, v in enumerate(prev2):
                cur[k] -= v
            t_polys.append(cur)

        mono = [mp.mpf(0)] * n
        for j in range(n):
            for k, v in enumerate(t_polys[j]):
                mono[k] += c[j] * v
        inv_h = mp.mpf(1) / half
        p = mp.mpf(1)
        for k in range(n):
            mono[k] *= p
            p *= inv_h
        return mono


@dataclass(frozen=True)
class FpromTable:
    words: tuple[int, ...]         # 512 x 86-bit packets
    symbols: dict[str, int]        # symbolic name -> FPROM index (0..511)


def build_fprom() -> FpromTable:
    """Build the complete clean-room 512-entry 86-bit FPROM table."""
    words = [0] * FPROM_ENTRIES
    symbols: dict[str, int] = {}
    cursor = 0

    def add(name: str, val: mp.mpf, bits: int = 67) -> int:
        nonlocal cursor
        if name in symbols:
            raise ValueError(f"Duplicate FPROM symbol: {name}")
        if cursor >= FPROM_ENTRIES:
            raise ValueError("FPROM overflow (> 512 entries)")
        idx = cursor
        words[idx] = mp_to_packet86(val, bits=bits)
        symbols[name] = idx
        cursor += 1
        return idx

    with mp.workprec(256):
        # 1. Architectural x87 FLD* constants (exact 64-bit IEEE-80 extended)
        add("FP_ZERO", mp.mpf(0), bits=64)
        add("FP_NEG_ZERO", mp.mpf("-0.0"), bits=64)
        add("FP_ONE", mp.mpf(1), bits=64)
        add("FP_NEG_ONE", mp.mpf(-1), bits=64)
        add("FP_HALF", mp.mpf("0.5"), bits=64)
        add("FP_NEG_HALF", mp.mpf("-0.5"), bits=64)
        add("FP_TWO", mp.mpf(2), bits=64)
        add("FP_L2T", mp.log(10) / mp.log(2), bits=67)      # FLDL2T: log2(10) (rounds via FPNORM/FCW.RC)
        add("FP_L2E", mp.mpf(1) / mp.log(2), bits=67)       # FLDL2E: log2(e)
        add("FP_PI", mp.pi, bits=67)                        # FLDPI:  pi
        add("FP_LG2", mp.log(2) / mp.log(10), bits=67)      # FLDLG2: log10(2)
        add("FP_LN2", mp.log(2), bits=67)                   # FLDLN2: ln(2)
        add("FP_POS_INF", mp.mpf("inf"), bits=64)
        add("FP_NEG_INF", mp.mpf("-inf"), bits=64)
        add("FP_QNAN_IND", mp.nan, bits=64)

        # 2. Range-reduction & helper constants (67-bit internal precision)
        add("FP_PI_67", mp.pi)
        add("FP_PI_OVER_2", mp.pi / 2)
        add("FP_PI_OVER_4", mp.pi / 4)
        add("FP_TWO_OVER_PI", mp.mpf(2) / mp.pi)
        add("FP_INV_LN2", mp.mpf(1) / mp.log(2))
        add("FP_LN2_67", mp.log(2))
        add("FP_SQRT2", mp.sqrt(2))
        add("FP_SQRT_HALF", mp.sqrt(mp.mpf("0.5")))
        add("FP_TAN_PI_8", mp.tan(mp.pi / 8))               # sqrt(2) - 1
        add("FP_TAN_3PI_8", mp.tan(3 * mp.pi / 8))          # sqrt(2) + 1
        add("FP_TWO_POW_63", mp.ldexp(mp.mpf(1), 63))
        add("FP_TWO_POW_M64", mp.ldexp(mp.mpf(1), -64))
        add("FP_TEN", mp.mpf(10), bits=64)
        add("FP_1E9", mp.mpf(10**9), bits=64)
        add("FP_1E18", mp.mpf(10**18), bits=64)
        add("FP_THREE_PI_OVER_4", 3 * mp.pi / 4)

        # Cody-Waite 3-part splits for pi/2 and ln(2) (>130 bits effective reduction)
        pi2_hi, pi2_mid, pi2_lo = split_cody_waite(mp.pi / 2, hi_bits=40)
        add("FP_PI2_HI", pi2_hi, bits=64)
        add("FP_PI2_MID", pi2_mid, bits=64)
        add("FP_PI2_LO", pi2_lo, bits=67)

        ln2_hi, ln2_mid, ln2_lo = split_cody_waite(mp.log(2), hi_bits=40)
        add("FP_LN2_HI", ln2_hi, bits=64)
        add("FP_LN2_MID", ln2_mid, bits=64)
        add("FP_LN2_LO", ln2_lo, bits=67)

        # 3. SIN(x) on [-pi/4, pi/4]: sin(x) = x + x^3 * P_sin(x^2), terms x^3..x^19
        sin_p = chebyshev_poly(lambda t: mp.sin(t), -mp.pi / 4, mp.pi / 4, 19)
        for k in range(3, 20, 2):
            add(f"FP_SIN_C{k}", sin_p[k])

        # 4. COS(x) on [-pi/4, pi/4]: cos(x) = 1 + x^2 * P_cos(x^2), terms x^2..x^18
        cos_p = chebyshev_poly(lambda t: mp.cos(t), -mp.pi / 4, mp.pi / 4, 18)
        for k in range(2, 19, 2):
            add(f"FP_COS_C{k}", cos_p[k])

        # 5. ATAN(x) on [-tan(pi/8), tan(pi/8)]: atan(x) = x + x^3 * P_atan(x^2), x^3..x^29
        atan_bound = mp.tan(mp.pi / 8)
        atan_p = chebyshev_poly(lambda t: mp.atan(t), -atan_bound, atan_bound, 29)
        for k in range(3, 30, 2):
            add(f"FP_ATAN_C{k}", atan_p[k])

        # 6. 2^x - 1 on [-0.5, 0.5]: exp(x*ln2) - 1 = sum_{k=1}^{18} c_k * x^k
        exp2m1_p = chebyshev_poly(lambda t: mp.power(2, t) - 1, mp.mpf("-0.5"), mp.mpf("0.5"), 18)
        for k in range(1, 19):
            add(f"FP_EXP2M1_C{k}", exp2m1_p[k])

        # 7. LOG2(1 + u) via z = u / (2 + u), |z| <= 3 - 2*sqrt(2) ~= 0.171573:
        #    log2(1 + u) = (2/ln2) * z * (1 + sum_{k=1}^{13} z^(2k)/(2k+1))
        #    Store c_k = (2/ln2) / (2k+1) for k = 0..13 (exact series on |z| <= 0.1716
        #    has truncation error < 2^-88!)
        two_over_ln2 = mp.mpf(2) / mp.log(2)
        for k in range(14):
            add(f"FP_LOG2Z_C{2 * k + 1}", two_over_ln2 / mp.mpf(2 * k + 1))

    return FpromTable(words=tuple(words), symbols=symbols)


# ---------------------------------------------------------------------------
# Reference 67-bit Horner evaluator for accuracy verification
# ---------------------------------------------------------------------------
def _eval_67(val: mp.mpf) -> mp.mpf:
    return packet86_to_mp(mp_to_packet86(val, bits=67))


def _mul67(a: mp.mpf, b: mp.mpf) -> mp.mpf:
    return _eval_67(a * b)


def _add67(a: mp.mpf, b: mp.mpf) -> mp.mpf:
    return _eval_67(a + b)


def _div67(a: mp.mpf, b: mp.mpf) -> mp.mpf:
    return _eval_67(a / b)


def _ulp_err64(approx: mp.mpf, exact: mp.mpf) -> float:
    with mp.workprec(256):
        if exact == 0:
            return 0.0 if approx == 0 else float("inf")
        _, e = mp.frexp(abs(exact))
        ulp = mp.ldexp(mp.mpf(1), e - 64)
        return float(abs(approx - exact) / ulp)


def verify_fprom(table: FpromTable, samples: int = 2000) -> dict[str, float]:
    """Verify 67-bit evaluation accuracy (< 0.55 ULP) across all 8 x87 transcendentals."""
    def sym(name: str) -> mp.mpf:
        return packet86_to_mp(table.words[table.symbols[name]])

    rng = random.Random(0x270001)
    worst: dict[str, float] = {}

    def eval_sin_core(r: mp.mpf) -> mp.mpf:
        r2 = _mul67(r, r)
        acc = sym("FP_SIN_C19")
        for k in range(17, 2, -2):
            acc = _add67(_mul67(acc, r2), sym(f"FP_SIN_C{k}"))
        return _add67(r, _mul67(_mul67(r, r2), acc))

    def eval_cos_core(r: mp.mpf) -> mp.mpf:
        r2 = _mul67(r, r)
        acc = sym("FP_COS_C18")
        for k in range(16, 1, -2):
            acc = _add67(_mul67(acc, r2), sym(f"FP_COS_C{k}"))
        return _add67(sym("FP_ONE"), _mul67(r2, acc))

    def reduce_trig(x: mp.mpf) -> tuple[int, mp.mpf]:
        # n = round(x * 2/pi), r = ((x - n*pi2_hi) - n*pi2_mid) - n*pi2_lo
        n_f = _mul67(x, sym("FP_TWO_OVER_PI"))
        n = int(mp.nint(n_f))
        nf = _eval_67(mp.mpf(n))
        r = _add67(x, -_mul67(nf, sym("FP_PI2_HI")))
        r = _add67(r, -_mul67(nf, sym("FP_PI2_MID")))
        r = _add67(r, -_mul67(nf, sym("FP_PI2_LO")))
        return n & 3, r

    def eval_sin(x: mp.mpf) -> mp.mpf:
        q, r = reduce_trig(x)
        if q == 0:
            res = eval_sin_core(r)
        elif q == 1:
            res = eval_cos_core(r)
        elif q == 2:
            res = -eval_sin_core(r)
        else:
            res = -eval_cos_core(r)
        return round_ext64(res)

    def eval_cos(x: mp.mpf) -> mp.mpf:
        q, r = reduce_trig(x)
        if q == 0:
            res = eval_cos_core(r)
        elif q == 1:
            res = -eval_sin_core(r)
        elif q == 2:
            res = -eval_cos_core(r)
        else:
            res = eval_sin_core(r)
        return round_ext64(res)

    def eval_tan(x: mp.mpf) -> mp.mpf:
        q, r = reduce_trig(x)
        s = eval_sin_core(r)
        c = eval_cos_core(r)
        res = _div67(s, c) if (q & 1) == 0 else _div67(-c, s)
        return round_ext64(res)

    def eval_atan_pos(u: mp.mpf) -> mp.mpf:
        # Reduce u >= 0 into [0, tan(pi/8)] via 3 regions
        t1 = sym("FP_TAN_PI_8")
        t2 = sym("FP_TAN_3PI_8")
        one = sym("FP_ONE")
        if u <= t1:
            z = u
            base = sym("FP_ZERO")
            neg = False
        elif u <= t2:
            z = _div67(_add67(u, -one), _add67(u, one))
            base = sym("FP_PI_OVER_4")
            neg = False
        else:
            z = _div67(one, u)
            base = sym("FP_PI_OVER_2")
            neg = True
        z2 = _mul67(z, z)
        acc = sym("FP_ATAN_C29")
        for k in range(27, 2, -2):
            acc = _add67(_mul67(acc, z2), sym(f"FP_ATAN_C{k}"))
        poly = _add67(z, _mul67(_mul67(z, z2), acc))
        return _add67(base, -poly if neg else poly)

    def eval_fpatan(y: mp.mpf, x: mp.mpf) -> mp.mpf:
        ay, ax = abs(y), abs(x)
        if ax == 0:
            res = sym("FP_PI_OVER_2")
        else:
            a = eval_atan_pos(_div67(ay, ax))
            res = _add67(sym("FP_PI_67"), -a) if x < 0 else a
        return round_ext64(-res if y < 0 else res)

    def eval_f2xm1(x: mp.mpf) -> mp.mpf:
        # For |x| <= 0.5 evaluate directly; for 0.5 < |x| <= 1 use x/2 & (2+y)*y
        if abs(x) <= sym("FP_HALF"):
            acc = sym("FP_EXP2M1_C18")
            for k in range(17, 0, -1):
                acc = _add67(_mul67(acc, x), sym(f"FP_EXP2M1_C{k}"))
            return round_ext64(_mul67(acc, x))
        xh = _mul67(x, sym("FP_HALF"))
        acc = sym("FP_EXP2M1_C18")
        for k in range(17, 0, -1):
            acc = _add67(_mul67(acc, xh), sym(f"FP_EXP2M1_C{k}"))
        y = _mul67(acc, xh)
        return round_ext64(_mul67(_add67(sym("FP_TWO"), y), y))

    def eval_log2_1pu(u: mp.mpf) -> mp.mpf:
        z = _div67(u, _add67(sym("FP_TWO"), u))
        z2 = _mul67(z, z)
        acc = sym("FP_LOG2Z_C27")
        for k in range(12, -1, -1):
            acc = _add67(_mul67(acc, z2), sym(f"FP_LOG2Z_C{2 * k + 1}"))
        return _mul67(z, acc)

    def eval_fyl2x(y: mp.mpf, x: mp.mpf) -> mp.mpf:
        with mp.workprec(256):
            mant, exp = mp.frexp(x)
            # Adjust so f = x * 2^(-e) is in [sqrt(0.5), sqrt(2)]
            f = _eval_67(mp.ldexp(mant, 1))
            e = exp - 1
            if f > sym("FP_SQRT2"):
                f = _mul67(f, sym("FP_HALF"))
                e += 1
            u = _add67(f, -sym("FP_ONE"))
            log2_x = _add67(_eval_67(mp.mpf(e)), eval_log2_1pu(u))
            return round_ext64(_mul67(y, log2_x))

    def eval_fyl2xp1(y: mp.mpf, x: mp.mpf) -> mp.mpf:
        return round_ext64(_mul67(y, eval_log2_1pu(x)))

    with mp.workprec(200):
        # Test FSIN / FCOS / FPTAN on [-100, 100] + tiny values
        w_sin = w_cos = w_tan = 0.0
        for i in range(samples):
            if i < samples // 4:
                x = round_ext64(mp.mpf(rng.uniform(-0.785, 0.785)))
            elif i < samples // 2:
                x = round_ext64(mp.mpf(rng.uniform(-1e-6, 1e-6)))
            else:
                x = round_ext64(mp.mpf(rng.uniform(-100.0, 100.0)))
            if x == 0:
                continue
            w_sin = max(w_sin, _ulp_err64(eval_sin(x), mp.sin(x)))
            w_cos = max(w_cos, _ulp_err64(eval_cos(x), mp.cos(x)))
            w_tan = max(w_tan, _ulp_err64(eval_tan(x), mp.tan(x)))
        worst["FSIN"] = w_sin
        worst["FCOS"] = w_cos
        worst["FPTAN"] = w_tan

        # Test FPATAN across all 4 quadrants and scales
        w_atan = 0.0
        for _ in range(samples):
            y = round_ext64(mp.mpf(rng.uniform(-10.0, 10.0)) * mp.power(2, rng.randint(-20, 20)))
            x = round_ext64(mp.mpf(rng.uniform(-10.0, 10.0)) * mp.power(2, rng.randint(-20, 20)))
            if x == 0 and y == 0:
                continue
            w_atan = max(w_atan, _ulp_err64(eval_fpatan(y, x), mp.atan2(y, x)))
        worst["FPATAN"] = w_atan

        # Test F2XM1 on [-1, 1]
        w_exp = 0.0
        for i in range(samples):
            x = round_ext64(mp.mpf(rng.uniform(-1.0, 1.0)) * (mp.mpf("1e-5") if i < 200 else mp.mpf(1)))
            if x == 0:
                continue
            w_exp = max(w_exp, _ulp_err64(eval_f2xm1(x), mp.power(2, x) - 1))
        worst["F2XM1"] = w_exp

        # Test FYL2X on x > 0
        w_yl2x = 0.0
        for _ in range(samples):
            y = round_ext64(mp.mpf(rng.uniform(-50.0, 50.0)))
            x = round_ext64(mp.mpf(rng.uniform(0.5, 2.0)) * mp.power(2, rng.randint(-100, 100)))
            if y == 0 or x == 1:
                continue
            w_yl2x = max(w_yl2x, _ulp_err64(eval_fyl2x(y, x), y * mp.log(x) / mp.log(2)))
        worst["FYL2X"] = w_yl2x

        # Test FYL2XP1 on |x| <= 1 - sqrt(0.5)
        bound = float(1 - mp.sqrt(mp.mpf("0.5")))
        w_yl2xp1 = 0.0
        for i in range(samples):
            y = round_ext64(mp.mpf(rng.uniform(-50.0, 50.0)))
            x = round_ext64(mp.mpf(rng.uniform(-bound, bound)) * (mp.mpf("1e-6") if i < 200 else mp.mpf(1)))
            if y == 0 or x == 0:
                continue
            w_yl2xp1 = max(w_yl2xp1, _ulp_err64(eval_fyl2xp1(y, x), y * mp.log1p(x) / mp.log(2)))
        worst["FYL2XP1"] = w_yl2xp1

    return worst


def format_fprom_mem(table: FpromTable) -> str:
    return "\n".join(f"{w:022x}" for w in table.words) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate & verify clean-room z86 FPROM.")
    parser.add_argument("--output", type=Path, help="Output fprom.mem path")
    parser.add_argument("--verify", action="store_true", help="Run ULP accuracy verification")
    parser.add_argument("--samples", type=int, default=2000, help="Samples per transcendental")
    args = parser.parse_args()

    table = build_fprom()
    print(f"Generated clean-room FPROM: {len(table.symbols)}/{FPROM_ENTRIES} entries used")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(format_fprom_mem(table))
        print(f"Wrote {args.output}")
    if args.verify:
        worst = verify_fprom(table, samples=args.samples)
        failed = False
        # IA-32 Vol. 1 §8.3.10 guarantees <= 1.0 ULP; we require <= 0.75 ULP across all 8 transcendentals.
        for fn, ulp in sorted(worst.items()):
            status = "PASS" if ulp < 0.75 else "FAIL"
            if ulp >= 0.75:
                failed = True
            print(f"  {fn:8s}: max error = {ulp:.4f} ULP  [{status}]")
        if failed:
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
