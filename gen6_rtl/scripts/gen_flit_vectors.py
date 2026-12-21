#!/usr/bin/env python3
"""gen_flit_vectors.py - reference model for the Gen6 Flit CRC and FEC.

Derived from the PCI Express Base Specification 6.0:
  * 4.2.3.4.3 CRC Bytes in Flit: Reed-Solomon style CRC over GF(2^8),
    primitive polynomial x^8+x^5+x^3+x+1, generator
    g(x) = (x+a)(x+a^2)...(x+a^8). Bytes 0..241 are the message, byte 0 the
    highest-degree coefficient; CRC0 (flit byte 242) is the x^0 coefficient
    of a(x) * x^8 mod g(x), CRC7 (byte 249) the x^7 coefficient. Bit b of a
    byte is the a^b coefficient. This matches the generator matrix of
    Appendix K (checked row by row when this script was written).
  * 4.2.3.4.4 ECC Bytes in Flit and Appendix J: 3-way interleaved code over
    GF(2^8) with primitive polynomial x^8+x^4+x^3+x^2+1 (0x1D). Each group
    has 84 information bytes B0..B83 (groups 1 and 2: B83 = 0), check byte
    B84 = sum(Bi * a^(84-i)) (bit b of Bi weighted a^(84-i+b)) and parity
    byte B85 = xor(Bi). Flit byte i (< 250) is group i % 3, offset i // 3;
    bytes 250..255 = ECC1[0], ECC2[0], ECC0[0], ECC1[1], ECC2[1], ECC0[1]
    (check, check, check, parity, parity, parity).

Outputs (run from the repository root):
  rtl/pcie_fl_tab.vh            Verilog functions: alpha power table for the
                                FEC (0x1D) and the 1936 CRC columns
  tb/vectors/pcie_fl_vectors.vh test vectors for tb_pcie_fl_crc_fec
"""
import random
import sys

# ----------------------------------------------------------------------------
# GF(2^8)
# ----------------------------------------------------------------------------
def gf_tables(poly):
    exp = [0] * 512
    log = [0] * 256
    x = 1
    for i in range(255):
        exp[i] = x
        log[x] = i
        x <<= 1
        if x & 0x100:
            x ^= poly
    for i in range(255, 512):
        exp[i] = exp[i - 255]
    return exp, log


def gf_mul(exp, log, a, b):
    if a == 0 or b == 0:
        return 0
    return exp[log[a] + log[b]]


# ----------------------------------------------------------------------------
# CRC (4.2.3.4.3)
# ----------------------------------------------------------------------------
CEXP, CLOG = gf_tables(0x12B)       # x^8+x^5+x^3+x+1


def crc_gen_poly():
    g = [1]
    for i in range(1, 9):
        r = CEXP[i]
        ng = [0] * (len(g) + 1)
        for j, c in enumerate(g):
            ng[j] ^= c
            ng[j + 1] ^= gf_mul(CEXP, CLOG, c, r)
        g = ng
    return g                        # highest degree first, g[0] = 1


CRC_G = crc_gen_poly()
# spec text: g(x) = x^8 + a^172 x^7 + a^116 x^6 + a^186 x^5 + a^172 x^4 +
#                   a^195 x^3 + a^134 x^2 + a^199 x + a^36
assert [CLOG[c] for c in CRC_G[1:]] == [172, 116, 186, 172, 195, 134, 199, 36], "CRC g(x)"


def flit_crc(msg242):
    """msg242: 242 ints (flit bytes 0..241). Returns 8 CRC bytes (flit 242..249)."""
    assert len(msg242) == 242
    r = list(msg242) + [0] * 8
    for i in range(242):
        c = r[i]
        if c:
            for j in range(1, 9):
                r[i + j] ^= gf_mul(CEXP, CLOG, c, CRC_G[j])
    rem = r[-8:]                    # highest degree first: x^7 .. x^0
    return rem[::-1]                # CRC0 = x^0 coefficient


def crc_columns():
    """CRC of a single set bit: column for bit (byte k, bit b), index 8*k+b."""
    cols = []
    for k in range(242):
        for b in range(8):
            m = [0] * 242
            m[k] = 1 << b
            c = flit_crc(m)
            v = 0
            for j in range(8):
                v |= c[j] << (8 * j)
            cols.append(v)
    return cols


# ----------------------------------------------------------------------------
# FEC (4.2.3.4.4, Appendix J)
# ----------------------------------------------------------------------------
FEXP, FLOG = gf_tables(0x11D)       # x^8+x^4+x^3+x^2+1


def ecc_check(b84):
    chk = 0
    par = 0
    for i, byte in enumerate(b84):
        par ^= byte
        for bit in range(8):
            if (byte >> bit) & 1:
                chk ^= FEXP[(84 - i + bit) % 255]
    return chk, par


def groups(flit250):
    g = [[flit250[3 * i + n] for i in range(83)] for n in range(3)]
    g[0].append(flit250[249])
    g[1].append(0)
    g[2].append(0)
    return g


def fec_encode(flit250):
    """Returns flit bytes 250..255."""
    cp = [ecc_check(gr) for gr in groups(flit250)]
    return [cp[1][0], cp[2][0], cp[0][0], cp[1][1], cp[2][1], cp[0][1]]


def ecc_decode86(b86):
    """Appendix J.4 algorithm. Returns (data84, status) status 0 ok, 1 single, 2 unc."""
    data = list(b86[:84])
    chk, par = ecc_check(data)
    sc = chk ^ b86[84]
    sp = par ^ b86[85]
    if sc == 0 and sp == 0:
        return data, 0
    if sc == 0:
        return data, 1              # error in B85
    if sp == 0:
        return data, 1              # error in B84
    lc, lp = FLOG[sc], FLOG[sp]
    diff = lc - lp if lc >= lp else 255 + lc - lp
    pos = 84 - diff
    if pos < 0 or pos >= 84:
        return data, 2
    data[pos] ^= sp
    return data, 1


def fec_decode(flit256):
    """Returns (corrected 250 bytes, [status per group])."""
    f = flit256
    ins = []
    for n in range(3):
        gr = [f[3 * i + n] for i in range(83)]
        gr.append(f[249] if n == 0 else 0)
        ecc_c = {0: f[252], 1: f[250], 2: f[251]}[n]
        ecc_p = {0: f[255], 1: f[253], 2: f[254]}[n]
        ins.append(gr + [ecc_c, ecc_p])
    out = list(f[:250])
    st = []
    for n in range(3):
        d, s = ecc_decode86(ins[n])
        st.append(s)
        for i in range(83):
            out[3 * i + n] = d[i]
        if n == 0:
            out[249] = d[83]
    return out, st


# ----------------------------------------------------------------------------
# outputs
# ----------------------------------------------------------------------------
def write_tab(path):
    cols = crc_columns()
    with open(path, "w") as f:
        f.write("// =============================================================================\n")
        f.write("// pcie_fl_tab.vh - GENERATED by scripts/gen_flit_vectors.py, do not edit\n")
        f.write("//\n")
        f.write("// fl_alpha(i)   : a^i in GF(2^8), primitive polynomial x^8+x^4+x^3+x^2+1\n")
        f.write("//                 (Flit FEC, spec 6.1 4.2.3.4.4, Figure 4-36), i = 0..254\n")
        f.write("// fl_log(v)     : i with a^i = v (Figure 4-37), v = 1..255\n")
        f.write("// fl_crc_col(n) : Flit CRC (spec 6.1 4.2.3.4.3) of a flit whose only set bit\n")
        f.write("//                 is bit n % 8 of byte n / 8 (n = 0..1935); {CRC7..CRC0}\n")
        f.write("// Include inside a module.\n")
        f.write("// =============================================================================\n\n")
        f.write("function [7:0] fl_alpha;\n    input [7:0] i;\n    begin\n        case (i)\n")
        for i in range(255):
            f.write("        8'd%d: fl_alpha = 8'h%02x;\n" % (i, FEXP[i]))
        f.write("        default: fl_alpha = 8'h01;\n        endcase\n    end\nendfunction\n\n")
        f.write("function [7:0] fl_log;\n    input [7:0] v;\n    begin\n        case (v)\n")
        for v in range(1, 256):
            f.write("        8'h%02x: fl_log = 8'd%d;\n" % (v, FLOG[v]))
        f.write("        default: fl_log = 8'd0;\n        endcase\n    end\nendfunction\n\n")
        f.write("function [63:0] fl_crc_col;\n    input [10:0] n;\n    begin\n        case (n)\n")
        for n, v in enumerate(cols):
            f.write("        11'd%d: fl_crc_col = 64'h%016x;\n" % (n, v))
        f.write("        default: fl_crc_col = 64'h0;\n        endcase\n    end\nendfunction\n")


def hexbytes(bs):
    """bytes as one Verilog hex literal, byte 0 in the least significant bits"""
    return "".join("%02x" % b for b in reversed(bs))


def write_vectors(path, n_vec=24, seed=6):
    rnd = random.Random(seed)
    lines = []
    for v in range(n_vec):
        if v == 0:
            msg = [0] * 250
        elif v == 1:
            msg = [0xFF] * 250
        else:
            msg = [rnd.randrange(256) for _ in range(250)]
        crc = flit_crc(msg[:242])
        msg = msg[:242] + crc
        ecc = fec_encode(msg)
        flit = msg + ecc
        # error case: kind 0 none, 1 one byte per group (correctable),
        # 2 two bytes in one group (CRC must catch it)
        kind = v % 3
        bad = list(flit)
        if kind == 1:
            for n in range(3):
                pos = 3 * rnd.randrange(84) + n
                pos = min(pos, 255)
                bad[pos] ^= rnd.randrange(1, 256)
        elif kind == 2:
            g = rnd.randrange(3)
            p1 = 3 * rnd.randrange(80) + g
            p2 = p1 + 3 * rnd.randrange(1, 3)
            bad[p1] ^= rnd.randrange(1, 256)
            bad[p2] ^= rnd.randrange(1, 256)
        dec, st = fec_decode(bad)
        crc_ok = flit_crc(dec[:242]) == dec[242:250]
        if kind < 2:
            assert dec == flit[:250] and crc_ok, "model: correctable case"
        lines.append("    vec_flit[%d] = 2048'h%s;" % (v, hexbytes(flit)))
        lines.append("    vec_bad[%d]  = 2048'h%s;" % (v, hexbytes(bad)))
        lines.append("    vec_kind[%d] = %d; vec_ok[%d] = %d;" % (v, kind, v, int(crc_ok)))
    with open(path, "w") as f:
        f.write("// GENERATED by scripts/gen_flit_vectors.py, do not edit\n")
        f.write("// vec_flit: 256-byte flit with CRC + ECC (byte 0 in [7:0]);\n")
        f.write("// vec_bad: the same flit with errors (kind 0 none, 1 one byte per ECC group,\n")
        f.write("// 2 two bytes in one group); vec_ok: CRC passes after FEC correction\n")
        f.write("localparam N_VEC = %d;\n" % n_vec)
        f.write("reg [2047:0] vec_flit [0:N_VEC-1];\nreg [2047:0] vec_bad [0:N_VEC-1];\n")
        f.write("integer vec_kind [0:N_VEC-1];\ninteger vec_ok [0:N_VEC-1];\n")
        f.write("initial begin\n" + "\n".join(lines) + "\nend\n")


if __name__ == "__main__":
    write_tab("rtl/pcie_fl_tab.vh")
    write_vectors("tb/vectors/pcie_fl_vectors.vh")
    print("wrote rtl/pcie_fl_tab.vh and tb/vectors/pcie_fl_vectors.vh")
    sys.exit(0)
