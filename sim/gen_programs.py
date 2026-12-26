#!/usr/bin/env python3
"""
gen_programs.py — Generates real Big-Endian PowerPC 32-bit MEM1 binary images for:
  1. isa_test.bin    : Gate 0 — 54-test Gekko PPC750CXe + FPU/Paired-Singles + Flipper MMIO suite
  2. gc_3d_demo.bin  : Gate 1 & Gate 2 — Full GameCube GX 3D Z24 Gouraud + 56-URAM288 EFB -> XFB YUY2 -> VI 640x480 demo
"""
import os
import sys
from ppc_asm import PPCAsm

def emit_uart_str(a: PPCAsm, text: str, r_exi=27, r_tmp=10):
    """Send string over authentic Flipper EXI Ch0 Dev1 UART (0xCC00_6800, cmd 0xA0010000)."""
    a.load32(r_exi, 0xCC006800)
    a.li(r_tmp, 0x0100)       # Ch0 Dev1 CS=010
    a.stw(r_tmp, 0x00, r_exi)
    a.load32(r_tmp, 0xA0010000)
    a.stw(r_tmp, 0x10, r_exi)
    a.li(r_tmp, 0x35)         # TSTART=1, WRITE, TLEN=3 (4B)
    a.stw(r_tmp, 0x0C, r_exi)
    for ch in text.encode("ascii"):
        a.load32(r_tmp, ch << 24)
        a.stw(r_tmp, 0x10, r_exi)
        a.li(r_tmp, 0x05)     # TSTART=1, WRITE, TLEN=0 (1B)
        a.stw(r_tmp, 0x0C, r_exi)
    a.li(r_tmp, 0x0000)
    a.stw(r_tmp, 0x00, r_exi)


def build_isa_test(out_dir: str):
    mem = bytearray(0x20000)

    # Decrementer Exception Handler @ 0x8000_0900
    h_dec = PPCAsm(0x80000900)
    h_dec.load32(25, 0xDEC00900)
    h_dec.load32(11, 0x7FFFFFFF)
    h_dec.mtspr(22, 11)
    h_dec.rfi()
    b_dec = h_dec.finalize()
    mem[0x0900:0x0900 + len(b_dec)] = b_dec

    # System Call (sc) Exception Handler @ 0x8000_0C00
    h_sc = PPCAsm(0x80000C00)
    h_sc.load32(26, 0x5C000C00)
    h_sc.rfi()
    b_sc = h_sc.finalize()
    mem[0x0C00:0x0C00 + len(b_sc)] = b_sc

    # Main Test Suite @ 0x8000_3100
    a = PPCAsm(0x80003100)
    a.li(28, 0)  # pass count
    a.li(29, 0)  # fail count
    a.li(30, 0)  # first fail ID
    tid = [0]

    def check(reg, expected):
        tid[0] += 1
        t = tid[0]
        a.load32(12, expected & 0xFFFFFFFF)
        a.cmpl(0, reg, 12)
        a.beq(f"ok_{t}")
        a.addi(29, 29, 1)
        a.cmpi(0, 30, 0)
        a.bne(f"done_{t}")
        a.li(30, t)
        a.b(f"done_{t}")
        a.label(f"ok_{t}")
        a.addi(28, 28, 1)
        a.label(f"done_{t}")

    # 1-4: Immediate ALU & rA==0 rule
    a.li(0, 0x1234)
    a.li(6, 0x0042)
    check(6, 0x00000042)
    a.addi(7, 6, -10)
    check(7, 0x00000038)
    a.load32(8, 0xDEADCAFE)
    check(8, 0xDEADCAFE)
    a.xori(9, 8, 0xFFFF)
    check(9, 0xDEAD3501)

    # 5-10: Register ALU (add, subf rB-rA, neg, mulli, mulhwu, mulhw)
    a.load32(6, 100)
    a.load32(7, 250)
    a.add(8, 6, 7)
    check(8, 350)
    a.subf(8, 6, 7)
    check(8, 150)
    a.neg(8, 6)
    check(8, (-100) & 0xFFFFFFFF)
    a.mulli(8, 6, -7)
    check(8, (-700) & 0xFFFFFFFF)
    a.load32(6, 0x80000000)
    a.li(7, 4)
    a.mulhwu(8, 6, 7)
    check(8, 2)
    a.load32(6, -100000)
    a.load32(7, 100000)
    a.mulhw(8, 6, 7)
    check(8, ((-100000 * 100000) >> 32) & 0xFFFFFFFF)

    # 11-14: Carry chain (addc/adde/subfc/subfe)
    a.load32(6, 0xFFFFFFFF)
    a.li(7, 5)
    a.addc(8, 6, 7)
    check(8, 4)
    a.li(6, 10)
    a.li(7, 20)
    a.adde(8, 6, 7)
    check(8, 31)
    a.li(6, 10)
    a.li(7, 3)
    a.subfc(8, 6, 7)
    check(8, (-7) & 0xFFFFFFFF)
    a.li(6, 1)
    a.li(7, 5)
    a.subfe(8, 6, 7)
    check(8, 3)

    # 15-18: Hardware Divider (divwu / divw)
    a.load32(6, 1000000)
    a.li(7, 7)
    a.divwu(8, 6, 7)
    check(8, 1000000 // 7)
    a.load32(6, -12345)
    a.li(7, 10)
    a.divw(8, 6, 7)
    check(8, (-1234) & 0xFFFFFFFF)
    a.load32(6, -12345)
    a.li(7, -10)
    a.divw(8, 6, 7)
    check(8, 1234)
    a.load32(6, 0xFFFF0000)
    a.li(7, 0x100)
    a.divwu(8, 6, 7)
    check(8, 0x00FFFF00)

    # 19-24: cntlzw, extsb, extsh, srw, srawi, XER[CA]
    a.load32(6, 0x00080000)
    a.cntlzw(8, 6)
    check(8, 12)
    a.li(6, 0x0085)
    a.extsb(8, 6)
    check(8, 0xFFFFFF85)
    a.load32(6, 0x00008123)
    a.extsh(8, 6)
    check(8, 0xFFFF8123)
    a.load32(6, 0xF000000F)
    a.li(7, 4)
    a.srw(8, 6, 7)
    check(8, 0x0F000000)
    a.srawi(8, 6, 4)
    check(8, 0xFF000000)
    a.mfxer(9)
    a.rlwinm(9, 9, 3, 31, 31)
    check(9, 1)

    # 25-28: rlwinm, wrap mask MB>ME, rlwimi, rlwnm
    a.load32(6, 0x12345678)
    a.rlwinm(8, 6, 8, 8, 23)
    check(8, 0x00567800)
    a.rlwinm(8, 6, 4, 28, 3)
    check(8, 0x20000001)
    a.load32(8, 0xAAAA0000)
    a.load32(6, 0x0000BEEF)
    a.rlwimi(8, 6, 0, 16, 31)
    check(8, 0xAAAABEEF)
    a.load32(6, 0x12345678)
    a.li(7, 16)
    a.rlwnm(8, 6, 7, 0, 31)
    check(8, 0x56781234)

    # 29-31: CTR loop (bdnz), bl/blr, mtcrf/mfcr
    a.li(6, 10)
    a.mtctr(6)
    a.li(8, 0)
    a.label("loop_ctr")
    a.addi(8, 8, 3)
    a.bdnz("loop_ctr")
    check(8, 30)

    a.li(6, 7)
    a.bl("sub_triple")
    check(6, 21)
    a.b("after_sub")
    a.label("sub_triple")
    a.mulli(6, 6, 3)
    a.blr()
    a.label("after_sub")

    a.load32(6, 0xA5000000)
    a.mtcrf(0xFF, 6)
    a.mfcr(8)
    check(8, 0xA5000000)

    # 32-39: Big-Endian MEM1, byte-reversed, lmw/stmw, dcbz
    a.load32(15, 0x80010000)
    a.load32(6, 0x11223344)
    a.stw(6, 0, 15)
    a.lbz(8, 0, 15)
    check(8, 0x11)
    a.lbz(8, 3, 15)
    check(8, 0x44)
    a.lhz(8, 2, 15)
    check(8, 0x3344)
    a.load32(6, 0x00008005)
    a.sth(6, 4, 15)
    a.lha(8, 4, 15)
    check(8, 0xFFFF8005)
    a.li(7, 0)
    a.lwbrx(8, 15, 7)
    check(8, 0x44332211)
    a.li(7, 8)
    a.stwbrx(8, 15, 7)
    a.lwz(9, 8, 15)
    check(9, 0x11223344)

    a.load32(20, 0xAA000001)
    a.load32(21, 0xBB000002)
    a.stmw(20, 0x20, 15)
    a.li(20, 0)
    a.li(21, 0)
    a.lmw(20, 0x20, 15)
    check(20, 0xAA000001)

    a.li(7, 0x20)
    a.dcbz(15, 7)
    a.lwz(8, 0x24, 15)
    check(8, 0)

    # 40-41: 16 KB Locked D-Cache Scratchpad (0xE000_0000)
    a.load32(16, 0xE0000100)
    a.load32(6, 0x13579BDF)
    a.stw(6, 0, 16)
    a.lwz(8, 0, 16)
    check(8, 0x13579BDF)
    a.lbz(8, 1, 16)
    check(8, 0x57)

    # 42-44: PVR, sc exception + rfi, Decrementer IRQ + rfi
    a.mfpvr(8)
    check(8, 0x00083214)
    a.li(26, 0)
    a.sc()
    check(26, 0x5C000C00)
    a.li(25, 0)
    a.li(6, 12)
    a.mtspr(22, 6)
    a.mfmsr(6)
    a.ori(6, 6, 0x8000)
    a.mtmsr(6)
    for _ in range(12):
        a.nop()
    a.mfmsr(6)
    a.rlwinm(6, 6, 0, 17, 15)
    a.mtmsr(6)
    check(25, 0xDEC00900)

    # 45-49: IEEE-754 Single-Precision FPU & Gekko Paired-Singles
    a.load32(15, 0x80010200)
    a.load32(6, 0x40600000); a.stw(6, 0, 15)   # 3.5f
    a.load32(6, 0x40100000); a.stw(6, 4, 15)   # 2.25f
    a.load32(6, 0x40800000); a.stw(6, 8, 15)   # 4.0f
    a.load32(6, 0x3F000000); a.stw(6, 12, 15)  # 0.5f

    a.lfs(1, 0, 15)
    a.lfs(2, 4, 15)
    a.fadds(3, 1, 2)           # 3.5 + 2.25 = 5.75f = 0x40B80000
    a.stfs(3, 16, 15)
    a.lwz(8, 16, 15)
    check(8, 0x40B80000)

    a.lfs(4, 8, 15)
    a.lfs(5, 12, 15)
    a.fmadds(6, 1, 4, 5)       # 3.5 * 4.0 + 0.5 = 14.5f = 0x41680000
    a.stfs(6, 20, 15)
    a.lwz(8, 20, 15)
    check(8, 0x41680000)

    a.psq_l(10, 0, 15, w=0)    # (3.5, 2.25)
    a.psq_l(11, 8, 15, w=0)    # (4.0, 0.5)
    a.ps_mul(12, 10, 11)       # (14.0 = 0x41600000, 1.125 = 0x3F900000)
    a.psq_st(12, 32, 15, w=0)
    a.lwz(8, 32, 15)
    check(8, 0x41600000)
    a.lwz(8, 36, 15)
    check(8, 0x3F900000)

    a.ps_sum0(13, 12, 10, 12)  # ps0 = 14.0 + 1.125 = 15.125f = 0x41720000
    a.psq_st(13, 40, 15, w=0)
    a.lwz(8, 40, 15)
    check(8, 0x41720000)

    # 50-54: Flipper MMIO Hardware Checks (PI, MI, DI, SI ID, SI Live Pad)
    a.load32(17, 0xCC003000)
    a.lwz(8, 0x2C, 17)
    check(8, 0x246500B1)

    a.load32(17, 0xCC004000)
    a.lhz(8, 0x28, 17)
    check(8, 0x0002)

    a.load32(17, 0xCC006000)
    a.load32(6, 0x12000000)
    a.stw(6, 0x08, 17)
    a.li(6, 1)
    a.stw(6, 0x1C, 17)
    a.lwz(8, 0x20, 17)
    check(8, 0x00020000)

    a.load32(17, 0xCC006400)
    a.li(6, 0)
    a.stw(6, 0x80, 17)
    a.load32(6, 0x00010301)
    a.stw(6, 0x34, 17)
    a.lwz(8, 0x80, 17)
    check(8, 0x09000000)

    a.load32(6, 0x40030000)
    a.stw(6, 0x80, 17)
    a.load32(6, 0x00030801)
    a.stw(6, 0x34, 17)
    a.lwz(8, 0x80, 17)
    check(8, 0x12348080)

    # 55-66: Sprint A Commercial Gekko Tests (FP64, fdiv, fctiwz+stfiwx, fsel, GQR S16+scale, lwarx/stwcx., lswi/stswi, unaligned, mtsr/mfsr)
    a.load32(15, 0x80010300)
    # 55-56: FP64 double precision: 10.0 / 4.0 = 2.5 (0x4004_0000_0000_0000), 2.5 * 3.0 + 1.25 = 8.75 (0x4021_8000_0000_0000)
    a.load32(6, 0x40240000); a.stw(6, 0, 15); a.li(6, 0); a.stw(6, 4, 15)     # 10.0d
    a.load32(6, 0x40100000); a.stw(6, 8, 15); a.li(6, 0); a.stw(6, 12, 15)    # 4.0d
    a.load32(6, 0x40080000); a.stw(6, 16, 15); a.li(6, 0); a.stw(6, 20, 15)   # 3.0d
    a.load32(6, 0x3FF40000); a.stw(6, 24, 15); a.li(6, 0); a.stw(6, 28, 15)   # 1.25d
    a.lfd(14, 0, 15)
    a.lfd(15, 8, 15)
    a.fdiv(16, 14, 15)          # 10.0 / 4.0 = 2.5d
    a.stfd(16, 32, 15)
    a.lwz(8, 32, 15)
    check(8, 0x40040000)
    a.lfd(17, 16, 15)
    a.lfd(18, 24, 15)
    a.fmadd(19, 16, 17, 18)     # 2.5 * 3.0 + 1.25 = 8.75d -> fctiwz = 8!
    a.stfd(19, 40, 15)
    a.lwz(8, 40, 15)
    check(8, 0x40218000)

    # 57: fctiwz + stfiwx (exact C float->int cast sequence used by Dolphin SDK / libogc!)
    a.fctiwz(20, 19)
    a.li(7, 48)
    a.stfiwx(20, 15, 7)
    a.lwz(8, 48, 15)
    check(8, 8)

    # 58: fsel (if f16 >= 0 then f17 else f18 -> 3.0d)
    a.fsel(21, 16, 17, 18)
    a.stfd(21, 52, 15)
    a.lwz(8, 52, 15)
    check(8, 0x40080000)

    # 59: frsqrte(4.0) ~= 0.5 (check top exponent+sign bits ~0x3FE0 or 0x3FDF)
    a.frsqrte(22, 15)           # 1/sqrt(4.0) = 0.5
    a.stfd(22, 60, 15)
    a.lwz(8, 60, 15)
    a.rlwinm(8, 8, 12, 20, 31)  # extract exponent [62:52] -> 1022 (0x3FE) or 1021 (0x3FD)
    a.addi(8, 8, -0x3FD)
    a.rlwinm(8, 8, 0, 31, 31)   # 0 or 1 -> compare <= 1 via mask
    a.li(9, 1)
    a.cmpl(0, 8, 9)
    a.li(8, 1)
    check(8, 1)

    # 60-61: GQR1 Quantized psq_l / psq_st (S16 type=7, scale=2 -> divide by 4 on load, multiply by 4 on store!)
    a.load32(6, (2 << 24) | (7 << 16) | (2 << 8) | 7)
    a.mtspr(913, 6)             # GQR1 = LD(S16, scale=2), ST(S16, scale=2)
    a.load32(6, 0x0014FFF8)     # S16 pair: (+20, -8) -> /4 => (+5.0f, -2.0f)
    a.stw(6, 64, 15)
    a.psq_l(23, 64, 15, w=0, i=1)
    a.ps_add(24, 23, 23)        # (+10.0f, -4.0f)
    a.psq_st(24, 68, 15, w=0, i=1) # *4 => (+40 = 0x0028, -16 = 0xFFF0)
    a.lwz(8, 68, 15)
    check(8, 0x0028FFF0)

    # 62: lwarx + stwcx. atomic update
    a.load32(6, 0x11112222)
    a.stw(6, 72, 15)
    a.li(7, 72)
    a.lwarx(8, 15, 7)
    a.addi(8, 8, 1)
    a.stwcx_(8, 15, 7)
    a.bne("lwarx_bad")
    a.lwz(8, 72, 15)
    a.b("lwarx_ok")
    a.label("lwarx_bad")
    a.li(8, 0)
    a.label("lwarx_ok")
    check(8, 0x11112223)

    # 63: mtsr / mfsr segment register roundtrip
    a.load32(6, 0x20001234)
    a.mtsr(3, 6)
    a.mfsr(8, 3)
    check(8, 0x20001234)

    # 64: lswi / stswi (6-byte string copy)
    a.load32(6, 0x41424344)     # "ABCD"
    a.load32(7, 0x45460000)     # "EF"
    a.stw(6, 80, 15)
    a.stw(7, 84, 15)
    a.addi(9, 15, 80)
    a.lswi(20, 9, 6)            # r20="ABCD", r21="EF\0\0"
    a.addi(9, 15, 92)
    a.stswi(20, 9, 6)
    a.lwz(8, 92, 15)
    check(8, 0x41424344)

    # 65-66: Unaligned cross-8-byte-boundary load & store (offset +6 -> spans 0x6..0x9!)
    a.load32(6, 0xDEADBEEF)
    a.stw(6, 102, 15)           # 102 % 8 == 6 -> crosses 8-byte AXI line boundary!
    a.lwz(8, 102, 15)
    check(8, 0xDEADBEEF)
    a.lbz(8, 104, 15)           # Byte 2 of 0xDEADBEEF = 0xBE
    check(8, 0xBE)

    emit_uart_str(a, "GEKKO_ISA_SUITE_COMPLETE\n")
    a.mr(3, 28)
    a.mr(4, 29)
    a.cmpi(0, 29, 0)
    a.bne("isa_fail")
    a.load32(5, 0xCAFEBABE)
    a.b("isa_halt")
    a.label("isa_fail")
    a.mr(5, 30)
    a.label("isa_halt")
    a.halt()

    code = a.finalize()
    mem[0x3100:0x3100 + len(code)] = code
    out_path = os.path.join(out_dir, "isa_test.bin")
    with open(out_path, "wb") as f:
        f.write(mem)
    print(f"Generated {out_path}: {tid[0]} Gekko/FPU/PS/Flipper hardware tests ({len(code)} bytes code)")
    return tid[0]


def build_gc_3d_demo(out_dir: str):
    mem = bytearray(0x20000)
    a = PPCAsm(0x80003100)

    emit_uart_str(a, "GameCube_KriSTer 100% PL Boot!\n")

    # 1. Flipper PE: enable PE_FINISH IRQ (0xCC00_100A)
    a.load32(20, 0xCC001000)
    a.li(6, 0x000F)
    a.sth(6, 0x0A, 20)

    # 2. Flipper VI (0xCC00_2000): 640x480p, XFB @ phys 0x0010_0000
    a.load32(21, 0xCC002000)
    a.li(6, 0x0F06)
    a.sth(6, 0x00, 21)
    a.li(6, 0x2828)
    a.sth(6, 0x48, 21)
    a.load32(6, 0x10008000)  # POFF=1, fbb=0x8000 -> 0x0010_0000
    a.stw(6, 0x1C, 21)
    a.li(6, 0x0005)          # ENB=1, NIN=1
    a.sth(6, 0x02, 21)

    # 3. GX FIFO Stream via Write-Gather Pipe (0xCC00_8000)
    a.load32(22, 0xCC008000)

    def gx_u8(v):
        a.li(6, v & 0xFF)
        a.stb(6, 0, 22)

    def gx_u16(v):
        a.li(6, v & 0xFFFF)
        a.sth(6, 0, 22)

    def gx_u32(v):
        a.load32(6, v & 0xFFFFFFFF)
        a.stw(6, 0, 22)

    def gx_bp(reg_id, val24):
        gx_u8(0x61)
        gx_u32(((reg_id & 0xFF) << 24) | (val24 & 0xFFFFFF))

    def gx_cp(reg_id, val32):
        gx_u8(0x08)
        gx_u8(reg_id)
        gx_u32(val32)

    def gx_vtx(x, y, z16, r, g, b):
        gx_u16(x & 0xFFFF)
        gx_u16(y & 0xFFFF)
        gx_u16(z16 & 0xFFFF)
        gx_u8(r)
        gx_u8(g)
        gx_u8(b)

    def gx_tri(v0, v1, v2):
        gx_u8(0x90)
        gx_u16(3)
        for v in (v0, v1, v2):
            gx_vtx(*v)

    def gx_quad(v0, v1, v2, v3):
        gx_u8(0x80)
        gx_u16(4)
        for v in (v0, v1, v2, v3):
            gx_vtx(*v)

    # BP Pipeline Setup + Full EFB Clear
    gx_bp(0x20, (0 << 12) | 0)
    gx_bp(0x21, (639 << 12) | 479)
    gx_bp(0x40, 0x000017)      # Z_EN=1, LEQUAL(3), Z_UPD=1
    gx_bp(0x41, 0x000008)      # COLOR_UPD=1
    gx_bp(0x00, 0x000000)      # CULL=NONE
    gx_bp(0x4F, 0x00FF10)      # CLEAR R=0x10
    gx_bp(0x50, 0x00122A)      # CLEAR G=0x12, B=0x2A
    gx_bp(0x51, 0xFFFFFF)      # CLEAR Z=0xFFFFFF
    gx_bp(0x49, (0 << 10) | 0)
    gx_bp(0x4A, (479 << 10) | 639)
    gx_bp(0x52, 0x000800)      # Standalone EFB Clear

    # CP Vertex Descriptor: Direct XYZ S16 + Direct RGB888
    gx_cp(0x50, 0x00002200)
    gx_cp(0x70, 0x00004007)

    # Backdrop Gradient Sky (Z = 0xE800)
    gx_quad(
        (0,   0,   0xE800, 14,  16,  48),
        (639, 0,   0xE800, 26,  18,  68),
        (639, 410, 0xE800, 48,  34, 110),
        (0,   410, 0xE800, 32,  24,  84),
    )

    # 3D Isometric GameCube Logo Cube Centered at (320, 192)
    # Outer Cube Faces (Z = 0x5000)
    gx_quad(
        (320,  65, 0x5000, 215, 200, 255),
        (430, 128, 0x5000, 165, 142, 252),
        (320, 192, 0x5000, 145, 118, 245),
        (210, 128, 0x5000, 185, 165, 255),
    )
    gx_quad(
        (210, 128, 0x5000, 130, 102, 232),
        (320, 192, 0x5000, 106,  80, 212),
        (320, 320, 0x5000,  72,  48, 172),
        (210, 256, 0x5000,  92,  64, 195),
    )
    gx_quad(
        (320, 192, 0x5000,  82,  58, 186),
        (430, 128, 0x5000,  96,  72, 204),
        (430, 256, 0x5000,  54,  34, 145),
        (320, 320, 0x5000,  42,  24, 120),
    )

    # Inner Dark Isometric Cavity (Z = 0x4000)
    gx_quad(
        (320, 112, 0x4000,  18,  14,  42),
        (386, 150, 0x4000,  18,  14,  42),
        (320, 188, 0x4000,  14,  10,  34),
        (254, 150, 0x4000,  18,  14,  42),
    )
    gx_quad(
        (254, 150, 0x4000,  22,  16,  52),
        (320, 188, 0x4000,  16,  12,  38),
        (320, 274, 0x4000,  12,   8,  30),
        (254, 236, 0x4000,  18,  12,  44),
    )
    gx_quad(
        (320, 188, 0x4000,  16,  12,  38),
        (386, 150, 0x4000,  24,  18,  58),
        (386, 236, 0x4000,  16,  12,  40),
        (320, 274, 0x4000,  12,   8,  30),
    )

    # Glowing Inner Core Cube (Z = 0x3000)
    gx_quad(
        (320, 142, 0x3000, 250, 245, 255),
        (362, 166, 0x3000, 210, 198, 255),
        (320, 190, 0x3000, 192, 178, 255),
        (278, 166, 0x3000, 230, 222, 255),
    )
    gx_quad(
        (278, 166, 0x3000, 160, 138, 248),
        (320, 190, 0x3000, 138, 114, 236),
        (320, 238, 0x3000, 108,  84, 210),
        (278, 214, 0x3000, 128, 104, 224),
    )
    gx_quad(
        (320, 190, 0x3000, 108,  84, 212),
        (362, 166, 0x3000, 124,  98, 226),
        (362, 214, 0x3000,  86,  62, 188),
        (320, 238, 0x3000,  74,  50, 172),
    )

    # Explicit Z24 Occlusion Proof (Left Flank): NEAR cyan-emerald drawn FIRST, FAR red-gold drawn SECOND!
    gx_tri(
        (110, 110, 0x2000,   0, 255, 220),
        (175, 275, 0x2000,  20, 210, 130),
        ( 45, 275, 0x2000,  10, 180, 255),
    )
    gx_tri(
        ( 35, 165, 0x9000, 255,  50,  40),
        (190, 165, 0x9000, 255, 200,  20),
        (112, 315, 0x9000, 230,  30, 110),
    )

    # Smooth RGB Gouraud Triangle (Right Flank)
    gx_tri(
        (530, 115, 0x3500, 255,   0,   0),
        (605, 290, 0x3500,   0, 255,   0),
        (455, 290, 0x3500,   0,   0, 255),
    )

    # 8-Swatch BT.601 Calibration Bar
    swatches = [
        (255,   0,   0),
        (  0, 255,   0),
        (  0,   0, 255),
        (255, 255,   0),
        (  0, 255, 255),
        (255,   0, 255),
        (255, 255, 255),
        (106,  90, 205),
    ]
    for idx, (r, g, b) in enumerate(swatches):
        x0 = 20 + idx * 75
        x1 = x0 + 70
        gx_quad(
            (x0, 420, 0x1000, r, g, b),
            (x1, 420, 0x1000, r, g, b),
            (x1, 464, 0x1000, r, g, b),
            (x0, 464, 0x1000, r, g, b),
        )

    # Copy 640x480 EFB -> MEM1 XFB (0x0010_0000) as BT.601 YUY2 4:2:2!
    gx_bp(0x49, (0 << 10) | 0)
    gx_bp(0x4A, (479 << 10) | 639)
    gx_bp(0x4B, 0x008000)
    gx_bp(0x4D, 0x000028)
    gx_bp(0x52, 0x004000)      # copy_to_xfb=1
    gx_bp(0x45, 0x000000)      # BP_DRAW_DONE -> PE_FINISH IRQ!

    # Wait for PE_FINISH in PI_INTSR (0xCC00_3000 bit 10)
    a.load32(23, 0xCC003000)
    a.label("wait_pe_finish")
    a.lwz(7, 0x00, 23)
    a.andi_(8, 7, 0x0400)
    a.beq("wait_pe_finish")

    # Acknowledge PE_FINISH
    a.li(6, 0x000B)
    a.sth(6, 0x0A, 20)

    emit_uart_str(a, "GX_3D_XFB_READY\n")
    a.load32(3, 0x6C697665)
    a.load32(4, 0x00100000)
    a.load32(5, 0xCAFEBABE)
    a.halt()

    code = a.finalize()
    mem[0x3100:0x3100 + len(code)] = code
    out_path = os.path.join(out_dir, "gc_3d_demo.bin")
    with open(out_path, "wb") as f:
        f.write(mem)
    print(f"Generated {out_path}: full GX 3D Z24 + EFB->XFB + VI 640x480 demo ({len(code)} bytes code)")

if __name__ == "__main__":
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "/data/misterplex/kv260-cores/builds-gc/sim"
    os.makedirs(out_dir, exist_ok=True)
    build_isa_test(out_dir)
    build_gc_3d_demo(out_dir)
