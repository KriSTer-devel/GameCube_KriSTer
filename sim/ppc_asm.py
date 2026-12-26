#!/usr/bin/env python3
"""
ppc_asm.py — Clean Big-Endian PowerPC 32-bit + IBM Gekko Paired-Singles Assembler
Produces authentic big-endian DOL-001 PowerPC machine code loaded into MEM1 (0x8000_xxxx).
"""
import struct

class PPCAsm:
    def __init__(self, base_addr=0x80003100):
        self.base = base_addr
        self.words = []
        self.labels = {}
        self.fixups = []  # (idx, kind, label, bo, bi, lk)

    @property
    def pc(self):
        return self.base + len(self.words) * 4

    def label(self, name):
        self.labels[name] = self.pc

    def emit(self, w):
        self.words.append(w & 0xFFFFFFFF)

    def emit_f32(self, val):
        w = struct.unpack(">I", struct.pack(">f", val))[0]
        self.emit(w)

    def emit_u32(self, w):
        self.emit(w)

    def align(self, n):
        while (self.pc % n) != 0:
            self.emit(0)

    def finalize(self):
        for idx, kind, lbl, bo, bi, lk in self.fixups:
            if lbl not in self.labels:
                raise KeyError(f"Undefined label: {lbl}")
            cur_pc = self.base + idx * 4
            target = self.labels[lbl]
            delta = target - cur_pc
            if kind == "b":
                assert -0x02000000 <= delta < 0x02000000 and (delta & 3) == 0
                self.words[idx] = (18 << 26) | (delta & 0x03FFFFFC) | (1 if lk else 0)
            elif kind == "bc":
                assert -0x8000 <= delta < 0x8000 and (delta & 3) == 0
                self.words[idx] = (16 << 26) | (bo << 21) | (bi << 16) | (delta & 0xFFFC) | (1 if lk else 0)
        return b"".join(struct.pack(">I", w) for w in self.words)

    @staticmethod
    def _d(op, rD, rA, imm):
        return (op << 26) | ((rD & 31) << 21) | ((rA & 31) << 16) | (imm & 0xFFFF)

    @staticmethod
    def _x(op, a, b, c, xo, rc=0):
        return (op << 26) | ((a & 31) << 21) | ((b & 31) << 16) | ((c & 31) << 11) | ((xo & 1023) << 1) | (rc & 1)

    @staticmethod
    def _xo(op, rD, rA, rB, xo, oe=0, rc=0):
        return (op << 26) | ((rD & 31) << 21) | ((rA & 31) << 16) | ((rB & 31) << 11) | ((oe & 1) << 10) | ((xo & 511) << 1) | (rc & 1)

    @staticmethod
    def _m(op, rS, rA, sh, mb, me, rc=0):
        return (op << 26) | ((rS & 31) << 21) | ((rA & 31) << 16) | ((sh & 31) << 11) | ((mb & 31) << 6) | ((me & 31) << 1) | (rc & 1)

    @staticmethod
    def _a(op, frD, frA, frB, frC, xo, rc=0):
        return (op << 26) | ((frD & 31) << 21) | ((frA & 31) << 16) | ((frB & 31) << 11) | ((frC & 31) << 6) | ((xo & 31) << 1) | (rc & 1)

    # Pseudo-ops
    def nop(self): self.ori(0, 0, 0)
    def li(self, rD, imm): self.addi(rD, 0, imm)
    def lis(self, rD, imm): self.addis(rD, 0, imm)
    def mr(self, rA, rS): self.or_(rA, rS, rS)
    def load32(self, rD, val):
        val &= 0xFFFFFFFF
        self.lis(rD, (val >> 16) & 0xFFFF)
        if val & 0xFFFF:
            self.ori(rD, rD, val & 0xFFFF)
    def halt(self):
        self.emit(0x0FE00000)  # twi 31, 0, 0

    # Immediate ALU
    def mulli(self, rD, rA, simm): self.emit(self._d(7, rD, rA, simm))
    def subfic(self, rD, rA, simm): self.emit(self._d(8, rD, rA, simm))
    def cmpli(self, crfD, rA, uimm): self.emit(self._d(10, crfD << 2, rA, uimm))
    def cmpi(self, crfD, rA, simm): self.emit(self._d(11, crfD << 2, rA, simm))
    def addic(self, rD, rA, simm): self.emit(self._d(12, rD, rA, simm))
    def addic_(self, rD, rA, simm): self.emit(self._d(13, rD, rA, simm))
    def addi(self, rD, rA, simm): self.emit(self._d(14, rD, rA, simm))
    def addis(self, rD, rA, simm): self.emit(self._d(15, rD, rA, simm))
    def ori(self, rA, rS, uimm): self.emit(self._d(24, rS, rA, uimm))
    def oris(self, rA, rS, uimm): self.emit(self._d(25, rS, rA, uimm))
    def xori(self, rA, rS, uimm): self.emit(self._d(26, rS, rA, uimm))
    def xoris(self, rA, rS, uimm): self.emit(self._d(27, rS, rA, uimm))
    def andi_(self, rA, rS, uimm): self.emit(self._d(28, rS, rA, uimm))
    def andis_(self, rA, rS, uimm): self.emit(self._d(29, rS, rA, uimm))

    # Rotate & Shift
    def rlwimi(self, rA, rS, sh, mb, me, rc=0): self.emit(self._m(20, rS, rA, sh, mb, me, rc))
    def rlwinm(self, rA, rS, sh, mb, me, rc=0): self.emit(self._m(21, rS, rA, sh, mb, me, rc))
    def rlwnm(self, rA, rS, rB, mb, me, rc=0): self.emit(self._m(23, rS, rA, rB, mb, me, rc))
    def slw(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 24, rc))
    def srw(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 536, rc))
    def sraw(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 792, rc))
    def srawi(self, rA, rS, sh, rc=0): self.emit(self._x(31, rS, rA, sh, 824, rc))
    def cntlzw(self, rA, rS, rc=0): self.emit(self._x(31, rS, rA, 0, 26, rc))
    def extsh(self, rA, rS, rc=0): self.emit(self._x(31, rS, rA, 0, 922, rc))
    def extsb(self, rA, rS, rc=0): self.emit(self._x(31, rS, rA, 0, 954, rc))

    # Register ALU & Compare
    def cmp(self, crfD, rA, rB): self.emit(self._x(31, crfD << 2, rA, rB, 0))
    def cmpl(self, crfD, rA, rB): self.emit(self._x(31, crfD << 2, rA, rB, 32))
    def subfc(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 8, oe, rc))
    def addc(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 10, oe, rc))
    def mulhwu(self, rD, rA, rB, rc=0): self.emit(self._xo(31, rD, rA, rB, 11, 0, rc))
    def subf(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 40, oe, rc))
    def mulhw(self, rD, rA, rB, rc=0): self.emit(self._xo(31, rD, rA, rB, 75, 0, rc))
    def neg(self, rD, rA, oe=0, rc=0): self.emit(self._xo(31, rD, rA, 0, 104, oe, rc))
    def subfe(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 136, oe, rc))
    def adde(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 138, oe, rc))
    def subfze(self, rD, rA, oe=0, rc=0): self.emit(self._xo(31, rD, rA, 0, 200, oe, rc))
    def addze(self, rD, rA, oe=0, rc=0): self.emit(self._xo(31, rD, rA, 0, 202, oe, rc))
    def subfme(self, rD, rA, oe=0, rc=0): self.emit(self._xo(31, rD, rA, 0, 232, oe, rc))
    def addme(self, rD, rA, oe=0, rc=0): self.emit(self._xo(31, rD, rA, 0, 234, oe, rc))
    def mullw(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 235, oe, rc))
    def add(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 266, oe, rc))
    def divwu(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 459, oe, rc))
    def divw(self, rD, rA, rB, oe=0, rc=0): self.emit(self._xo(31, rD, rA, rB, 491, oe, rc))

    def and_(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 28, rc))
    def andc(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 60, rc))
    def nor(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 124, rc))
    def eqv(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 284, rc))
    def xor(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 316, rc))
    def orc(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 412, rc))
    def or_(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 444, rc))
    def nand(self, rA, rS, rB, rc=0): self.emit(self._x(31, rS, rA, rB, 476, rc))

    # Branches & CR
    def b(self, lbl): self.fixups.append((len(self.words), "b", lbl, 0, 0, 0)); self.emit(0)
    def bl(self, lbl): self.fixups.append((len(self.words), "b", lbl, 0, 0, 1)); self.emit(0)
    def bc(self, bo, bi, lbl, lk=0): self.fixups.append((len(self.words), "bc", lbl, bo, bi, lk)); self.emit(0)
    def beq(self, lbl, crf=0): self.bc(12, crf*4 + 2, lbl)
    def bne(self, lbl, crf=0): self.bc(4,  crf*4 + 2, lbl)
    def blt(self, lbl, crf=0): self.bc(12, crf*4 + 0, lbl)
    def bgt(self, lbl, crf=0): self.bc(12, crf*4 + 1, lbl)
    def ble(self, lbl, crf=0): self.bc(4,  crf*4 + 1, lbl)
    def bge(self, lbl, crf=0): self.bc(4,  crf*4 + 0, lbl)
    def bdnz(self, lbl): self.bc(16, 0, lbl)
    def bdz(self, lbl): self.bc(18, 0, lbl)
    def blr(self): self.emit(self._x(19, 20, 0, 0, 16, 0))
    def bctr(self): self.emit(self._x(19, 20, 0, 0, 528, 0))
    def bctrl(self): self.emit(self._x(19, 20, 0, 0, 528, 1))
    def sc(self): self.emit((17 << 26) | 2)
    def rfi(self): self.emit(self._x(19, 0, 0, 0, 50, 0))
    def mfcr(self, rD): self.emit(self._x(31, rD, 0, 0, 19))
    def mtcrf(self, crm, rS): self.emit((31 << 26) | (rS << 21) | ((crm & 0xFF) << 12) | (144 << 1))
    def crxor(self, d, a, b): self.emit(self._x(19, d, a, b, 193))
    def cror(self, d, a, b): self.emit(self._x(19, d, a, b, 449))
    def crand(self, d, a, b): self.emit(self._x(19, d, a, b, 257))
    def mfmsr(self, rD): self.emit(self._x(31, rD, 0, 0, 83))
    def mtmsr(self, rS): self.emit(self._x(31, rS, 0, 0, 146))
    def sync(self): self.emit(self._x(31, 0, 0, 0, 598))
    def isync(self): self.emit(self._x(19, 0, 0, 0, 150))

    # SPRs
    def mfspr(self, rD, spr):
        spr_enc = ((spr & 31) << 5) | ((spr >> 5) & 31)
        self.emit((31 << 26) | (rD << 21) | (spr_enc << 11) | (339 << 1))
    def mtspr(self, spr, rS):
        spr_enc = ((spr & 31) << 5) | ((spr >> 5) & 31)
        self.emit((31 << 26) | (rS << 21) | (spr_enc << 11) | (467 << 1))
    def mftb(self, rD, tbr=268):
        spr_enc = ((tbr & 31) << 5) | ((tbr >> 5) & 31)
        self.emit((31 << 26) | (rD << 21) | (spr_enc << 11) | (371 << 1))
    def mfxer(self, rD): self.mfspr(rD, 1)
    def mtxer(self, rS): self.mtspr(1, rS)
    def mflr(self, rD): self.mfspr(rD, 8)
    def mtlr(self, rS): self.mtspr(8, rS)
    def mfctr(self, rD): self.mfspr(rD, 9)
    def mtctr(self, rS): self.mtspr(9, rS)
    def mfpvr(self, rD): self.mfspr(rD, 287)

    # Loads & Stores
    def lwz(self, rD, disp, rA): self.emit(self._d(32, rD, rA, disp))
    def lwzu(self, rD, disp, rA): self.emit(self._d(33, rD, rA, disp))
    def lbz(self, rD, disp, rA): self.emit(self._d(34, rD, rA, disp))
    def lbzu(self, rD, disp, rA): self.emit(self._d(35, rD, rA, disp))
    def stw(self, rS, disp, rA): self.emit(self._d(36, rS, rA, disp))
    def stwu(self, rS, disp, rA): self.emit(self._d(37, rS, rA, disp))
    def stb(self, rS, disp, rA): self.emit(self._d(38, rS, rA, disp))
    def stbu(self, rS, disp, rA): self.emit(self._d(39, rS, rA, disp))
    def lhz(self, rD, disp, rA): self.emit(self._d(40, rD, rA, disp))
    def lhzu(self, rD, disp, rA): self.emit(self._d(41, rD, rA, disp))
    def lha(self, rD, disp, rA): self.emit(self._d(42, rD, rA, disp))
    def sth(self, rS, disp, rA): self.emit(self._d(44, rS, rA, disp))
    def lmw(self, rD, disp, rA): self.emit(self._d(46, rD, rA, disp))
    def stmw(self, rS, disp, rA): self.emit(self._d(47, rS, rA, disp))
    def lwzx(self, rD, rA, rB): self.emit(self._x(31, rD, rA, rB, 23))
    def stwx(self, rS, rA, rB): self.emit(self._x(31, rS, rA, rB, 151))
    def lwbrx(self, rD, rA, rB): self.emit(self._x(31, rD, rA, rB, 534))
    def stwbrx(self, rS, rA, rB): self.emit(self._x(31, rS, rA, rB, 662))
    def lhbrx(self, rD, rA, rB): self.emit(self._x(31, rD, rA, rB, 790))
    def sthbrx(self, rS, rA, rB): self.emit(self._x(31, rS, rA, rB, 918))
    def dcbz(self, rA, rB): self.emit(self._x(31, 0, rA, rB, 1014))

    # FPU & Gekko Paired-Singles
    def lfs(self, frD, disp, rA): self.emit(self._d(48, frD, rA, disp))
    def lfd(self, frD, disp, rA): self.emit(self._d(50, frD, rA, disp))
    def stfs(self, frS, disp, rA): self.emit(self._d(52, frS, rA, disp))
    def stfd(self, frS, disp, rA): self.emit(self._d(54, frS, rA, disp))
    def psq_l(self, frD, disp, rA, w=0, i=0):
        self.emit((56 << 26) | (frD << 21) | (rA << 16) | ((w & 1) << 15) | ((i & 7) << 12) | (disp & 0xFFF))
    def psq_st(self, frS, disp, rA, w=0, i=0):
        self.emit((60 << 26) | (frS << 21) | (rA << 16) | ((w & 1) << 15) | ((i & 7) << 12) | (disp & 0xFFF))

    def fsubs(self, d, a, b): self.emit(self._a(59, d, a, b, 0, 20))
    def fadds(self, d, a, b): self.emit(self._a(59, d, a, b, 0, 21))
    def fmuls(self, d, a, c): self.emit(self._a(59, d, a, 0, c, 25))
    def fmsubs(self, d, a, c, b): self.emit(self._a(59, d, a, b, c, 28))
    def fmadds(self, d, a, c, b): self.emit(self._a(59, d, a, b, c, 29))
    def fcmpu(self, crfD, a, b): self.emit(self._x(63, crfD << 2, a, b, 0))
    def fneg(self, d, b): self.emit(self._x(63, d, 0, b, 40))
    def fabs(self, d, b): self.emit(self._x(63, d, 0, b, 264))

    def ps_sum0(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 10))
    def ps_sum1(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 11))
    def ps_muls0(self, d, a, c): self.emit(self._a(4, d, a, 0, c, 12))
    def ps_muls1(self, d, a, c): self.emit(self._a(4, d, a, 0, c, 13))
    def ps_madds0(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 14))
    def ps_madds1(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 15))
    def ps_sub(self, d, a, b): self.emit(self._a(4, d, a, b, 0, 20))
    def ps_add(self, d, a, b): self.emit(self._a(4, d, a, b, 0, 21))
    def ps_mul(self, d, a, c): self.emit(self._a(4, d, a, 0, c, 25))
    def ps_msub(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 28))
    def ps_madd(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 29))
    def ps_nmadd(self, d, a, c, b): self.emit(self._a(4, d, a, b, c, 31))
    def ps_merge00(self, d, a, b): self.emit(self._x(4, d, a, b, 528))
    def ps_merge01(self, d, a, b): self.emit(self._x(4, d, a, b, 560))
    def ps_merge10(self, d, a, b): self.emit(self._x(4, d, a, b, 592))
    def ps_merge11(self, d, a, b): self.emit(self._x(4, d, a, b, 624))
    def ps_cmpu0(self, crfD, a, b): self.emit(self._x(4, crfD << 2, a, b, 0))
    def ps_cmpu1(self, crfD, a, b): self.emit(self._x(4, crfD << 2, a, b, 64))

    # Commercial PPC32 + FP64 extensions
    def lwarx(self, rD, rA, rB): self.emit(self._x(31, rD, rA, rB, 20))
    def stwcx_(self, rS, rA, rB): self.emit(self._x(31, rS, rA, rB, 150, 1))
    def mtsr(self, sr, rS): self.emit((31 << 26) | ((rS & 31) << 21) | ((sr & 15) << 16) | (210 << 1))
    def mfsr(self, rD, sr): self.emit((31 << 26) | ((rD & 31) << 21) | ((sr & 15) << 16) | (595 << 1))
    def lswi(self, rD, rA, nb): self.emit(self._x(31, rD, rA, nb & 31, 597))
    def stswi(self, rS, rA, nb): self.emit(self._x(31, rS, rA, nb & 31, 725))
    def stfiwx(self, frS, rA, rB): self.emit(self._x(31, frS, rA, rB, 983))
    def fdivs(self, d, a, b): self.emit(self._a(59, d, a, b, 0, 18))
    def fres(self, d, b): self.emit(self._a(59, d, 0, b, 0, 24))
    def fdiv(self, d, a, b): self.emit(self._a(63, d, a, b, 0, 18))
    def fsub(self, d, a, b): self.emit(self._a(63, d, a, b, 0, 20))
    def fadd(self, d, a, b): self.emit(self._a(63, d, a, b, 0, 21))
    def fsel(self, d, a, c, b): self.emit(self._a(63, d, a, b, c, 23))
    def fmul(self, d, a, c): self.emit(self._a(63, d, a, 0, c, 25))
    def frsqrte(self, d, b): self.emit(self._a(63, d, 0, b, 0, 26))
    def fmadd(self, d, a, c, b): self.emit(self._a(63, d, a, b, c, 29))
    def frsp(self, d, b): self.emit(self._x(63, d, 0, b, 12))
    def fctiwz(self, d, b): self.emit(self._x(63, d, 0, b, 15))
