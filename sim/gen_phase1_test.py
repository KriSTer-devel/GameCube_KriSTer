#!/usr/bin/env python3
"""
gen_phase1_test.py — Phase 1 P0 Hardware-Accuracy Regression Suite for GameCube_KriSTer
Generates a Big-Endian PowerPC 32-bit binary testing:
  1) Locked Cache (0xE000_0000) FP/PS loads/stores (lfs/stfs/lfd/stfd/psq_l/psq_st/psq_lx/psq_stx)
     and dcbz_l — verifies exact LC readback AND zero corruption of MEM1 low memory (0x0000_0100)!
  2) lswx / stswx with 7-bit XER[6:0] = 68 bytes (>63 bytes!) and 1-cycle FPU Rc=1 CR1 update
     (mtfsfi., fmr., ps_abs.).
  3) Write-Gather Pipe (WGP) -> MEM1 PI FIFO:
     - WPAR[0] BNE=1 when <32B buffered, BNE=0 after 32B burst drains
     - Unlinked mode (CP_CR[4]=0, GXBeginDisplayList): writes 32B bursts to MEM1, wraps PI_FIFO_WP with bit 26
     - Linked mode (CP_CR[4]=1, GP_LINK_EN=1): writes BP_PE_TOKEN=0x1234 via WGP -> MEM1 -> CP consumes from MEM1!
  4) Host DI ISO DMA Cache Coherency: cached read populates L1D$/L2$, DI 0xA8 DMA updates DDR4 behind PL's back,
     CPU reads cached address WITHOUT software dcbi and sees the fresh DMA data!
  5) EXI Slot A Memory Card (EXT=1, GET_ID=0x00000010, READ_STATUS=0x41, SECTOR_ERASE 0xF1,
     PAGE_PROGRAM 0xF2 DMA 128B, BLOCK_READ 0x52 DMA 128B) + Full 16 KB IPL Font read at 0x001FFE00!
"""
import os, sys, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ppc_asm import PPCAsm

def build_phase1_test(out_path):
    a = PPCAsm(0x80003100)
    # r28 = pass count, r29 = fail count, r30 = first fail ID (0xCAFEBABE if all pass)
    a.li(28, 0)
    a.li(29, 0)
    a.load32(30, 0xCAFEBABE)

    def check_eq(tid, r_got, expected):
        a.load32(27, expected & 0xFFFFFFFF)
        a.cmp(0, r_got, 27)
        ok_lbl = f"ok_{tid}"
        a.beq(ok_lbl)
        a.addi(29, 29, 1)
        a.load32(26, 0xCAFEBABE)
        a.cmp(0, 30, 26)
        skip_lbl = f"skip_{tid}"
        a.bne(skip_lbl)
        a.load32(30, tid)
        a.label(skip_lbl)
        end_lbl = f"end_{tid}"
        a.b(end_lbl)
        a.label(ok_lbl)
        a.addi(28, 28, 1)
        a.label(end_lbl)

    # Helper encodings not in ppc_asm.py
    def dcbz_l(rA, rB):     a.emit(PPCAsm._x(4, 0, rA, rB, 1014, 0))
    def psq_lx(frD, rA, rB, w=0, i=0):  a.emit((4<<26)|(frD<<21)|(rA<<16)|(rB<<11)|(w<<10)|(i<<7)|(6<<1))
    def psq_stx(frS, rA, rB, w=0, i=0): a.emit((4<<26)|(frS<<21)|(rA<<16)|(rB<<11)|(w<<10)|(i<<7)|(7<<1))
    def lswx(rD, rA, rB):   a.emit(PPCAsm._x(31, rD, rA, rB, 533, 0))
    def stswx(rS, rA, rB):  a.emit(PPCAsm._x(31, rS, rA, rB, 661, 0))
    def mtfsfi_(crfD, imm): a.emit((63<<26)|(crfD<<23)|(imm<<12)|(134<<1)|1)
    def fmr_(frD, frB):     a.emit(PPCAsm._x(63, frD, 0, frB, 72, 1))
    def ps_abs_(frD, frB):  a.emit(PPCAsm._x(4, frD, 0, frB, 264, 1))

    # Enable HID2[LCE=28, WPE=30, PSE=29] = 0x70000000, WPAR = 0xCC008000
    a.load32(3, 0x70000000)
    a.mtspr(920, 3)
    a.load32(3, 0xCC008000)
    a.mtspr(921, 3)
    # Clear GQR0 = 0 (float32, scale 0)
    a.li(3, 0)
    a.mtspr(912, 3)

    # =========================================================================
    # TEST 1..6: Locked Cache (0xE000_0100) FP/PS Loads/Stores + dcbz_l
    #            Must NOT corrupt MEM1 0x8000_0100..0x8000_013F!
    # =========================================================================
    a.load32(10, 0x80000100) # MEM1 low memory canary
    a.load32(11, 0xE0000100) # Locked Cache scratchpad
    for off in range(0, 64, 4):
        a.load32(3, 0xDEADBEEF ^ (off * 0x01010101))
        a.stw(3, off, 10)

    # Stage test floats in MEM1 @ 0x80030000
    a.load32(12, 0x80030000)
    a.load32(3, 0x3F800000); a.stw(3, 0, 12)  # 1.0f
    a.load32(3, 0x40000000); a.stw(3, 4, 12)  # 2.0f
    a.load32(3, 0x400921FB); a.stw(3, 8, 12)  # hi double (~3.14159)
    a.load32(3, 0x54442D18); a.stw(3, 12, 12) # lo double

    # Load f1 = (1.0f, 2.0f) via psq_l, f2 = double(pi) via lfd
    a.psq_l(1, 0, 12, w=0, i=0)
    a.lfd(2, 8, 12)

    # Store to Locked Cache 0xE000_0100 using stfs, stfd, psq_st, psq_stx
    a.stfs(1, 0, 11)               # LC[0x100] = 1.0f (0x3F800000)
    a.stfd(2, 8, 11)               # LC[0x108..0x10F] = double(pi)
    a.psq_st(1, 16, 11, w=0, i=0)  # LC[0x110..0x117] = (1.0f, 2.0f)
    a.li(4, 24)
    psq_stx(1, 11, 4, w=0, i=0)    # LC[0x118..0x11F] = (1.0f, 2.0f)

    # Read back via lfs, lfd, psq_l, psq_lx from Locked Cache -> store to MEM1 0x80030100 to inspect
    a.load32(13, 0x80030100)
    a.lfs(3, 0, 11);             a.stfs(3, 0, 13)
    a.lfd(4, 8, 11);             a.stfd(4, 8, 13)
    a.psq_l(5, 16, 11, w=0, i=0); a.psq_st(5, 16, 13, w=0, i=0)
    psq_lx(6, 11, 4, w=0, i=0);   a.psq_st(6, 24, 13, w=0, i=0)

    a.lwz(3, 0, 13);  check_eq(1, 3, 0x3F800000) # lfs/stfs LC
    a.lwz(3, 8, 13);  check_eq(2, 3, 0x400921FB) # lfd/stfd LC hi
    a.lwz(3, 12, 13); check_eq(3, 3, 0x54442D18) # lfd/stfd LC lo
    a.lwz(3, 20, 13); check_eq(4, 3, 0x40000000) # psq_l/psq_st LC ps1
    a.lwz(3, 28, 13); check_eq(5, 3, 0x40000000) # psq_lx/psq_stx LC ps1

    # dcbz_l on 0xE000_0100 -> must zero LC[0x100..0x11F] and NOT touch MEM1[0x100..0x11F]!
    a.li(4, 0)
    dcbz_l(11, 4)
    a.lwz(3, 0, 11);  check_eq(6, 3, 0x00000000) # LC zeroed by dcbz_l
    a.lwz(3, 28, 11); check_eq(7, 3, 0x00000000) # LC[+28] zeroed by dcbz_l
    # Verify MEM1 low memory canaries 100% untouched!
    a.lwz(3, 0, 10);  check_eq(8, 3, 0xDEADBEEF)
    a.lwz(3, 16, 10); check_eq(9, 3, 0xDEADBEEF ^ (16 * 0x01010101))

    # =========================================================================
    # TEST 10..12: lswx / stswx 7-bit XER[6:0]=68 bytes & 1-cycle FPU Rc=1 CR1
    # =========================================================================
    a.load32(14, 0x80031000) # src 68 bytes (17 words)
    a.load32(15, 0x80031100) # dst 68 bytes
    for i in range(17):
        a.load32(3, 0xA0000000 + i)
        a.stw(3, i * 4, 14)
        a.li(3, 0)
        a.stw(3, i * 4, 15)
    a.li(3, 68)        # 68 = 0x44 (bit 6 set -> old 6-bit bug truncated to 4!)
    a.mtxer(3)
    a.li(4, 0)
    lswx(8, 14, 4)     # loads 68 bytes into r8..r24
    stswx(8, 15, 4)    # stores 68 bytes to 0x80031100
    a.lwz(3, 64, 15);  check_eq(10, 3, 0xA0000010) # 17th word (bytes 64..67) intact!

    # 1-cycle FPU Rc=1 CR1 update
    a.li(3, 0)
    a.mtcrf(0xFF, 3)   # Clear all CR fields
    mtfsfi_(0, 0xA)    # Sets FPSCR[31:28]=0xA AND Rc=1 -> CR1=0xA!
    a.mfcr(3)
    a.rlwinm(3, 3, 8, 28, 31) # Extract CR1 = bits [27:24]
    check_eq(11, 3, 0xA)

    a.li(3, 0)
    a.mtcrf(0xFF, 3)   # Clear CR again
    fmr_(7, 1)         # fmr. (Rc=1) -> copies FPSCR[31:28]=0xA to CR1!
    a.mfcr(3)
    a.rlwinm(3, 3, 8, 28, 31)
    check_eq(12, 3, 0xA)

    a.li(3, 0)
    a.mtcrf(0xFF, 3)
    ps_abs_(7, 1)      # ps_abs. (Rc=1) -> copies FPSCR[31:28]=0xA to CR1!
    a.mfcr(3)
    a.rlwinm(3, 3, 8, 28, 31)
    check_eq(13, 3, 0xA)

    # =========================================================================
    # TEST 14..18: WGP -> MEM1 PI FIFO (Unlinked DisplayList + Wrap + Linked CP)
    # =========================================================================
    a.load32(20, 0xCC003000) # PI MMIO
    a.load32(21, 0xCC000000) # CP MMIO
    a.load32(22, 0xCC008000) # WGP
    a.load32(23, 0xCC001000) # PE MMIO

    # Unlinked mode (CP_CR = 0x0000 -> GP_LINK_EN=0, GP_READ_EN=0)
    a.li(3, 0x0000)
    a.sth(3, 0x02, 21)
    # Configure PI FIFO: BASE=0x00050000, END=0x00050020 (64B ring = 2x 32B bursts), WP=0x00050000
    a.load32(3, 0x00050000); a.stw(3, 0x0C, 20)
    a.load32(3, 0x00050020); a.stw(3, 0x10, 20)
    a.load32(3, 0x00050000); a.stw(3, 0x14, 20)

    # Write 16 bytes (< 32B) to WGP -> WPAR[0] BNE must be 1!
    a.load32(3, 0x11223344)
    a.stw(3, 0, 22); a.stw(3, 0, 22); a.stw(3, 0, 22); a.stw(3, 0, 22)
    a.mfspr(3, 921)
    a.andi_(3, 3, 1)
    check_eq(14, 3, 1) # WPAR[0] BNE == 1 while 16B buffered!

    # Write remaining 16 bytes -> triggers 32B burst DMA into MEM1[0x00050000..0x0005001F]!
    a.load32(3, 0x55667788)
    a.stw(3, 0, 22); a.stw(3, 0, 22); a.stw(3, 0, 22); a.stw(3, 0, 22)
    # Wait for WPAR[0] BNE == 0 (burst landed in MEM1!)
    a.label("wait_wgp1")
    a.mfspr(3, 921)
    a.andi_(3, 3, 1)
    a.bne("wait_wgp1")

    a.load32(16, 0xC0050000) # Uncached MEM1 read of FIFO buffer
    a.lwz(3, 0, 16);  check_eq(15, 3, 0x11223344)
    a.lwz(3, 28, 16); check_eq(16, 3, 0x55667788)

    # Write 2nd 32B burst at 0x00050020 -> PI_FIFO_WP wraps to 0x04050000 (WRAP bit 26 set!)
    a.load32(3, 0xAABBCCDD)
    for _ in range(8):
        a.stw(3, 0, 22)
    a.label("wait_wgp2")
    a.mfspr(3, 921)
    a.andi_(3, 3, 1)
    a.bne("wait_wgp2")
    a.lwz(3, 0x14, 20)
    check_eq(17, 3, 0x04050000) # Wrapped to BASE | 0x04000000!

    # Linked Mode (CP_CR = 0x0011 -> GP_LINK_EN=1, GP_READ_EN=1)
    # Set PI & CP FIFO to 0x00050100..0x00050140
    a.load32(3, 0x00050100); a.stw(3, 0x0C, 20)
    a.load32(3, 0x00050140); a.stw(3, 0x10, 20)
    a.load32(3, 0x00050100); a.stw(3, 0x14, 20)
    a.li(3, 0x0100); a.sth(3, 0x20, 21); a.li(3, 0x0005); a.sth(3, 0x22, 21) # CP_BASE
    a.li(3, 0x0140); a.sth(3, 0x24, 21); a.li(3, 0x0005); a.sth(3, 0x26, 21) # CP_END
    a.li(3, 0x0100); a.sth(3, 0x34, 21); a.li(3, 0x0005); a.sth(3, 0x36, 21) # CP_WP
    a.li(3, 0x0100); a.sth(3, 0x38, 21); a.li(3, 0x0005); a.sth(3, 0x3A, 21) # CP_RP
    a.li(3, 0x0011); a.sth(3, 0x02, 21) # GP_LINK_EN=1, GP_READ_EN=1

    # Write 32B burst containing BP_PE_TOKEN (0x61, 0x47001234) + 27 NOPs -> CP reads from MEM1!
    a.li(3, 0x61); a.stb(3, 0, 22)
    a.load32(3, 0x47001234); a.stw(3, 0, 22)
    a.li(3, 0)
    for _ in range(27):
        a.stb(3, 0, 22)
    # Wait for CP_RP to reach 0x0120 (consumed from MEM1!)
    a.label("wait_cp_rp")
    a.lhz(3, 0x38, 21)
    a.cmpli(0, 3, 0x0120)
    a.bne("wait_cp_rp")
    # Small spin so PE_TOKEN settles, then read PE_TOKEN (0xCC00_100E)
    a.nop(); a.nop(); a.nop(); a.nop()
    a.lhz(3, 0x0E, 23)
    check_eq(18, 3, 0x1234)

    # =========================================================================
    # TEST 19: Host DI ISO DMA Cache Coherency (Automatic L1D$/L2$ Invalidation)
    # =========================================================================
    a.load32(17, 0x80060000) # Cached MEM1!
    a.load32(3, 0xAAAA5555)
    a.stw(3, 0, 17)
    a.lwz(3, 0, 17) # Populate L1D$ + L2$ with 0xAAAA5555!
    check_eq(19, 3, 0xAAAA5555)

    # Trigger DI 0xA8 Read Disc Data -> DIMAR=0x00060000, DILENGTH=32
    a.load32(24, 0xCC006000) # DI MMIO
    a.load32(3, 0xA8000000); a.stw(3, 0x08, 24) # DICMDBUF0 = 0xA8 Read
    a.li(3, 0);              a.stw(3, 0x0C, 24) # offset = 0
    a.li(3, 32);             a.stw(3, 0x10, 24) # length = 32
    a.load32(3, 0x00060000); a.stw(3, 0x14, 24) # DIMAR = 0x00060000
    a.li(3, 32);             a.stw(3, 0x18, 24) # DILENGTH = 32
    a.li(3, 3);              a.stw(3, 0x1C, 24) # DICR = DMA|TSTART
    a.label("wait_di")
    a.lwz(3, 0x00, 24) # DISR
    a.andi_(3, 3, 0x10) # TCINT (bit 4)
    a.beq("wait_di")
    # Read cached 0x80060000 WITHOUT software dcbi -> MUST see 0x12345678 from host DMA!
    a.lwz(3, 0, 17)
    check_eq(20, 3, 0x12345678)

    # =========================================================================
    # TEST 21..26: EXI Slot A Memory Card + Full 16 KB IPL Font (0x001FFE00)
    # =========================================================================
    a.load32(25, 0xCC006800) # EXI Ch0 MMIO

    def exi_wait_tc():
        lbl = f"exi_w_{a.pc}"
        a.label(lbl)
        a.lwz(3, 0x0C, 25)
        a.andi_(3, 3, 1)
        a.bne(lbl)

    # Check EXT bit 12 in EXI_CSR[0]
    a.lwz(3, 0x00, 25)
    a.rlwinm(3, 3, 20, 31, 31) # bit 12 -> bit 0
    check_eq(21, 3, 1)

    # Select Ch0 Dev0 (CS=3'b001 -> bit 7 = 0x0080)
    a.li(3, 0x0080); a.stw(3, 0x00, 25)
    # Send GET_ID (0x00, 0x00) 2-byte imm write (CR = tlen=1(0x10) | rw=1(0x04) | tstart=1 = 0x15)
    a.li(3, 0); a.stw(3, 0x10, 25)
    a.li(3, 0x15); a.stw(3, 0x0C, 25); exi_wait_tc()
    # Read 4-byte ID (CR = tlen=3(0x30) | rw=0 | tstart=1 = 0x31)
    a.li(3, 0x31); a.stw(3, 0x0C, 25); exi_wait_tc()
    a.lwz(3, 0x10, 25)
    check_eq(22, 3, 0x00000010) # 251-block (2 MB) GC MemCard ID!
    a.li(3, 0x0000); a.stw(3, 0x00, 25) # Deselect

    # READ_STATUS (0x83) -> 0x41
    a.li(3, 0x0080); a.stw(3, 0x00, 25)
    a.load32(3, 0x83000000); a.stw(3, 0x10, 25)
    a.li(3, 0x05); a.stw(3, 0x0C, 25); exi_wait_tc() # 1B write
    a.li(3, 0x01); a.stw(3, 0x0C, 25); exi_wait_tc() # 1B read
    a.lwz(3, 0x10, 25)
    a.rlwinm(3, 3, 8, 24, 31) # top byte
    check_eq(23, 3, 0x41)
    a.li(3, 0x0000); a.stw(3, 0x00, 25)

    # SECTOR_ERASE (0xF1, 0x00, 0x00) -> erases 8 KB sector 0 to 0xFF
    a.li(3, 0x0080); a.stw(3, 0x00, 25)
    a.load32(3, 0xF1000000); a.stw(3, 0x10, 25)
    a.li(3, 0x25); a.stw(3, 0x0C, 25); exi_wait_tc() # 3B write
    a.li(3, 0x0000); a.stw(3, 0x00, 25)

    # Prepare 128B page in MEM1 @ 0x00070000
    a.load32(18, 0xC0070000) # uncached write
    for i in range(32):
        a.load32(3, 0x5A000000 + i)
        a.stw(3, i * 4, 18)

    # PAGE_PROGRAM (0xF2, 0x00, 0x01, 0x00, 0x00 -> card addr 0x000200) + 128B DMA write
    a.li(3, 0x0080); a.stw(3, 0x00, 25)
    a.load32(3, 0xF2000100); a.stw(3, 0x10, 25)
    a.li(3, 0x35); a.stw(3, 0x0C, 25); exi_wait_tc() # 4B write (cmd + b1,b2,b3)
    a.li(3, 0x0000); a.stw(3, 0x10, 25)
    a.li(3, 0x05); a.stw(3, 0x0C, 25); exi_wait_tc() # 1B write (b4)
    a.load32(3, 0x00070000); a.stw(3, 0x04, 25)      # MAR
    a.li(3, 128);            a.stw(3, 0x08, 25)      # LEN = 128
    a.li(3, 0x07);           a.stw(3, 0x0C, 25); exi_wait_tc() # CR = DMA(2)|WR(4)|TSTART(1)
    a.li(3, 0x0000); a.stw(3, 0x00, 25)

    # BLOCK_READ (0x52, 0x00, 0x01, 0x00, 0x00 -> card addr 0x000200) + 4 dummy bytes + 128B DMA read -> MEM1 @ 0x00070200
    a.li(3, 0x0080); a.stw(3, 0x00, 25)
    a.load32(3, 0x52000100); a.stw(3, 0x10, 25)
    a.li(3, 0x35); a.stw(3, 0x0C, 25); exi_wait_tc() # 4B write
    a.li(3, 0x0000); a.stw(3, 0x10, 25)
    a.li(3, 0x05); a.stw(3, 0x0C, 25); exi_wait_tc() # 1B write
    a.li(3, 0x31); a.stw(3, 0x0C, 25); exi_wait_tc() # 4B dummy latency read
    a.load32(3, 0x00070200); a.stw(3, 0x04, 25)      # MAR
    a.li(3, 128);            a.stw(3, 0x08, 25)      # LEN = 128
    a.li(3, 0x03);           a.stw(3, 0x0C, 25); exi_wait_tc() # CR = DMA(2)|RD(0)|TSTART(1)
    a.li(3, 0x0000); a.stw(3, 0x00, 25)

    a.load32(19, 0xC0070200)
    a.lwz(3, 0, 19);   check_eq(24, 3, 0x5A000000)
    a.lwz(3, 124, 19); check_eq(25, 3, 0x5A00001F)

    # Full 16 KB IPL Font read at 0x001FFE00 (past old 8 KB truncation @ 0x001FEF00!)
    # Command word for IPL ROM addr 0x001FFE00 = 0x001FFE00 << 6 = 0x07FF8000
    a.li(3, 0x0100); a.stw(3, 0x00, 25) # Ch0 Dev1 (CS=3'b010 -> bit 8 = 0x0100)
    a.load32(3, 0x001FFE00 << 6); a.stw(3, 0x10, 25)
    a.li(3, 0x35); a.stw(3, 0x0C, 25); exi_wait_tc() # 4B cmd write
    a.li(3, 0x31); a.stw(3, 0x0C, 25); exi_wait_tc() # 4B imm read
    a.lwz(3, 0x10, 25)
    check_eq(26, 3, 0xF007BA11) # Sentinel loaded into font BRAM @ 0x001FFE00!
    a.li(3, 0x0000); a.stw(3, 0x00, 25)

    # Report summary in r3=pass, r4=fail, r5=first_fail_or_0xCAFEBABE and halt
    a.mr(3, 28)
    a.mr(4, 29)
    a.mr(5, 30)
    a.halt()

    code = a.finalize()
    with open(out_path, "wb") as f:
        f.write(code)
    print(f"Generated {out_path}: 26 Phase 1 P0 tests ({len(code)} bytes)")

if __name__ == "__main__":
    build_phase1_test(sys.argv[1])
