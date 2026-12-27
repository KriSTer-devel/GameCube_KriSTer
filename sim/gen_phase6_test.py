#!/usr/bin/env python3
"""Generate Phase 6 PowerPC bare-metal test proving:
  1) GP FIFO wrap-around with unaligned CP_FIFO_END = base + size - 4 (0x000800FC) + PE_FINISH IRQ
  2) Dolphin-OS +342 scissor (BP[20]=0x156156, BP[21]=0x3D5334, NO BP[59]) + Red IA8 Ortho Quad (133..509, 188..292) -> EFB->XFB (0x00100000)
  3) AI DMA (0xCC005030..36) stereo 16-bit PCM streaming out of MEM1 (0x00090000)
"""
import os, struct, sys
from ppc_asm import PPCAsm

def build_phase6_test(out_dir):
    a = PPCAsm(0x80003100)
    # r20 = WGP (0xCC008000), r21 = CP (0xCC000000), r22 = PE (0xCC001000)
    # r23 = PI (0xCC003000), r24 = DSP (0xCC005000), r25 = VI (0xCC002000), r26 = result @ 0x80002000
    a.load32(20, 0xCC008000)
    a.load32(21, 0xCC000000)
    a.load32(22, 0xCC001000)
    a.load32(23, 0xCC003000)
    a.load32(24, 0xCC005000)
    a.load32(25, 0xCC002000)
    a.load32(26, 0x80002000)

    def wgp_u8(v):
        a.li(3, v & 0xFF); a.stb(3, 0, 20)
    def wgp_u16(v):
        a.li(3, v & 0xFFFF); a.sth(3, 0, 20)
    def wgp_u32(v):
        a.load32(3, v & 0xFFFFFFFF); a.stw(3, 0, 20)
    def gx_bp(reg, val):
        wgp_u8(0x61); wgp_u32(((reg & 0xFF) << 24) | (val & 0xFFFFFF))
    def gx_cp(reg, val):
        wgp_u8(0x08); wgp_u8(reg); wgp_u32(val)
    def gx_xf(addr, words):
        wgp_u8(0x10); wgp_u32(((len(words) - 1) << 16) | (addr & 0xFFFF))
        for w in words:
            wgp_u32(w)
    def gx_flush():
        # Flush 32B WGP burst with NOPs (8 x 4B = 32B)
        for _ in range(8):
            wgp_u32(0)

    # ---- 1. Configure 256-byte Linked GP FIFO with UNALIGNED END = base + 256 - 4 (0x000800FC)! ----
    # PI FIFO: BASE=0x00080000, END=0x000800FC, WPTR=0x00080000
    a.load32(3, 0x00080000); a.stw(3, 0x0C, 23)
    a.load32(3, 0x000803FC); a.stw(3, 0x10, 23)
    a.load32(3, 0x00080000); a.stw(3, 0x14, 23)
    # CP FIFO: disable read/link first, set BASE/END(unaligned!)/WPTR/RPTR, then enable GP_LINK_EN | GP_READ_EN (0x11)
    a.li(3, 0x0000); a.sth(3, 0x02, 21)
    a.li(3, 0x0000); a.sth(3, 0x20, 21); a.li(3, 0x0008); a.sth(3, 0x22, 21) # BASE = 0x00080000
    a.li(3, 0x03FC); a.sth(3, 0x24, 21); a.li(3, 0x0008); a.sth(3, 0x26, 21) # END  = 0x000800FC (UNALIGNED!)
    a.li(3, 0x0000); a.sth(3, 0x34, 21); a.li(3, 0x0008); a.sth(3, 0x36, 21) # WPTR = 0x00080000
    a.li(3, 0x0000); a.sth(3, 0x38, 21); a.li(3, 0x0008); a.sth(3, 0x3A, 21) # RPTR = 0x00080000
    a.li(3, 0x0011); a.sth(3, 0x02, 21) # GP_LINK_EN=1, GP_READ_EN=1
    # Enable PE_FINISH IRQ in PE_ICR (0xCC00100A: bit1=FINISH_EN, bit3=clear FINISH_ST)
    a.li(3, 0x000A); a.sth(3, 0x0A, 22)

    # ---- 2. Emit >640 bytes of GX setup (wrapping the 256B FIFO >2.5x!) + Nintendo-logo-style Red IA8 Quad ----
    # Dolphin OS +342 scissor WITHOUT writing BP[59]!
    gx_bp(0x20, 0x156156) # x0=342, y0=342
    gx_bp(0x21, 0x3D5334) # x1=981, y1=820
    gx_bp(0x40, 0x000006) # Z disabled
    gx_bp(0x41, 0x00F4BD) # BLEND enabled, color+alpha update, SRCALPHA/INVSRCALPHA
    gx_bp(0xF3, 0x3F0000) # Alpha test ALWAYS
    # Clear color = black
    gx_bp(0x4F, 0x000000)
    gx_bp(0x50, 0x000000)
    gx_bp(0x51, 0xFFFFFF)

    # Viewport & Ortho projection (exact Wind Waker Nintendo logo setup!)
    def f32(x): return struct.unpack(">I", struct.pack(">f", x))[0]
    gx_xf(0x101A, [f32(320.0), f32(-240.0), f32(16777215.0), f32(662.0), f32(582.0), f32(16777215.0)])
    gx_xf(0x1020, [f32(1.0/320.0), f32(-1.0), f32(-1.0/240.0), f32(1.0), f32(0.0), f32(-0.5), 1])
    # Identity ModelView + translation (133.0, 188.0, 0.0)
    gx_xf(0x0000, [f32(1.0), f32(0.0), f32(0.0), f32(133.0),
                   f32(0.0), f32(1.0), f32(0.0), f32(188.0),
                   f32(0.0), f32(0.0), f32(1.0), f32(0.0)])
    gx_xf(0x1009, [1]) # 1 color channel
    gx_xf(0x103F, [1]) # 1 texgen
    gx_xf(0x100E, [0x00000401]) # COLOR0 = vertex color
    gx_xf(0x1010, [0x00000001]) # ALPHA0 = vertex alpha
    gx_xf(0x1040, [0x00000280]) # TEXCOORD0 src=TEX0
    gx_cp(0x30, 0x3CF3CF00)
    gx_xf(0x1018, [0x3CF3CF00])

    # TEX0: 4x4 IA8 solid white (alpha=0xFF, intensity=0xFF) at MEM1 0x000A0000 (0x000A0000 >> 5 = 0x5000)
    gx_bp(0x80, 0x000000) # nearest, clamp
    gx_bp(0x84, 0x000000)
    gx_bp(0x88, (3 << 20) | (3 << 10) | 3) # IA8 (3), 4x4
    gx_bp(0x94, 0x005000) # addr = 0x000A0000
    gx_bp(0x30, 0x000003) # SU_SSIZE0 = 3 (4)
    gx_bp(0x31, 0x000003) # SU_TSIZE0 = 3 (4)

    # 2-Stage TEV (exact Wind Waker Nintendo logo: Stage0=TEX, Stage1=lerp(C0=black, C1=red(220,0,0), PREV)!)
    gx_bp(0x00, 0x000411) # 2 TEV stages, 1 texgen, 1 color
    gx_bp(0x28, 0x3803C0) # stage0 & stage1 tex0 enabled
    gx_bp(0xE2, 0x000000); gx_bp(0xE3, 0x000000) # C0 = (0,0,0,0)
    gx_bp(0xE4, 0x0FF0DC); gx_bp(0xE5, 0x000000) # C1 = (220,0,0,255) RED!
    gx_bp(0xC0, 0x088FFF); gx_bp(0xC1, 0x089FF0) # Stage 0: C=TEXC, A=TEXA
    gx_bp(0xC2, 0x08240F); gx_bp(0xC3, 0x082870) # Stage 1: C=lerp(C0,C1,CPREV), A=lerp(A0,A1,APREV)

    # VCD/VAT0: POS(XYZ, F32), CLR0(RGBA8), TEX0(ST, U16, shft=15)
    gx_cp(0x50, 0x00002200)
    gx_cp(0x60, 0x00000001)
    gx_cp(0x70, 0x5EB77009)
    gx_cp(0x80, 0xB9DCEEF5)
    gx_cp(0x90, 0x3B9DCEE7)

    # Draw 376x104 Quad at (133,188)..(509,292) — COMPLETELY ABOVE y=342!
    wgp_u8(0x80); wgp_u16(4) # GX_QUADS, VAT0, 4 verts
    for (px, py, tu, tv) in [(0.0, 0.0, 0, 0), (376.0, 0.0, 0x8000, 0),
                              (376.0, 104.0, 0x8000, 0x8000), (0.0, 104.0, 0, 0x8000)]:
        wgp_u32(f32(px)); wgp_u32(f32(py)); wgp_u32(f32(0.0))
        wgp_u32(0xFFFFFFFF)
        wgp_u16(tu); wgp_u16(tv)

    # ---- 2b. CI8 + BP[64]/BP[65] TLUT DMA immediately followed by PRIM (exact Dolby Pro Logic II race!) ----
    # TLUT @ 0x000A1000 (>>5 = 0x5080), 16x32B = 512B (256 RGB5A3 entries), entry 1 = bright green (0x83E0)
    gx_bp(0x64, 0x005080) # TX_LOADTLUT0
    gx_bp(0x65, 0x004200) # TX_LOADTLUT1: count=16 (512B DMA!), tmem_off=0x200
    gx_bp(0x88, (9 << 20) | (3 << 10) | 7) # CI8 (9), 8x4
    gx_bp(0x94, 0x005040) # CI8 texture @ 0x000A0800 (>>5 = 0x5040)
    gx_bp(0x98, 0x000A00) # TX_SETTLUT: tmem_off=0x200, fmt=RGB5A3 (2)
    gx_bp(0x30, 0x000007) # SU_SSIZE0 = 7 (8)
    gx_bp(0x31, 0x000003) # SU_TSIZE0 = 3 (4)
    gx_bp(0x00, 0x000011) # 1 TEV stage (direct TEXC/TEXA)
    gx_bp(0xC0, 0x088FFF); gx_bp(0xC1, 0x089FF0)
    # Draw 64x32 CI8 Quad at (140,300)..(204,332) immediately after BP[65] TLUT DMA!
    wgp_u8(0x80); wgp_u16(4)
    for (px, py, tu, tv) in [(7.0, 112.0, 0, 0), (71.0, 112.0, 0x8000, 0),
                              (71.0, 144.0, 0x8000, 0x8000), (7.0, 144.0, 0, 0x8000)]:
        wgp_u32(f32(px)); wgp_u32(f32(py)); wgp_u32(f32(0.0))
        wgp_u32(0xFFFFFFFF)
        wgp_u16(tu); wgp_u16(tv)

    # ---- 2c. Phase 8 GX_CULL_BACK / GX_CULL_FRONT winding test ----
    # Note: MV translates (px,py) -> screen (133+px, 188+py). Use solid RASC (TEV stage 0: C=RASC, A=RASA).
    gx_bp(0x28, 0x000038) # TREF0: tex_en=0, ras_chan=0 (COLOR0A0)
    gx_bp(0xC0, 0x08AFFF); gx_bp(0xC1, 0x085FF0) # Stage 0: C=RASC (0xA), A=RASA (0x5)
    # GX_CULL_BACK (GENMODE[15:14] = 2 -> 0x008011):
    #   CW screen tri at (300..400, -140..-40) -> screen (433..533, 48..148) BLUE -> MUST RENDER!
    #   CCW screen tri at (300..400, 120..220) -> screen (433..533, 308..408) RED  -> MUST BE CULLED!
    gx_bp(0x00, 0x008011) # 1 TEV stage, CULL_BACK (2)
    wgp_u8(0x90); wgp_u16(6) # GX_TRIANGLES, VAT0, 6 verts (2 tris)
    for (px, py, col) in [
        (300.0, -140.0, 0x0000FFFF), (400.0, -140.0, 0x0000FFFF), (300.0, -40.0, 0x0000FFFF), # CW BLUE (front)
        (300.0,  120.0, 0xFF0000FF), (300.0,  220.0, 0xFF0000FF), (400.0, 120.0, 0xFF0000FF), # CCW RED (back)
    ]:
        wgp_u32(f32(px)); wgp_u32(f32(py)); wgp_u32(f32(0.0))
        wgp_u32(col)
        wgp_u16(0); wgp_u16(0)
    # GX_CULL_FRONT (GENMODE[15:14] = 1 -> 0x004011):
    #   CW screen tri at (-100..0, 120..220) -> screen (33..133, 308..408) RED -> MUST BE CULLED!
    gx_bp(0x00, 0x004011) # 1 TEV stage, CULL_FRONT (1)
    wgp_u8(0x90); wgp_u16(3)
    for (px, py, col) in [
        (-100.0, 120.0, 0xFF0000FF), (0.0, 120.0, 0xFF0000FF), (-100.0, 220.0, 0xFF0000FF), # CW RED (front -> culled!)
    ]:
        wgp_u32(f32(px)); wgp_u32(f32(py)); wgp_u32(f32(0.0))
        wgp_u32(col)
        wgp_u16(0); wgp_u16(0)

    # ---- 2g. Phase 9 Test 7: XF_COLOR0_CTRL GX_AF_SPOT (bits[10:9]=2'b11) 3D Lighting ----
    # Light 0 at XF 0x0600..0x060F: color=0x00FF80FF, k0=1.0, pos=(0,0,+100), spec_dir=(0,0,0)
    gx_xf(0x0603, [0x00FF80FF]) # Light 0 color (bright cyan-green)
    gx_xf(0x0607, [f32(1.0), f32(0.0), f32(0.0)]) # k0=1, k1=0, k2=0
    gx_xf(0x060A, [f32(0.0), f32(0.0), f32(100.0)]) # pos=(0,0,+100)
    gx_xf(0x060D, [f32(0.0), f32(0.0), f32(0.0)]) # spec_dir=(0,0,0)
    # Normal matrix 0 at XF 0x0400..0x0408 = Identity 3x3
    gx_xf(0x0400, [f32(1.0), f32(0.0), f32(0.0), f32(0.0), f32(1.0), f32(0.0), f32(0.0), f32(0.0), f32(1.0)])
    gx_xf(0x100A, [0x000000FF]) # AMB0 = black (lighting must come purely from Light 0!)
    gx_xf(0x100C, [0xFFFFFFFF]) # MAT0 = white
    # COL0_CTRL: mat_src=0(REG), light_en=1, light0=1(bit2), amb_src=0(REG), diff_fn=CLAMP(2<<7), attn_en=1(bit9), attn_sel=SPOT(bit10) -> 0x0706
    gx_xf(0x100E, [0x00000706])
    # Enable NRM (GX_DIRECT: bits[12:11]=1) + POS + CLR0 + TEX0; VAT0 NRM=F32 (bits[12:10]=4 -> 0x1000)
    gx_cp(0x50, (1 << 9) | (1 << 11) | (1 << 13)) # POS=DIR, NRM=DIR, CLR0=DIR
    gx_cp(0x70, 0x5EB77009)                       # POS=3xF32, NRM=3xF32 (fmt=4), CLR0=RGBA8, TEX0=2xU16
    gx_bp(0x00, 0x008011)                         # 1 TEV stage, CULL_BACK
    # Draw CW front-facing lit triangle at (-90..+10, -160..-60) -> screen (43..143, 28..128)
    wgp_u8(0x90); wgp_u16(3)
    for (px, py) in [(-90.0, -160.0), (10.0, -160.0), (-90.0, -60.0)]:
        wgp_u32(f32(px)); wgp_u32(f32(py)); wgp_u32(f32(0.0))       # POS
        wgp_u32(f32(0.0)); wgp_u32(f32(0.0)); wgp_u32(f32(1.0))     # NRM=(0,0,+1)
        wgp_u32(0xFFFFFFFF)                                         # CLR0
        wgp_u16(0); wgp_u16(0)                                      # TEX0

    # Copy EFB -> XFB at 0x00100000 (0x00100000 >> 5 = 0x8000), 640x480, stride=40 (1280B), clear=1
    gx_bp(0x49, 0x000000) # src (0,0)
    gx_bp(0x4A, (479 << 10) | 639) # 640x480
    gx_bp(0x4B, 0x008000) # dst = 0x00100000
    gx_bp(0x4D, 40)       # stride = 40 * 32 = 1280B
    gx_bp(0x52, 0x004803) # copy_to_xfb=1, copy_clear=1
    # GXDrawDone (BP 0x45 = 2) AFTER >2.5x FIFO wraps!
    gx_bp(0x45, 0x000002)
    gx_flush()

    # ---- 3. Wait for PE_FINISH IRQ (PI_INTSR bit 10 = 0x400) ----
    a.label("wait_pe")
    a.lwz(4, 0x00, 23) # PI_INTSR
    a.andi_(5, 4, 0x0400)
    a.beq("wait_pe")
    # Record PI_INTSR and CP_FIFO_RW_DIST
    a.stw(4, 0x04, 26)
    a.lhz(5, 0x30, 21) # CP_FIFO_RW_DIST_LO
    a.stw(5, 0x08, 26)

    # ---- 4. Point VI at XFB 0x00100000 and enable VI ----
    # VI_TFBL = (1 << 28) | (0x00100000 >> 5) = 0x10008000 -> hi=0x1000, lo=0x8000
    a.li(3, 0x1000); a.sth(3, 0x1C, 25)
    a.li(3, 0x8000); a.sth(3, 0x1E, 25)
    a.li(3, 0x0001); a.sth(3, 0x02, 25) # VI_DCR = ENB

    # ---- 5. Start AI DMA on 0x00090000 (4 x 32B blocks = 128B = 32 stereo samples) ----
    a.li(3, 0x0009); a.sth(3, 0x30, 24) # AI_DMA_START_H
    a.li(3, 0x0000); a.sth(3, 0x32, 24) # AI_DMA_START_L
    a.li(3, 0x8004); a.sth(3, 0x36, 24) # AI_DMA_CTRL: EN=1, 4 blocks

    # Signal done magic 0x50483621 ("PH6!") at 0x80002000
    a.load32(3, 0x50483621); a.stw(3, 0x00, 26)
    a.label("spin")
    a.b("spin")

    code = a.finalize()
    mem = bytearray(0x000B0000)
    mem[0x3100:0x3100+len(code)] = code
    # Fill 4x4 IA8 texture at 0x000A0000: corner (0,0) TRANSPARENT (0x00FF), rest OPAQUE (0xFFFF)!
    for i in range(0, 32, 2):
        mem[0x000A0000 + i]     = 0x00 if i == 0 else 0xFF
        mem[0x000A0000 + i + 1] = 0xFF
    # Fill 8x4 CI8 texture at 0x000A0800 (32 bytes): index 0 at (0,0), index 1 everywhere else
    for i in range(32):
        mem[0x000A0800 + i] = 0 if i == 0 else 1
    # Fill 256-entry RGB5A3 TLUT at 0x000A1000 (512 bytes): entry 0=0x0000 (transparent), entry 1=0x83E0 (opaque green)
    struct.pack_into(">H", mem, 0x000A1000, 0x0000)
    struct.pack_into(">H", mem, 0x000A1002, 0x83E0)
    # Fill 128B stereo PCM test tone at 0x00090000: L=+12000 (0x2EE0), R=-12000 (0xD120)
    for i in range(0, 128, 4):
        struct.pack_into(">hh", mem, 0x00090000 + i, 12000, -12000)

    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "phase6_test.bin")
    with open(out_path, "wb") as f:
        f.write(mem)
    print(f"Wrote {out_path} ({len(mem)} bytes, code={len(code)} bytes)")

if __name__ == "__main__":
    build_phase6_test(sys.argv[1] if len(sys.argv) > 1 else "/tmp/gc_p6_sim")
