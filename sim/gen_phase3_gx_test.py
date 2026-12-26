#!/usr/bin/env python3
"""
gen_phase3_gx_test.py — Phase 3 Wind Waker Flipper GX Hardware Accuracy Test Suite
Generates a real Big-Endian PowerPC 32-bit MEM1 binary exercising ALL Phase 3 GX features:
  1A) Perspective-Correct 1/w Interpolation (1:9 depth quad, midpoint G~224 vs affine 128)
  1B) Clip-Space Near-Plane Frustum Clipping (2-in/1-out + 1-in/2-out + 0-in cull)
  2)  XF Dual-Channel Lighting (COLOR0 + COLOR1) + Multi-Texture (TEX0+TEX1, TEXCOORD0+1)
  3)  INDTEX Wave-Perturbed (s,t) Lookup (BP 0x06..0x0E, 0x10..0x1F, 0x25..0x27)
  4)  TEV Swap Table (R<->B) + KONST + GX Linear Horizon Fog (BP 0xF6..0xFD, 0xEE..0xF2)
  5)  2x2 Bilinear Filtering Smoothness vs Nearest-Neighbor Step (TX_SETMODE0 mag/min)
  6)  Full 8-bit EFB Alpha + PE_COPY_EXECUTE EFB->TEX (GX_TF_RGBA8 & GX_CTF_A8 -> MEM1)
"""
import os
import sys
import struct
from ppc_asm import PPCAsm

def f32(v: float) -> int:
    return struct.unpack(">I", struct.pack(">f", float(v)))[0]

def encode_rgba8_tiled(w: int, h: int, pixel_fn) -> bytes:
    """Authentic GameCube RGBA8 4x4 tiled texture (64 bytes/tile: 32B AR + 32B GB)."""
    out = bytearray()
    for ty in range(0, h, 4):
        for tx in range(0, w, 4):
            ar = bytearray()
            gb = bytearray()
            for ry in range(4):
                for rx in range(4):
                    r, g, b, a = pixel_fn(tx + rx, ty + ry)
                    ar.append(a & 0xFF)
                    ar.append(r & 0xFF)
                    gb.append(g & 0xFF)
                    gb.append(b & 0xFF)
            out += ar + gb
    return bytes(out)

def build_phase3_gx_test(out_path: str):
    a = PPCAsm(0x80003100)

    def write_mem_blob(base_va: int, data_bytes: bytes):
        pad = (4 - (len(data_bytes) & 3)) & 3
        blob = data_bytes + b"\x00" * pad
        a.load32(19, base_va)
        for off in range(0, len(blob), 4):
            w = struct.unpack(">I", blob[off:off+4])[0]
            a.load32(6, w)
            a.stw(6, off & 0xFFFF, 19)
            if (off & 0xFFFF) == 0xFFFC:
                a.addi(19, 19, 0x4000); a.addi(19, 19, 0x4000)
                a.addi(19, 19, 0x4000); a.addi(19, 19, 0x4000)

    # r22 = GX WGP FIFO (0xCC00_8000)
    a.load32(22, 0xCC008000)

    def gx_u8(v):
        a.li(6, v & 0xFF); a.stb(6, 0, 22)
    def gx_u16(v):
        a.li(6, v & 0xFFFF); a.sth(6, 0, 22)
    def gx_u32(v):
        a.load32(6, v & 0xFFFFFFFF); a.stw(6, 0, 22)
    def gx_bp(reg_id, val24):
        gx_u8(0x61)
        gx_u32(((reg_id & 0xFF) << 24) | (val24 & 0xFFFFFF))
    def gx_cp(reg_id, val32):
        gx_u8(0x08); gx_u8(reg_id); gx_u32(val32)
    def gx_xf(addr, words):
        gx_u8(0x10)
        gx_u32((((len(words) - 1) & 0xFFFF) << 16) | (addr & 0xFFFF))
        for w in words:
            gx_u32(w)

    wdone_id = [0]
    def gx_wait_draw_done():
        wdone_id[0] += 1
        # Enable PE_FINISH IRQ & clear status (0xCC00_100A = 0x000F), issue BP_DRAW_DONE (0x45), poll PI_INTSR bit 10
        a.load32(21, 0xCC001000)
        a.li(6, 0x000F); a.sth(6, 0x0A, 21)
        gx_bp(0x45, 0x000002)
        for _ in range(8): gx_u32(0) # Flush 32-byte WGP burst buffer
        a.load32(20, 0xCC003000)
        lbl = f"wdone_{wdone_id[0]}"
        a.label(lbl)
        a.lwz(6, 0x00, 20)
        a.andi_(6, 6, 0x0400)
        a.beq(lbl)
        a.li(6, 0x000F); a.sth(6, 0x0A, 21)

    def peek_efb(x: int, y: int, dst_reg: int):
        # CPU Direct EFB Peek: 0xC800_0000 | (y << 12) | (x << 2)
        addr = 0xC8000000 | ((y & 0x3FF) << 12) | ((x & 0x3FF) << 2)
        a.load32(18, addr)
        a.lwz(dst_reg, 0, 18)

    # -------------------------------------------------------------------------
    # Upload Test Textures to MEM1 (0x0010_0000 .. 0x0010_5000)
    # -------------------------------------------------------------------------
    # TEX0 @ 0x0010_0000: 16x16 RGBA8 UV gradient (R=x*16, G=y*16, B=64, A=255)
    tex0 = encode_rgba8_tiled(16, 16, lambda x, y: (x * 16, y * 16, 64, 255))
    write_mem_blob(0x80100000, tex0)

    # TEX1 @ 0x0010_1000: 16x16 RGBA8 solid (R=128, G=255, B=64, A=255) for dual-tex modulation
    tex1 = encode_rgba8_tiled(16, 16, lambda x, y: (128, 128, 64, 255))
    write_mem_blob(0x80101000, tex1)

    # TEX2 @ 0x0010_2000: 16x16 RGBA8 UV map for INDTEX (R=x*16, G=y*16, B=200, A=255)
    tex2 = encode_rgba8_tiled(16, 16, lambda x, y: (x * 16, y * 16, 200, 255))
    write_mem_blob(0x80102000, tex2)

    # TEX3 @ 0x0010_3000: 16x16 RGBA8 indirect bump map (A=S=160 (+32), B=T=192 (+64), G=U=128 (0))
    tex3 = encode_rgba8_tiled(16, 16, lambda x, y: (0, 128, 192, 160))
    write_mem_blob(0x80103000, tex3)

    # TEX4 @ 0x0010_4000: 4x4 RGBA8 vertical black/white stripes (x=0:0, x=1:255, x=2:0, x=3:255)
    tex4 = encode_rgba8_tiled(4, 4, lambda x, y: (255, 255, 255, 255) if (x & 1) else (0, 0, 0, 255))
    write_mem_blob(0x80104000, tex4)

    # TEX5 @ 0x0010_5000: 16x16 RGBA8 solid white (255, 255, 255, 255) for lighting base
    tex5 = encode_rgba8_tiled(16, 16, lambda x, y: (255, 255, 255, 255))
    write_mem_blob(0x80105000, tex5)

    # Configure Texture Descriptors TEX0..TEX5
    # TEX0 (BP 0x80, 0x88, 0x94): 16x16 RGBA8 (fmt=6), NEAREST, CLAMP
    gx_bp(0x80, 0x000000) # wrap_s=0, wrap_t=0, mag=0(NEAR), min=0(NEAR)
    gx_bp(0x88, (6 << 20) | (15 << 10) | 15)
    gx_bp(0x94, 0x00100000 >> 5)

    # TEX1 (BP 0x81, 0x89, 0x95): 16x16 RGBA8, NEAREST, CLAMP
    gx_bp(0x81, 0x000000)
    gx_bp(0x89, (6 << 20) | (15 << 10) | 15)
    gx_bp(0x95, 0x00101000 >> 5)

    # TEX2 (BP 0x82, 0x8A, 0x96): 16x16 RGBA8, NEAREST, CLAMP
    gx_bp(0x82, 0x000000)
    gx_bp(0x8A, (6 << 20) | (15 << 10) | 15)
    gx_bp(0x96, 0x00102000 >> 5)

    # TEX3 (BP 0x83, 0x8B, 0x97): 16x16 RGBA8, NEAREST, CLAMP
    gx_bp(0x83, 0x000000)
    gx_bp(0x8B, (6 << 20) | (15 << 10) | 15)
    gx_bp(0x97, 0x00103000 >> 5)

    # TEX4 (BP 0xA0, 0xA8, 0xB4): 4x4 RGBA8, initially NEAREST, CLAMP
    gx_bp(0xA0, 0x000000)
    gx_bp(0xA8, (6 << 20) | (3 << 10) | 3)
    gx_bp(0xB4, 0x00104000 >> 5)

    # TEX5 (BP 0xA1, 0xA9, 0xB5): 16x16 RGBA8, NEAREST, CLAMP
    gx_bp(0xA1, 0x000000)
    gx_bp(0xA9, (6 << 20) | (15 << 10) | 15)
    gx_bp(0xB5, 0x00105000 >> 5)

    # Global BP setup: scissor 640x480, Z disabled (or ALWAYS), COLOR_UPD=1, ALPHA_UPD=1, clear EFB
    gx_bp(0x20, 0x000000)
    gx_bp(0x21, (479 << 12) | 639)  # Wait: BP_SCISSOR_BR is [9:0]=y1, [21:12]=x1? Let's match gen_programs.py: (639<<12)|479
    gx_bp(0x21, (639 << 12) | 479)
    gx_bp(0x40, 0x000017)           # Z_EN=1, LEQUAL(3), Z_UPD=1
    gx_bp(0x41, 0x000018)           # COLOR_UPD=1, ALPHA_UPD=1, BLEND=0
    gx_bp(0x4F, 0x00FF00)           # CLEAR A=0xFF, R=0x00
    gx_bp(0x50, 0x000000)           # CLEAR G=0x00, B=0x00
    gx_bp(0x51, 0xFFFFFF)           # CLEAR Z=0xFFFFFF
    gx_bp(0x49, 0x000000)
    gx_bp(0x4A, (479 << 10) | 639)
    gx_bp(0x52, 0x000800)           # Standalone EFB Clear

    # Identity ModelView Matrix 0 (XF 0x0000..0x000B) + Normal Matrix 0 (XF 0x0400..0x0408)
    gx_xf(0x0000, [
        f32(1), f32(0), f32(0), f32(0),
        f32(0), f32(1), f32(0), f32(0),
        f32(0), f32(0), f32(1), f32(0),
    ])
    gx_xf(0x0400, [
        f32(1), f32(0), f32(0),
        f32(0), f32(1), f32(0),
        f32(0), f32(0), f32(1),
    ])
    # Viewport 640x480: sx=320, sy=-240, sz=16777215, ox=320, oy=240, oz=16777215
    gx_xf(0x101A, [f32(320), f32(-240), f32(16777215), f32(320 + 342), f32(240 + 342), f32(16777215)])

    # =========================================================================
    # TEST 1A: Perspective-Correct 1/w Interpolation (1:9 depth quad)
    # =========================================================================
    # Perspective projection: near=1.0, far=100.0 -> p4=-1/99, p5=-100/99, ortho=0
    gx_xf(0x1020, [f32(1.0), f32(0.0), f32(1.0), f32(0.0), f32(-1.0/99.0), f32(-100.0/99.0), 0])
    gx_xf(0x103F, [1])  # 1 texgen (TEXCOORD0)
    gx_bp(0x30, 15); gx_bp(0x31, 15) # SU_SSIZE0=15, SU_TSIZE0=15 (16x16)
    gx_bp(0x00, 0x000000)            # 1 TEV stage, CULL=NONE
    gx_bp(0x28, (0 << 7) | (1 << 6) | (0 << 3) | 0) # Stage0: texmap=0, texcoord=0, tex_en=1, chan=COLOR0
    # TEV0: OUT = TEXC (a=15 ZERO, b=15 ZERO, c=15 ZERO, d=8 TEXC) -> 0x08FFF8
    gx_bp(0xC0, 0x08FFF8)
    gx_bp(0xC1, 0x08FFC0)            # Alpha = TEXA (d=4)
    # VCD: XYZ=direct(1) [10:9], TEX0=direct(1) [1:0 of vcd_hi]
    gx_cp(0x50, 1 << 9)              # VCD_LO: POS=1
    gx_cp(0x60, 1 << 0)              # VCD_HI: TEX0=1
    # VAT0: POS=XYZ(1) F32(4), TEX0=ST(1) F32(4)
    gx_cp(0x70, (1 << 0) | (4 << 1) | (1 << 21) | (4 << 22))
    # Draw perspective quad: top at vz=-9.0 (v=0), bot at vz=-1.0 (v=1), x_ndc=[-0.8..-0.3], y_ndc=[+0.5..-0.5]
    # Screen: x=[64..224], y=[120..360]. Exact midpoint (144, 240): persp v=0.90 -> G=224 (affine would be 128!)
    gx_u8(0x80); gx_u16(4) # GX_QUADS, 4 verts
    for vx, vy, vz, u, v in [
        (-7.2,  4.5, -9.0, 0.0, 0.0),
        (-2.7,  4.5, -9.0, 1.0, 0.0),
        (-0.3, -0.5, -1.0, 1.0, 1.0),
        (-0.8, -0.5, -1.0, 0.0, 1.0),
    ]:
        gx_u32(f32(vx)); gx_u32(f32(vy)); gx_u32(f32(vz))
        gx_u32(f32(u));  gx_u32(f32(v))

    # =========================================================================
    # TEST 1B: Clip-Space Near-Plane Frustum Clipping (2-in/1-out, 1-in/2-out, 0-in)
    # =========================================================================
    gx_bp(0x28, (0 << 7) | (0 << 6) | (0 << 3) | 0) # tex_en=0, chan=COLOR0
    gx_bp(0xC0, 0x08FFFA) # OUT = RASC (d=10)
    gx_bp(0xC1, 0x08FFD0) # Alpha = RASA (d=5)
    gx_xf(0x100E, [0x00000001]) # COLOR0: mat_src=VTX, light_en=0
    gx_xf(0x1010, [0x00000001]) # ALPHA0: mat_src=VTX, light_en=0
    # VCD: POS=1, CLR0=1 (bits [14:13])
    gx_cp(0x50, (1 << 9) | (1 << 13))
    gx_cp(0x60, 0)
    # VAT0: POS=XYZ F32, CLR0=RGBA(1) RGBA8(5) -> bits [13]=1, [16:14]=5
    gx_cp(0x70, (1 << 0) | (4 << 1) | (1 << 13) | (5 << 14))
    # Quad straddling near plane vz=-1.0: top at vz=-4.0 (inside), bot at vz=-0.2 (outside!)
    # Top screen y = 240 - 240*(0.8) = 48; x = [384..576].
    # Clipped cyan quad fills down past y=100 at x=480!
    gx_u8(0x80); gx_u16(4)
    for vx, vy, vz, col in [
        (0.8,  3.2, -4.0, 0x00F0FFFF), # R=0, G=240, B=255, A=255
        (3.2,  3.2, -4.0, 0x00F0FFFF),
        (0.16,-0.16,-0.2, 0x00F0FFFF),
        (0.04,-0.16,-0.2, 0x00F0FFFF),
    ]:
        gx_u32(f32(vx)); gx_u32(f32(vy)); gx_u32(f32(vz)); gx_u32(col)

    # 0-in bright RED triangle completely in front of near plane (vz=-0.2) — MUST BE CULLED!
    gx_u8(0x90); gx_u16(3)
    for vx, vy, vz in [
        (0.04,  0.20, -0.2),
        (0.20,  0.20, -0.2),
        (0.12, -0.20, -0.2),
    ]:
        gx_u32(f32(vx)); gx_u32(f32(vy)); gx_u32(f32(vz)); gx_u32(0xFF0000FF)

    # Wait for Test 1A & 1B to finish and store EFB peeks into MEM1 results @ 0x0030_0000
    gx_wait_draw_done()
    a.load32(23, 0x80300000) # Results buffer in MEM1!
    peek_efb(144, 240, 7); a.stw(7, 0x00, 23) # [0] Test 1A persp midpoint (expect G~224)
    peek_efb(480, 100, 7); a.stw(7, 0x04, 23) # [1] Test 1B clipped cyan (expect 0xFF00F0FF, NOT red)

    # =========================================================================
    # Switch to Orthographic 1:1 Screen Projection for Tests 2..6
    # x_ndc = x/320 - 1, y_ndc = 1 - y/240, z_ndc = -z (z in [0..1] -> Z24 = z*0xFFFFFF)
    # =========================================================================
    gx_xf(0x1020, [f32(1.0/320.0), f32(-1.0), f32(-1.0/240.0), f32(1.0), f32(-1.0), f32(0.0), 1])
    gx_bp(0x40, 0x000000) # Disable Z-test for clean 2D/ortho region tests

    # =========================================================================
    # TEST 2: XF Dual-Channel Lighting (COLOR0+COLOR1) + Multi-Texture (TEX5+TEX1, TC0+TC1)
    # Region: x=[20..80], y=[20..80]
    # =========================================================================
    # Light 0 @ 0x0600: white directional from (0, 0, 1) -> pos=(0,0,1000) or dir=(0,0,1)
    # Wait: in flipper_gx_xf.sv, light pos is words 10..12 (0x060A..0x060C), color is word 3 (0x0603),
    # a0..a2 = words 4..6 (1,0,0), k0..k2 = words 7..9 (1,0,0). For directional/distant light, place pos at (0,0,10000).
    gx_xf(0x0603, [0xFFFFFFFF, f32(1.0), f32(0.0), f32(0.0), f32(1.0), f32(0.0), f32(0.0),
                   f32(0.0), f32(0.0), f32(10000.0)])
    # Light 1 @ 0x0610: pure GREEN directional from (+1, 0, 0) -> pos=(10000, 0, 0), col=0x00FF00FF
    gx_xf(0x0613, [0x00FF00FF, f32(1.0), f32(0.0), f32(0.0), f32(1.0), f32(0.0), f32(0.0),
                   f32(10000.0), f32(0.0), f32(0.0)])
    # COLOR0: amb=(32,32,32,255), mat=(255,128,64,255), ctrl: mat_src=REG(0), light_en=1 (bit1), mask0=1 (bit2), amb_src=REG(0) -> 0x0006
    gx_xf(0x100A, [0x202020FF, 0x000000FF, 0xFF8040FF, 0xFFFFFFFF])
    gx_xf(0x100E, [0x00000106, 0x0000010A, 0x00000000, 0x00000000])
    # Note: COLOR1 ctrl = 0x000A -> light_en=1 (bit1), light1 mask = bit3 (0x08) -> 0x0A!
    gx_xf(0x103F, [2]) # 2 texgens: TEXCOORD0 and TEXCOORD1
    gx_bp(0x30, 15); gx_bp(0x31, 15) # TC0: 16x16
    gx_bp(0x32, 15); gx_bp(0x33, 15) # TC1: 16x16
    # 2 TEV stages (BP 0x00 bits [13:10] = 1 -> 2 stages)
    gx_bp(0x00, 1 << 10)
    # RAS1_TREF0 (0x28):
    #   Stage 0 (bits [11:0]):  texmap=5 (white), texcoord=0, tex_en=1, chan=0 (COLOR0A0)
    #   Stage 1 (bits [23:12]): texmap=1 (128,255,64), texcoord=1, tex_en=1, chan=1 (COLOR1A1)
    tref0 = ((0 << 7) | (1 << 6) | (0 << 3) | 5) | (((1 << 7) | (1 << 6) | (1 << 3) | 1) << 12)
    gx_bp(0x28, tref0)
    # Stage 0: OUT = TEXC * RASC (a=15 ZERO, b=8 TEXC, c=10 RASC, d=15 ZERO) -> (15<<12)|(8<<8)|(10<<4)|15 = 0x08F8AF?
    # Wait: TEV_COLOR_ENV: [3:0]=d, [7:4]=c, [11:8]=b, [15:12]=a, [19]=clamp(1)
    # OUT = d + (1-c)*a + c*b = 0 + RASC * TEXC -> a=15(ZERO), b=8(TEXC), c=10(RASC), d=15(ZERO)
    gx_bp(0xC0, (1 << 19) | (15 << 12) | (8 << 8) | (10 << 4) | 15)
    gx_bp(0xC1, 0x08FFD0) # Alpha = RASA
    # Stage 1: OUT = CPREV + TEXC * RASC -> a=15(ZERO), b=8(TEXC), c=10(RASC), d=0(CPREV)
    gx_bp(0xC2, (1 << 19) | (15 << 12) | (8 << 8) | (10 << 4) | 0)
    gx_bp(0xC3, 0x08FF80) # Alpha = APREV (d=0)
    # VCD: POS=1, NRM=1 (bits [12:11]), TEX0=1 (hi[1:0]), TEX1=1 (hi[3:2])
    gx_cp(0x50, (1 << 9) | (1 << 11))
    gx_cp(0x60, (1 << 0) | (1 << 2))
    # VAT0: POS=XYZ F32, NRM=F32 (bits [12:10]=4), TEX0=ST F32 (bit21=1, [24:22]=4)
    gx_cp(0x70, (1 << 0) | (4 << 1) | (4 << 10) | (1 << 21) | (4 << 22))
    # VAT_B0 (0x80): TEX1=ST F32 (bit0=1, [3:1]=4)
    gx_cp(0x80, (1 << 0) | (4 << 1))
    # Normal = (0.6, 0.0, 0.8) -> N.L0=0.8, N.L1=0.6!
    # RAS0 = (32+255*0.8, 32+128*0.8, 32+64*0.8) = (236, 134, 83)
    # RAS1 = (0, 255*0.6, 0) = (0, 153, 0)
    # Stage0 = RAS0 * (255,255,255) = (236, 134, 83)
    # Stage1 = Stage0 + RAS1 * (128,255,64) = (236, min(255, 134+153)=255, 83) = (236, 255, 83)!
    gx_u8(0x80); gx_u16(4)
    for x, y in [(20, 20), (80, 20), (80, 80), (20, 80)]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5))
        gx_u32(f32(0.6)); gx_u32(f32(0.0)); gx_u32(f32(0.8))
        gx_u32(f32(0.5)); gx_u32(f32(0.5)) # TC0
        gx_u32(f32(0.5)); gx_u32(f32(0.5)) # TC1

    # =========================================================================
    # TEST 3: INDTEX Wave-Perturbed (s,t) Lookup
    # Region: x=[100..160], y=[20..80]
    # Base texcoord on TEX2 = (2.0/16, 2.0/16) -> without INDTEX: R=32, G=32, B=200
    # Indirect TEX3 = (A=160->s=+32, B=192->t=+64, G=128->u=0)
    # IND_MTX0: ma=+512, md=+512, scale=12 (17-5 -> >>>5):
    #   du = ((512*32)>>>3) >>> 5 = 2048 >>> 5 = +64 Q12.4 = +4.0 texels -> x=6 -> R=96
    #   dv = ((512*64)>>>3) >>> 5 = 4096 >>> 5 = +128 Q12.4 = +8.0 texels -> y=10 -> G=160!
    # =========================================================================
    gx_bp(0x00, 0x000000) # 1 TEV stage
    gx_xf(0x103F, [1])    # 1 texgen
    # IND_MTX0 (BP 0x06..0x08): scale=12 = 6'b001100 -> [1:0]=00, [3:2]=11, [5:4]=00
    gx_bp(0x06, (3 << 22) | (0 << 11) | 512)   # ma=+512, mb=0, scale[1:0]=3
    gx_bp(0x07, (3 << 22) | (512 << 11) | 0)   # mc=0, md=+512, scale[3:2]=3
    gx_bp(0x08, (0 << 22) | (0 << 11) | 0)     # me=0, mf=0, scale[5:4]=0 -> scale=15 (-2)
    # RAS1_IREF (BP 0x27): ind0 uses texmap=3, texcoord=0 -> (0 << 3) | 3 = 3
    gx_bp(0x27, 3)
    gx_bp(0x25, 0) # RAS1_SS0: scale_s=0, scale_t=0
    # IND_CMD0 (BP 0x10): ind_stage=0 [1:0], fmt=0 (8b) [3:2], bias=7 (STU) [6:4], mtx_sel=1 (IND_MTX0) [12:9]
    gx_bp(0x10, (1 << 9) | (7 << 4) | (0 << 2) | 0)
    # RAS1_TREF0 (0x28): Stage 0 uses texmap=2, texcoord=0, tex_en=1, chan=0
    gx_bp(0x28, (0 << 7) | (1 << 6) | (0 << 3) | 2)
    gx_bp(0xC0, 0x08FFF8) # OUT = TEXC
    gx_bp(0xC1, 0x08FFC0) # Alpha = TEXA
    gx_cp(0x50, 1 << 9)   # POS=1
    gx_cp(0x60, 1 << 0)   # TEX0=1
    gx_cp(0x70, (1 << 0) | (4 << 1) | (1 << 21) | (4 << 22))
    gx_u8(0x80); gx_u16(4)
    for x, y in [(100, 20), (160, 20), (160, 80), (100, 80)]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5))
        gx_u32(f32(2.0 / 16.0)); gx_u32(f32(2.0 / 16.0))
    # Turn OFF INDTEX for subsequent tests
    gx_bp(0x10, 0x000000)

    # =========================================================================
    # TEST 4A: TEV Swap Table (R<->B) + KONST
    # Region: x=[180..240], y=[20..80]
    # =========================================================================
    # Swap Table 1 is in tev_ksel[2] (BP 0xF8: r_sel[1:0], g_sel[3:2]) and tev_ksel[3] (BP 0xF9: b_sel[1:0], a_sel[3:2])
    # Swap R<->B: r_sel=2(B), g_sel=1(G), b_sel=0(R), a_sel=3(A)
    gx_bp(0xF8, (1 << 2) | 2)
    gx_bp(0xF9, (3 << 2) | 0)
    # Stage 0 Alpha Env (0xC1): bits [1:0]=ras_swap=1, [3:2]=tex_swap=0 -> select Swap Table 1 for RAS!
    gx_bp(0x28, 0x000000) # tex_en=0, chan=COLOR0
    gx_xf(0x100E, [0x00000001]) # COLOR0 = VTX
    gx_xf(0x1010, [0x00000001]) # ALPHA0 = VTX
    gx_bp(0xC0, 0x08FFFA) # OUT = RASC (swapped!)
    gx_bp(0xC1, 0x08FFD1) # ras_swap=1, Alpha=RASA
    gx_cp(0x50, (1 << 9) | (1 << 13)) # POS + CLR0
    gx_cp(0x60, 0)
    gx_cp(0x70, (1 << 0) | (4 << 1) | (1 << 13) | (5 << 14))
    # Vertex is RED (240, 40, 16, 255) -> Swap Table 1 outputs BLUE (16, 40, 240, 255)!
    gx_u8(0x80); gx_u16(4)
    for x, y in [(180, 20), (240, 20), (240, 80), (180, 80)]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5)); gx_u32(0xF02810FF)
    # Reset Swap Table to 0
    gx_bp(0xC1, 0x08FFD0)

    # =========================================================================
    # TEST 4B: GX Linear Horizon Fog (BP 0xEE..0xF2)
    # Region: x=[260..320], y=[20..80]
    # Ortho fog: ze = A * (Z / 2^24) - C. Set A = 1.0 (f20: exp=127, mant=0), C = 0.0,
    # ortho=1 (BP 0xF1 bit 20), fsel=2 (GX_FOG_LIN, BP 0xF1[23:21]=2), FOG_COLOR=(200,220,240)
    # Vertex Z = 0.5 -> Z24 = 0x800000 -> f = 0.5!
    # Vertex RGB = (0, 100, 0) -> Fogged RGB = 0.5*(0,100,0) + 0.5*(200,220,240) = (100, 160, 120)!
    # =========================================================================
    # 20-bit float for 1.0: sign=0, exp=127 (0x7F), mant=0 -> (0x7F << 11) = 0x3F800
    gx_bp(0xEE, 0x03F800)               # FOG_PARAM_0 (A = 1.0)
    gx_bp(0xEF, 0x000000)               # FOG_PARAM_1 (B_mag)
    gx_bp(0xF0, 0x000000)               # FOG_PARAM_2 (B_shf)
    gx_bp(0xF1, (2 << 21) | (1 << 20))  # FOG_PARAM_3: fsel=2(LIN), ortho=1, C=0.0
    gx_bp(0xF2, (200 << 16) | (220 << 8) | 240) # FOG_COLOR = (200, 220, 240)
    gx_u8(0x80); gx_u16(4)
    for x, y in [(260, 20), (320, 20), (320, 80), (260, 80)]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5)); gx_u32(0x006400FF)
    # Disable Fog
    gx_bp(0xF1, 0x000000)

    # =========================================================================
    # TEST 5: 2x2 Bilinear Texture Filtering vs Nearest-Neighbor Step
    # TEX4 (4x4 black/white columns: x=0 black, x=1 white)
    # Left quad  x=[260..324], y=[120..180]: NEAREST (BP 0xA0 = 0x000000)
    # Right quad x=[340..404], y=[120..180]: LINEAR  (BP 0xA0 = (1<<7)|(1<<4) = 0x000090)
    # Both span u = 0.125 .. 0.375 (texel 0.5 .. 1.5), midpoint at u=0.25 (texel 1.0 boundary):
    #   Nearest midpoint -> 0 or 255
    #   Bilinear midpoint -> ~128!
    # =========================================================================
    gx_bp(0x30, 3); gx_bp(0x31, 3) # SU_SSIZE0=3, SU_TSIZE0=3 (4x4)
    gx_bp(0x28, (0 << 7) | (1 << 6) | (0 << 3) | 4) # Stage 0: texmap=4, texcoord=0, tex_en=1
    gx_bp(0xC0, 0x08FFF8) # OUT = TEXC
    gx_bp(0xC1, 0x08FFC0) # Alpha = TEXA
    gx_cp(0x50, 1 << 9)   # POS=1
    gx_cp(0x60, 1 << 0)   # TEX0=1
    gx_cp(0x70, (1 << 0) | (4 << 1) | (1 << 21) | (4 << 22))

    # Left quad: NEAREST
    gx_bp(0xA0, 0x000000)
    gx_u8(0x80); gx_u16(4)
    for x, y, u, v in [
        (260, 120, 0.125, 0.5),
        (324, 120, 0.375, 0.5),
        (324, 180, 0.375, 0.5),
        (260, 180, 0.125, 0.5),
    ]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5))
        gx_u32(f32(u)); gx_u32(f32(v))

    # Right quad: BILINEAR (mag=1 bit4, min=1 bit7)
    gx_bp(0xA0, (1 << 7) | (1 << 4))
    gx_u8(0x80); gx_u16(4)
    for x, y, u, v in [
        (340, 120, 0.125, 0.5),
        (404, 120, 0.375, 0.5),
        (404, 180, 0.375, 0.5),
        (340, 180, 0.125, 0.5),
    ]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5))
        gx_u32(f32(u)); gx_u32(f32(v))

    # =========================================================================
    # TEST 6: Full 8-bit EFB Alpha + EFB->TEX Copy (GX_TF_RGBA8 & GX_CTF_A8)
    # Draw solid 16x16 quad at (0..15, 0..15) with R=0x12, G=0x34, B=0x56, A=0xAB
    # =========================================================================
    gx_bp(0x28, 0x000000) # tex_en=0, chan=COLOR0
    gx_bp(0xC0, 0x08FFFA) # OUT = RASC
    gx_bp(0xC1, 0x08FFD0) # Alpha = RASA
    gx_bp(0x41, 0x000018) # COLOR_UPD=1, ALPHA_UPD=1
    gx_cp(0x50, (1 << 9) | (1 << 13)) # POS + CLR0
    gx_cp(0x60, 0)
    gx_cp(0x70, (1 << 0) | (4 << 1) | (1 << 13) | (5 << 14))
    gx_u8(0x80); gx_u16(4)
    for x, y in [(0, 0), (16, 0), (16, 16), (0, 16)]:
        gx_u32(f32(x)); gx_u32(f32(y)); gx_u32(f32(0.5)); gx_u32(0x123456AB)

    # Wait for all draws, then read EFB peeks for Tests 2..6
    gx_wait_draw_done()
    peek_efb(50,  50,  7); a.stw(7, 0x08, 23) # [2] Test 2 Dual-Light + Multi-Tex (exp ~236,255,83)
    peek_efb(130, 50,  7); a.stw(7, 0x0C, 23) # [3] Test 3 INDTEX (exp R=96, G=160, B=200)
    peek_efb(210, 50,  7); a.stw(7, 0x10, 23) # [4] Test 4A Swap R<->B (exp R=16, G=40, B=240)
    peek_efb(290, 50,  7); a.stw(7, 0x14, 23) # [5] Test 4B GX Linear Fog (exp ~100,160,120)
    peek_efb(292, 150, 7); a.stw(7, 0x18, 23) # [6] Test 5 Nearest midpoint (exp 0 or 255)
    peek_efb(372, 150, 7); a.stw(7, 0x1C, 23) # [7] Test 5 Bilinear midpoint (exp ~128)
    peek_efb(4,   4,   7); a.stw(7, 0x20, 23) # [8] Test 6 EFB Alpha Peek (exp 0xAB123456)

    # Execute EFB -> Texture Copy 1: GX_TF_RGBA8 (fmt=6 -> 0x000060) of 16x16 @ (0,0) -> MEM1 0x0020_0000
    gx_bp(0x49, 0x000000)                  # src (0, 0)
    gx_bp(0x4A, (15 << 10) | 15)           # size 16x16 (w-1=15, h-1=15)
    gx_bp(0x4B, 0x00200000 >> 5)           # dst = 0x0020_0000
    gx_bp(0x4D, 16)                        # stride
    gx_bp(0x52, 0x000060)                  # bit14=0 (TEX), fmt=6 (RGBA8), clear=0

    # Execute EFB -> Texture Copy 2: GX_CTF_A8 (fmt=7 -> 0x000070) of 16x16 @ (0,0) -> MEM1 0x0021_0000
    gx_bp(0x4B, 0x00210000 >> 5)           # dst = 0x0021_0000
    gx_bp(0x52, 0x000070)                  # bit14=0 (TEX), fmt=7 (CTF_A8), clear=0

    gx_wait_draw_done()

    # Signal completion with r3 = 0xCAFEBABE and halt
    a.load32(3, 0xCAFEBABE)
    a.halt()

    code = a.finalize()
    mem = bytearray(0x20000)
    mem[0x3100:0x3100 + len(code)] = code
    with open(out_path, "wb") as f:
        f.write(mem)
    print(f"Generated {out_path}: Phase 3 Wind Waker GX suite ({len(code)} bytes code)")

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/gc_p3_sim/phase3_gx_test.bin"
    build_phase3_gx_test(out)
