#!/usr/bin/env python3
"""Generate Phase 2 PPC32 benchmark binary:
1. Pure sequential ALU + integer mul + bdnz loop (200 iterations x 9 insns = 1800 insns)
2. Wind-Waker-style Paired-Singles (psq_l, ps_add, psq_st) + Locked Cache loop (64 iters x 5 insns = 320 insns)
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ppc_asm import PPCAsm

def build_phase2_bench(out_path):
    a = PPCAsm(0x80003100)

    # Enable FPU (MSR[FP]=1<<13) and Locked Cache (HID2: PSE=1<<29, LCE=1<<28)
    a.li(3, 0x2000)
    a.emit((31 << 26) | (3 << 21) | (146 << 1)) # mtmsr r3
    a.lis(4, 0x3000)
    a.mtspr(920, 4) # HID2

    # Initialize Locked Cache @ 0xE000_0000:
    #   [0x00] = 1.5f (0x3FC00000), [0x04] = 2.0f (0x40000000)
    #   [0x08] = 0.5f (0x3F000000), [0x0C] = 0.25f (0x3E800000)
    a.lis(10, 0xE000)
    a.lis(5, 0x3FC0); a.stw(5, 0, 10)
    a.lis(5, 0x4000); a.stw(5, 4, 10)
    a.lis(5, 0x3F00); a.stw(5, 8, 10)
    a.lis(5, 0x3E80); a.stw(5, 12, 10)

    # Load f3 = (1.5, 2.0) via psq_l (disp=0, rA=10, w=0, i=0)
    a.psq_l(3, 0, 10, 0, 0)

    # --- Benchmark 1: Pure Sequential ALU + Multiply + bdnz Loop (200 iterations = 1800 insns) ---
    a.li(20, 0)
    a.li(21, 3)
    a.li(22, 1)
    a.li(23, 200)
    a.mtctr(23)
    a.mftb(24)
    a.label("alu_loop")
    a.add(20, 20, 22)
    a.addi(20, 20, 5)
    a.add(20, 20, 21)
    a.subf(20, 22, 20)   # r20 += 8 per iter
    a.addi(22, 22, 1)
    a.subf(22, 21, 22)
    a.addi(22, 22, 2)    # r22 remains 1
    a.mullw(25, 20, 21)  # r25 = r20 * 3
    a.bdnz("alu_loop")
    a.mftb(26)

    # Save ALU results at MEM1 0x8000_0200..0x8000_0208
    a.load32(11, 0x80000200)
    a.stw(20, 0, 11)     # 1600
    a.stw(25, 4, 11)     # 4800
    a.subf(27, 24, 26)
    a.stw(27, 8, 11)     # TB delta

    # --- Benchmark 2: Wind-Waker Paired-Singles + Locked Cache Loop (64 iterations = 320 insns) ---
    # f3 += (0.5, 0.25) x 64 -> (33.5 = 0x42060000, 18.0 = 0x41900000)
    a.li(23, 64)
    a.mtctr(23)
    a.mftb(24)
    a.label("ps_loop")
    a.psq_l(4, 8, 10, 0, 0)
    a.ps_add(3, 3, 4)
    a.psq_st(3, 16, 10, 0, 0)
    a.addi(20, 20, 1)
    a.bdnz("ps_loop")
    a.mftb(26)

    a.lwz(5, 16, 10)
    a.lwz(6, 20, 10)
    a.stw(5, 16, 11)
    a.stw(6, 20, 11)
    a.subf(27, 24, 26)
    a.stw(27, 24, 11)
    a.stw(20, 28, 11)    # 1664

    a.load32(3, 0xCAFEBABE)
    a.halt()

    blob = a.finalize()
    with open(out_path, "wb") as f:
        f.write(blob)
    print(f"Generated {out_path}: Phase 2 IPC benchmark ({len(blob)} bytes)")

if __name__ == "__main__":
    build_phase2_bench(sys.argv[1])
