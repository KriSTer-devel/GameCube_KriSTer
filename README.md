# GameCube_KriSTer — 100% FPGA (PL-Only) Nintendo GameCube (`DOL-001`) for AMD Kria KV260

A clean-room, **100% FPGA (Programmable Logic)** Nintendo GameCube (`DOL-001`) console core engineered specifically for the **AMD Kria KV260** (`xck26-sfvc784-2LV-c`) as part of the **KriSTer FPGA** ecosystem.

## Design Tenet: Zero HPS/ARM Emulation
Unlike hybrid FPGA designs (such as `nullgc` on DE10-Nano, which emulates the Gekko PowerPC CPU, GX vertex transform/lighting, audio DSP, and Flipper I/O in software on the Cortex-A9), **GameCube_KriSTer** executes **every GameCube silicon block in PL RTL**:
- **IBM Gekko (PowerPC 750CXe)** 32-bit RISC CPU + IEEE-754 FPU & Paired-Singles + Write-Gather Pipe + MMU/BATs
- **ArtX/ATI Flipper GX** immediate-mode 3D graphics pipeline (CP, XF, SU, RAS, TEV, PE) with **the entire 2 MB 1T-SRAM Embedded Frame Buffer (`640x528 x 48-bit`) residing 100% on-chip in 56 of KV260's 64 UltraRAM (`URAM288`) blocks**
- **Flipper VI** (Video Interface: native YUY2 4:2:2 XFB scanout -> BT.601 RGB888 -> DisplayPort Live Video)
- **Flipper PI, MI, EXI, SI, DI** system fabric and I/O controllers
- **Macronix 16-bit Audio DSP + AI + ARAM**

The ZynqMP PS/ARM Linux host acts strictly as a dumb I/O peripheral bridge (bitstream loading, SD/NVMe `.iso`/`.gcm` block DMA for DI, USB gamepad HID forwarding to SI, and DisplayPort live-video enablement).

## Documentation & Verification
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — First-principles architecture, `nullgc` hybrid vs `GameCube_KriSTer` 100% PL comparison, full `xck26-sfvc784-2LV-c` resource & bandwidth budget, and Shift-Left Verification Gates (Gates 0–5).
- `rtl/` — Synthesizable SystemVerilog (`common/`, `gekko/`, `flipper/`, `top/`).
- `sim/` — Shift-left Verilator testbench (`tb_gamecube.cpp`), pure-Python Big-Endian PowerPC assembler (`ppc_asm.py`), ISA verification suite, and real GameCube GX 3D + EFB->XFB + VI scanout framebuffer verification (`run_sim.sh`).
- `vivado/` — Out-of-Context Vivado 2024.1 synthesis script targeting `xck26-sfvc784-2LV-c`.
