# GameCube_KriSTer — First-Principles 100% FPGA (PL-Only) Architecture for AMD Kria KV260

## 1. Mission & Non-Negotiable Principle
**GameCube_KriSTer** is a clean-room, **100% FPGA (Programmable Logic)** Nintendo GameCube (`DOL-001`) console core engineered for the **AMD Kria KV260** (`xck26-sfvc784-2LV-c`).

Every active GameCube silicon subsystem executes natively in PL RTL:
1. **IBM Gekko (PowerPC 750CXe)** 32-bit RISC CPU + 64-bit IEEE-754 FPU & Paired-Singles + Write-Gather Pipe + MMU/BATs + L1/L2/Locked Caches
2. **ArtX / ATI Flipper GX** Immediate-Mode 3D Graphics Pipeline (`CP -> XF -> SU -> RAS -> TEX -> TEV -> PE -> EFB -> Copy`) with the **entire 2 MB 1T-SRAM Embedded Frame Buffer (`640x528 x 48-bit`) residing 100% on-chip in KV260 UltraRAM (`URAM288`)**
3. **Flipper VI** (Video Interface: YUY2 4:2:2 XFB DMA scanout -> BT.601 RGB888 -> DisplayPort Live Video)
4. **Macronix 16-bit Audio DSP + ARAM + AI**
5. **Flipper System & I/O Fabric** (`MI`, `PI`, `EXI`, `SI`, `DI`)

**Strict PS/ARM Boundary (Zero Emulation):**
The ZynqMP Cortex-A53 Linux host performs **ZERO** PowerPC execution, **ZERO** GX vertex/pixel rendering, **ZERO** DSP/audio execution, and **ZERO** Flipper state emulation. It acts strictly as an external platform I/O daemon over AXI4-Lite control registers + shared DDR4 DMA rings:
- Bitstream programming and cold reset release
- Block storage service for `DI` (DVD-ROM `.iso`/`.gcm` sector DMA into DDR4) and `EXI` (Memory Card `.raw` persistence)
- USB HID gamepad packet forwarding into `SI` hardware controller registers
- DisplayPort live-video mixer enablement (`dp_live_video_in_*`)

---

## 2. Architectural Contrast: `nullgc` (Hybrid HPS/FPGA on DE10-Nano) vs. `GameCube_KriSTer` (100% PL on KV260)

Inspecting [`skmp/nullgc`](https://github.com/skmp/nullgc) (`docs/de10/DE10.md`, `docs/fpga/AREA.md`, `docs/fpga/BOARD.md`, `fpga/synth/budget.txt`) highlights how hardware constraints of the Terasic DE10-Nano (`5CSEBA6U23I7`: `41,910 ALMs`, `553 M10Ks = 691 KB`, `112 DSPs`) forced a hybrid HPS+FPGA design, and how the AMD Kria KV260 (`xck26-sfvc784-2LV-c`: `117,120 LUT6`, `234,240 FF`, `144 RAMB36E2 = 648 KB`, `64 URAM288 = 2.25 MiB`, `1,248 DSP48E2`) unlocks a true **100% PL silicon recreation**:

| Subsystem | `nullgc` on DE10-Nano (Hybrid HPS + `clipper-rtl-lite`) | `GameCube_KriSTer` on AMD Kria KV260 (100% PL RTL) |
|---|---|---|
| **Gekko PPC750CXe CPU** | **HPS Software Emulation** (Cortex-A9 ARM32 dynarec JIT / interpreter in C++). Zero CPU logic in FPGA. | **100% PL RTL** (`rtl/gekko/gekko_cpu.sv` + `gekko_fpu_ps.sv` + `gekko_wgp.sv`). Native PPC32 integer + DSP48E2 FPU/Paired-Singles + 32 KB I$/32 KB D$/16 KB LC + 256 KB URAM L2. |
| **GX Command Processor & Vertex Transform (`CP`/`XF`)** | **HPS Software Emulation** (`crl_enc` on Cortex-A9 parses GX FIFO, transforms/lights vertices, bins primitives into tiles, deduplicates state, emits custom `GV_CMD`/`SEGMENT` arenas into DDR3). | **100% PL RTL** (`flipper_gx_cp.sv` + DSP48E2 XF T&L engine). Parses authentic GameCube GX FIFO byte streams directly from the Gekko Write-Gather Pipe (`0xCC00_8000`) / MEM1 CP ring. |
| **GX Rendering Architecture & 2 MB EFB** | **PowerVR-Style Tile-Based Deferred Renderer** (`isp_raster` + `isp_hsr` + `tsp_att` + `pe` tile buffers) forced because Cyclone V only has 691 KB M10K BRAM and cannot store the 2 MB EFB on-chip. Consumes `38,617 / 41,910 ALMs (92%)` & `446 / 553 M10K (81%)` for rasterizer/pixel backend alone. | **Authentic Immediate-Mode Flipper Architecture with 100% On-Chip 2 MB EFB**. **56 of 64 `URAM288`** (`56 x 36 KB = 2,016 KB`) store the full `640x528 x 48-bit` (`RGB8/RGBA6 + Z24`) EFB natively on-chip with zero DDR4 tile-spill, zero software tile binning, and single-cycle 3-row access for Flipper's vertical copy filter! |
| **GX TEV / Texture / Fog / Copy** | FPGA (`clipper-rtl-lite` wave 1/2: 32 KB L1 tex cache, 2-4 lane TEV, PE, copy; only `30-38 / 112 DSPs`, heavy ALM pressure). | FPGA PL heavily accelerated by **KV260's 1,248 DSP48E2** (~266 DSPs for XF/RAS/TEX/TEV/Copy, slashing LUT usage by >40% and hitting 162 MHz cleanly). |
| **Macronix 16-bit Audio DSP + ARAM + AI** | **HPS Software Emulation** in C++ (with experimental FPGA DSP fit `crl_dsp_fit` taking 51 M10K separately, unable to co-exist with CPU). | **100% PL RTL** Macronix 16-bit DSP core (10 DSP48E2 + 12 BRAM36 for IROM/IRAM/DROM/DRAM) + 16 MB ARAM mapped to KV260 DDR4 HP1 + hardware AI 48 kHz DP audio packetizer. |
| **Flipper System I/O (`PI`/`MI`/`EXI`/`SI`/`DI`)** | **HPS Software Emulation** in C++ (`src/gc/{pi,mi,exi,si,di}`). Guest RAM mirrored/flushed between ARM caches and DDR3 via `mem_wc.ko`. | **100% PL RTL** (`rtl/flipper/`). Zero CPU-to-GPU cache-mirroring coherence tax; Gekko, GX, VI, DSP, EXI, and DI share coherent hardware arbitrated MEM1/ARAM over ZynqMP AXI4 HP0/HP1. |
| **Video Output (`VI`)** | Dedicated FPGA VI scanout (`crl_board`) converting YUY2 XFB to ADV7513 HDMI (bypassing MiSTer `ascal` which lacks YUV 4:2:2). | **Dedicated PL `flipper_vi.sv`** scanning YUY2 XFB directly from MEM1 -> BT.601 RGB888 -> lightweight **6-BRAM36 480p->1080p linebuffer** driving ZynqMP DisplayPort Live Video (**0 URAMs** vs. 29 URAMs for `ascal`!). |

---

## 3. Target Silicon & Bottom-Up KV260 Resource Budget (`xck26-sfvc784-2LV-c`)

### 3.1 Available KV260 PL Resources
| Resource | `xck26-sfvc784-2LV-c` Capacity | Notes |
|---|---:|---|
| **CLB LUTs (LUT6)** | `117,120` | Plus `57,600` LUTRAM / SRL distributed RAM |
| **CLB Flip-Flops** | `234,240` | 2:1 FF:LUT ratio enables deep 162–200 MHz pipelining |
| **RAMB36E2 (BRAM)** | `144` (`5.184 Mb` / `648 KB`) | True dual-port 36 Kb blocks (or 288 × RAMB18E2) |
| **URAM288 (UltraRAM)** | `64` (`18.432 Mb` / `2,304 KB` / `2.25 MiB`) | `4096 x 72-bit` per block with **9-bit byte write enables** |
| **DSP48E2** | `1,248` | `27x18` signed multiply + 48-bit pre-add/accumulator |
| **PS-PL AXI4 HP Ports** | `4 x 128-bit` (`HP0`–`HP3`) | Direct high-bandwidth access to 4 GB KV260 DDR4 |

### 3.2 Breakthrough On-Chip 2 MB EFB Architecture (`56 / 64 URAM288`)
Real Nintendo GameCube Flipper silicon integrates **2 MB of embedded 1T-SRAM** holding up to `640 x 528` pixels in 48-bit-per-pixel native color+depth formats (`PE_PF_RGB8_Z24`: 24-bit RGB8 + 24-bit Z24; `PE_PF_RGBA6_Z24`: 24-bit RGBA6 + 24-bit Z24; or `PE_PF_RGB565_Z16`: 32-bit/pixel).

Check the exact bit geometry of `640 x 528 x 48 bits` on KV260 `URAM288`:
- Total active pixels: $640 \times 528 = 337{,}920$ pixels.
- Total EFB bits: $337{,}920 \times 48\text{ bits} = 16{,}220{,}160\text{ bits}$ ($1.9336\text{ MiB}$).
- Capacity of one `URAM288`: $4096 \times 72\text{ bits} = 294{,}912\text{ bits}$.
- Theoretical minimum URAM count: $16{,}220{,}160 / 294{,}912 = \mathbf{55.0000}$ `URAM288` blocks **EXACTLY**!

**3-Row Vertical Strip Packing (`144-bit = 2 x 72-bit URAM288`):**
Because $528 = 176 \times 3$ is evenly divisible by 3, we group every 3 vertically adjacent pixels $(x, 3k)$, $(x, 3k+1)$, $(x, 3k+2)$ into a single **144-bit wide word** (`lo[71:0]` + `hi[71:0]`):
- Address: `addr = row_grp * 640 + x = (row_grp << 9) + (row_grp << 7) + x`, where `row_grp = (y * 1366) >> 12` (exact integer `floor(y/3)` for all $0 \le y \le 2047$!) and `sub = y - 3*row_grp` $\in \{0,1,2\}$.
- Depth: $176 \times 640 = 112{,}640$ words, organized into **4 banks × `28,672` words (`7` URAM288 cascade per bank × `2` lanes wide)** = **`56 URAM288`** (`114,688` words total capacity).
- **Exact Byte-Write Enable Alignment (Zero RMW!):** Each 48-bit pixel = **6 bytes** (`Color[23:0]` = 3 bytes, `Z[23:0]` = 3 bytes). Across the 18 byte lanes of `{hi[71:0], lo[71:0]}`:
  - `sub == 0`: Color = `lo[23:0]` (`BWE_lo[2:0]`), Z = `lo[47:24]` (`BWE_lo[5:3]`)
  - `sub == 1`: Color = `lo[71:48]` (`BWE_lo[8:6]`), Z = `hi[23:0]` (`BWE_hi[2:0]`)
  - `sub == 2`: Color = `hi[47:24]` (`BWE_hi[5:3]`), Z = `hi[71:48]` (`BWE_hi[8:6]`)
- **Massive Side Benefits:**
  1. Independent single-cycle Color-only, Z-only, or Color+Z updates per pixel using native `URAM288` `BWE[8:0]`.
  2. **Single-cycle 3-row fetch** for Flipper's hardware 3-row vertical EFB-to-XFB deflicker copy filter!
  3. **7-deep URAM cascade** easily closes timing above `200 MHz` on `-2LV` UltraScale+.
  4. **Zero `ascal` URAM tax:** Replacing MiSTer's 29-URAM `ascal` scaler with a 6-BRAM36 480p->1080p linebuffer frees **ALL 64 `URAM288`** for GameCube (**56 URAM288** for EFB + **8 URAM288 = 288 KB** for Gekko's full 256 KB L2 Cache!).

### 3.3 Full Console Resource Budget (`xck26-sfvc784-2LV-c`)

| Subsystem / Module | LUT6 | FF | RAMB36E2 | URAM288 | DSP48E2 | Architecture Notes |
|---|---:|---:|---:|---:|---:|---|
| **Gekko PPC750CXe Integer + MMU + WGP** | 12,500 | 11,500 | 2 | 0 | 4 | 5-stage pipelined PPC32, 32x32 GPR, CR/XER/LR/CTR, IBAT/DBAT, 128B WGP |
| **Gekko IEEE-754 FPU + Paired-Singles** | 6,000 | 7,000 | 0 | 0 | 44 | Dual-lane FP32 FMA (`ps_madd`/`ps_mul`) + FP64 53x53 mul + 32x64b FPR + GQR0-7 |
| **Gekko Caches (32K I$ + 32K D$ + 16K LC + 256K L2)** | 3,000 | 3,500 | 28 | 8 | 0 | L1 I$/D$/LC in BRAM36 (24) + L2 tags (4); 256 KB L2 data in 8 × URAM288 |
| **GX CP (Command Processor + VCD/VAT/DL)** | 3,800 | 4,500 | 8 | 0 | 0 | Direct GX FIFO ring & WGP stream parser, vertex array fetch & dequant |
| **GX XF (Transform, 8-Light Engine & Clip)** | 10,500 | 13,000 | 6 | 0 | 112 | 4x4 pos/tex & 3x3 normal matrix pipes, 8 HW lights, frustum clip/project |
| **GX SU + RAS (Setup & Quad Rasterizer)** | 7,500 | 9,500 | 4 | 0 | 56 | 2x2 quad edge equations, perspective-correct Z/W/Color/UV interpolation |
| **GX TEX (Addr + 32 KB L1 + TLUT + Filter)** | 12,000 | 13,500 | 36 | 0 | 32 | 32 KB 2-way L1 (16 BRAM) + 64 KB TMEM/TLUT (16 BRAM) + S3TC/CMPR/RGB5A3 bilinear |
| **GX TEV (16-Stage Combiner + Bump + Fog)** | 8,000 | 9,500 | 4 | 0 | 48 | 2-lane DSP48 4-input `d + ((1-c)*a + c*b)` color/alpha + indirect + alpha test |
| **GX PE + 2 MB On-Chip EFB + Copy Engine** | 6,500 | 7,800 | 8 | 56 | 18 | **56 URAM288** (`640x528 x 48b` RGB8/RGBA6+Z24), early/late Z, blend, RGB->YUY2 copy |
| **Macronix 16-bit Audio DSP + ARAM DMA** | 4,000 | 3,600 | 12 | 0 | 10 | Native 16-bit DSP (40b MAC), 8K IROM + 4K IRAM + 4K DROM + 4K DRAM + ADPCM |
| **Flipper AI (Audio Interface + DP Audio)** | 1,200 | 1,200 | 2 | 0 | 4 | 32/48 kHz stereo DMA + linear resampler -> IEC 60958 48 kHz DP audio |
| **Flipper MI + AXI4 HP0/HP1/HP2 Arbiters** | 3,800 | 4,600 | 8 | 0 | 0 | Multi-master MEM1 (24 MB) + ARAM (16 MB) DDR4 arbiter & burst FIFOs |
| **Flipper VI + DP Live Video Linebuffer** | 2,400 | 2,800 | 6 | 0 | 6 | YUY2->BT.601 RGB888 scanout + 480p->1080p60 linebuffer (**0 URAM!**) |
| **Flipper PI + EXI + SI + DI + PS Ctrl Bridge** | 3,000 | 3,000 | 6 | 0 | 0 | 14-line IRQ controller, 3ch EXI/IPL/SRAM/RTC, 4ch SI pads, DI DVD DMA |
| **TOTAL (Full Production DOL-001 Core)** | **84,200** | **95,000** | **130** | **64** | **334** | **Clean P&R Closure Headroom** |
| **KV260 (`xck26-sfvc784-2LV-c`) Capacity** | **117,120** | **234,240** | **144** | **64** | **1,248** | — |
| **Utilization (%)** | **71.9%** | **40.6%** | **90.3%** | **100.0%** | **26.8%** | **Optimal utilization of URAM, BRAM, DSP, and LUTs** |

*(Note: Optional alternate URAM split if an extra 128 KB GX TMEM L2 is preferred over a 256 KB Gekko L2: `56 URAM` EFB + `4 URAM` 128 KB Gekko L2 + `4 URAM` 128 KB GX TMEM L2 = `64 URAM288`.)*

---

## 4. GameCube Memory Map, KV260 DDR4 Layout & Bandwidth Budget

### 4.1 DOL-001 CPU Virtual / Physical Address Map
| Virtual Range | Physical Range | Region | PL Target |
|---|---|---|---|
| `0x8000_0000`–`0x817F_FFFF` | `0x0000_0000`–`0x017F_FFFF` | **24 MB MEM1** (Cached) | Gekko L1/L2 -> Flipper MI -> KV260 DDR4 `HP0` (`0x4000_0000`–`0x417F_FFFF`) |
| `0xC000_0000`–`0xC17F_FFFF` | `0x0000_0000`–`0x017F_FFFF` | **24 MB MEM1** (Uncached) | Flipper MI -> KV260 DDR4 `HP0` (`0x4000_0000`–`0x417F_FFFF`) |
| `0xC800_0000`–`0xC83F_FFFF` | `0x0800_0000`–`0x083F_FFFF` | **2 MB EFB CPU Poke/Peek** | Direct path into `flipper_gx_efb` URAM288 array |
| `0xCC00_0000`–`0xCC00_0FFF` | `0x0C00_0000`–`0x0C00_0FFF` | **CP** (Command Processor) | `flipper_gx_cp.sv` (16-bit regs) |
| `0xCC00_1000`–`0xCC00_1FFF` | `0x0C00_1000`–`0x0C00_1FFF` | **PE** (Pixel Engine) | `flipper_gx_cp.sv` / `flipper_gx_efb.sv` (16-bit regs) |
| `0xCC00_2000`–`0xCC00_2FFF` | `0x0C00_2000`–`0x0C00_2FFF` | **VI** (Video Interface) | `flipper_vi.sv` (16-bit regs) |
| `0xCC00_3000`–`0xCC00_3FFF` | `0x0C00_3000`–`0x0C00_3FFF` | **PI** (Processor Interface) | `flipper_pi.sv` (32-bit regs) |
| `0xCC00_4000`–`0xCC00_4FFF` | `0x0C00_4000`–`0x0C00_4FFF` | **MI** (Memory Interface) | `flipper_mi.sv` (16-bit regs) |
| `0xCC00_5000`–`0xCC00_5FFF` | `0x0C00_5000`–`0x0C00_5FFF` | **DSP** (Audio DSP & ARAM DMA) | `flipper_dsp.sv` (16-bit regs) |
| `0xCC00_6000`–`0xCC00_63FF` | `0x0C00_6000`–`0x0C00_63FF` | **DI** (DVD Interface) | `flipper_di.sv` (32-bit regs) |
| `0xCC00_6400`–`0xCC00_67FF` | `0x0C00_6400`–`0x0C00_67FF` | **SI** (Serial / Controllers) | `flipper_si.sv` (32-bit regs) |
| `0xCC00_6800`–`0xCC00_6BFF` | `0x0C00_6800`–`0x0C00_6BFF` | **EXI** (IPL/SRAM/RTC/Memcard) | `flipper_exi.sv` (32-bit regs) |
| `0xCC00_6C00`–`0xCC00_6FFF` | `0x0C00_6C00`–`0x0C00_6FFF` | **AI** (Audio Interface) | `flipper_ai.sv` (32-bit regs) |
| `0xCC00_8000`–`0xCC00_801F` | `0x0C00_8000`–`0x0C00_801F` | **WGP** (Write-Gather Pipe) | `gekko_wgp.sv` -> 32-byte burst FIFO -> `flipper_gx_cp` |
| `0xE000_0000`–`0xE000_3FFF` | Internal | **16 KB Locked D-Cache** | Gekko 16 KB BRAM scratchpad (`HID2[LCE]`) |
| `0xFFF0_0000`–`0xFFF0_0FFF` | Reset Vector | **IPL Boot Stub / BS1** | Boot ROM / EXI Ch0 Dev1 IPL fetch |

### 4.2 KV260 DDR4 Allocation & Compatibility with KriSTer Reserved Memory
GameCube's entire external RAM footprint is `24 MB MEM1 + 16 MB ARAM = 40 MB`, which fits cleanly **inside the existing 64 MB KV260 reserved-memory region (`0x4000_0000`–`0x43FF_FFFF`)** used by KriSTer KV260 bitstreams:
- **HP0 (`0x4000_0000`–`0x41FF_FFFF`, 32 MB, 64-bit/128-bit AXI4):**
  - `0x4000_0000`–`0x417F_FFFF`: **24 MB MEM1** (CPU, GX CP/Vertex/Textures, XFB, DI/EXI DMA)
  - `0x4180_0000`–`0x419F_FFFF`: **2 MB IPL ROM** shadow (loaded by PS host if user provides legal IPL dump; clean open-source boot stub otherwise)
  - `0x41A0_0000`–`0x41FF_FFFF`: **6 MB** DVD sector staging / Memcard DMA buffer
- **HP1 (`0x4200_0000`–`0x43FF_FFFF`, 32 MB, 64-bit/128-bit AXI4):**
  - `0x4200_0000`–`0x42FF_FFFF`: **16 MB ARAM** (Audio RAM dedicated to Macronix DSP & ARAM DMA)
  - `0x4300_0000`–`0x43FF_FFFF`: **16 MB** reserved expansion (optional Memcard A/B 16 MB shadow + debug trace ring)

### 4.3 DDR4 Memory Bandwidth Budget
Because the **2 MB EFB is 100% on-chip in URAM288** (eliminating `>10 GB/s` of internal read-modify-write pixel/Z traffic from DDR4!), external DDR4 traffic drops dramatically:

| Stream | Access Pattern | Sustained BW | Peak BW | AXI4 Port |
|---|---|---:|---:|---|
| Gekko L2 Cache Misses + Uncached | 32-byte burst reads/writes | `350 MB/s` | `800 MB/s` | HP0 |
| GX CP Ring + Vertex Arrays | Sequential 32B/64B bursts | `120 MB/s` | `300 MB/s` | HP0 |
| GX Texture Cache L1 Misses | 32-byte 4x4/8x4 tile lines | `400 MB/s` | `1,200 MB/s` | HP0 (or HP2) |
| GX EFB -> XFB Copy (640x480 YUY2 @ 60 Hz) | Sequential 64B burst writes | `36.9 MB/s` | `120 MB/s` | HP0 |
| VI XFB Scanout (640x480 YUY2 @ 60 Hz) | Sequential 64B burst reads | `36.9 MB/s` | `54 MB/s` | HP0 |
| ARAM / Macronix DSP + AI Audio DMA | Sequential bursts | `18 MB/s` | `81 MB/s` | HP1 |
| DI DVD-ROM + EXI DMA | 2 KB / 32 KB bursts | `3 MB/s` | `12 MB/s` | HP0 |
| **Total External DDR4 Bandwidth** | — | **`~0.96 GB/s`** | **`~2.57 GB/s`** | **HP0+HP1: >3.8 GB/s sustained (`64b @ 250 MHz` or `128b @ 150 MHz`)** |

---

## 5. Clock Domain Architecture
Real DOL-001 ratios (`486 MHz` Gekko : `162 MHz` Flipper : `81 MHz` DSP : `54/27 MHz` VI) map cleanly onto KV260 ZynqMP MMCMs:
- `clk_flipper` (`162.0 MHz`, Phase 1 OOC target `108–162 MHz`): Flipper GX, MI, PI, EXI, SI, DI, and Phase 1 Gekko CPU core (single synchronous domain minimizes CDC latency; Phase 3+ can push Gekko to `216–243 MHz` with IPC-optimized superscalar/dual-issue integer+FPU to match real Gekko throughput).
- `clk_dsp` (`81.0 MHz`, derived `/2` enable from `clk_flipper`): Macronix Audio DSP.
- `clk_vi` (`27.0 MHz` / `54.0 MHz`): Flipper VI pixel timing and YUY2->RGB888 scanout.
- `clk_dp` (`148.5 MHz`): ZynqMP DisplayPort Live Video `1920x1080p60` (line-doubled/centered 640x480 -> 1440x960 via 6-BRAM36 linebuffer) or native `25.175/27 MHz` 480p60.
- `clk_aud` (`24.576 MHz`): 48 kHz IEC 60958 DisplayPort Live Audio.

---

## 6. Shift-Left Verification Gates

Every phase must pass automated simulation **before** invoking Vivado or deploying to KV260 hardware:

| Gate | Scope | Tooling | Pass Criteria |
|---|---|---|---|
| **Gate 0** | **Gekko PPC750CXe ISA & FPU/PS Unit Verification** | Verilator 5.053 (`tb_gamecube.cpp`) + `ppc_asm.py` | 100% pass on comprehensive big-endian PowerPC 32-bit ISA suite (ALU, carry/overflow, `rlwinm`/`rlwimi`/`rlwnm`, mul/div, branches/CR/LR/CTR, lbz/lhz/lha/lwz/stb/sth/stw + update/indexed/byte-reversed + `lmw`/`stmw`, SPRs `TB`/`DEC`/`HID0`/`HID2`/`WPAR`/`BATs`, `sc`/`rfi` exceptions, Write-Gather Pipe, and IEEE-754 FPU/Paired-Singles ops). |
| **Gate 1** | **Full-System Boot + Flipper VI YUY2->RGB888 Scanout** | Verilator 5.053 | Real PowerPC program boots in MEM1 on 100% PL Gekko, initializes `PI`/`MI`/`EXI`/`SI`/`DI`/`VI` (`TFBL`, `DCR`, `VTR`, `HSW`), draws test patterns + reads controller/EXI/PI revision, and `flipper_vi.sv` scans out a full `640x480` YUY2 XFB into a visually verified `640x480` RGB888 PNG frame with exact timing & HSYNC/VSYNC/DE counts. |
| **Gate 2** | **100% PL GX CP -> EFB (URAM) -> Rasterizer -> XFB Copy** | Verilator 5.053 | Gekko streams authentic GX FIFO commands (`0x61` Load BP clear/zmode/copy, `0x08` Load CP VCD/VAT, `0x10` Load XF viewport, `0x90` Draw Triangles) through the Write-Gather Pipe (`0xCC00_8000`); `flipper_gx_cp` + `flipper_gx_efb` clear EFB, rasterize overlapping Z-buffered Gouraud-shaded 3D triangles into EFB, execute `BP_COPY` (`0x52`) RGB888->YUY2 DMA into MEM1 XFB, raise `PE_FINISH` IRQ, and VI scans out the rendered 3D frame to PNG! |
| **Gate 3** | **Full XF/TEX/TEV + Macronix Audio DSP + libogc Homebrew `.dol`** | Verilator 5.053 | Full 16-stage TEV, S3TC/CMPR/RGB5A3 textures, 4x4 XF T&L, Macronix DSP audio playback, and unmodified `devkitPPC`/`libogc` homebrew `.dol` binaries rendering golden frames. |
| **Gate 4** | **Vivado `xck26-sfvc784-2LV-c` Synthesis & Timing Closure** | Vivado 2024.1 (`synth_gamecube_ooc.tcl`, `--jobs 4`) | Zero synthesis errors, verified URAM288 EFB inference (`56` URAM288 in full-res mode), verified DSP48E2 mapping, LUT/FF/BRAM within budget, positive slack on target clocks. |
| **Gate 5** | **KV260 Live HDMI/DP Bringup** | Kria KV260 Hardware | Live 480p/1080p DisplayPort video + 48 kHz DP audio + USB GameCube controller via SI + SD/NVMe `.dol`/`.iso` boot via DI. |
