# GameCube_KriSTer — 100% FPGA (PL-Only) Nintendo GameCube (`DOL-001`) for AMD Kria KV260

A clean-room, **100% FPGA (Programmable Logic)** Nintendo GameCube (`DOL-001`) console core engineered from first principles for the **AMD Kria KV260** (`xck26-sfvc784-2LV-c`) under the **KriSTer FPGA** ecosystem.

## Design Tenet: Zero HPS / ARM Emulation
Unlike hybrid designs that emulate the PowerPC CPU, GX vertex transform/lighting, or audio DSP in ARM software, **GameCube_KriSTer** executes **every GameCube silicon block in synthesizable PL SystemVerilog**:

- **IBM Gekko (PowerPC 750CXe)** (`rtl/gekko/`): 32-bit big-endian PowerPC core with full IEEE-754 FP64/FP32 & Paired-Singles FPU (`GQR0-7` quantization), MMU/IBAT/DBAT, **4 KB PIPT 1-cycle L1 Instruction Cache** + **4 KB write-through 1-cycle L1 Data Cache** + **256 KB 8-URAM L2 Cache** + **1-entry Posted Write Buffer** + DMA snoop coherency (`~27–30 MIPS` @ `81.000 MHz`), 128-byte LUTRAM Write-Gather Pipe (`WPAR`), and exact `40.500 MHz` (`TB_CLK_DIV=2`) Timebase.
- **ArtX/ATI Flipper GX** (`rtl/flipper/flipper_gx_*.sv`): Immediate-mode 3D graphics pipeline — CP (VCD/VAT/Display Lists/indexed attributes), XF (FP32 matrix transform, diffuse/point/specular lighting), SU/RAS (Top-Left Fill Rule, backface culling, perspective-correct interpolation), TEX (`CMPR`/DXT1, `RGB5A3`, `RGB565`, `RGBA8`, `I4/I8/IA4/IA8`, `CI4/CI8` TLUT), 16-stage TEV, Z-Texture (`BP 0xF4/0xF5`), Early-Z/Late-Z (`BP 0x43[6]`), PE alpha/logic blending, **2 MB native `640×528` RGB24+Z24 EFB residing 100% on-chip in 56 UltraRAM (`URAM288`) tiles**, `BP 0x4E` EFB->XFB Y-Scale + 3-tap chroma filter, and hardware `EFB -> Texture Copy` (`29/29` formats).
- **Flipper Macronix GC-DSP + ARAM + AI** (`rtl/flipper/flipper_dsp_core.sv`, `flipper_dsp.sv`, `flipper_ai.sv`): Full 16-bit GC-DSP ISA (118+ main ops, 15+ parallel EXT ops, circular `WR` addressing, hardware 4-bit GC-ADPCM decoder at `0xFFDD`, `DIRQ` `0xFFFB`, `COEF/DROM` `0x1000..0x17FF`, CPU<->DSP mailboxes), 16 MB ARAM DMA (`AR_SIZE=0x0043`), and 48/32 kHz stereo PCM AI Audio DMA.
- **Flipper VI, MI, PI, SI, DI, EXI** (`rtl/flipper/`): Native YUY2 4:2:2 XFB scanout with **480i Weave Deinterlacing**, **240p Line-Doubling**, and **480p Progressive**; 64-bit AXI4 MEM1/ARAM memory controller strictly hardware-clamped inside reserved PL DDR4 (`0x4000_0000..0x43FF_FFFF`); PI interrupt controller; SI controller (`0x0900_0300` GC pad); DI DVD interface (`0x12` Inquiry, `0xA8` Read/ReadID); EXI DMA with valid-checksum NTSC Progressive SRAM, RTC, UART, and 8 KB Western Font BRAM.
- **KV260 DisplayPort Live Video & Audio Wrapper** (`rtl/top/kv260_gc_dp_scaler.sv`, `kv260_gamecube_bd_top.sv`): Dual-MMCM clocking (`81.000 MHz` exact GC core = `3 × 27.000 MHz` VI pixel clock & real GC-DSP clock; `148.500 MHz` exact CEA-861 1080p60 DP clock; `24.545 MHz` DP audio clock), **zero-URAM / zero-DSP full-frame `640×480` 8-bit `YCbCr 4:2:0` dual-clock BRAM framebuffer** with exact 4:3 pillarbox (`1440×1080` active inside `1920×1080p60`), and TREADY-paced IEC 60958 / AES3 DisplayPort Live Audio.

The ZynqMP ARM Linux host (`host/ag_gc_host.c`) performs **zero emulation** — it strictly verifies `/proc/iomem` DDR4 safety, sets PS `PL1`/`AFIFM2` 64-bit widths, preloads optional open-source BRAM blobs (`dsp_rom`/`dsp_coef`/font), stages `.dol`/`.iso` into MEM1, switches DisplayPort `AV_BUF`/`V_BLEND` to PL Live Video/Audio (restoring `fb0` cleanly on exit), services dumb `.iso` sector DMA reads for `flipper_di_dma`, and forwards `/dev/input/js0` gamepad state to `flipper_si`.

---

## AMD Kria KV260 Post-Route Implementation (`xck26-sfvc784-2LV-c`, Vivado 2024.1)

**Pass #5 Final Golden Bitstream:** `7.5 MB` (`bootgen -arch zynqmp -process_bitstream bin`), **`0` Errors**, **`0` DRC Errors**, **`All user specified timing constraints are met` (`0 / 153,012` failing endpoints)**.

| Resource | Used | Available | Utilization | Notes |
| --- | ---: | ---: | ---: | --- |
| **CLB LUTs** | `115,148` | `117,120` | `98.32%` | Full Gekko + L1 I$/D$ + Flipper GX + GC-DSP + I/O + DP Scaler |
| **CLB Registers** | `54,960` | `234,240` | `23.46%` | Zero latches |
| **Block RAM (`RAMB36E2`)** | `139.0` | `144` | `96.53%` | Full-frame `640×480` YCbCr 4:2:0 DP FB (`114`) + L1 I$/D$ + DSP/EXI/GX/VI (`25`) |
| **UltraRAM (`URAM288`)** | `64` | `64` | `100.00%` | Exact fit: `56` native 2 MB EFB (`640×528` RGB24+Z24) + `8` 256 KB Gekko L2 |
| **DSP48E2** | `94` | `1,248` | `7.53%` | FPU/PS, GX XF/RAS/TEV, GC-DSP MAC/ADPCM (`0` in EFB YCbCr & DP scaler) |

| Clock Domain | Frequency | WNS (ns) | WHS (ns) | Failing / Total Endpoints |
| --- | ---: | ---: | ---: | ---: |
| `gc_mmcm` (Gekko + Flipper + DSP) | `81.000 MHz` | **`+0.650`** | **`+0.010`** | `0 / 118,012` |
| `dp_mmcm` (1080p60 DP Scaler) | `148.500 MHz` | **`+0.666`** | **`+0.058`** | `0 / 2,116` |
| `aud_mmcm` (IEC 60958 DP Audio) | `24.545 MHz` | **`+35.829`** | **`+0.090`** | `0 / 186` |
| `clk_pl_0` (ZynqMP PS AXI) | `100.000 MHz` | **`+5.480`** | **`+0.018`** | `0 / 3,129` |
| **Overall Design** | — | **`+0.650`** | **`+0.010`** | **`0 / 153,012`** |

---

## Shift-Left Verification Results (Verilator 5.053 — `0` Warnings, `0` Errors)

- **Self-Checking Architecture Gates:**
  - **Gate 0 (Gekko ISA + FPU/PS + LC-DMA + L2/L1 + Flipper MMIO):** `72/72 PASS`
  - **Gate 1+2 (GX 3D + EFB->XFB + VI 640×480p Scanout):** `PASS` (`307,200` active px)
  - **Gate 2B (CMPR/RGB5A3 Textured Lighting + Alpha Blending):** `PASS`
- **Subsystem Unit Testbenches (`fails = 0`):**
  - **Wind-Waker-Certified GC-DSP (`sim_dsp_ww` + `sim_dsp_multiframe`):** Boots real open-source `dsp_rom.bin` -> `0x8071_FEED` -> DMAs & executes Wind Waker's 7,456 B retail `JAudio` Zelda DSP microcode across 3 consecutive 7-subframe frames (`0xDCD1_0000` -> `0xF355_1111` -> `0xF355_FF01..07` -> `0xDCD1_0005` yield -> `0xCDD1_0003` `ILRR` resume, exact `2,240 B`/frame DMA bounds, 18/18 bit-exact 4-bit GC-ADPCM decode).
  - **Flipper SI (`sim_si`), Full-Frame 1080p60 DP Scaler (`sim_dp_scaler` @ `VI_PIX_DIV=3`), & Full KV260 Wrapper (`sim_bd_top`):** All `fails = 0`.
- **Real GameCube Silicon `hwtest-bins` Suites (100% PASS, `0` failures):**
  `smoke_alu (81/81)`, `smoke_branch (24/24)`, `smoke_ldst (27/27)`, `int_cmp (213/213)`, `int_logic (1218/1218)`, `int_div (20/20)`, `br_cond (737/737)`, `br_crops (63/63)`, `ps_quant (55/55)`, `ls_int (79/79)`, `ls_wpar (5/5)`, `ai_counter (5/5 @ 2.70 CPI = 30.0 MIPS)`, `dsp_mail_aram (19/19)`, `gx_tev (23/23)`, `gx_copy_xfb (24/24)`, plus `29/29` EFB->Texture copy formats in `gx_copy_tex`.
- **5 Unmodified Compiled `devkitPPC`/`libogc`/`OpenGX`/`GRRLIB` 3D GameCube Binaries Visually Verified Live in PL RTL:**
  1. `gl2gears.dol` — Lit, Z24-buffered, backface-culled interlocking 3D red/green/blue gears
  2. `cube_tex.dol` — Full `libpng` inflate + `RGBA8` 4×4 tile swizzle rotating numbered 3D cube
  3. `3D_sample1.dol` — GX bitmap font + rotating perspective 3D cube
  4. `3D_Light1.dol` — FreeType anti-aliased TTF rendering
  5. `fbo.dol` — OpenGX render-to-texture FBO via hardware `EFB -> Texture Copy`
- **Retail Commercial Game Milestone — *The Legend of Zelda: The Wind Waker (USA)* (`GZLE01`):**
  - Boots unmodified retail `.iso` through **all 13/13 Dolphin SDK subsystems** (`EXI`, `SI`, `OS`, `DVD`, `AR`, `ARQ`, `VI`, `GX`, `PAD`, `CARD`, `DSP`, `GBA`, `AI`), live Yaz0 `JKRDecomp` decompression, `DynamicLink` `.rel` loading, `AIInit()` clock calibration, and live 100% PL Macronix `JAudio` Zelda DSP microcode execution (`113.37M+` retail PowerPC instructions, `1,776+` DVD `DI-DMA` transfers = `16.28 MB`, zero crashes/exceptions).
  - Visually verified live crimson-red **`Nintendo®`** logo (`dScnLogo`) with smooth hardware PE alpha-blended fade animation (`Frames #288..#436`).

---

## Building & Running on AMD Kria KV260

### 1. Build Full KV260 Bitstream (Vivado 2024.1)
```bash
export GC_BUILD_DIR=/path/to/build_kv260
vivado -mode batch -nojournal -nolog -source vivado/build_gamecube_kv260.tcl
```
Convert the generated `.bit` to `.bit.bin` with `bootgen -arch zynqmp -process_bitstream bin`.

### 2. Build Static AArch64 Host Bridge (`host/ag_gc_host.c`)
```bash
aarch64-linux-gnu-gcc -O2 -Wall -Wextra -static host/ag_gc_host.c -o ag_gc_host
```

### 3. Deploy & Run on KV260 Linux
```bash
fpgautil -b /tmp/mister_gamecube_kv260.bit.bin
./ag_gc_host \
  --dsp-rom /path/to/dsp_rom.bin \
  --dsp-coef /path/to/dsp_coef.bin \
  --font /path/to/font_western.bin \
  --media /path/to/game.iso
```
*Safety:* `ag_gc_host` verifies `/proc/iomem` before touching `0x4000_0000..0x43FF_FFFF`, PL AXI4 master addresses are hardware-clamped to `0x4000_0000..0x43FF_FFFF`, and DisplayPort `AV_BUF`/`V_BLEND` is restored cleanly to `fb0` on exit.

## Documentation
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — First-principles architecture, resource & bandwidth budget, and Shift-Left Verification Gates.
