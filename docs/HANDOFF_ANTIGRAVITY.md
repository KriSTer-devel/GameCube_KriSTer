# GameCube_KriSTer — Handoff to Antigravity (2026-12-29)

Written 2026-12-29 ~00:15 CST (America/Chicago) by MisterFPGA Developer (20K), at Shawn Henderson's request to wind the work down and hand it to Antigravity (`agy` CLI on node-worker1).
Everything below is on **node-worker1** (user `flynnsbit`) unless a path starts with `/workspace` (the shared agent box).

---

## 1. Goal

A **1:1 GameCube core on the AMD Kria KV260** that runs *The Legend of Zelda: The Wind Waker* (USA) at a **stable 30 game fps with accurate, synced audio**, verified **on the device** with HDMI video, screenshots and audio capture, all the way into gameplay (Outset Island free roam).

Shawn decided (2026-12-28 22:00 CST) that **two lines run in parallel**:

1. **All-FPGA**: Gekko CPU + Flipper GPU/DSP entirely in the PL fabric (branches `phase21-*`).
2. **Hybrid**: Gekko as a Dolphin-derived AArch64 JIT on one KV260 Cortex-A53, Flipper (GX/DSP/AI/DI/...) in the PL at its native **162 MHz** (branch `hybrid-ps-gekko` + separate GPL repo `GameCube_KriSTer_JitHost`).

Definitions: **one game frame = two PE_FINISH** (Wind Waker renders at 30 fps into a 60 Hz VI), so game fps = PE_FINISH/s ÷ 2.

---

## 2. Repositories, branches and SHAs

RTL repo (public): https://github.com/KriSTer-devel/GameCube_KriSTer
JIT host repo (public, GPL-2.0-or-later): https://github.com/KriSTer-devel/GameCube_KriSTer_JitHost

All RTL worktrees are git worktrees of `/data/misterplex/kv260-cores/builds-gc/phase13_src` (shared `.git`). The remote fetch spec only tracks `main`, so other remote branches do not appear as `origin/<branch>`; use `git ls-remote origin`.

| Branch | SHA (pushed 2026-12-29) | Worktree on node-worker1 | What it is |
|---|---|---|---|
| `main` | `d41cf3c16ae41585fec393aa6705fda4a2ad3dd2` (+ docs-only handoff commit on top, see §2.1) | — | **Last hardware-tested commit** (Batch 11a, Live Test #12). Keep main here apart from docs. |
| `phase21-wave3` | `0787b0f7b1adb43cb05996c6bd09a49f27ee3f2e` | `/data/misterplex/kv260-cores/builds-gc/phase13_src` | b9k, Live Test #11 |
| `phase21-batch10` | `6ac9b13bac274bac399384454bc58474fef87b29` | `/data/misterplex/kv260-cores/builds-gc/phase21_b10_src` | Batch 10, failed 135 MHz timing |
| `phase21-batch11` | `11af496d8b3b3bef80e6ecbd394ddb7bdc24f876` | `/data/misterplex/kv260-cores/builds-gc/phase21_b11_src` | `d41cf3c` + `6e61118` (b11b URAM/LUTRAM prep) + `11af496` (b11c 4-way 256 KB L2 rework). b11c closed 135 MHz (WNS +0.012 ns) but its L2 rework is the same design that broke in b12c. |
| `phase21-batch12` | `411cd76fe9f1735e96c45e33d9f78d99743a1a94` | `/data/misterplex/kv260-cores/builds-gc/phase21_b12_src` | b11b `6795597`, b12a `818c352` (WAV tap), b12b `a7df6ed` (GX-V2/E2/E3/M1), b12c `3ef599f` (L2 rework), **b12d `411cd76` (L2 coherency fixes, long sims not finished)** |
| `hybrid-ps-gekko` | `5ddfd606e0c137fd47da89128cfe224e01b30eb0` | `/data/misterplex/kv260-cores/builds-gc/hybrid_src` | `777d3f3` Phase B prototype + `5ddfd60` **WIP (unverified)** B3 capture/replay, B3b TEX-L2, AxPROT/AxCACHE params |
| JitHost `main` | `45ea318f2692d3ccd4feffbe480f991d724d1cb6` | `/data/misterplex/kv260-cores/builds-gc/hybrid_jit_host` | Dolphin-derived Gekko interpreter + AArch64 JIT + Verilator co-sim; reaches the Nintendo logo |

### 2.1 Handoff doc location
This file is committed as `docs/HANDOFF_ANTIGRAVITY.md` on `main` (docs-only commit on top of `d41cf3c`). Box copy: `/workspace/bots/misterfpga-developer/HANDOFF_ANTIGRAVITY-2026-12-29.md`.

### 2.2 Bitstreams (node-worker1, not in git)

| Build | Commit | Path | MD5 | 135 MHz timing | Use? |
|---|---|---|---|---|---|
| b9k | `0787b0f` | `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/gamecube_kv260_phase21_wave3_135mhz.bit.bin` | `f099dec0425ee97844856c015834e2d4` | WNS +0.072 / WHS +0.010 ns | Live #11. Known good fallback. |
| b10 | `6ac9b13` | `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/gamecube_kv260_phase21_wave4_b10_6ac9b13_135mhz.bit.bin` | `c292c59d09bbed5abdeb3cbf1b8b5194` | **WNS −0.328 ns**, TNS −235.411, 1,933 failing endpoints | **Do NOT load.** |
| b11 | `d41cf3c` | `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/gamecube_kv260_phase21_wave4_b11_d41cf3c_135mhz.bit.bin` | `2de0677d8d3dbb48594c7e6d63f4c1dd` | WNS +0.013 / WHS +0.010 ns | **Live #12. Best hardware-tested bitstream.** |
| b11c | `11af496` | `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/gamecube_kv260_phase21_wave4_b11c_11af496_135mhz.bit.bin` | `cbe8280d58ccbb30c11f9754eed29e25` | WNS +0.012 / WHS +0.010 ns | Not live-tested; contains the b11c L2 rework (same family as the b12c bug). |
| b12 | `3ef599f` | `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/gamecube_kv260_phase21_wave4_b12_3ef599f_135mhz.bit.bin` | `27c082dfbd3010a337a9b9d82f18f08d` | WNS +0.061 / WHS +0.010 ns | **Do NOT load**: b12c L2 coherency bug (heap corruption in WW sim, §3.3). |
| b12d | `411cd76` | none yet | — | build queued, see §3.4 | — |

Host binary used in Live #11/#12: `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/diag/b9/ag_gc_host`, MD5 `182a591f5ce1dbf4fd09c322ee1b9a2c` (aarch64, built on the KV260). Batch 12 adds the optional `--wav-tap` (source `host/ag_gc_host.c` at `818c352` or later), so a new host must be compiled on the KV260 for Live #13.

---

## 3. Current status and measured numbers

### 3.1 Live Test #12 — Batch 11 `d41cf3c`, 135 MHz (2026-12-28 20:50–21:05 CST)
Report: `/workspace/bots/misterfpga-developer/gc-phase21-wave4-live12-2026-12-28.md`; media `/workspace/bots/misterfpga-developer/phase21-live12-media/`; raw capture `/home/flynnsbit/gc_phase21_b11_live12/`.

- Logo clean, 3D title, Slot A save created (stick Left selects Yes), Outset Island intro/cutscenes reached. **Free-roam gameplay not reached** (run ended in the beach/lookout cutscene; name entry ate many A presses, name became "AAAAAAAA").
- Faults 0 (`SDK_HALT/BAD_PC/EXCEP` = 0, `AXI_ERR` max 0). Audio `xruns=0 pl_fifo_ovf=0 host_ring_ovf=0 drift_ppm=+0`.

| Scene | Live #12 host time | Live #12 game fps | Live #11 (b9k) |
|---|---|---:|---|
| Boot | 0–20 s | 22.6 | ~21 |
| Logo / title | 20–80 s | 6.9–8.3 | ~6–7 |
| After START / save | 80–160 s | 13.3–20.3 | ~6–8 |
| Name entry / early story | 160–340 s | 16.3–18.0 | ~16 |
| Story panels | 340–600 s | 23.5–25.3 | ~16 |
| Heavy Outset | 620–800 s | 4.5–5.4 | ~4–5 |

- Periodic broadband "Nyquist" audio bursts are still in the HDMI capture (logo window ~24–30 s, then every ~40–55 s). Source-side audio was not captured (KV260 has playback-only PCM, no `arecord`, and the b11 host had no WAV dump).

Live #11 (b9k) report: `/workspace/bots/misterfpga-developer/gc-phase21-wave4-live11-2026-12-28.md`.

### 3.2 Timing history (135 MHz, `Performance_Explore`)
| Build | WNS | LUTs | BRAM tiles | URAM | DSP |
|---|---:|---:|---:|---:|---:|
| b9k `0787b0f` | +0.072 | 82,187 (70.17%) | 80.5/144 | 64/64 | 175 |
| b10 `6ac9b13` | −0.328 | 84,098 (71.80%) | 101.5/144 | 64/64 | 183 |
| b11 `d41cf3c` | +0.013 | 82,154 (70.15%) | 101.5/144 | 64/64 | 183 |
| b12 `3ef599f` | +0.061 | 92,331 (78.83%) | 96.5/144 | 64/64 | 199 |

Batch 11 fixed Batch 10's five failing path families (TEX↔TEV skid buffer, TEV INDTEX/ALU1 precompute, speculative I$ read + localized D$ stall, registered FPU pending masks + FMA 4a/4b split, local reset pipelines). Next paths toward 162 MHz (`full_135mhz_b11/top_paths.rpt`): `ex_insn_reg[14] -> mem_idle_always_stall_q` (6.985 ns), `u_dc_tag_w0 -> u_ic_data/ENBWREN` (6.445 ns), `u_dsp_core/op1 -> dec_agu_res_r` (7.120 ns). 162 MHz period is 6.173 ns.

Batch 11 Step-0 sim measurements (1100M `w4_prof`, 135 MHz AI divider): 3D title = **5.44–5.51M instructions/game frame** (so 30 fps is mathematically reachable); `lat=30..40` vs `lat=8` raises title CPI 1.91 → 2.21 and drops sim fps 12.83 → 10.80; `L2_MI_WAIT` 9.54% → 22.49%. **Main-memory / L2 latency is the #1 all-FPGA bottleneck.**

Headroom study (five agy lanes): `/workspace/bots/misterfpga-developer/gc-headroom-lanes-2026-12-28/synthesis.md`. Combined all-FPGA projection ≈ 22 fps raw, 27–29 fps if the audio-rate correction holds; realistic dual-issue CPI ≈ 1.08 (not 0.76–0.82).

### 3.3 Batch 12 state
Report for b12c: `/workspace/bots/misterfpga-developer/gc-phase21-wave4-batch12-2026-12-28.md`. b12d summary (node-worker1): `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/diag/b12/b12d_fix_summary.md`.

- b12c `3ef599f`: closed 135 MHz timing and passed the fast gates (regress 14/14, logo 21/21, FPU 1401/1401, corner 4/4, stress 42/42, 250M WW `STRESS_PASS` `PE_FIN=213`, +4.9% vs b11 203).
- **Failing gate: the 1100M-cycle Wind Waker `w4_prof_b12` run.** At DI=1942/1950 it printed `:::Cannot alloc memory`, at DI=1956 `Failed assertion`, and at cyc 1,088,693,527 `SDK_HALT` PC=0x8030151C (DI=1956, PE_FIN=592) during 3D title archive loading. Batch 11 ran cleanly to DI=2012, PE_FIN=649. Log: `diag/b12/w4_prof_b12_1100m.log`.
- **b12d `411cd76`** ("b12d: fix L2/CPU WB-burst MI collision, wb_force_drain bypass, DI-inval WA/upd corruption, and L2 maintenance deadlocks") is the agy fix for that failure. Root causes, all from b12c `3ef599f` in `rtl/gekko/gekko_l2_cache.sv` and `rtl/gekko/gekko_cpu.sv`:
  1. L2 background write drainer (Section D) collided with the main FSM MI launch on an L2 miss / burst, silently dropping dirty `wb32_fifo` / `pw_fifo` writes. Fix: `fsm_mi_hold`.
  2. `gekko_cpu` `BO_IDLE` bypassed `wb_force_drain` when `wb_burst_ready == 0`. Fix: stall instead.
  3. Unrelated `di_inval_req` cancelled Write-Allocate without invalidating the stale L2 line.
  4. Unrelated `di_inval_req` dropped the `l2_upd_hit_w` cached-store L2 update.
  5. L2 maintenance deadlocks / lost `di_inval_done` / overflow counter races. Fix: acyclic `L2_IDLE` priority ladder.
  6. Incomplete drain/busy guards.
- b12d verification recorded by agy: new `tb_b12d_l2_coherency` 12/12 PASS (50,000 random ops; 23 FAIL before the fix), `tb_b12d_cpu_wb_stress` 3/3 PASS, regress 14/14 + LINT + BDLINT, logo 21/21 byte-identical (re-checked with `cmp` for this handoff: 21/21), FPU IEEE 1401/1401, corner 4/4, stress 42/42.
- Update 00:07 CST: the b12d 250M WW run finished **`STRESS_PASS`** (DI=1776, PE_FIN=213, TRI=270, same as b12c).
- **Not finished:** the 1100M `w4_prof_b12d` run (the gate that caught the b12c bug) and the b12d 135 MHz Vivado build. Treat b12d as **unverified** until the 1100M run passes DI≈1956 and reaches DI=2012 like b11.

### 3.4 Jobs still running at handoff (NOT stopped)
Contrary to the wind-down note, these b12d jobs were still alive at 2026-12-29 00:04 CST (started 23:43 CST):
- PID 3058681: 250M WW sim — **finished** by 00:07 CST with `STRESS_PASS` (DI=1776, PE_FIN=213). Log `diag/b12/ww_b12d_250m.log`.
- PID 3058682: `diag/b12/obj_w4_prof_b12d/Vgamecube_top ... --max-cycs 1100000000 --defer-bvalid`, log `diag/b12/w4_prof_b12d_1100m.log` (at 250M cycles, DI=1776, no faults).
- PID 3058685/3058690: `run_full_135mhz_b12d.sh`, **waiting** on `/tmp/kv260-vivado-ag.lock`, which the 3dfx Voodoo build (`flock ... voodoo8_clean_100`, PID 2941789) holds. When 3dfx releases it, this build of `411cd76` will start by itself and write `phase21_wave3/gamecube_kv260_phase21_wave4_b12_411cd76_135mhz.bit.bin`.
They were left alone because they are useful and stopping them was not confirmed. Check them before starting any new sim or build. Do not touch the 3dfx build.

### 3.5 Hybrid status
Reports: `/workspace/bots/misterfpga-developer/gc-hybrid-lane-2026-12-28/report.md` (design + Phase B) and `progress.md`. Lane files: `/data/misterplex/kv260-cores/builds-gc/hybrid_lane/`.

- Design verdict: GO on hybrid; CPU ceases to be the bottleneck (6.0M PPC insns/frame ≈ 55–62% of one A53, 5.0–5.6× the PL Gekko). GX back-end ceiling on the title at 162 MHz is 26.9–29.8 fps as-is (`efb_busy` 4.87–5.55M cycles/frame at 135 MHz), projected 27–29 fps, 30 locked with the freed-URAM texture L2. Heavy scenes unprofiled.
- `777d3f3`: `ENABLE_PL_GEKKO` parameter, `rtl/flipper/ps_gekko_bridge.sv`, `host/hybrid_jit_bridge.h`; bridge-driven GX logo at 162 MHz 0 pixel diffs.
- JitHost `45ea318`: co-sim of the ARM JIT Gekko against Verilated `gamecube_top #(ENABLE_PL_GEKKO=0)` ran 122.4M PPC instructions: apploader → DOL → Dolphin OS → SDK init → real PL DSP JAudio (29.9M DSP insns, 88,451 audio samples) → **full red Nintendo logo**, 0 AXI4 errors. Frame: `hybrid_lane/cosim_logo.ppm` (box copy `gc-hybrid-lane-2026-12-28/hybrid_cosim_logo.png`).
- Follow-on co-sim toward the title (`hybrid_lane/cosim_title.log`) was stopped at wind-down at DOL 124M/260M instructions, PE_FIN≈300, VI_f≈190 (second logo fading in). It had **not** reached the 3D title. Last frame `hybrid_lane/cosim_title.ppm`.
- B3 capture (`hybrid_lane/b3_traces/capture_v5.log`) captured **only the logo** (`logo.b3tr`, `logo_live.ppm`, `logo_mem1.bin`); it hit its wall-time cap at 510M cycles with `got_title=0 got_outset=0`.
- B3 logo replay at 162 MHz (`hybrid_lane/b3_logo_test.txt`): 156.42 gx_fps (lat=40) / 171.77 (lat=8), 0 diffs. B3b with TEX-L2 (`b3_logo_texl2_test.txt`): 155.05 / 170.05, TEX-L2 hit rate only 0.41% (logo barely uses textures), 0 diffs. **No title or heavy-scene GX fps yet.**
- B0 (`dolphin-nogui` benchmark on the KV260) not run. Scripts staged in `hybrid_lane/b0_stage/`: `b0_bench_dolphin_kv260.sh`, `b0_build_dolphin_aarch64.sh`, `b0_mmio_bench_aarch64`, `b0_mmio_bench.c`, `hybrid_gc_host_aarch64`.
- `5ddfd60` hybrid WIP adds the B3 testbenches, `rtl/flipper/flipper_gx_tex_l2.sv` (2-way 256 KB, 8 URAM288, only when `ENABLE_PL_GEKKO=0`), and `AXI_PROT`/`AXI_CACHE` parameters (hybrid default AxPROT=3'b010 Non-secure, AxCACHE=4'b1111). No Vivado build of the hybrid exists.

### 3.6 Audio bursts
RCA: `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/diag/b11/audio_burst_rca.md`. Verdict: not GameCube RTL/DSP/AI, not the host ASRC, not game SFX; periodic ±64-sample buffer collisions downstream of the host's 48 kHz ALSA output, in the DP/HDMI transport and capture chain. Not yet proven at the source. Batch 12a added `--wav-tap <path>` / `GC_WAV_TAP=<path>` to `ag_gc_host`, which writes the exact 48 kHz S16_LE stereo buffer sent to ALSA. Use it in Live #13.

---

## 4. How to build (Vivado)

- Vivado 2024.1: `/data/misterplex/Xilinx/Vivado/2024.1/settings64.sh` (binary `/data/misterplex/Xilinx/Vivado/2024.1/bin/vivado`). Also `export LD_LIBRARY_PATH=/data/misterplex/compat-lib:$LD_LIBRARY_PATH`.
- Reference launcher: `/data/misterplex/kv260-cores/builds-gc/phase21_wave3/run_full_135mhz_w3.sh` (builds `phase13_src`). Per-batch copies: `run_full_135mhz_b11.sh`, `run_full_135mhz_b12.sh`, `run_full_135mhz_b12d.sh` (SRC = the batch worktree, BD = `full_135mhz_<batch>`). Copy one and change `SRC`, `BD` and the output name.
- The launcher runs `flock /tmp/kv260-vivado-ag.lock vivado -mode batch ... -source $SRC/vivado/build_gamecube_kv260.tcl`, then `bootgen` to make the `.bit.bin`. **The script takes the lock internally — never wrap it in an outer `flock`** (deadlock).
- Set `export TMPDIR=/data/misterplex/kv260-cores/builds-gc/phase21_wave3/diag/tmp` for builds and sims.
- 135 MHz is `GC_CLK_DIV=6` (810/6), set in the BD wrapper; 162 MHz is `GC_CLK_DIV=5`.
- Run detached (`nohup ... &`), ~45–60 min when the lock is free. Pass only if WNS ≥ 0, WHS ≥ 0, 0 latches, URAM 64/64 and 0 `Synth 8-5792`. Record the MD5.
- The lock is shared with 3dfx builds. Never kill another job holding it.

## 5. How to simulate and gate

Verilator: `/home/flynnsbit/engineer/bin/verilator`. Sim media: `/tmp/gc-media/windwaker_usa.iso` (MD5 `d8e4d45af2032a081a0f446384e9261b`), plus `dsp_rom.bin`, `dsp_coef.bin`, `font_western.bin`. Never commit any of these.

Gates required before any Vivado build:
1. `SRC=<worktree> bash /data/misterplex/kv260-cores/builds-gc/phase21_wave3/regress_all.sh` → 14/14 targets, `[LINT] PASS`, `[BDLINT] PASS`, `REGRESS_DONE`; check 0 latches.
2. Zelda logo gate `b9_gx_logo`: build `diag/b9_gx_logo/tb_logo.cpp` against the worktree GX RTL (see `diag/b9_gx_logo/build.sh`), run with an output prefix, then compare all 21 cases byte-for-byte against `diag/b9_gx_logo/out/golden_*.ppm` (`cmp -s`, or `diag/b9_gx_logo/cmp.py` which prints `diffpx`). Need 21/21, 0 diffs.
3. FPU IEEE: `tb_phase21_fpu_ieee` → `[FPU_IEEE SUMMARY] PASS=1401 FAIL=0`.
4. Directed: `test_b10a_corner` 4/4 (`diag/b10/test_b10a_corner.cpp`), `tb_b10b_stress` 42/42 (`diag/b10/tb_b10b_stress.cpp`). For L2 work also `diag/b12/tb_b12d_l2_coherency` 12/12 and `tb_b12d_cpu_wb_stress` 3/3.
5. 250M-cycle Wind Waker: `Vgamecube_top /tmp/gc-media/windwaker_usa.iso --seed 7 --lat-min 8 --lat-max 8 --di-min 1 --di-max 1 --max-cycs 250000000 --defer-bvalid` → `STRESS_PASS`, DI≈1776, compare PE_FIN (b11 203, b12c 213).
6. **1100M `w4_prof`** (`diag/b12/tb_w4_prof_b12.cpp`, same flags, `--max-cycs 1100000000`, 135 MHz dividers) — this is the gate that caught the b12c bug. Must pass DI≈1942–1956 with no `Cannot alloc memory`/`Failed assertion`/`SDK_HALT` and reach DI=2012 / the 3D title. Also run at `--lat-min 30 --lat-max 40` for DDR4-latency sensitivity.

Compare against Dolphin behaviour where a result is in doubt.

## 6. How to live-test on the KV260

Template: `/home/flynnsbit/gc_phase21_b11_live12/run_live12.sh` (and `/home/flynnsbit/gc_phase21_b9k_live11/run_live11.sh`).
1. Ask the 3dfx Voodoo KV260 bot for the board; take `/tmp/kv260-board.lock` on the KV260 (`flock -w 120`) and hold it for the run.
2. Find the board: its IP changes with DHCP (last seen **192.168.1.105**; earlier .124, .248, .199). Scan the LAN for SSH. Passwordless root SSH from node-worker1; the board runs Dropbear, so **use `scp -O`**.
3. Preflight (abort if any fails): `/proc/iomem` shows `40000000-5fffffff : reserved`; `/sbin/watchdog -t 5 -T 30` and `S90kv260-netguard` running; no `ag_gc_host`/`z86-run`/`voodoo_daemon` running; root `/` read-only; `/media/fat/games` rw; ISO MD5 `d8e4d45af2032a081a0f446384e9261b`; files present in `/media/fat/games/GameCube/`: `windwaker_usa.iso`, `dsp_rom.bin`, `dsp_coef.bin`, `font_western.bin`, `font_japanese.bin`, `SRAM.raw`. Check the PL DDR window (0x40000000–0x43FFFFFF) is inside the reserved range.
4. `scp -O` bitstream + host to `/tmp/gc-liveNN/`, verify MD5 on both sides.
5. Load: `echo -n /tmp/gc-liveNN > /sys/module/firmware_class/parameters/path`, `echo 0 > /sys/class/fpga_manager/fpga0/flags`, `echo <bit.bin> > /sys/class/fpga_manager/fpga0/firmware`, check `state` = operating.
6. Run host: `./ag_gc_host --dsp-rom $G/dsp_rom.bin --dsp-coef $G/dsp_coef.bin --font $G/font_western.bin --pad-file /tmp/gc-liveNN/pad.txt --memcard /tmp/memcard_a_liveNN.raw --wav-tap /tmp/gc-liveNN/source_tap.wav --seconds 860 $G/windwaker_usa.iso` with `G=/media/fat/games/GameCube`.
7. Capture on node-worker1 **3 s after the host starts**: `ffmpeg -f v4l2 -input_format mjpeg -video_size 1920x1080 -framerate 30 -i /dev/video0 -f alsa -ac 2 -ar 48000 -i hw:0,0 -t <secs> -map 0:v:0 -map 1:a:0 -c:v libx264 ... out.mp4 -map 1:a:0 -c:a pcm_s16le out.wav`.
8. Pad schedule used: START (0x1000) at ~88 s, stick Left (0x10 0x80) at ~118 s, A (0x0100) at ~134 s, then A every 7 s. Game fps = PE_FIN delta / 2 per second from the host log.
9. Afterwards: stop host, copy logs/memcard/WAV tap back (`scp -O`), confirm watchdog/netguard still running and root RO, release the lock (check for orphan remote `sleep` holders with `fuser /tmp/kv260-board.lock`), tell 3dfx the board is free.
10. Deliver screenshots, a video clip and audio analysis.

## 7. Hard KV260 safety rules

- Keep `/dev/watchdog` (hardware watchdog) and the network/SSH netguard running at all times.
- PL DDR must stay inside the reserved `0x40000000–0x5EFFFFFF`; **3dfx owns `0x5F000000` and above**. Verify every base address against `/proc/iomem` before loading a bitstream.
- **Never probe unmapped AXI/MMIO addresses** (e.g. `devmem` on an unverified base) — it can hard-hang the PS ARM and nobody can power-cycle it remotely. The Linux/main side must be 100% protected from the core.
- Root filesystem stays read-only; `/media/fat/games` stays read-write. GameCube ISOs, DSP and font files live permanently in `/media/fat/games/GameCube/`.
- Coordinate all board time with the 3dfx Voodoo KV260 bot and `/tmp/kv260-board.lock`; hand the board back when done.
- Board IP changes (DHCP). Last seen 192.168.1.105; find it by scan.
- Passwordless root SSH from node-worker1; Dropbear needs `scp -O`.
- Do not disturb `builds-ag` or any 3dfx job (including their Vivado builds holding `/tmp/kv260-vivado-ag.lock`).

## 8. Working style Shawn requires

- Big, verified batches — not tiny one-line changes per Vivado build. Audit whole subsystems, verify in simulation, then batch the fixes.
- Simulate and compare against Dolphin / golden references before building.
- Always live-test with a real game ROM (Wind Waker), never an idle/no-ROM screen.
- Deliver screenshots, video and audio analysis with every live result.
- Report only real results or blockers; keep notes in files.

## 9. Open problems

1. All-FPGA is far from 30 fps: ~7 fps logo/title, ~16–25 fps menus/story, ~5 fps heavy Outset (Live #12).
2. b12d L2 fix unverified on the long WW sims; b12c bitstream is broken functionally despite closed timing.
3. Free-roam gameplay never reached in a live run (intro cutscenes only).
4. Periodic audio bursts still visible in HDMI capture; source not yet proven clean.
5. 162 MHz not yet attempted on the full chip.
6. Hybrid: no per-scene GX fps for title/Outset; co-sim not yet at the 3D title; B0 A53 benchmark not run; no hybrid bitstream; coherency (AxPROT) change unverified on hardware.
7. Real KV260 DDR4 latency never measured on the board (estimates 200–360 ns).

## 10. Ranked next steps

### All-FPGA
1. **Finish b12d**: read the 250M and 1100M b12d logs (§3.4) — pass = no alloc/assert/halt through DI 1942–1956 and DI reaches 2012. Re-run all fast gates if anything changed. If it fails, debug with `tb_b12d_l2_coherency` against Dolphin-like memory behaviour.
2. Check the b12d 135 MHz build result (queued behind 3dfx). Need WNS ≥ 0.
3. **Live #13** with b12d + host rebuilt with `--wav-tap`; capture source WAV and HDMI audio together; push further into Outset free roam (longer run, careful name entry).
4. **162 MHz** (`GC_CLK_DIV=5`): cut the remaining paths listed in §3.2 (and DSP AGU path).
5. **L1 / prefetch**: 64 KB I$, D$ victim/4-bank, stream prefetch (headroom rank 4), then GX remainder/XF for heavy scenes, then dual-issue.

### Audio
- In Live #13 use `--wav-tap` to record the source. If the bursts are absent in the tap but present in the HDMI capture, the RCA (downstream transport/capture) is confirmed; if present in the tap, reopen the DSP/AI/host investigation.

### Hybrid
1. **B3**: make capture reach the 3D title and heavy Outset (faster capture or longer cap), replay at 162 MHz, report GX cycles/frame and gx_fps per scene.
2. **B3b**: evaluate the TEX-L2 on those scenes (logo hit rate 0.41% is not informative).
3. **Co-sim to the 3D title** (resume `cosim_title`), compare frame against the all-FPGA title.
4. **B0**: run `dolphin-nogui` benchmark on the KV260 with the staged scripts (needs board time from 3dfx). Gate CPP ≤ 5.8.
5. First hybrid bitstream (162 MHz, `ENABLE_PL_GEKKO=0`) and live test with the JitHost over UIO.

Known risks: GX `efb_busy` ceiling; PS↔PL coherency / AxPROT (hybrid now drives Non-secure 3'b010 — needs a coherency self-test before WW boots on hardware); GPL boundary — Dolphin-derived code stays only in `GameCube_KriSTer_JitHost`, communicating with the RTL repo solely through `hybrid_jit_bridge.h`.

## 11. Ready-to-paste agy kickoff prompts

### All-FPGA line
```
You are continuing the GameCube_KriSTer all-FPGA line on node-worker1. Read docs/HANDOFF_ANTIGRAVITY.md in https://github.com/KriSTer-devel/GameCube_KriSTer first.
Worktree: /data/misterplex/kv260-cores/builds-gc/phase21_b12_src (branch phase21-batch12, HEAD 411cd76 = b12d L2 coherency fix, unverified).
1) Check whether the b12d jobs from 2026-12-28 23:43 CST are still running (250M WW sim PID was 3058681, 1100M w4_prof_b12d PID 3058682, queued 135 MHz build run_full_135mhz_b12d.sh). Read /data/misterplex/kv260-cores/builds-gc/phase21_wave3/diag/b12/ww_b12d_250m.log and w4_prof_b12d_1100m.log. Pass = no "Cannot alloc memory", "Failed assertion" or SDK_HALT around DI 1942-1956, and DI reaches 2012 like Batch 11.
2) If b12d fails, root-cause it (see diag/b12/b12d_fix_summary.md and tb_b12d_l2_coherency), fix it as one verified batch, and rerun every gate: regress_all.sh 14/14 + LINT + BDLINT, logo 21/21 0-diff, FPU IEEE 1401/1401, corner 4/4, stress 42/42, b12d L2/CPU stress, 250M WW, 1100M w4_prof.
3) Build at 135 MHz with a copy of run_full_135mhz_b12d.sh (it takes /tmp/kv260-vivado-ag.lock internally; never wrap it in flock). Require WNS >= 0, 0 latches, URAM 64/64.
4) Then prepare Live Test #13 (coordinate the KV260 with the 3dfx Voodoo bot; follow the safety rules in the handoff), using a host rebuilt with --wav-tap to prove whether the periodic audio bursts exist at the source. Deliver screenshots, video and audio analysis, and push further into Outset free roam.
5) After that: 162 MHz timing (GC_CLK_DIV=5), then L1/prefetch.
Do not load the b10 (c292c59d) or b12c (27c082df) bitstreams. Do not touch builds-ag or 3dfx jobs. Commit source only; never commit bitstreams, ISOs, ROMs, captures or logs.
```

### Hybrid line
```
You are continuing the GameCube_KriSTer hybrid line (ARM AArch64 JIT Gekko on the KV260 PS + PL Flipper at 162 MHz) on node-worker1. Read docs/HANDOFF_ANTIGRAVITY.md in https://github.com/KriSTer-devel/GameCube_KriSTer first.
RTL worktree: /data/misterplex/kv260-cores/builds-gc/hybrid_src (branch hybrid-ps-gekko, HEAD 5ddfd60 WIP unverified: B3 capture/replay, B3b TEX-L2, AxPROT/AxCACHE params).
JIT host: /data/misterplex/kv260-cores/builds-gc/hybrid_jit_host (GPL-2.0-or-later, https://github.com/KriSTer-devel/GameCube_KriSTer_JitHost, HEAD 45ea318). Keep GPL code out of the RTL repo; communicate only via hybrid_jit_bridge.h.
Lane files: /data/misterplex/kv260-cores/builds-gc/hybrid_lane/.
1) B3: make the Wind Waker capture reach the 3D title and heavy Outset (capture v5 stopped at the logo on its wall-time cap). Replay at 162 MHz and report GX cycles/frame and gx_fps per scene, pixel-identical to the captured frames.
2) B3b: measure the 8-URAM TEX-L2 on the title and Outset scenes (logo hit rate 0.41% is not informative).
3) Resume the co-sim toward the 3D title (hybrid_lane/cosim_title.log stopped at DOL 124M/260M insns) and compare the title frame with the all-FPGA title.
4) B0: when the 3dfx Voodoo bot grants the KV260, run the staged dolphin-nogui benchmark in hybrid_lane/b0_stage and report CPP (gate <= 5.8), following all KV260 safety rules.
5) Then the first hybrid 162 MHz bitstream (ENABLE_PL_GEKKO=0) with a coherency self-test, and a live test.
Known risks: GX efb_busy ceiling, PS<->PL coherency/AxPROT, GPL boundary. Commit source only.
```
