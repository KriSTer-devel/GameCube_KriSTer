#!/usr/bin/env bash
set -euo pipefail

REPO="/home/flynnsbit/GameCube_KriSTer"
BUILD="/data/misterplex/kv260-cores/builds-gc/sim"
VERILATOR="/home/flynnsbit/engineer/bin/verilator"
VINC="$BUILD/verilator_include"

mkdir -p "$BUILD" "$BUILD/obj_o"

if [ ! -f "$VINC/verilated.cpp" ]; then
  echo "[0/4] Extracting Verilator runtime headers into $VINC..."
  mkdir -p "$VINC"
  docker run --rm -u "$(id -u):$(id -g)" -v "$VINC:/out" hdlc/sim:osvb \
    sh -c 'cp -r /usr/local/share/verilator/include/* /out/'
fi

echo "[1/4] Generating authentic Big-Endian PowerPC 32-bit binaries..."
python3 "$REPO/sim/gen_programs.py" "$BUILD"

echo "[2/4] Verilating 100% PL GameCube RTL (gamecube_top) -> C++..."
rm -rf "$BUILD/obj_dir" "$BUILD/obj_o"
mkdir -p "$BUILD/obj_dir" "$BUILD/obj_o"
"$VERILATOR" --cc --exe --compiler gcc -O3 --x-assign fast --x-initial fast --output-split 10000 --output-split-cfuncs 500 \
  --Mdir "$BUILD/obj_dir" \
  -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL -Wno-DECLFILENAME -Wno-WIDTHEXPAND \
  --top-module gamecube_top \
  "$REPO/rtl/common/gc_types_pkg.sv" \
  "$REPO/rtl/gekko/gekko_fpu_ps.sv" \
  "$REPO/rtl/gekko/gekko_wgp.sv" \
  "$REPO/rtl/gekko/gekko_l2_cache.sv" \
  "$REPO/rtl/gekko/gekko_cpu.sv" \
  "$REPO/rtl/flipper/flipper_pi.sv" \
  "$REPO/rtl/flipper/flipper_mi.sv" \
  "$REPO/rtl/flipper/flipper_vi.sv" \
  "$REPO/rtl/flipper/flipper_exi_dma.sv" \
  "$REPO/rtl/flipper/flipper_si.sv" \
  "$REPO/rtl/flipper/flipper_di_dma.sv" \
  "$REPO/rtl/flipper/flipper_ai.sv" \
  "$REPO/rtl/flipper/flipper_dsp_core.sv" \
  "$REPO/rtl/flipper/flipper_dsp.sv" \
  "$REPO/rtl/flipper/flipper_gx_xf.sv" \
  "$REPO/rtl/flipper/flipper_gx_tex.sv" \
  "$REPO/rtl/flipper/flipper_gx_tev.sv" \
  "$REPO/rtl/flipper/flipper_gx_efb.sv" \
  "$REPO/rtl/flipper/flipper_gx_cp.sv" \
  "$REPO/rtl/top/gamecube_top.sv" \
  "$REPO/sim/tb_gamecube.cpp"

echo "[2b/4] Compiling native host binary in parallel with g++..."
SRCS=("$VINC/verilated.cpp" "$VINC/verilated_threads.cpp" "$REPO/sim/tb_gamecube.cpp" "$BUILD/obj_dir/"Vgamecube_top*.cpp)
OBJS=()
JOBS=0
for f in "${SRCS[@]}"; do
  base=$(basename "$f" .cpp)
  obj="$BUILD/obj_o/${base}.o"
  OBJS+=("$obj")
  OPT="-O3 -march=native"
  if [ "$(stat -c%s "$f")" -gt 3000000 ]; then OPT="-O1"; fi
  g++ $OPT -std=gnu++20 -pthread -I"$BUILD/obj_dir" -I"$VINC" -I"$VINC/vltstd" \
    -DVERILATOR=1 -DVM_COVERAGE=0 -DVM_SC=0 -DVM_TIMING=0 -DVM_TRACE=0 \
    -c "$f" -o "$obj" &
  JOBS=$((JOBS + 1))
  if [ "$JOBS" -ge 8 ]; then wait; JOBS=0; fi
done
wait
g++ -pthread "${OBJS[@]}" -o "$BUILD/sim_gamecube"

echo "[3/4] Running Shift-Left Gate 0 (ISA+FPU+PS+MMIO) and Gate 1+2 (GX 3D + 56-URAM EFB -> XFB -> VI 640x480)..."
"$BUILD/sim_gamecube" "$BUILD/isa_test.bin" "$BUILD/gc_3d_demo.bin" "$BUILD/frame_640x480.ppm" "$BUILD/gc_sprintB_3d.bin" "$BUILD/sprintB_640x480.ppm"

echo "[4/4] Encoding simulated 640x480 RGB888 frame to PNG..."
encode_png() {
python3 - "$1" "$2" << 'PY'
import struct, sys, zlib

ppm_path, png_path = sys.argv[1], sys.argv[2]
with open(ppm_path, "rb") as f:
    magic = f.readline().strip()
    assert magic == b"P6", f"Bad PPM: {magic}"
    w, h = map(int, f.readline().split())
    maxv = int(f.readline().strip())
    assert maxv == 255
    rgb = f.read(w * h * 3)

raw = bytearray()
stride = w * 3
for y in range(h):
    raw.append(0)
    raw.extend(rgb[y*stride:(y+1)*stride])

def chunk(tag, data):
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

png = b"\x89PNG\r\n\x1a\n"
png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
png += chunk(b"IDAT", zlib.compress(bytes(raw), 6))
png += chunk(b"IEND", b"")
with open(png_path, "wb") as f:
    f.write(png)
print(f"Wrote verified 640x480 PNG: {png_path} ({len(png)} bytes)")
PY

}
encode_png "$BUILD/frame_640x480.ppm" "$BUILD/frame_640x480.png"
encode_png "$BUILD/sprintB_640x480.ppm" "$BUILD/sprintB_640x480.png"
