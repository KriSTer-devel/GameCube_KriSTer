#!/usr/bin/env bash
# run_s8_ooc_timing.sh — Guarded Wave 2 S8 Out-of-Context Synthesis & Timing Runner
# Usage: ./vivado/run_s8_ooc_timing.sh [top_mod] [target_mhz] [out_dir]
# Examples:
#   ./vivado/run_s8_ooc_timing.sh flipper_gx_tev 162
#   ./vivado/run_s8_ooc_timing.sh kv260_gc_dp_scaler 135
#   ./vivado/run_s8_ooc_timing.sh gamecube_top 135
#   ./vivado/run_s8_ooc_timing.sh kv260_gamecube_bd_top 162
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOP_MOD="${1:-flipper_gx_tev}"
TARGET_MHZ="${2:-162}"
OUT_DIR="${3:-/data/misterplex/kv260-cores/builds-gc/vivado_s8_ooc/${TOP_MOD}_${TARGET_MHZ}mhz}"
VIVADO_BIN="${VIVADO_BIN:-/data/misterplex/Xilinx/Vivado/2024.1/bin/vivado}"
LOCK_FILE="/tmp/kv260-vivado-ag.lock"

mkdir -p "$OUT_DIR"

# RAM safety gate: require >= 20 GiB available RAM before invoking Vivado
AVAIL_GB=$(free -g | awk '/^Mem:/ {print $7}')
echo "Available RAM: ${AVAIL_GB} GiB (minimum required: 20 GiB)"
if [ "$AVAIL_GB" -lt 20 ]; then
  echo "SKIPPING Vivado OOC: available RAM (${AVAIL_GB} GiB) < 20 GiB safety floor!"
  exit 10
fi

# Non-blocking flock check so we NEVER contend with builds-ag or unified queue
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "SKIPPING Vivado OOC: $LOCK_FILE is currently held by another Vivado job!"
  exit 11
fi

export LD_LIBRARY_PATH="/data/misterplex/compat-lib:${LD_LIBRARY_PATH:-}"
cd "$OUT_DIR"
"$VIVADO_BIN" -mode batch -nojournal -log "$OUT_DIR/vivado_ooc.log" \
  -source "$SCRIPT_DIR/synth_s8_ooc.tcl" \
  -tclargs "$TOP_MOD" "$TARGET_MHZ" "$OUT_DIR"
