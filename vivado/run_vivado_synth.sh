#!/usr/bin/env bash
set -euo pipefail

VIVADO_BIN="/data/misterplex/Xilinx/Vivado/2024.1/bin/vivado"
OUT_DIR="/data/misterplex/kv260-cores/builds-gc/vivado"
LOCK_FILE="/tmp/kv260-vivado-ag.lock"

mkdir -p "$OUT_DIR"

# RAM safety gate: require >= 20 GiB available RAM before invoking Vivado
AVAIL_GB=$(free -g | awk '/^Mem:/ {print $7}')
echo "Available RAM: ${AVAIL_GB} GiB (minimum required: 20 GiB)"
if [ "$AVAIL_GB" -lt 20 ]; then
  echo "SKIPPING Vivado: available RAM (${AVAIL_GB} GiB) < 20 GiB safety floor!"
  exit 10
fi

# Non-blocking flock check so we NEVER contend with builds-ag
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "SKIPPING Vivado: $LOCK_FILE is currently held by another Vivado job!"
  exit 11
fi

export LD_LIBRARY_PATH="/data/misterplex/compat-lib:${LD_LIBRARY_PATH:-}"
cd "$OUT_DIR"
"$VIVADO_BIN" -mode batch -nojournal -log "$OUT_DIR/vivado_ooc.log" \
  -source /home/flynnsbit/GameCube_KriSTer/vivado/synth_gamecube_ooc.tcl \
  -tclargs "$OUT_DIR"
