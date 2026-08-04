#!/bin/bash
# NUC: Orbbec cameras → ZMQ JPEG on :5560 (see deoxys/camera/zmq_camera_bridge.py).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

CONFIG="${1:-config/camera_config_harness_vla.json}"
PORT="${CAMERA_ZMQ_PORT:-5560}"
BIND="${CAMERA_ZMQ_BIND:-0.0.0.0}"

if [[ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]]; then
  # shellcheck source=/dev/null
  source "$HOME/miniconda3/etc/profile.d/conda.sh"
  if conda env list | grep -q '^dc '; then
    conda activate dc
  else
    conda activate deoxys
  fi
fi

export PYTHONPATH="${ROOT}:${PYTHONPATH:-}"

pkill -f 'deoxys.camera.zmq_camera_bridge serve' 2>/dev/null || true
sleep 1

while true; do
  echo "[auto_camera_bridge] starting config=$CONFIG bind=$BIND port=$PORT"
  python -m deoxys.camera.zmq_camera_bridge serve \
    --config "$CONFIG" --bind "$BIND" --port "$PORT" || true
  echo "[auto_camera_bridge] exited, restart in 2s..."
  sleep 2
done
