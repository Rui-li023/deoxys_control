#!/bin/bash
# NUC: Orbbec exterior camera -> ZMQ RGB-D on :5561.
# This is additive and does not replace auto_camera_bridge.sh / :5560.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

CONFIG="${1:-config/camera_config_harness_vla_rgbd.json}"
SERIAL="${CAMERA_RGBD_SERIAL:-CP2R553000YK}"
PORT="${CAMERA_RGBD_ZMQ_PORT:-5561}"
BIND="${CAMERA_RGBD_ZMQ_BIND:-tcp://*:${PORT}}"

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

pkill -f 'deoxys.camera.zmq_rgbd_camera_bridge publish' 2>/dev/null || true
sleep 1

while true; do
  echo "[auto_rgbd_camera_bridge] starting config=$CONFIG serial=$SERIAL bind=$BIND"
  python -m deoxys.camera.zmq_rgbd_camera_bridge publish     --config "$CONFIG" --serial "$SERIAL" --bind "$BIND" || true
  echo "[auto_rgbd_camera_bridge] exited, restart in 2s..."
  sleep 2
done
