#!/usr/bin/env bash
ROOT="/home/ubuntu/workspace/deoxys_control/deoxys"
cd "$ROOT"
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda activate dc
export PYTHONPATH="$ROOT:${PYTHONPATH:-}"
mkdir -p logs
while true; do
  echo "[$(date -Is)] starting camera bridge :5560" >> logs/camera_bridge.log
  PYTHONUNBUFFERED=1 python -u -m deoxys.camera.zmq_camera_bridge serve \
    --config config/camera_config_harness_vla.json --bind 0.0.0.0 --port 5560 \
    >> logs/camera_bridge.log 2>&1
  echo "[$(date -Is)] camera bridge exited rc=$?, restart in 2s" >> logs/camera_bridge.log
  sleep 2
done
