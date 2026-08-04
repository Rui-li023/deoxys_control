#!/usr/bin/env bash
# Restart NUC Deoxys arm (:5556) + Robotiq gripper (:5558) with auto-respawn.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

# Kill only the real binaries / dedicated loops (avoid matching this script's argv).
for pat in \
  '[.]/build/franka-interface' \
  '[.]/build/binary-gripper-interface' \
  'auto_scripts/_run_arm_loop[.]sh' \
  'auto_scripts/_run_gripper_loop[.]sh'
do
  pkill -f "$pat" 2>/dev/null || true
done
sleep 2

if ! nc -zv -w2 172.16.1.2 1337 >/dev/null 2>&1; then
  echo "FCI 172.16.1.2:1337 not reachable — enable FCI in Desk first."
  exit 1
fi

mkdir -p logs
chmod +x auto_scripts/_run_arm_loop.sh auto_scripts/_run_gripper_loop.sh

if command -v cpufreq-set >/dev/null 2>&1; then
  sudo -n cpufreq-set -g performance 2>/dev/null || true
fi

setsid "$ROOT/auto_scripts/_run_arm_loop.sh" </dev/null >/dev/null 2>&1 &
sleep 6
setsid "$ROOT/auto_scripts/_run_gripper_loop.sh" </dev/null >/dev/null 2>&1 &
sleep 10

echo "=== listening ==="
ss -tlnp | grep -E '5556|5558' || { echo "ports not up"; exit 1; }
echo "=== processes ==="
pgrep -af './build/franka-interface|./build/binary-gripper-interface|_run_arm_loop|_run_gripper_loop' || true
