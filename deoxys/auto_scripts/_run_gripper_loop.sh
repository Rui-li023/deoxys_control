#!/usr/bin/env bash
ROOT="/home/ubuntu/workspace/deoxys_control/deoxys"
cd "$ROOT"
. auto_scripts/fix_ld_issue.sh
LOCK_FILE="${DEOXYS_GRIPPER_LOCK_FILE:-/tmp/deoxys-hande-usb.lock}"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "Gripper adapter is owned by another launcher ($LOCK_FILE); gripper loop not started." >&2
  exit 1
fi

while true; do
  echo "[$(date -Is)] starting binary-gripper-interface" >> logs/nuc_gripper_boot.log
  ./build/binary-gripper-interface config/charmander.yml >> logs/nuc_gripper_boot.log 2>&1
  echo "[$(date -Is)] binary-gripper exited rc=$?, restart in 1s" >> logs/nuc_gripper_boot.log
  sleep 1
done
