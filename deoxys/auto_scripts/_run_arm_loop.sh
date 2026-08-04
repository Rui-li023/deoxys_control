#!/usr/bin/env bash
ROOT="/home/ubuntu/workspace/deoxys_control/deoxys"
cd "$ROOT"
. auto_scripts/fix_ld_issue.sh
LOCK_FILE="${DEOXYS_FCI_LOCK_FILE:-/tmp/deoxys-franka-fci.lock}"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "Franka FCI is owned by another launcher ($LOCK_FILE); arm loop not started." >&2
  exit 1
fi

while true; do
  echo "[$(date -Is)] starting franka-interface" >> logs/nuc_arm_boot.log
  ./build/franka-interface config/charmander.yml >> logs/nuc_arm_boot.log 2>&1
  echo "[$(date -Is)] franka-interface exited rc=$?, restart in 1s" >> logs/nuc_arm_boot.log
  sleep 1
done
