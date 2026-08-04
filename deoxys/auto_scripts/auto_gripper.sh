#!/bin/bash
# NUC side: Franka Hand gripper (libfranka). For Robotiq use auto_robotiq.sh instead.
. $(dirname "$0")/color_variables.sh
. $(dirname "$0")/fix_ld_issue.sh

LOCK_FILE="${DEOXYS_GRIPPER_LOCK_FILE:-/tmp/deoxys-hande-usb.lock}"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
    echo "Gripper interface is owned by another launcher ($LOCK_FILE); auto_gripper not started." >&2
    exit 1
fi

while true
do
    build/gripper-interface $@
    sleep 0.1
done
