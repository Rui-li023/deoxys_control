#!/bin/bash
# NUC side: Robotiq 2F-85 gripper (Modbus RTU). Use with charmander.yml ROBOTIQ section.
. $(dirname "$0")/color_variables.sh
. $(dirname "$0")/fix_ld_issue.sh

LOCK_FILE="${DEOXYS_GRIPPER_LOCK_FILE:-/tmp/deoxys-hande-usb.lock}"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
    echo "Gripper adapter is owned by another launcher ($LOCK_FILE); auto_robotiq not started." >&2
    exit 1
fi

while true
do
    build/binary-gripper-interface $@
    sleep 0.1
done

