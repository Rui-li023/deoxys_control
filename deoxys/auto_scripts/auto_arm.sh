#!/bin/bash
# NUC side: Franka arm interface. Rebuild after C++ changes:
#   cd build && cmake --build . --target franka-interface -j
. $(dirname "$0")/color_variables.sh
. $(dirname "$0")/fix_ld_issue.sh

LOCK_FILE="${DEOXYS_FCI_LOCK_FILE:-/tmp/deoxys-franka-fci.lock}"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
    echo "Franka FCI is owned by another launcher ($LOCK_FILE); auto_arm not started." >&2
    exit 1
fi

printf "${BIRed} Make sure you are in the Performance Mode!!! ${Color_Off} \n"

RTOS_MODE=$(cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor)

echo $RTOS_MODE

for mode in $RTOS_MODE
do
    if [ "${mode}" = "powersave" ]; then
	printf "${BIRed} Not in Performance Mode, will cause errors for franka codebase!!! ${Color_Off} \n"
    fi
done

while true
do
    build/franka-interface $@
    sleep 1
done
