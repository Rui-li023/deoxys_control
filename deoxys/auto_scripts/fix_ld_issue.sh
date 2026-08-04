#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="${SCRIPT_DIR}/../lib:${LD_LIBRARY_PATH}"

# libfranka 0.15 may link against pinocchio from ROS Jazzy on this NUC.
if [ -d /opt/ros/jazzy/lib/x86_64-linux-gnu ]; then
  export LD_LIBRARY_PATH="/opt/ros/jazzy/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH}"
fi
if [ -d /opt/openrobots/lib ]; then
  export LD_LIBRARY_PATH="/opt/openrobots/lib:${LD_LIBRARY_PATH}"
fi
