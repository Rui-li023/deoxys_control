#!/usr/bin/env python3
"""Keep Deoxys command PUB ports bound (PC-side 5555 / 5557).

NUC franka-interface / gripper-interface subscribe to PC.IP:SUB_PORT and
PC.IP:GRIPPER_SUB_PORT. This process binds those ports so the control path
stays up even when no policy client is running.
"""
from __future__ import annotations

import argparse
import signal
import sys
import time

import yaml
import zmq


def load_ports(cfg_path: str) -> tuple[int, int]:
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    return int(cfg["NUC"]["SUB_PORT"]), int(cfg["NUC"]["GRIPPER_SUB_PORT"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        default="config/charmander.yml",
        help="Deoxys interface YAML (default: config/charmander.yml)",
    )
    parser.add_argument(
        "--heartbeat",
        type=float,
        default=0.0,
        help="Optional empty PUB heartbeat interval in seconds (0=disabled)",
    )
    args = parser.parse_args()

    arm_port, gripper_port = load_ports(args.config)
    ctx = zmq.Context()
    arm_pub = ctx.socket(zmq.PUB)
    grip_pub = ctx.socket(zmq.PUB)
    arm_pub.setsockopt(zmq.LINGER, 0)
    grip_pub.setsockopt(zmq.LINGER, 0)
    arm_pub.bind(f"tcp://*:{arm_port}")
    grip_pub.bind(f"tcp://*:{gripper_port}")
    print(f"Command ports listening: *:{arm_port} (arm), *:{gripper_port} (gripper)", flush=True)

    stop = False

    def _stop(*_args):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    while not stop:
        if args.heartbeat > 0:
            # Empty frames are harmless heartbeats for socket liveness only.
            arm_pub.send(b"")
            grip_pub.send(b"")
            time.sleep(args.heartbeat)
        else:
            time.sleep(1.0)

    arm_pub.close()
    grip_pub.close()
    ctx.term()
    print("Command ports stopped", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
