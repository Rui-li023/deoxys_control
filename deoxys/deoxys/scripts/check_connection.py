"""Verify Deoxys ZMQ connectivity between PC and NUC."""
import argparse
import sys

from deoxys import config_root
from deoxys.franka_interface import FrankaInterface


def parse_args():
    parser = argparse.ArgumentParser(
        description="Check Deoxys arm/gripper state streams from NUC."
    )
    parser.add_argument(
        "--interface-cfg",
        type=str,
        default="charmander.yml",
        help="Interface config under deoxys/config/",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for state buffers to populate",
    )
    parser.add_argument(
        "--no-gripper",
        action="store_true",
        help="Only require arm state, skip gripper check",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    cfg_path = (
        args.interface_cfg
        if args.interface_cfg.startswith("/")
        else f"{config_root}/{args.interface_cfg}"
    )

    ok, message = FrankaInterface.check_connection(
        general_cfg_file=cfg_path,
        timeout=args.timeout,
        has_gripper=not args.no_gripper,
    )
    print(message)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
