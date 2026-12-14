"""Start the bridge: python -m go2bridge [--mock [--mock-fault F]] [--port 8765] [--interface en7]."""

from __future__ import annotations

import argparse
import logging
import os
import signal
from pathlib import Path

import uvicorn

from . import config
from .drivers.mock import FAULTS, MockDriver
from .main import create_app
from .pairing import LOOPBACK, Pairing

ROOT = Path(__file__).resolve().parents[3]   # repo root (bridge/src/go2bridge -> GO2)


def lan_address() -> str:
    """This computer's address on the network the tablets are on."""
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("10.255.255.255", 1))        # no packet is sent; picks the route's address
            return s.getsockname()[0]
        except OSError:
            return "<this-computer-address>"


def main() -> None:
    parser = argparse.ArgumentParser(description="Go2 Blocks bridge")
    parser.add_argument("--mock", action="store_true", help="use a simulated robot (no hardware)")
    parser.add_argument("--host", default="127.0.0.1",
                        help="use 0.0.0.0 to allow tablets/other computers on the network")
    parser.add_argument("--tablet", action="store_true",
                        help="let tablets on the network use the editor: listens on 0.0.0.0 and "
                             "asks every other device for a 4-digit code printed here")
    parser.add_argument("--pin", help="with --tablet: use this 4-digit code instead of a random one")
    parser.add_argument("--port", type=int, default=config.DEFAULT_PORT)
    parser.add_argument("--interface", help="network interface to the robot, e.g. en7 (auto by default)")
    parser.add_argument("--mock-fault", choices=sorted(FAULTS),
                        help="with --mock: rehearse a robot problem in 🐕 Robot mode: "
                             + "; ".join(f"{k} = {v}" for k, v in sorted(FAULTS.items()))
                             .replace("%", "%%"))   # argparse treats % as a format code
    args = parser.parse_args()
    if args.mock_fault and not args.mock:
        parser.error("--mock-fault only works together with --mock")

    if args.pin and not (args.pin.isdigit() and len(args.pin) == 4):
        parser.error("--pin must be 4 digits")
    if args.tablet:
        args.host = "0.0.0.0"

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    if args.mock:
        robot = MockDriver(battery=85.0, fault=args.mock_fault)
    else:
        from .drivers.go2_sdk import Go2SdkDriver
        robot = Go2SdkDriver(interface=args.interface)

    app = create_app(robot, MockDriver(battery=100.0),
                     projects_dir=ROOT / "projects", examples_dir=ROOT / "examples",
                     ui_dir=ROOT / "ui" / "dist", music_dir=ROOT / "music",
                     user_music_dir=ROOT / "projects" / "music")
    # Closing the Terminal window sends SIGHUP, which uvicorn ignores (it handles SIGINT and
    # SIGTERM). Turn it into SIGTERM so the normal shutdown stops the robot.
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, lambda *_: os.kill(os.getpid(), signal.SIGTERM))
    if args.host not in LOOPBACK:       # reachable from other devices: they need the code
        pin = args.pin or Pairing.new_pin()
        app = Pairing(app, pin)
        print(f"\n  Tablet address: http://{lan_address()}:{args.port}\n"
              f"  Code to type on the tablet: {pin}\n", flush=True)
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
