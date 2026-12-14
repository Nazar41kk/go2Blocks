"""Connection checks for the setup guide (data-model.md ConnectionDiagnostics)."""

from __future__ import annotations

import asyncio
import re
import subprocess
import sys

from . import config
from .drivers.base import RobotDriver


def find_robot_interface() -> str | None:
    """Return the network interface that has an address on the robot subnet. One whose cable
    is unplugged (macOS: "status: inactive") does not count: the robot's Wi-Fi is tried then."""
    for cmd in (["ifconfig"], ["ip", "-o", "-4", "addr"]):
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=3).stdout
        except (OSError, subprocess.TimeoutExpired):
            continue
        found = robot_interface_in(out)
        if found:
            return found
    return None


def robot_interface_in(listing: str) -> str | None:
    """The first active interface with a robot-subnet address in `ifconfig` / `ip` output."""
    current, robot, inactive = None, [], set()
    for line in listing.splitlines():
        head = re.match(r"^(?:\d+:\s*)?([A-Za-z0-9._-]+):?\s", line)
        if head and not line[0].isspace():
            current = head.group(1)
        if re.search(r"inet " + re.escape(config.ROBOT_SUBNET_PREFIX) + r"\d+", line) \
                and current not in robot:
            robot.append(current)
        if re.search(r"status: inactive", line):
            inactive.add(current)
    return next((i for i in robot if i not in inactive), None)


async def ping(host: str) -> bool:
    if sys.platform == "win32":
        args = ["ping", "-n", "1", "-w", "1000", host]
    elif sys.platform == "darwin":
        args = ["ping", "-c", "1", "-W", "1000", host]
    else:
        args = ["ping", "-c", "1", "-W", "1", host]
    try:
        proc = await asyncio.create_subprocess_exec(
            *args, stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
        return await asyncio.wait_for(proc.wait(), 3) == 0
    except (OSError, asyncio.TimeoutError):
        return False


def calibration_check(driver: RobotDriver) -> dict:
    """Not calibrated is a warning, not a failure: the robot still walks, just less exactly."""
    cal = driver.calibration
    return {"key": "movement_calibrated", "status": "pass" if cal.calibrated else "warn",
            "hintKey": None if cal.calibrated else "hint_not_calibrated", "detail": cal.created}


def firmware_check(driver: RobotDriver) -> dict:
    """Firmware 1.1.6+ runs the combined "mcf" controller, which knows every move (R13). Older
    firmware ("older") still walks and does the classic tricks, so it is a warning."""
    name = getattr(driver, "firmware_mode", None)
    if name is None:
        return {"key": "firmware_all_moves", "status": "pending", "hintKey": None}
    ok = name == "mcf"
    return {"key": "firmware_all_moves", "status": "pass" if ok else "warn",
            "hintKey": None if ok else "hint_firmware", "detail": name}


async def run_diagnostics(driver: RobotDriver) -> list[dict]:
    if driver.transport == "mock":
        return [{"key": k, "status": "pass", "hintKey": None}
                for k in ("interface_found", "robot_ping", "dds_state_received",
                          "movement_calibrated", "firmware_all_moves")]

    checks = []
    wifi = getattr(driver, "transport", "ethernet") == "wifi"
    iface = "wifi" if wifi else await asyncio.to_thread(find_robot_interface)
    note = getattr(driver, "_note", None) or ""
    hint = f"hint_{note}" if note.startswith("wifi_") else "hint_interface"
    checks.append({"key": "interface_found", "status": "pass" if iface else "fail",
                   "hintKey": None if iface else hint, "detail": iface})
    if not iface:
        checks += [{"key": "robot_ping", "status": "pending", "hintKey": None},
                   {"key": "dds_state_received", "status": "pending", "hintKey": None},
                   calibration_check(driver),
                   {"key": "firmware_all_moves", "status": "pending", "hintKey": None}]
        return checks

    ok = await ping(getattr(driver, "robot_ip", config.ROBOT_IP))
    checks.append({"key": "robot_ping", "status": "pass" if ok else "fail",
                   "hintKey": None if ok else "hint_ping"})
    st = driver.status()
    data = st.connection == "connected"
    checks.append({"key": "dds_state_received", "status": "pass" if data else "fail",
                   "hintKey": None if data else (st.note and f"hint_{st.note}") or "hint_dds"})
    checks.append(calibration_check(driver))
    checks.append(firmware_check(driver))
    return checks
