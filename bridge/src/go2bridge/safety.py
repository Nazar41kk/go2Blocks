"""Run preconditions (FR-011)."""

from __future__ import annotations

from . import config
from .drivers.base import RobotStatus


def can_run(st: RobotStatus, running: bool = False) -> tuple[bool, str | None]:
    """Whether a program may start (or, with running=True, go on), and a locale key why not.

    A robot error code only blocks the start. During a run it is ignored: the robot's firmware
    uses error_code for its state while walking (research.md R13), and a real fault shows up
    as damping, lying down, not getting anywhere or lost data, which the executor checks."""
    if st.connection != "connected":
        return False, st.note or "not_connected"
    if st.error_code and not running:
        return False, "robot_error"
    # Damping (motors off) does not block a new run: the program stands the robot up. Some
    # firmware reports damping after every lie-down. During a run, damping that the program
    # did not cause still ends the run (executor._check: "robot_damped").
    if st.battery_percent is None:      # the battery floor must not be skipped for lack of data
        return False, "no_battery_data"
    if st.battery_percent < config.BATTERY_MIN:
        return False, "battery_too_low"
    return True, None


def status_payload(st: RobotStatus) -> dict:
    ok, reason = can_run(st)
    return {
        "connection": st.connection,
        "transport": st.transport,
        "batteryPercent": None if st.battery_percent is None else round(st.battery_percent),
        "pose": st.pose,
        "errorCode": st.error_code,
        "odom": {k: round(v, 3) for k, v in st.odom.items()},
        "canRun": ok,
        "reason": reason,
        "style": st.style,
        "lights": st.lights,
        "robotName": st.robot_name,
    }
