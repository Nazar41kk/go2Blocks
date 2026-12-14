"""RobotDriver interface shared by the real Go2 driver and the mock (contracts/bridge-api.md)."""

from __future__ import annotations

import asyncio
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Awaitable, Callable

from ..calibration import Calibration

# The SDK's "API not implemented" reply (unitree_sdk2py/rpc/internal.py): this firmware does
# not know the action.
API_NOT_IMPLEMENTED = 3203
# The robot's answer to a command it cannot do in its present state: a jump while still walking,
# Sit or RiseSit while lying (seen 2026-11-04 and 2026-11-05).
SPORT_BUSY = 4201


# Awaited when a move really starts (RobotDriver.trick).
OnStart = Callable[[], Awaitable[None]]


class ActionRefused(Exception):
    """The robot answered an action (trick, stunt or gait switch) with an error code."""

    def __init__(self, action: str, code: int) -> None:
        super().__init__(f"{action} returned {code}")
        self.action = action
        self.code = code

    @property
    def reason(self) -> str:
        """Locale key for the kid-facing message."""
        return "move_not_supported" if self.code == API_NOT_IMPLEMENTED else "robot_refused"



@dataclass
class RobotStatus:
    connection: str = "disconnected"        # disconnected | connecting | connected
    transport: str = "mock"                 # ethernet | wifi | mock
    battery_percent: float | None = None
    pose: str = "unknown"                   # standing | lying | sitting | moving | damping | unknown
    error_code: int = 0
    odom: dict = field(default_factory=lambda: {"x": 0.0, "y": 0.0, "yaw": 0.0})
    note: str | None = None                 # locale key explaining a connection problem
    style: str | None = None                # walk | run | ai as set by the app in this run, else None
    lights: int | None = None               # head light brightness 0-10 as set by the app, else None
    robot_name: str | None = None           # the robot picked over Wi-Fi (its network), else None


class RobotDriver(ABC):
    """High-level, kid-safe robot actions. All methods are safe to call at any time."""

    transport = "mock"
    # Per-robot corrections for moves (calibration.py). Belongs to the driver, so the real
    # robot's calibration never leaks into practice mode.
    calibration: Calibration = Calibration()

    async def start(self) -> None:
        """Begin connecting (may return before the robot is reachable)."""

    async def close(self) -> None:
        await self.stop()

    @abstractmethod
    def status(self) -> RobotStatus: ...

    @abstractmethod
    def odometry(self) -> tuple[float, float, float]:
        """(x m, y m, yaw rad) in the robot's odometry frame."""

    @abstractmethod
    def odometry_age(self) -> float:
        """Seconds since odometry() last got fresh data from the robot (inf if never).

        Required, so a new driver cannot silently switch off the fresh-data check."""

    def now(self) -> float:
        """Robot-time clock in seconds. Timeouts during moves use it (the mock runs it faster)."""
        return time.monotonic()

    @abstractmethod
    async def stand_up(self) -> None: ...

    @abstractmethod
    async def lie_down(self) -> None: ...

    @abstractmethod
    async def sit(self) -> None: ...

    @abstractmethod
    async def rise(self) -> None: ...

    @abstractmethod
    async def recover(self) -> None:
        """Get up after a fall (RecoveryStand), ending up standing."""

    @abstractmethod
    async def trick(self, name: str, on_start: OnStart | None = None) -> None:
        """One of actions.TRICKS. Returns when it is done. `on_start` is awaited the moment the
        move itself starts (after standing still, switching modes): the dances' music starts
        then (research.md R19).

        Raises ActionRefused if the robot answers with an error code."""

    @abstractmethod
    async def stunt(self, name: str) -> None:
        """One of actions.STUNTS, like trick(). A held stunt (handstand) is always ended again,
        also when the run is cancelled halfway."""

    @abstractmethod
    async def set_style(self, style: str) -> bool:
        """Walk in this actions.STYLES style from now on: its gait and speed caps.

        Returns whether the gait was switched. Cheap when nothing changes, so the executor
        calls it before every move."""

    @abstractmethod
    async def move_velocity(self, vx: float, vy: float, vyaw: float) -> None:
        """Must be re-sent at CONTROL_HZ while moving."""

    async def set_avoidance(self, on: bool) -> None:
        """Walk with the robot's own obstacle avoidance (its lidar) on or off. Only the real
        robot has it."""

    async def obstacle_ahead(self) -> float | None:
        """How far ahead of the robot the nearest thing is (metres; inf: nothing), from its
        lidar; None if the lidar gives no data."""
        return None

    @abstractmethod
    async def set_lights(self, level: int) -> None:
        """Head light brightness, 0 (off) to 10. Raises ActionRefused on an error code."""

    @abstractmethod
    async def photo(self) -> tuple[bytes, str]:
        """A picture from the robot's camera: (data, media type). Raises ActionRefused."""

    @abstractmethod
    async def look(self) -> dict[str, float]:
        """Colour recognition (vision.py): the share of the camera picture's middle that is each
        colour in vision.COLORS. Raises ActionRefused when the camera does not answer."""

    def prepare_music(self, sources: dict) -> None:
        """The music file of each dance ({track: Path}). A robot with a speaker puts them on
        it, in the background (research.md R19)."""

    async def play_music(self, track: str) -> bool:
        """Play a dance's music on the robot's own speaker, from the start. False if it cannot
        (no speaker, or the track is not on it yet): then the editor plays it."""
        return False

    async def stop_music(self) -> None:
        """End the music the robot is playing, if any."""

    def show_color(self, color: str | None) -> None:
        """Practice only: the colour card a kid holds up to the practice robot (the editor's
        colour buttons). The real robot sees through its camera and ignores this."""

    async def halt(self) -> None:
        """End a walk normally: zero velocity, keeping the gait (StopMove would reset it)."""
        await self.move_velocity(0.0, 0.0, 0.0)

    @abstractmethod
    async def stop(self) -> None:
        """Stop all motion now. Idempotent; never changes pose (no standing up).

        Commands must reach the robot in the order they were sent: a Move() sent before
        stop() must never arrive after it (main.py cancels the run before calling stop())."""

    async def sleep(self, seconds: float) -> None:
        await asyncio.sleep(seconds)
