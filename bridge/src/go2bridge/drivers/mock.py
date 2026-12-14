"""Simulated Go2 for tests and practice mode.

The physics are simple, but they include what closed-loop moves have to cope with: the
robot speeds up and slows down gradually (a first-order lag of ``response_s``), so it
coasts a little after StopMove, like the real robot.

Fault switches let tests and rehearsals (``python -m go2bridge --mock --mock-fault ...``)
check how the executor reacts when something goes wrong.

Time: by default the simulation follows the real clock (``time_scale`` x faster), as practice
mode needs. With ``virtual_time=True`` its clock only moves when someone sleeps, so a run is
exactly repeatable and a pause of the test process (garbage collection, a busy computer)
cannot move the robot. Accuracy tests use that.
"""

from __future__ import annotations

import asyncio
import math
import time
from collections import deque

from .. import vision
from ..actions import STUNTS, STYLES, TRICKS, Action
from ..calibration import Calibration
from .base import SPORT_BUSY, ActionRefused, OnStart, RobotDriver, RobotStatus

# Approximate real durations (seconds) so practice mode feels like the robot. Tricks and
# stunts take their durations from actions.py, like the real driver.
POSE_SECONDS = {"stand_up": 1.5, "lie_down": 1.5, "sit": 2.0, "rise": 1.5, "recover": 3.0}
GAIT_SWITCH_SECONDS = 0.2   # e.g. walking -> running
HOP_SECONDS = 0.6           # a jump's flight: it covers Action.forward_m in this time

FAULTS = {
    "frozen_odometry": "odometry keeps arriving but never changes",
    "silent_odometry": "odometry stops arriving (like a pulled cable)",
    "blocked": "something is in the way: the robot cannot move",
    "slow_floor": "slippery floor: the robot only reaches 35% of its speed",
}


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# The colour cards in practice photos (vision.COLORS).
CARD_FILL = {"red": "#e53935", "yellow": "#fdd835", "green": "#43a047", "blue": "#1e88e5"}

class MockDriver(RobotDriver):
    def __init__(self, *, time_scale: float = 1.0, battery: float = 90.0,
                 pose: str = "lying", transport: str = "mock", response_s: float = 0.15,
                 odom_scale: float = 1.0, yaw_scale: float = 1.0, speed_factor: float = 1.0,
                 start_delay_s: float = 0.0, stop_reply_s: float = 0.0,
                 virtual_time: bool = False, fault: str | None = None) -> None:
        self.time_scale = time_scale
        self.virtual_time = virtual_time
        self._clock = 0.0                   # robot time when virtual_time is on
        self.transport = transport
        self.battery = battery
        self.pose = pose
        self.connected = True
        self.error_code = 0
        self.response_s = response_s        # time constant of speeding up / slowing down
        self.odom_scale = odom_scale        # odometry reports this x the true distance
        self.yaw_scale = yaw_scale          # ...and this x the true turn
        self.speed_factor = speed_factor    # true speed = commanded x this (slippery floor)
        self.start_delay_s = start_delay_s  # from rest, the robot ignores Move() this long
        self.stop_reply_s = stop_reply_s    # StopMove acts at once but its reply takes this long
        self.blocked = False                # something in the way: the robot cannot move
        # The gait the app selected (actions.STYLES). None: the robot's default gait, which it
        # goes back to after StopMove (research.md R13) and, to be safe, after any action.
        self._gait: str | None = None
        self._style: str | None = None      # the style the app chose (walk and slow share a gait)
        self.gait_calls: list[str] = []     # gait switches, kept apart from `calls` (tests)
        self.lights: int | None = None      # head light brightness 0-10 as last set
        self.refuse: dict[str, int] = {}    # SDK method -> error code the robot answers (tests)
        self.shown_color: str | None = None  # the colour card held up to it (show_color)
        # The simulator knows its own physics exactly: no scale error, coasting = response_s.
        self.calibration = Calibration.uniform(stop_lag=response_s, source="mock")
        self.x = self.y = self.yaw = 0.0    # true pose in the world (yaw wrapped to ±pi)
        self._yaw_total = 0.0               # true yaw, not wrapped (for yaw_scale)
        self._vel = (0.0, 0.0, 0.0)         # commanded body velocity
        self._actual = (0.0, 0.0, 0.0)      # actual body velocity (lags behind the command)
        self._t: float | None = None
        self._frozen: tuple[float, float, float] | None = None
        self._silent_since: float | None = None
        self._moving_since: float | None = None   # robot time of the first Move() from rest
        self.calls: list[str] = []          # action log for tests
        self.commands: deque[tuple[float, str]] = deque(maxlen=2000)  # (robot time, Move/StopMove)
        if fault:
            self.inject(fault)

    # --- faults -------------------------------------------------------------
    def inject(self, fault: str) -> None:
        if fault == "frozen_odometry":
            self.freeze_odometry()
        elif fault == "silent_odometry":
            self.silence_odometry()
        elif fault == "blocked":
            self.blocked = True
        elif fault == "slow_floor":
            self.speed_factor = 0.35
        else:
            raise ValueError(f"unknown fault {fault!r}, expected one of {sorted(FAULTS)}")

    def freeze_odometry(self) -> None:
        """Odometry keeps 'arriving' but repeats the current values from now on."""
        self._frozen = self._reported()

    def silence_odometry(self) -> None:
        """Odometry stops arriving: values freeze and odometry_age() grows."""
        self._frozen = self._reported()
        self._silent_since = self.now()

    # --- simulation -------------------------------------------------------
    def now(self) -> float:
        return self._clock if self.virtual_time else time.monotonic() * self.time_scale

    def _integrate(self) -> None:
        now = self.now()
        if self._t is not None and now > self._t:
            self._step(now - self._t)
        self._t = now

    def _step(self, dt: float) -> None:
        waiting = (self._moving_since is not None
                   and self.now() - self._moving_since < self.start_delay_s)
        if self.blocked or waiting:
            target = (0.0, 0.0, 0.0)
        else:
            target = tuple(c * self.speed_factor for c in self._vel)
        tau = self.response_s
        if tau > 0:
            # v(t) = target + (v0 - target) * exp(-t / tau), integrated exactly over dt
            decay = math.exp(-dt / tau)
            disp = [tg * dt + (v0 - tg) * tau * (1.0 - decay) for v0, tg in zip(self._actual, target)]
            self._actual = tuple(tg + (v0 - tg) * decay for v0, tg in zip(self._actual, target))
        else:
            disp = [tg * dt for tg in target]
            self._actual = target
        dx, dy, dyaw = disp
        heading = self.yaw + dyaw / 2         # midpoint heading for the body -> world rotation
        c, s = math.cos(heading), math.sin(heading)
        self.x += dx * c - dy * s
        self.y += dx * s + dy * c
        self._yaw_total += dyaw
        self.yaw = _wrap(self.yaw + dyaw)

    def _reported(self) -> tuple[float, float, float]:
        """What the robot's own odometry would say (with its scale errors)."""
        return (self.x * self.odom_scale, self.y * self.odom_scale,
                _wrap(self._yaw_total * self.yaw_scale))

    async def sleep(self, seconds: float) -> None:
        if self.virtual_time:
            self._integrate()               # the physics up to now, then jump the clock
            self._clock += max(seconds, 0.0)
            await asyncio.sleep(0)          # still let other tasks run
        else:
            await asyncio.sleep(seconds / self.time_scale)

    async def _act(self, name: str, seconds: float, end_pose: str | None) -> None:
        self.calls.append(name)
        self._integrate()
        self._vel = (0.0, 0.0, 0.0)
        before = self.pose
        self.pose = "moving" if end_pose != before else before
        try:
            await self.sleep(seconds)
        finally:
            self.pose = end_pose or before

    # --- RobotDriver --------------------------------------------------------
    def status(self) -> RobotStatus:
        x, y, yaw = self.odometry()
        return RobotStatus(
            connection="connected" if self.connected else "disconnected",
            transport=self.transport,
            battery_percent=self.battery if self.connected else None,
            pose=self.pose,
            error_code=self.error_code,
            odom={"x": x, "y": y, "yaw": yaw},
            style=self.style,
            lights=self.lights,
        )

    @property
    def style(self) -> str | None:
        """The walking style the app selected, or None for the robot's default."""
        return self._style

    def odometry(self) -> tuple[float, float, float]:
        self._integrate()
        return self._frozen if self._frozen is not None else self._reported()

    def odometry_age(self) -> float:
        return 0.0 if self._silent_since is None else self.now() - self._silent_since

    async def stand_up(self) -> None:
        await self._pose("stand_up", "StandUp", "standing")

    async def lie_down(self) -> None:
        await self._pose("lie_down", "StandDown", "lying")

    async def sit(self) -> None:
        await self._pose("sit", "Sit", "sitting")

    async def rise(self) -> None:
        await self._pose("rise", "RiseSit", "standing")

    async def recover(self) -> None:
        await self._pose("recover", "RecoveryStand", "standing")

    async def _pose(self, name: str, sdk: str, end_pose: str) -> None:
        if sdk in self.refuse:
            raise ActionRefused(sdk, self.refuse[sdk])
        if sdk in ("Sit", "RiseSit") and self.pose in ("lying", "damping"):
            # Like the real robot: sent while it was lying, both were refused (2026-11-05).
            raise ActionRefused(sdk, SPORT_BUSY)
        await self._act(name, POSE_SECONDS[name], end_pose)

    async def trick(self, name: str, on_start: OnStart | None = None) -> None:
        if name not in TRICKS:
            raise ValueError(name)
        await self._perform(f"trick:{name}", TRICKS[name], on_start)

    async def stunt(self, name: str) -> None:
        if name not in STUNTS:
            raise ValueError(name)
        await self._perform(f"stunt:{name}", STUNTS[name])

    async def _perform(self, label: str, action: Action, on_start: OnStart | None = None) -> None:
        """A trick or stunt. The pose is left alone, so the remote can still change it meanwhile."""
        if action.sdk in self.refuse:
            raise ActionRefused(action.sdk, self.refuse[action.sdk])
        self.calls.append(label)
        if on_start is not None:
            await on_start()
        self._integrate()
        self._vel = (0.0, 0.0, 0.0)
        self._gait = self._style = None
        try:
            if action.forward_m:                # a jump: fly forward, then land and recover
                self._vel = (action.forward_m / HOP_SECONDS, 0.0, 0.0)
                await self.sleep(HOP_SECONDS)
                self._integrate()
                self._vel = (0.0, 0.0, 0.0)
                await self.sleep(action.seconds - HOP_SECONDS)
            elif action.dance:                  # our dances: the steps move it a little
                lights_before = self.lights
                try:
                    for kind, value, seconds in action.dance:
                        self._integrate()
                        self._vel = value if kind == "step" else (0.0, 0.0, 0.0)
                        if kind == "lights":
                            self.lights = value         # the eyes glow on the practice grid
                        else:
                            await self.sleep(TRICKS[value].seconds if kind == "trick"
                                             else seconds)
                finally:
                    self.lights = lights_before
            else:
                await self.sleep(action.seconds)
        finally:
            self._integrate()
            self._vel = (0.0, 0.0, 0.0)
            if action.held:                     # like HandStand(False): back on four legs
                self.calls.append(f"{label}:off")
        if action.ends_down:                    # e.g. wallow: it ends lying on the floor
            self.pose = "lying"

    async def set_lights(self, level: int) -> None:
        if "SetBrightness" in self.refuse:
            raise ActionRefused("SetBrightness", self.refuse["SetBrightness"])
        self.calls.append(f"lights:{level}")
        self.lights = level

    async def photo(self) -> tuple[bytes, str]:
        """The practice robot's "camera": a drawing of the practice grid with its position, and
        the colour card held up to it, if any."""
        if "GetImageSample" in self.refuse:
            raise ActionRefused("GetImageSample", self.refuse["GetImageSample"])
        self.calls.append("photo")
        x, y, yaw = self.odometry()
        card = (f'<rect x="250" y="40" width="140" height="190" rx="12" '
                f'fill="{CARD_FILL[self.shown_color]}" stroke="#1f2a44" stroke-width="4"/>'
                if self.shown_color else
                '<text x="320" y="120" font-size="64" text-anchor="middle">📸🐕</text>')
        svg = (
            '<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" viewBox="0 0 640 360">'
            '<rect width="640" height="360" fill="#cfe8ff"/>'
            '<rect y="200" width="640" height="160" fill="#e9f5e1"/>'
            '<path d="M0 200 H640" stroke="#9cc59c" stroke-width="4"/>'
            f'{card}'
            '<text x="320" y="290" font-size="26" text-anchor="middle" font-family="Helvetica" '
            f'fill="#1f2a44">Practice photo at x {x:+.2f} m, y {y:+.2f} m, '
            f'facing {round(math.degrees(yaw))}°</text></svg>')
        return svg.encode(), "image/svg+xml"

    async def look(self) -> dict[str, float]:
        """The practice robot sees the colour card held up to it (show_color), all of it."""
        if "GetImageSample" in self.refuse:
            raise ActionRefused("GetImageSample", self.refuse["GetImageSample"])
        return {name: (0.5 if name == self.shown_color else 0.0) for name in vision.COLORS}

    def show_color(self, color: str | None) -> None:
        self.shown_color = color

    async def set_style(self, style: str) -> bool:
        wanted = STYLES[style]
        if self._gait == wanted.gait:
            self._style = style
            return False
        if wanted.gait in self.refuse:
            raise ActionRefused(wanted.gait, self.refuse[wanted.gait])
        self.gait_calls.append(style)
        await self.sleep(GAIT_SWITCH_SECONDS)
        self._gait, self._style = wanted.gait, style
        return True

    async def obstacle_ahead(self) -> float | None:
        """The practice robot has no lidar and nothing is ever in its way."""
        return math.inf

    async def move_velocity(self, vx: float, vy: float, vyaw: float) -> None:
        self._integrate()
        self.commands.append((self.now(), "Move"))
        if self._vel == (0.0, 0.0, 0.0) and (vx or vy or vyaw):
            self._moving_since = self.now()
        self._vel = (vx, vy, vyaw)
        if self.pose == "standing" and (vx or vy or vyaw):
            self.pose = "moving"
        elif self.pose == "moving" and not (vx or vy or vyaw):
            self.pose = "standing"          # a walk ended with zero velocity (executor.halt)

    async def stop(self) -> None:
        self._integrate()
        self.commands.append((self.now(), "StopMove"))
        self._vel = (0.0, 0.0, 0.0)
        self._moving_since = None
        self._gait = self._style = None     # StopMove puts the robot back in its default gait
        if self.pose == "moving":
            self.pose = "standing"
        if self.stop_reply_s:
            await self.sleep(self.stop_reply_s)     # like the SDK waiting for the robot's reply
