"""Runs a validated program on a RobotDriver, emitting block events (research.md R6/R7)."""

from __future__ import annotations

import logging
import math
import random
import time
from collections import deque
from dataclasses import dataclass
from typing import Awaitable, Callable

from . import config, values, vision
from .actions import DEFAULT_STYLE, LIGHTS, STUNTS, STYLES, TRICKS
from .drivers.base import ActionRefused, RobotDriver
from .safety import can_run

log = logging.getLogger(__name__)

Emit = Callable[[dict], Awaitable[None]]
Odom = tuple[float, float, float]
PhotoSink = Callable[[bytes, str], Awaitable[str]]     # (data, media type) -> URL to show it


class SoundPort:
    """Where the sound blocks go: the editor plays the sounds (main.py / ui/src/sounds.ts).
    Volume and effects arrive as absolute numbers, already in range."""

    async def play(self, sound: str, until_done: bool) -> None: ...
    async def stop(self) -> None: ...
    async def set_volume(self, percent: float) -> None: ...
    async def set_effect(self, effect: str, value: float) -> None: ...
    async def clear_effects(self) -> None: ...


class RunEnded(Exception):
    """Ends a run early with a status other than 'finished'."""

    def __init__(self, status: str, reason: str) -> None:
        super().__init__(reason)
        self.status = status
        self.reason = reason


@dataclass
class MoveResult:
    """What one closed-loop move did, in odometry units (m or rad). scripts/calibrate.sh uses it."""

    target: float           # progress the executor aimed for (after calibration)
    at_stop: float          # progress when the robot was told to stop
    speed_at_stop: float    # measured speed at that moment (m/s or rad/s)
    final: float            # progress once the robot stood still again
    start_delay: float      # seconds from the first command until the robot was clearly moving
    settle_time: float      # seconds from the stop until the robot stood still


# Direction of each walk in the robot's body frame. The speed comes from the style (walking,
# running, AI: actions.STYLES).
_MOVE_AXES = {
    "forward": (1.0, 0.0),
    "backward": (-1.0, 0.0),
    "left": (0.0, 1.0),
    "right": (0.0, -1.0),
}


# Poses the executor stands the robot up from, if the program (or the start position) put it
# there. Damping counts: our robot's firmware reports it after StandDown (research.md R8).
_DOWN = ("lying", "sitting", "damping")


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Executor:
    def __init__(self, driver: RobotDriver, emit: Emit, run_id: str,
                 time_cap: float = config.RUN_TIME_CAP_S,
                 on_photo: PhotoSink | None = None, music_on: bool = True,
                 sounds: SoundPort | None = None) -> None:
        self.driver = driver
        self.emit = emit
        self.run_id = run_id
        self.time_cap = time_cap
        self.on_photo = on_photo        # saves a photo from the "take a photo" block
        self.music_on = music_on        # the editor's 🔊 button: the dances' music
        self.random = random.Random()   # the "% chance" condition (tests seed it)
        self.style = DEFAULT_STYLE      # walking, running or AI ("switch to ... mode" block)
        self._started = time.monotonic()
        # Who put the robot down? The executor stands a lying or sitting robot up before a
        # move, but only if the program (or the start position) put it there. If it lies or
        # sits down by itself during the run (the remote, a low battery), that is an outside
        # stop: the run ends instead of standing the robot up again.
        self._may_stand = driver.status().pose in _DOWN
        self._armed = False     # robot seen standing since the last pose change / trick
        self._near_since: float | None = None   # "something ahead" while walking: since when
        self._seen: list[str] | None = None     # colours the camera saw at the last check
        self.sounds = sounds
        self._variables: dict = {}
        self._volume = float(config.VOLUME_RANGE[1])
        self._effects = {name: 0.0 for name in config.EFFECT_RANGES}
        self.scope = values.Scope(
            variables=self._variables,
            timer=lambda: time.monotonic() - self._started,
            battery=lambda: self.driver.status().battery_percent or 0.0,
            random=lambda: self.random.random())

    async def run(self, program: dict) -> None:
        self._started = time.monotonic()
        self._seen = None
        self._may_stand = self.driver.status().pose in _DOWN
        self._armed = False
        await self.driver.set_avoidance(True)       # every run starts with obstacle avoidance on
        # Every run starts in walking mode, whatever the last run left the robot in. The gait
        # is selected before the first move, not here.
        self.style = DEFAULT_STYLE
        self._variables.clear()             # a run starts with no variables (they read as 0)
        self._volume = float(config.VOLUME_RANGE[1])
        self._effects = {name: 0.0 for name in config.EFFECT_RANGES}
        if self.sounds is not None:
            await self.sounds.set_volume(self._volume)
            await self.sounds.clear_effects()
        await self._block(program["body"])

    # --- helpers --------------------------------------------------------------
    def _check(self) -> None:
        if time.monotonic() - self._started > self.time_cap:
            raise RunEnded("stopped", "time_limit")
        st = self.driver.status()
        ok, reason = can_run(st, running=True)
        if not ok:
            log.warning("Run ended: %s (robot status %s)", reason, st)
            raise RunEnded("failed", reason or "not_connected")
        if st.pose in ("standing", "moving"):
            self._armed, self._may_stand = True, False
        elif st.pose == "damping" and not self._may_stand:
            # Motors off, but the program did not put the robot down: the remote's emergency
            # stop. The run ends and the robot is not stood up again in this run. (Some
            # firmware also reports damping after a programmed lie-down: research.md R8.)
            log.warning("Robot was damped during the run (the remote) - stopping")
            raise RunEnded("stopped", "robot_damped")
        elif st.pose in ("lying", "sitting") and self._armed:
            log.warning("Robot went %s during the run without the program asking - stopping",
                        st.pose)
            raise RunEnded("stopped", "pose_changed")

    def _check_odometry(self) -> None:
        age = self.driver.odometry_age()
        if age > config.ODOM_STALE_S:
            log.warning("No fresh odometry for %.2f s during a move - stopping", age)
            raise RunEnded("failed", "no_robot_data")

    async def _ensure_standing(self) -> None:
        pose = self.driver.status().pose
        if pose in ("lying", "damping"):
            if not self._may_stand:      # it was standing in this run, so someone put it down
                log.warning("Robot is lying but the program did not lie it down - stopping")
                raise RunEnded("stopped", "pose_changed")
            self._armed = False
            await self._steps("stand up", [self.driver.stand_up])
        elif pose == "sitting":         # tricks such as "hello" may end close to sitting
            self._armed = False
            await self._steps("get up", [self.driver.rise])

    async def _pose(self, target: str) -> None:
        """Take the robot to a pose from whatever pose it is in, the way moves stand it up
        first. The robot sits and lies down from standing, and RiseSit gets it up only from
        sitting: sent while it was lying, Sit and RiseSit were refused (4201) and the robot
        stayed down while the program went on (seen 2026-11-05)."""
        d = self.driver
        pose = d.status().pose
        up, down = pose in ("standing", "moving"), pose in ("lying", "damping")
        if target in ("stand_up", "rise"):
            steps = [d.rise] if pose == "sitting" else [] if up else [d.stand_up]
        elif target == "sit":
            steps = [] if pose == "sitting" else ([] if up else [d.stand_up]) + [d.sit]
        elif target == "lie_down":
            steps = [] if down else ([d.rise] if pose == "sitting" else []) + [d.lie_down]
        else:                           # "recover": get up after a fall
            steps = [] if up else [d.recover]
        await self._steps(target, steps)

    async def _steps(self, what: str, steps: list[Callable[[], Awaitable[None]]]) -> None:
        """Pose commands in order. A refusal ends the run, so the program never goes on as if
        the robot had moved when it had not."""
        try:
            for step in steps:
                await step()
        except ActionRefused as e:
            log.warning("The robot refused to %s: %s", what.replace("_", " "), e)
            raise RunEnded("failed", e.reason) from e

    async def _block(self, stmts: list[dict]) -> None:
        for s in stmts:
            await self._stmt(s)

    async def _stmt(self, s: dict) -> None:
        self._check()
        await self.emit({"type": "block_started", "runId": self.run_id, "blockId": s["id"]})
        op = s["op"]
        if op == "move":
            await self.move(s["direction"], await self._num(s, "steps") * config.STEP_METERS)
        elif op == "turn":
            sign = 1.0 if s["direction"] == "left" else -1.0
            await self.turn(sign * math.radians(await self._num(s, "degrees")))
        elif op == "style":
            self.style = s["style"]
            await self._ensure_standing()
            await self._ensure_style()
        elif op == "pose":
            self._armed = False
            if s["pose"] in ("lie_down", "sit"):
                self._may_stand = True
            await self._pose(s["pose"])
        elif op in ("trick", "stunt"):
            await self._ensure_standing()
            self._armed = False          # tricks and stunts pass through other poses
            music = TRICKS[s[op]].music if op == "trick" else None
            if music:
                # A dance with music from its first beat (research.md R19): the robot's own
                # speaker plays it if it can, else the editor (the computer's speaker).
                on_robot = []

                async def started() -> None:
                    if self.music_on and await self.driver.play_music(music):
                        on_robot.append(True)
                    await self._music(s["id"], music, "play", bool(on_robot))

                try:
                    await self._act(lambda name: self.driver.trick(name, on_start=started),
                                    s[op])
                finally:
                    if on_robot:
                        await self.driver.stop_music()
                await self._music(s["id"], music, "stop", bool(on_robot))
            else:
                action = self.driver.trick if op == "trick" else self.driver.stunt
                await self._act(action, s[op])
            if (TRICKS if op == "trick" else STUNTS)[s[op]].ends_down:
                self._may_stand = True   # it may end lying down (wallow): stand up for the next
        elif op == "wait":
            await self.driver.sleep(await self._num(s, "seconds"))
        elif op == "repeat":
            for _ in range(int(await self._num(s, "times"))):
                await self._block(s["body"])
        elif op == "forever":
            while True:
                await self._block(s["body"])
                await self.driver.sleep(0.05)   # yield even if body is empty
                self._check()
        elif op == "if_battery_low":
            if await self._test({"kind": "battery_low"}):
                await self._block(s["body"])
        elif op == "if":
            await self._block(s["body"] if await self._test(s["cond"]) else s.get("else", []))
        elif op == "repeat_until":
            while not await self._test(s["cond"]):
                await self._block(s["body"])
                await self.driver.sleep(0.05)   # yield even if body is empty
                self._check()
        elif op == "wait_until":
            while not await self._test(s["cond"]):
                await self.driver.sleep(0.1)
                self._check()
        elif op == "lights":
            await self._act(self.driver.set_lights, LIGHTS[s["level"]])
        elif op == "blink":
            before = self.driver.status().lights
            for _ in range(int(await self._num(s, "times"))):
                await self._act(self.driver.set_lights, LIGHTS["bright"])
                await self.driver.sleep(config.BLINK_S)
                await self._act(self.driver.set_lights, LIGHTS["off"])
                await self.driver.sleep(config.BLINK_S)
            if before:
                await self._act(self.driver.set_lights, before)
        elif op == "photo":
            await self._photo(s["id"])
        elif op == "avoidance":
            await self.driver.set_avoidance(bool(s["on"]))
        elif op == "walk_until":
            await self.walk_until(s["direction"], s["cond"])
        elif op == "circle":
            await self.circle(s["direction"])
        elif op == "curve":
            await self.curve(s)
        elif op == "set_var":
            self._variables[s["name"]] = values.evaluate(s["value"], self.scope)
        elif op == "change_var":
            self._variables[s["name"]] = values.finite(
                values.to_num(self._variables.get(s["name"], 0.0)) + values.to_num(values.evaluate(s["by"], self.scope)))
        elif op.startswith("sound_"):
            await self._sound(s)
        await self.emit({"type": "block_finished", "runId": self.run_id, "blockId": s["id"]})

    # --- values and sounds -----------------------------------------------------------------
    async def _num(self, s: dict, field: str) -> float:
        """A number field of a block, computed if it holds a value, and clamped to the block's
        limits like `program.prepare` clamps typed numbers (a computed number is only known now)."""
        raw = values.to_num(values.evaluate(s[field], self.scope))
        limits = config.LIMITS.get((s["op"], field))
        if limits is None:
            return raw
        lo, hi = limits
        new = min(hi, max(lo, raw))
        if (s["op"], field) in config.INTEGER_FIELDS:
            new = float(values.round_half_up(new))
        if new != raw and isinstance(s[field], dict):
            await self.emit({"type": "warning", "runId": self.run_id, "blockId": s["id"], "key": "value_clamped",
                             "detail": {"field": field, "from": _plain(raw), "to": _plain(new)}})
        return new

    async def _sound(self, s: dict) -> None:
        """The sound blocks: volume and effects are kept in range here, the editor plays."""
        if self.sounds is None:
            return
        op = s["op"]
        if op == "sound_play":
            await self.sounds.play(s["sound"], False)
        elif op == "sound_play_done":
            await self.sounds.play(s["sound"], True)
        elif op == "sound_stop":
            await self.sounds.stop()
        elif op in ("sound_set_volume", "sound_change_volume"):
            n = values.to_num(values.evaluate(s["value"], self.scope))
            lo, hi = config.VOLUME_RANGE
            self._volume = min(hi, max(lo, n if op == "sound_set_volume" else self._volume + n))
            await self.sounds.set_volume(self._volume)
        elif op in ("sound_set_effect", "sound_change_effect"):
            n = values.to_num(values.evaluate(s["value"], self.scope))
            lo, hi = config.EFFECT_RANGES[s["effect"]]
            cur = self._effects[s["effect"]]
            self._effects[s["effect"]] = min(hi, max(lo, n if op == "sound_set_effect" else cur + n))
            await self.sounds.set_effect(s["effect"], self._effects[s["effect"]])
        elif op == "sound_clear_effects":
            self._effects = {name: 0.0 for name in config.EFFECT_RANGES}
            await self.sounds.clear_effects()

    # --- conditions and photos (research.md R15) ------------------------------------
    async def _test(self, cond: dict) -> bool:
        """A condition block: battery low, a % chance, the robot's pose, a colour the camera
        sees, or not <condition>."""
        kind = cond["kind"]
        if kind == "not":
            return not await self._test(cond["cond"])
        if kind == "sees_color":
            return cond["color"] in await self._look()
        if kind == "obstacle_ahead":
            # It must stay there for LIDAR_CONFIRM_S: someone running across the robot's path
            # is not an obstacle.
            if not await self._near_now(cond):
                return False
            end = self.driver.now() + config.LIDAR_CONFIRM_S
            while self.driver.now() < end:
                await self.driver.sleep(0.1)
                self._check()
                if not await self._near_now(cond):
                    return False
            return True
        if kind == "and":
            return await self._test(cond["a"]) and await self._test(cond["b"])
        if kind == "or":
            return await self._test(cond["a"]) or await self._test(cond["b"])
        if kind in ("cmp", "contains", "between", "divisible", "bool"):
            return values.test(cond, self.scope)
        if kind == "chance":
            percent = values.to_num(values.evaluate(cond["percent"], self.scope))
            return self.random.random() * 100 < min(100.0, max(0.0, percent))
        st = self.driver.status()
        if kind == "battery_low":
            return st.battery_percent is not None and st.battery_percent < config.BATTERY_LOW
        if kind == "pose":
            poses = {"lying": ("lying", "damping"), "sitting": ("sitting",),
                     "standing": ("standing", "moving")}[cond["pose"]]
            return st.pose in poses
        raise ValueError(f"unknown condition {kind!r}")

    async def _music(self, block_id: str, track: str, action: str, on_robot: bool) -> None:
        """Tell the editor a dance's music starts or ends, and where it plays: on the robot,
        or by the editor itself (which also ends it when the run ends)."""
        await self.emit({"type": "music", "runId": self.run_id, "blockId": block_id,
                         "track": track, "action": action,
                         "where": "robot" if on_robot else "editor"})

    async def _look(self) -> list[str]:
        """The colours the camera sees now (research.md R16). The editor hears when they change,
        so kids can see what the robot sees."""
        try:
            shares = await self.driver.look()
        except ActionRefused as e:
            log.warning("The robot's camera did not answer: %s", e)
            raise RunEnded("failed", "camera_unavailable") from e
        colors = vision.seen(shares)
        if colors != self._seen:
            self._seen = colors
            log.info("Camera: %s; sees %s", ", ".join(f"{name} {share:.0%}"
                                                     for name, share in shares.items()),
                     ", ".join(colors) or "no colour")
            await self.emit({"type": "seen", "runId": self.run_id, "colors": colors})
        return colors

    async def _photo(self, block_id: str) -> None:
        try:
            data, media_type = await self.driver.photo()
        except ActionRefused as e:
            log.warning("The robot's camera did not answer: %s", e)
            raise RunEnded("failed", "camera_unavailable") from e
        if self.on_photo is not None:
            url = await self.on_photo(data, media_type)
            await self.emit({"type": "photo", "runId": self.run_id, "blockId": block_id,
                             "url": url})

    # --- tricks, stunts and styles (research.md R13) -----------------------------------
    async def _act(self, action: Callable[[str], Awaitable[None]], name: str) -> None:
        try:
            await action(name)
        except ActionRefused as e:
            log.warning("The robot refused %s: %s", name, e)
            raise RunEnded("failed", e.reason) from e

    async def _ensure_style(self) -> None:
        """Select the run's gait (walking, running, AI). The robot drops it after StopMove and
        maybe after tricks, so this runs before every move; it costs nothing if it is set."""
        try:
            if await self.driver.set_style(self.style):
                self._armed = False      # HW-CHECK: the robot may change pose while switching
        except ActionRefused as e:
            log.warning("The robot refused %s mode: %s", self.style, e)
            raise RunEnded("failed", e.reason) from e

    # --- closed-loop moves (research.md R7) ------------------------------------------
    async def _near_now(self, cond: dict) -> bool:
        """Is something within the distance of a "something ahead" check right now (one look)?"""
        within = min(config.LIDAR_MAX_RANGE_M,
                     max(0.1, values.to_num(values.evaluate(cond["meters"], self.scope))))
        d = await self.driver.obstacle_ahead()
        if d is None:
            raise RunEnded("failed", "no_lidar")           # no map: do not guess
        return d <= within

    async def _near_held(self, cond: dict) -> bool:
        """The same check while the robot walks: it must not pause the walk, so it does not
        wait. True once something has been there for LIDAR_CONFIRM_S without a break."""
        if not await self._near_now(cond):
            self._near_since = None
            return False
        t = self.driver.now()
        if self._near_since is None:
            self._near_since = t
        return t - self._near_since >= config.LIDAR_CONFIRM_S

    async def walk_until(self, direction: str, cond: dict) -> MoveResult:
        """Walk until the check is true (or WALK_UNTIL_MAX_M, whichever comes first)."""
        await self._ensure_standing()
        await self._ensure_style()
        forward, side, _ = STYLES[self.style].speeds
        ax, ay = _MOVE_AXES[direction]
        vx, vy = ax * forward, ay * side
        cal = self.driver.calibration.get(direction)
        x0, y0, _ = self._start_odometry()
        self._near_since = None

        def progress(o: Odom) -> float:
            return math.hypot(o[0] - x0, o[1] - y0)

        return await self._drive(direction, (vx, vy, 0.0), math.hypot(vx, vy),
                                 config.WALK_UNTIL_MAX_M / cal.scale, cal.stop_lag, progress,
                                 until=(lambda: self._near_held(cond)) if cond.get("kind") == "obstacle_ahead"
                                 else (lambda: self._test(cond)))

    async def move(self, direction: str, distance: float) -> MoveResult:
        """Walk `distance` real metres forward, backward, left or right."""
        await self._ensure_standing()
        await self._ensure_style()
        forward, side, _ = STYLES[self.style].speeds
        ax, ay = _MOVE_AXES[direction]
        vx, vy = ax * forward, ay * side
        cal = self.driver.calibration.get(direction)
        x0, y0, _ = self._start_odometry()

        # Straight-line distance from the start. It does not depend on how the odometry
        # frame is rotated relative to the IMU yaw, which is not verified on the robot yet.
        def progress(o: Odom) -> float:
            return math.hypot(o[0] - x0, o[1] - y0)

        return await self._drive(direction, (vx, vy, 0.0), math.hypot(vx, vy),
                                 distance / cal.scale, cal.stop_lag, progress)

    async def turn(self, angle: float) -> MoveResult:
        """Turn on the spot by `angle` real radians (positive = left)."""
        await self._ensure_standing()
        await self._ensure_style()
        yaw_speed = STYLES[self.style].speeds[2]
        kind = "turn_left" if angle > 0 else "turn_right"
        sign = 1.0 if angle > 0 else -1.0
        cal = self.driver.calibration.get(kind)
        last = self._start_odometry()[2]
        turned = 0.0

        # Yaw accumulated in the commanded direction. Turning the wrong way counts as no
        # progress, so the stall check catches a sign mix-up instead of spinning on.
        def progress(o: Odom) -> float:
            nonlocal last, turned
            turned += _wrap(o[2] - last)
            last = o[2]
            return turned * sign

        return await self._drive(kind, (0.0, 0.0, sign * yaw_speed), yaw_speed,
                                 abs(angle) / cal.scale, cal.stop_lag, progress)

    async def circle(self, direction: str) -> MoveResult:
        """Walk a full circle (0.5 m radius): forward and turning together until it has turned
        360°, measured like a turn."""
        await self._ensure_standing()
        await self._ensure_style()
        sign = 1.0 if direction == "left" else -1.0
        kind = "turn_left" if sign > 0 else "turn_right"
        cal = self.driver.calibration.get(kind)
        last = self._start_odometry()[2]
        turned = 0.0

        def progress(o: Odom) -> float:
            nonlocal last, turned
            turned += _wrap(o[2] - last)
            last = o[2]
            return turned * sign

        return await self._drive(f"circle_{direction}",
                                 (config.CIRCLE_SPEED, 0.0, sign * config.CIRCLE_YAW),
                                 config.CIRCLE_YAW, 2 * math.pi / cal.scale, cal.stop_lag, progress)

    async def curve(self, s: dict) -> MoveResult | None:
        """Walk along y = f(x) for x from `from` to `to` (both in steps; the function is a value
        that reads the variable x), the shape starting where the robot stands. The robot keeps facing forward and walks forward at a steady
        speed while its sideways speed follows the slope of the curve, corrected by how far off
        the curve it is (odometry). It slows down for a steep curve so the sideways speed stays
        within the style's limit, and stops the run if it gets far off the curve."""
        lo = await self._num(s, "from")
        hi = await self._num(s, "to")
        if hi - lo > config.CURVE_MAX_STEPS:
            hi = lo + config.CURVE_MAX_STEPS
            await self.emit({"type": "warning", "runId": self.run_id, "blockId": s["id"], "key": "value_clamped",
                             "detail": {"field": "to", "from": _plain(await self._num(s, "to")), "to": _plain(hi)}})
        if hi <= lo:
            return None
        await self._ensure_standing()
        await self._ensure_style()
        step = config.STEP_METERS

        def raw(x: float) -> float:
            self.scope.curve_x = x
            try:
                return values.to_num(values.evaluate(s["fn"], self.scope))
            finally:
                self.scope.curve_x = 0.0

        start = raw(lo)

        def f(x: float) -> float:
            """How far sideways (steps) the curve is from where it starts, at x (steps), held to
            +-CURVE_MAX_Y: the shape starts where the robot stands, whatever f(from) is."""
            return min(config.CURVE_MAX_Y, max(-config.CURVE_MAX_Y, raw(x) - start))

        def slope(x: float) -> float:
            h = config.CURVE_SLOPE_H
            m = (f(x + h) - f(x - h)) / (2 * h)
            return min(config.CURVE_MAX_SLOPE, max(-config.CURVE_MAX_SLOPE, m))

        forward, side, _ = STYLES[self.style].speeds
        steepest = max(abs(slope(lo + (hi - lo) * i / config.CURVE_SAMPLES)) for i in range(config.CURVE_SAMPLES + 1))
        vx = min(forward, side / steepest) if steepest > 0 else forward     # the sideways speed stays <= side
        cal = self.driver.calibration.get("forward")
        x0, y0, yaw0 = self._start_odometry()
        cos0, sin0 = math.cos(yaw0), math.sin(yaw0)

        def where(o: Odom) -> tuple[float, float]:
            """Forward and sideways metres from the start, in the robot's start direction."""
            dx, dy = o[0] - x0, o[1] - y0
            return dx * cos0 + dy * sin0, -dx * sin0 + dy * cos0

        def progress(o: Odom) -> float:
            return where(o)[0]

        def steer() -> tuple[float, float, float]:
            o = self.driver.odometry()
            if not _finite(o):
                return vx, 0.0, 0.0
            px, py = where(o)
            x = lo + px / step
            off = f(x) * step - py
            if abs(off) > config.CURVE_MAX_OFF_M:
                raise RunEnded("failed", "robot_stuck")             # far from the curve: not getting anywhere
            vy = vx * slope(x) + config.CURVE_GAIN * off
            return vx, min(side, max(-side, vy)), 0.0

        return await self._drive("curve", (vx, 0.0, 0.0), vx, (hi - lo) * step / cal.scale, cal.stop_lag,
                                 progress, steer)

    def _start_odometry(self) -> Odom:
        """Odometry at the start of a move. Never move on data that is stale or not a number."""
        self._check_odometry()
        o = self.driver.odometry()
        if not _finite(o):
            log.warning("Odometry is not a number (%s) - not moving", o)
            raise RunEnded("failed", "no_robot_data")
        return o

    async def _drive(self, kind: str, cmd: tuple[float, float, float], speed: float,
                     target: float, stop_lag: float, progress: Callable[[Odom], float],
                     steer: Callable[[], tuple[float, float, float]] | None = None,
                     until: Callable[[], Awaitable[bool]] | None = None) -> MoveResult:
        """Stream Move() at CONTROL_HZ until odometry shows the target is reached.

        - Stops early by the distance the robot coasts after it is told to stop (speed x
          stop_lag), so it ends on the target, not past it. When that moment falls between
          two control ticks, it sleeps until exactly then instead of stopping up to a tick
          (50 ms) late.
        - Stops the run ("robot_stuck") if, in any STALL_WINDOW_S, the robot covers less than
          STALL_MIN_FRACTION of what its speed should cover: blocked, or odometry not
          updating. Without this check a frozen reading would keep it walking until the timeout.
        - Stops the run ("robot_stuck") if the move takes much longer than expected.
        - Stops the run ("no_robot_data") if odometry stops arriving, or is not a number
          (NaN/inf) for longer than ODOM_STALE_S. Single bad readings are skipped.
        """
        d = self.driver
        period = 1.0 / config.CONTROL_HZ
        if target <= 0:
            return MoveResult(target, 0.0, 0.0, 0.0, 0.0, 0.0)
        start = d.now()
        # The start grace is in the timeout too, or raising it would not help short moves.
        timeout = (target / speed * config.MOVE_TIMEOUT_FACTOR + 1.0
                   + config.STALL_START_GRACE_S)
        min_gain = config.STALL_MIN_FRACTION * speed * config.STALL_WINDOW_S
        mark, deadline = 0.0, start + config.STALL_WINDOW_S + config.STALL_START_GRACE_S
        recent: deque[tuple[float, float]] = deque([(start, 0.0)])
        started_at: float | None = None
        bad_since: float | None = None
        p = v = 0.0
        arrived = False
        try:
            while True:
                self._check()
                self._check_odometry()
                await d.move_velocity(*(steer() if steer is not None else cmd))
                await d.sleep(period)
                t = d.now()
                o = d.odometry()
                if not _finite(o):
                    bad_since = t if bad_since is None else bad_since
                    if t - bad_since > config.ODOM_STALE_S:
                        log.warning("%s: odometry not a number for %.2f s (%s) - stopping",
                                    kind, t - bad_since, o)
                        raise RunEnded("failed", "no_robot_data")
                    continue
                bad_since = None
                p = progress(o)
                v = _measured_speed(recent, t, p, speed)
                if until is not None and await until():
                    break                       # the check came true: stop here
                if started_at is None and p >= 0.1 * speed:
                    started_at = t
                remaining = target - v * stop_lag - p    # still to go before stopping
                if remaining <= 0:
                    break
                # Due before the next tick: sleep until exactly then. Never longer than one
                # period, because Move() must be re-sent every period while walking.
                if v > 0 and remaining < v * period:
                    await d.sleep(remaining / v)
                    t, o = d.now(), d.odometry()
                    if _finite(o):      # progress and speed at the moment of stopping
                        p = progress(o)
                        v = _measured_speed(recent, t, p, speed)
                    break
                if p - mark >= min_gain:
                    mark, deadline = p, t + config.STALL_WINDOW_S
                elif t >= deadline:
                    log.warning("%s: robot not getting anywhere (%.3f of %.3f after %.1f s, "
                                "needed +%.3f since %.3f) - stopping", kind, p, target, t - start,
                                min_gain, mark)
                    raise RunEnded("failed", "robot_stuck")
                if t - start >= timeout:
                    log.warning("%s: took longer than %.1f s (%.3f of %.3f) - stopping",
                                kind, timeout, p, target)
                    raise RunEnded("failed", "robot_stuck")
            arrived = True
        finally:
            # Arrived: zero velocity, which keeps the gait (running mode lasts for the next
            # move). Anything else (STOP, a failure): StopMove, the full stop.
            if arrived:
                await d.halt()
            else:
                await d.stop()
        stopped = d.now()
        final, settle_time = await self._settle(progress, p)
        return MoveResult(target, p, v, final,
                          (started_at if started_at is not None else stopped) - start, settle_time)

    async def _settle(self, progress: Callable[[Odom], float], p: float) -> tuple[float, float]:
        """Wait until the robot stands still after stopping, so the next block starts from rest.

        The coasting after the stop is what finishes this move (see stop_lag). If the next
        move started at once, it would count that coasting again as its own progress, and
        repeated moves would come up short: "repeat 4: turn right 90" ended about 25° short
        in the simulator. Returns (final progress, seconds waited).
        """
        d = self.driver
        period = 1.0 / config.CONTROL_HZ
        t0 = t_prev = d.now()
        prev = d.odometry()
        if _finite(prev):
            p = progress(prev)
        still = 0
        while d.now() - t0 < config.SETTLE_MAX_S:
            await d.sleep(period)
            o, t = d.odometry(), d.now()
            if not _finite(o):
                continue
            if not _finite(prev):
                prev, t_prev = o, t
                continue
            p = progress(o)
            dt = max(t - t_prev, 1e-6)
            lin = math.hypot(o[0] - prev[0], o[1] - prev[1]) / dt
            yaw = abs(_wrap(o[2] - prev[2])) / dt
            prev, t_prev = o, t
            still = still + 1 if lin < config.SETTLE_SPEED and yaw < config.SETTLE_YAW_RATE else 0
            if still >= 2:
                break
        return p, d.now() - t0


def _plain(x: float) -> float | int:
    return int(x) if x == int(x) else x


def _finite(o: Odom) -> bool:
    return all(math.isfinite(v) for v in o)


def _measured_speed(recent: deque[tuple[float, float]], t: float, p: float, cap: float) -> float:
    """Speed over about the last SPEED_WINDOW_S, from progress samples. Clamped to 0..1.5 x cap."""
    recent.append((t, p))
    while len(recent) > 2 and t - recent[1][0] >= config.SPEED_WINDOW_S:
        recent.popleft()
    t0, p0 = recent[0]
    if t <= t0:
        return 0.0
    return min(max((p - p0) / (t - t0), 0.0), 1.5 * cap)
