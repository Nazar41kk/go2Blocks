"""The robot's built-in actions that blocks can use, in one table (research.md R13, R14).

Both drivers read it, so the practice robot behaves like the real one: same names and same
durations. The UI has the same names in ui/src/actions.ts, and program.schema.json only
accepts these.

Two firmware generations (research.md R13): the combined "mcf" controller of firmware 1.1.6+,
whose IDs the vendored unitree_sdk2_python uses, and older firmware ("older"), which answers
3203 to the newer calls but still has some moves that mcf dropped (wiggle hips, wallow, body
height, SwitchGait). `Action.firmware` says which one has a move; the driver refuses a move
the connected robot's firmware lacks with "The robot does not know this move". The stunts of
the robot's AI mode (`mode="ai"`) need, on older firmware, its separate AI mode: the driver
switches the robot to it and sends the move under its ID from Unitree's SDK before firmware 1.1.6
(`Action.older`: 1039-1051), then, if the robot does not know that (3203), the newer 2041-2051
call (research.md R15, R17).

Where the moves come from (R14): the IDs and parameters are from Unitree's SDKs (BSD-3-Clause)
and the open-source unitree_webrtc_connect (MIT) and go2_ros2_sdk (BSD-2-Clause) command
tables; trick durations from community measurements (ezgo, MIT; zerobot, Apache-2.0). The
"animations" (nod, shake head, wag, look around) are ours: keyframes for the robot's own body
posture command, Euler.

NOT YET VERIFIED ON HARDWARE unless research.md R13 says so: durations, distances, angles and
the Euler signs are marked HW-CHECK (quickstart.md V19-V26).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import config


@dataclass(frozen=True)
class Action:
    sdk: str                    # SportClient method (see drivers/go2_sdk._SportCalls)
    seconds: float              # HW-CHECK: how long it takes
    on: tuple = ()              # arguments for the SDK call
    # An action that is held: call(*on), wait `seconds`, then call(*off) to end it (handstand,
    # leaning). None: a one-shot action that ends by itself; its call returns when it is done.
    off: tuple | None = None
    forward_m: float = 0.0      # HW-CHECK: roughly how far forward it carries the robot
    # Sent like Move: no reply, and re-sent while it is held (Unitree's C++ SDK sends Euler so).
    stream: bool = False
    # An animation: (arguments, seconds) poses streamed one after the other, then `off`.
    keyframes: tuple = ()
    firmware: str = "any"       # which controller has it: "any", "mcf" (1.1.6+) or "older"
    ends_down: bool = False     # HW-CHECK: it may end lying down (the next move stands it up)
    # While held, keep the robot stepping with tiny Move commands. The continuous gait only
    # shows while the robot is walking: on its own it did nothing (seen 2026-11-04).
    stepping: bool = False
    # Older firmware: the motion mode the move needs ("ai" for its AI mode's moves; None: the
    # normal mode), and another call to try there if the robot does not know this one (3203).
    mode: str | None = None
    older: Action | None = None
    # mcf firmware: our own version of a move that firmware dropped, used there instead.
    mcf: Action | None = None
    # One of our dances (research.md R18): ("pose", (roll, pitch, yaw), s), ("step",
    # (vx, vy, vyaw), s), ("lights", level, 0) or ("trick", name, 0), in order.
    dance: tuple = ()
    # Its music (music/<name>.mp3, research.md R19): the editor plays it from the first beat.
    music: str | None = None

    @property
    def held(self) -> bool:
        return self.off is not None


_LOOK = 0.3                     # HW-CHECK: rad (17°) the body tilts for the look and lean moves
_LEVEL = (0.0, 0.0, 0.0)


def _euler(roll: float, pitch: float, yaw: float) -> Action:
    # HW-CHECK: the signs (which way is up, left) on the robot. Limits: roll and pitch ±0.75,
    # yaw ±0.6 rad.
    return Action("Euler", 2.0, on=(roll, pitch, yaw), off=_LEVEL, stream=True)


def _ai(sdk: str, seconds: float, held: bool = False) -> Action:
    """A move under its older-firmware AI-mode ID: {"data": true} starts it, {"data": false}
    ends a held one (research.md R15, R17). HW-CHECK: whether our robot's AI mode has it."""
    return Action(sdk, seconds, on=(True,), off=(False,) if held else None, firmware="older",
                  mode="ai")


def _ai_stunt(sdk: str, held: bool = False, older: Action | None = None) -> Action:
    """A stunt of the robot's AI mode: the 2041-2051 call on firmware 1.1.6+; on older firmware,
    in its AI mode, `older` first and then this call (research.md R17)."""
    return Action(sdk, 4.0, on=(True,) if held else (), off=(False,) if held else None,
                  mode="ai", older=older)


def _circle(radius: float, step_s: float, rounds: int = 2, steps: int = 8) -> list:
    """Body poses around a circle of roll and pitch: the body circles like a hula hoop."""
    return [((round(radius * math.cos(2 * math.pi * i / steps), 3),
              round(radius * math.sin(2 * math.pi * i / steps), 3), 0.0), step_s)
            for i in range(steps * rounds)]


def _animation(*poses: tuple[tuple[float, float, float], float]) -> Action:
    """Body poses (roll, pitch, yaw in rad) held for so many seconds each, then level again."""
    return Action("Euler", round(sum(s for _p, s in poses), 2), on=poses[0][0], off=_LEVEL,
                  stream=True, keyframes=tuple(poses))


# --- our dances (research.md R18) -----------------------------------------------------------
# The robot's own Dance3/Dance4 are not on our firmware (3203), so these are ours: body poses on
# a beat, small steps that cancel out (back where it started), the head lights, and a wave.
# HW-CHECK: how big the poses look, and how far the steps go.
_BEAT, _HALF = 0.5, 0.25        # 120 beats a minute
_HELLO_S = 4.5                  # Hello's measured length (research.md R13)


def _repeat(kind: str, values: list, seconds: float, times: int) -> list:
    return [(kind, v, seconds) for v in values * times]


def _flash_bob(times: int) -> list:
    """Lights off and nose down, lights on and nose up, on the half beat."""
    return [x for _ in range(times) for x in (
        ("lights", 0, 0.0), ("pose", (0.0, 0.2, 0.0), _HALF),
        ("lights", 10, 0.0), ("pose", (0.0, -0.05, 0.0), _HALF))]


_DANCE3 = (
    ("lights", 10, 0.0),
    *_repeat("pose", [(0.0, 0.25, 0.0), (0.0, -0.05, 0.0)], _HALF, 4),       # nod to the beat
    *_repeat("pose", [(0.2, 0.0, 0.2), (-0.2, 0.0, -0.2)], _BEAT, 4),        # sway
    *_repeat("step", [(0.0, 0.25, 0.0), (0.0, -0.25, 0.0)], _BEAT, 2),       # side shuffle
    *_flash_bob(4),
    *[("pose", pose, s) for pose, s in _circle(0.2, _HALF)],                 # hula circle
    ("pose", (0.0, 0.45, 0.0), 2 * _BEAT), ("pose", _LEVEL, _BEAT),          # bow
)

_DANCE4 = (
    ("lights", 3, 0.0),
    *_repeat("pose", [(0.0, 0.0, 0.4), (0.0, 0.0, -0.4)], _BEAT, 2),         # look left, right
    ("lights", 10, 0.0),
    *_repeat("step", [(0.3, 0.0, 0.0), (-0.3, 0.0, 0.0)], _BEAT, 4),         # forward and back
    *_repeat("step", [(0.0, 0.0, 0.9)], _BEAT, 2),                           # turn left...
    *_repeat("step", [(0.0, 0.0, -0.9)], _BEAT, 2),                          # ...and back
    *_repeat("pose", [(0.15, 0.0, 0.0), (-0.15, 0.0, 0.0)], _HALF, 4),       # wiggle
    *_repeat("pose", [(0.2, 0.15, 0.0), (-0.2, -0.1, 0.0)], _HALF, 4),       # shimmy
    ("pose", _LEVEL, _HALF),
    ("trick", "hello", 0.0),                                                 # wave goodbye
)


def _dance(steps: tuple, music: str) -> Action:
    seconds = sum(_HELLO_S if kind == "trick" else s for kind, _v, s in steps)
    return Action("Dance", round(seconds, 2), dance=steps, music=music)


# Durations: measured by community SDK wrappers (research.md R13).
TRICKS: dict[str, Action] = {
    "hello": Action("Hello", _HELLO_S),
    "stretch": Action("Stretch", 4.5),
    "dance1": Action("Dance1", 17.3, music="dance1"),
    "dance2": Action("Dance2", 37.1, music="dance2"),
    "heart": Action("Heart", 5.7),
    "bow": Action("Scrape", 6.5),
    "happy": Action("Content", 4.1),
    # Unitree's WiggleHips is gone from the mcf firmware: there, the hips are wiggled with body
    # tilts (roll against yaw), about as long. HW-CHECK on the robot.
    "wiggle_hips": Action("WiggleHips", 5.0, firmware="older", mcf=_animation(
        *[((0.18 * (1 if i % 2 == 0 else -1), 0.0, 0.25 * (1 if i % 2 == 0 else -1)), 0.3)
          for i in range(16)])),
    "wallow": Action("Wallow", 6.0, firmware="older", ends_down=True),   # HW-CHECK: all of it
    # ContinuousGait (1019) is gone from firmware 1.1.6+ (Unitree's SDK, research.md R17).
    # mcf firmware: no gait call, only the tiny steps (forward and back, so it stays in place).
    "march": Action("ContinuousGait", 4.0, on=(True,), off=(False,), stepping=True,
                    firmware="older", mcf=Action("", 4.0, stepping=True)),
    # Unitree's Dance3 (1037) and Dance4 (1038) answered 3203 on our robot (2026-11-05) and are
    # gone from 1.1.6+ (R17): "dance 3" and "dance 4" are our own dances instead (R18).
    "dance3": _dance(_DANCE3, "dance3"),
    "dance4": _dance(_DANCE4, "dance4"),
    # Body moves while standing (the "look" block): tilt, hold, level again.
    "look_up": _euler(0.0, -_LOOK, 0.0),
    "look_down": _euler(0.0, _LOOK, 0.0),
    "look_left": _euler(0.0, 0.0, _LOOK),
    "look_right": _euler(0.0, 0.0, -_LOOK),
    "lean_left": _euler(-_LOOK, 0.0, 0.0),
    "lean_right": _euler(_LOOK, 0.0, 0.0),
    # Animations (ours): keyframes for the body posture. HW-CHECK: how far the robot gets
    # towards each pose in its time.
    "nod": _animation(((0.0, 0.25, 0.0), 0.4), ((0.0, -0.1, 0.0), 0.4),
                      ((0.0, 0.25, 0.0), 0.4), ((0.0, -0.1, 0.0), 0.4)),
    "shake_head": _animation(((0.0, 0.0, 0.35), 0.4), ((0.0, 0.0, -0.35), 0.4),
                             ((0.0, 0.0, 0.35), 0.4), ((0.0, 0.0, -0.35), 0.4)),
    "wag": _animation(((0.2, 0.0, 0.0), 0.3), ((-0.2, 0.0, 0.0), 0.3), ((0.2, 0.0, 0.0), 0.3),
                      ((-0.2, 0.0, 0.0), 0.3), ((0.2, 0.0, 0.0), 0.3), ((-0.2, 0.0, 0.0), 0.3)),
    "look_around": _animation(((0.0, 0.0, 0.45), 1.0), ((0.0, -0.15, 0.0), 0.6),
                              ((0.0, 0.0, -0.45), 1.0)),
    "crouch": Action("BodyHeight", 2.5, on=(-0.12,), off=(0.0,), firmware="older"),
    "sway": _animation(((0.18, 0.0, 0.2), 0.5), ((-0.18, 0.0, -0.2), 0.5),
                       ((0.18, 0.0, 0.2), 0.5), ((-0.18, 0.0, -0.2), 0.5)),
    "bob": _animation(((0.0, 0.15, 0.0), 0.25), ((0.0, -0.05, 0.0), 0.25),
                      ((0.0, 0.15, 0.0), 0.25), ((0.0, -0.05, 0.0), 0.25),
                      ((0.0, 0.15, 0.0), 0.25), ((0.0, -0.05, 0.0), 0.25)),
    # More of our animations (research.md R17). HW-CHECK like the others.
    "tilt_head": _animation(((0.28, 0.0, 0.12), 1.2), (_LEVEL, 0.3),       # a curious dog
                            ((-0.28, 0.0, -0.12), 1.2)),
    "sniff": _animation(((0.0, 0.35, 0.15), 0.5), ((0.0, 0.38, -0.15), 0.5),   # nose down
                        ((0.0, 0.35, 0.15), 0.5), ((0.0, 0.38, -0.15), 0.5)),
    "play_bow": _animation(((0.0, 0.45, 0.0), 1.8)),     # front down: a dog's "let's play"
    "twist": _animation(*_circle(0.2, 0.25)),            # the body circles like a hula hoop
    "peekaboo": _animation(((0.15, 0.0, 0.45), 0.7), (_LEVEL, 0.4),
                           ((-0.15, 0.0, -0.45), 0.7), (_LEVEL, 0.4)),
    "shiver": _animation(*[((0.15 if i % 2 == 0 else -0.15, 0.0, 0.0), 0.2) for i in range(10)]),
    # Older firmware's body height (BodyHeight, -0.12 m and back), three times.
    "squats": Action("BodyHeight", 4.2, on=(-0.12,), off=(0.0,), firmware="older",
                     keyframes=(((-0.12,), 0.7), ((0.0,), 0.7)) * 3),
}

# The robot's head lights (VUI brightness 0-10). HW-CHECK: how bright each level looks.
LIGHTS: dict[str, int] = {"off": 0, "dim": 3, "bright": 10}

# Stunts: the robot's big moves. A jump or flip that has started finishes even after STOP;
# STOP ends a held one (handstand, hopping) at once.
STUNTS: dict[str, Action] = {
    "front_jump": Action("FrontJump", 3.0, forward_m=0.5),
    "front_pounce": Action("FrontPounce", 3.0, forward_m=0.3),
    "front_flip": Action("FrontFlip", 4.0),
    # The AI mode's stunts (research.md R17). Older firmware: in its AI mode, the IDs of
    # Unitree's SDK before 1.1.6 first. (A community table's 1302/1304 were wrong: Bound 1304
    # answered 3203 in AI mode on our robot, 2026-11-04.)
    "back_flip": _ai_stunt("BackFlip", older=_ai("BackFlipAi", 4.0)),
    "side_flip": _ai_stunt("LeftFlip", older=_ai("LeftFlipAi", 4.0)),
    "handstand": _ai_stunt("HandStand", held=True, older=_ai("HandStandAi", 4.0, held=True)),
    "walk_upright": _ai_stunt("WalkUpright", held=True,
                              older=_ai("WalkUprightAi", 4.0, held=True)),
    "hop": _ai_stunt("FreeJump", held=True, older=_ai("FreeJumpAi", 4.0, held=True)),
    "bound": _ai_stunt("FreeBound", held=True, older=_ai("FreeBoundAi", 4.0, held=True)),
    "cross_step": _ai_stunt("CrossStep", held=True, older=_ai("CrossStepAi", 4.0, held=True)),
    # Normal mode of older firmware, in Unitree's SDK before 1.1.6 but never documented (R17).
    # HW-CHECK: whether our robot has them, and what they look like.
    "hop_spin_left": Action("HopSpinLeft", 3.0, firmware="older"),
    "hop_spin_right": Action("HopSpinRight", 3.0, firmware="older"),
}


@dataclass(frozen=True)
class Style:
    """How the robot walks: the gait to select, and the speeds to walk at."""

    gait: str                   # SportClient call that selects the gait (mcf firmware)
    speeds: tuple[float, float, float]   # forward m/s, sideways m/s, turning rad/s
    max_speeds: tuple[float, float, float]   # hard caps in the driver for this style
    # The same gait on older firmware: SwitchGait(n), 1 = trot (walking), 2 = trot running.
    # None: older firmware has no such gait.
    older_gait: int | None = None


_WALK_SPEEDS = (config.SPEED_FORWARD, config.SPEED_SIDE, config.SPEED_YAW)
_WALK_MAX = (config.MAX_VX, config.MAX_VY, config.MAX_VYAW)

STYLES: dict[str, Style] = {
    "walk": Style("StaticWalk", _WALK_SPEEDS, _WALK_MAX, older_gait=1),    # normal walk
    "run": Style("TrotRun",                                                # running mode
                 (config.RUN_SPEED_FORWARD, config.RUN_SPEED_SIDE, config.SPEED_YAW),
                 (config.RUN_MAX_VX, config.RUN_MAX_VY, config.MAX_VYAW), older_gait=2),
    "ai": Style("FreeWalk", _WALK_SPEEDS, _WALK_MAX),           # the learned "AI" gait
    "slow": Style("StaticWalk", (config.SLOW_SPEED_FORWARD, config.SLOW_SPEED_SIDE,
                                 config.SLOW_SPEED_YAW), _WALK_MAX, older_gait=1),
}
DEFAULT_STYLE = "walk"          # every run starts in walking mode
