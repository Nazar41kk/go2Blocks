"""Measure how this robot really walks and save corrections for the app (scripts/calibrate.sh).

For adults only. The robot walks 1 m forward and back, 1 m left and right, and turns a full
circle each way. For every move it records two things:

1. How far the robot coasted after it was told to stop. This is measured automatically from
   odometry and becomes ``stop_lag``.
2. How far the robot really went, which you measure with a tape measure. Compared with what
   the odometry reported, this becomes ``scale``.

The values are saved to ~/.go2blocks/calibration.json. The app loads that file at start,
for the real robot only, never for practice mode.

    ./scripts/calibrate.sh                          # real robot, all six moves
    ./scripts/calibrate.sh --only forward,turn_right
    ./scripts/calibrate.sh --mock                   # rehearse with the simulator
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import math
import signal
import sys
import time
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

from . import calibration, config
from .calibration import MOVE_KINDS, Calibration, MoveCal
from .drivers.base import RobotDriver
from .drivers.mock import MockDriver
from .executor import Executor, MoveResult, RunEnded
from .safety import can_run

log = logging.getLogger(__name__)

INTRO = """\
Go2 Blocks · movement calibration (for adults)

The robot will walk {cm:.0f} cm forward and back, {cm:.0f} cm left and right, and turn a full
circle each way. You measure each move with a tape measure. This takes about 5 minutes.

Before you start:
  • Use the floor the kids will use, and clear {clear:.1f} m on every side of the robot.
  • Have a tape measure and some masking tape ready.
  • Keep the Unitree remote in your hand. Its stop works even if this script does not.
  • Close the Go2 Blocks app. Two programs must not drive the robot at the same time.
  • If the robot is lying down, it stands up by itself first.
Press Ctrl+C at any time to stop the robot.
"""

WALK_HOW = ("Put a small piece of tape on the floor right next to the robot's front-left paw.\n"
            "  When it has stopped, measure from the tape to the same paw.")
TURN_HOW = ("Lay a strip of tape on the floor along the robot's left side.\n"
            "  When it has stopped, compare the robot with the tape.")

# Adult-facing explanations of the reasons the executor and safety checks use.
REASONS = {
    "not_connected": "not connected (check the cable and the Mac's 192.168.123.222 address)",
    "no_interface": "no network port with a 192.168.123.x address on this Mac",
    "sdk_missing": "the Unitree SDK is not installed (run scripts/install-sdk.sh)",
    "sdk_init_failed": "the Unitree SDK failed to start (see the messages above)",
    "no_robot_data": "the robot sends no data (is it on? is the cable in?)",
    "no_motion_data": "the robot sends battery data but no movement data: restart the robot",
    "robot_error": "the robot reports an error: check it with the Unitree app",
    "battery_too_low": "the battery is below 5%: charge it first",
    "robot_stuck": "the robot was not getting anywhere (blocked, or its odometry is not updating)",
    "robot_damped": "the robot's motors are switched off (damping): stand it up with the remote",
    "pose_changed": "the robot sat or lay down by itself or with the remote",
    "no_battery_data": "the robot sends no battery data: restart the robot",
    "time_limit": "time limit reached",
}

# Closing the Terminal window (SIGHUP) or `kill` (SIGTERM) must stop the robot like Ctrl+C.
_EXIT_SIGNALS = tuple(getattr(signal, n) for n in ("SIGINT", "SIGTERM", "SIGHUP") if hasattr(signal, n))
_EXPECTED_HEADING = {"forward": 0.0, "backward": math.pi, "left": math.pi / 2, "right": -math.pi / 2}
HEADING_TOLERANCE = math.radians(20)


def _raise_interrupt(_signum, _frame) -> None:
    raise KeyboardInterrupt


def _set_handlers(handler) -> dict:
    """Set a handler for all exit signals; returns the previous ones (empty if not possible)."""
    previous = {}
    for sig in _EXIT_SIGNALS:
        try:
            previous[sig] = signal.signal(sig, handler)
        except (ValueError, OSError):       # not the main thread
            pass
    return previous


def _restore_handlers(previous: dict) -> None:
    for sig, handler in previous.items():
        try:
            signal.signal(sig, handler)
        except (ValueError, OSError, TypeError):
            pass


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class Trial:
    kind: str           # one of calibration.MOVE_KINDS
    label: str          # what the robot will do
    how: str            # how to measure it

    @property
    def is_turn(self) -> bool:
        return self.kind.startswith("turn")


def make_trials(steps: int) -> list[Trial]:
    cm = steps * config.STEP_METERS * 100
    return [
        Trial("forward", f"Walk forward {steps} steps ({cm:.0f} cm)", WALK_HOW),
        Trial("backward", f"Walk backward {steps} steps ({cm:.0f} cm), back to the start", WALK_HOW),
        Trial("left", f"Step left {steps} steps ({cm:.0f} cm)", WALK_HOW),
        Trial("right", f"Step right {steps} steps ({cm:.0f} cm), back to the start", WALK_HOW),
        Trial("turn_left", "Turn left a full circle (360°)", TURN_HOW),
        Trial("turn_right", "Turn right a full circle (360°)", TURN_HOW),
    ]


def commanded_speed(kind: str) -> float:
    if kind.startswith("turn"):
        return config.SPEED_YAW
    return config.SPEED_FORWARD if kind in ("forward", "backward") else config.SPEED_SIDE


@dataclass
class TrialResult:
    kind: str
    move: MoveResult            # what the robot's odometry saw (m or rad)
    measured: float | None      # what really happened (m or rad); None = not measured
    heading_error: float | None = None  # walks: direction of travel vs. the robot's heading (rad)


def compute(results: list[TrialResult], base: Calibration) -> tuple[Calibration, list[str]]:
    """Turn trial results into a calibration. Moves without a result keep their `base` values."""
    moves: dict[str, MoveCal] = {k: base.get(k) for k in MOVE_KINDS}
    notes: list[str] = []
    lag_lo, lag_hi = config.CAL_STOP_LAG_RANGE
    first_window = config.STALL_WINDOW_S + config.STALL_START_GRACE_S
    for r in results:
        m, old, name = r.move, base.get(r.kind), r.kind.replace("_", " ")
        lag, scale = old.stop_lag, old.scale
        coast = m.final - m.at_stop
        if m.speed_at_stop >= 0.5 * commanded_speed(r.kind):
            raw = coast / m.speed_at_stop
            lag = min(max(raw, lag_lo), lag_hi)
            if lag != raw:
                notes.append(f"{name}: coasting of {raw:.2f} s is outside {lag_lo}-{lag_hi} s, "
                             f"limited to {lag:.2f} s. Check the floor and the robot.")
        else:
            notes.append(f"{name}: the robot was not at full speed when it stopped, so its "
                         f"coasting could not be measured. Kept {lag:.2f} s.")
        if r.measured is not None and m.final > 0 and calibration.scale_ok(r.measured / m.final):
            scale = r.measured / m.final
        measured = r.measured is not None
        if not measured:
            notes.append(f"{name}: not measured with the tape, so its distance is not corrected.")
        moves[r.kind] = MoveCal(scale, lag, measured or old.measured)
        if m.start_delay > first_window - 0.5:
            notes.append(f"{name}: the robot needed {m.start_delay:.1f} s to start moving. The "
                         f"'not getting anywhere' check allows {first_window:.1f} s, so raise "
                         f"STALL_START_GRACE_S in config.py.")
        if r.heading_error is not None and abs(r.heading_error) > HEADING_TOLERANCE:
            notes.append(f"{name}: the position data moved {math.degrees(r.heading_error):+.0f}° "
                         f"away from the direction the heading data says the robot faced. They "
                         f"may use different frames (research.md R7). Distances are still "
                         f"right, but the on-screen robot will not match the real one.")
        if m.settle_time >= config.SETTLE_MAX_S - 1e-6:
            notes.append(f"{name}: the robot never counted as standing still within "
                         f"{config.SETTLE_MAX_S:.1f} s after stopping, so every move pauses that "
                         f"long. Its odometry may be noisy while standing: raise SETTLE_SPEED "
                         f"and SETTLE_YAW_RATE in config.py.")
    created = datetime.now(timezone.utc).isoformat(timespec="seconds")
    return Calibration(moves, source="file", created=created), notes


def report(results: list[TrialResult], cal: Calibration) -> str:
    lines = ["", "Results", f"  {'move':<12}{'odometry':>12}{'measured':>12}{'coasted':>18}"
             f"{'correction':>14}"]
    for r in results:
        m, c = r.move, cal.get(r.kind)
        if r.kind.startswith("turn"):
            fmt = lambda v: f"{math.degrees(v):.1f}°"   # noqa: E731
        else:
            fmt = lambda v: f"{v * 100:.1f} cm"         # noqa: E731
        measured = "-" if r.measured is None else fmt(r.measured)
        coasted = f"{fmt(m.final - m.at_stop)} ({c.stop_lag:.2f} s)"
        lines.append(f"  {r.kind.replace('_', ' '):<12}{fmt(m.final):>12}{measured:>12}"
                     f"{coasted:>18}{'x ' + format(c.scale, '.3f'):>14}")
    return "\n".join(lines)


async def _no_events(_event: dict) -> None:
    pass


class Calibrator:
    """Interactive calibration session. `ask`/`say` are input/print, replaceable in tests."""

    def __init__(self, driver: RobotDriver, *, steps: int = 4, kinds: tuple[str, ...] = MOVE_KINDS,
                 output: Path | None = None, check: bool = True,
                 ask: Callable[[str], str] = input, say: Callable[[str], None] = print) -> None:
        self.driver = driver
        self.steps = steps
        self.trials = [t for t in make_trials(steps) if t.kind in kinds]
        self.output = output or calibration.default_path()
        self.check = check
        self.ask = ask
        self.say = say
        self.loop = asyncio.new_event_loop()
        self._task: asyncio.Task | None = None

    # --- running robot actions so that Ctrl+C always stops the robot ----------------
    def _act(self, coro):
        """Run one robot action. Ctrl+C / SIGTERM / SIGHUP cancel it, which sends StopMove."""
        self._task = task = self.loop.create_task(coro)
        installed = []
        for sig in _EXIT_SIGNALS:
            try:
                self.loop.add_signal_handler(sig, task.cancel)
                installed.append(sig)
            except (NotImplementedError, RuntimeError, ValueError):   # Windows / not main thread
                pass
        try:
            return self.loop.run_until_complete(task)
        except asyncio.CancelledError:
            raise KeyboardInterrupt from None
        finally:
            for sig in installed:
                self.loop.remove_signal_handler(sig)
            if installed:       # removing restores the defaults: put ours back for the prompts
                _set_handlers(_raise_interrupt)

    def _stop_robot(self) -> None:
        task = self._task
        if task is not None and not task.done():
            task.cancel()
            try:
                self.loop.run_until_complete(asyncio.gather(task, return_exceptions=True))
            except BaseException:
                pass
        try:
            self.loop.run_until_complete(self.driver.stop())
        except Exception:
            log.exception("StopMove failed")

    async def _wait_ready(self, timeout: float = 15.0) -> tuple[bool, str | None]:
        """Wait for the connection; give up at once on problems that waiting will not fix."""
        end = time.monotonic() + timeout
        while True:
            ok, reason = can_run(self.driver.status())
            if ok and self.driver.odometry_age() < config.ODOM_STALE_S:
                return True, None
            if reason in ("battery_too_low", "robot_error", "sdk_missing") or time.monotonic() > end:
                return False, reason or "no_robot_data"
            await asyncio.sleep(0.2)

    # --- session ------------------------------------------------------------------------
    def run(self) -> int:
        previous = _set_handlers(_raise_interrupt)     # SIGTERM / SIGHUP behave like Ctrl+C
        try:
            return self._session()
        except (KeyboardInterrupt, EOFError):
            self._say_safely("\nStopped. Nothing was saved unless it said 'Saved'.")
            return 130
        except RunEnded as e:
            self._say_safely(f"\nThe robot stopped: {REASONS.get(e.reason, e.reason)}.")
            return 1
        finally:
            _set_handlers(signal.SIG_IGN)   # pressing Ctrl+C again must not cut the cleanup short
            try:
                self._stop_robot()
                try:
                    self.loop.run_until_complete(self.driver.close())
                except Exception:
                    log.exception("closing the robot driver failed")
                self.loop.close()
            finally:
                _restore_handlers(previous)

    def _say_safely(self, text: str) -> None:
        try:
            self.say(text)
        except OSError:         # the Terminal window was closed (SIGHUP): nowhere to print
            pass

    def _session(self) -> int:
        d = self.driver
        walk = self.steps * config.STEP_METERS
        self.say(INTRO.format(cm=walk * 100, clear=walk + 0.5))
        self.ask("Press Enter to connect to the robot... ")
        self._act(d.start())
        ok, reason = self._act(self._wait_ready())
        if not ok:
            self.say(f"The robot is not ready: {REASONS.get(reason, reason)}.")
            return 1

        base = calibration.load(self.output)     # moves not measured now keep their values
        d.calibration = Calibration.uniform(stop_lag=0.0, source="neutral")  # measure the raw robot
        ex = Executor(d, _no_events, "calibration", time_cap=math.inf)
        results: list[TrialResult] = []
        for trial in self.trials:
            self.say(f"\n▶ {trial.label}\n  {trial.how}")
            answer = self.ask("  Press Enter to start, s to skip, q to finish: ").strip().lower()
            if answer == "q":
                break
            if answer == "s":
                continue
            truth = self._truth()
            move, heading_error = self._act(self._perform(ex, trial))
            results.append(TrialResult(trial.kind, move, self._ask_measurement(trial, move, truth),
                                       heading_error))

        if not results:
            self.say("\nNothing was measured, so nothing was saved.")
            return 0
        cal, notes = compute(results, base)
        self.say(report(results, cal))
        for note in notes:
            self.say(f"  ⚠ {note}")
        if cal.missing:
            self.say(f"  Still using defaults: {', '.join(k.replace('_', ' ') for k in cal.missing)}.")
        if self.ask(f"\nSave to {self.output}? [y/N] ").strip().lower() != "y":
            self.say("Not saved.")
            return 0
        path = calibration.save(cal, self.output)
        self.say(f"Saved {path}. Restart Go2 Blocks to use it.")
        if self.check and any(r.kind == "forward" and r.measured is not None for r in results):
            self._check_walk(ex, cal)
        self.say("\nDone. The robot is still standing: lie it down with the remote or the app.")
        return 0

    async def _perform(self, ex: Executor, trial: Trial) -> tuple[MoveResult, float | None]:
        d = self.driver
        sign = 1.0 if trial.kind == "turn_left" else -1.0
        start = d.odometry()
        if trial.is_turn:
            move = await ex.turn(sign * 2 * math.pi)
        else:
            move = await ex.move(trial.kind, self.steps * config.STEP_METERS)
        # The executor calls the robot "still" below SETTLE_SPEED; the last few millimetres of
        # coasting come after that. The tape measures them, so the odometry must include them too.
        before = d.odometry()
        await d.sleep(1.0)
        after = d.odometry()
        if trial.is_turn:
            creep = sign * _wrap(after[2] - before[2])
            heading_error = None
        else:
            creep = math.hypot(after[0] - before[0], after[1] - before[1])
            # Does the position data move the way the heading data says the robot faces?
            travel = math.atan2(after[1] - start[1], after[0] - start[0])
            heading_error = _wrap(travel - start[2] - _EXPECTED_HEADING[trial.kind])
        if not math.isfinite(creep):
            creep = 0.0
        return replace(move, final=move.final + creep), heading_error

    def _truth(self) -> tuple[float, float, float] | None:
        """In a rehearsal with the simulator, where the robot really is (to 'measure' it)."""
        d = self.driver
        if isinstance(d, MockDriver):
            d.odometry()        # bring the simulation up to date
            return d.x, d.y, d._yaw_total
        return None

    def _ask_measurement(self, trial: Trial, move: MoveResult,
                         truth: tuple[float, float, float] | None) -> float | None:
        coast = move.final - move.at_stop
        now = self._truth()
        if not math.isfinite(move.final) or move.final <= 0:
            self.say("  The odometry did not change, so a measurement cannot be used.")
            return None
        if trial.is_turn:
            off = math.degrees(move.final) - 360.0
            where = f"{abs(off):.1f}° {'past' if off >= 0 else 'short of'} the start direction"
            self.say(f"  The robot's gyro says it turned {math.degrees(move.final):.1f}° "
                     f"(it coasted {math.degrees(coast):.1f}° after stopping),\n"
                     f"  so it should now face {where}.")
            if truth and now:
                self.say(f"  (Simulator: it really turned {math.degrees(abs(now[2] - truth[2])):.1f}°.)")
            prompt = ("  Does it? Enter = yes. If not, type where it really ended, in degrees past (+)\n"
                      "  or short (-) of the start direction, e.g. +10 or -5: ")
        else:
            self.say(f"  The robot's odometry says {move.final * 100:.1f} cm "
                     f"(it coasted {coast * 100:.1f} cm after stopping).")
            if truth and now:
                real = math.hypot(now[0] - truth[0], now[1] - truth[1])
                self.say(f"  (Simulator: it really moved {real * 100:.1f} cm.)")
            prompt = "  How far did it really move, in cm? (Enter = skip): "
        while True:
            text = self.ask(prompt).strip().replace(",", ".").replace("−", "-").rstrip("°").strip()
            if not text:
                # Turns: Enter trusts the gyro (it is usually accurate). Walks: Enter skips.
                return move.final if trial.is_turn else None
            try:
                value = float(text)
            except ValueError:
                self.say("  Please type a number, for example 97.5.")
                continue
            real = math.radians(360.0 + value) if trial.is_turn else value / 100.0
            if math.isfinite(real) and calibration.scale_ok(real / move.final):
                return real
            lo, hi = config.CAL_SCALE_RANGE
            self.say(f"  That is very different from what the robot measured (more than "
                     f"{(1 - lo) * 100:.0f}% off). Check the measurement and type it again.")

    def _check_walk(self, ex: Executor, cal: Calibration) -> None:
        cm = self.steps * config.STEP_METERS * 100
        if self.ask(f"\nCheck the new values now? The robot walks forward {self.steps} steps "
                    f"({cm:.0f} cm) again. [y/N] ").strip().lower() != "y":
            return
        self.driver.calibration = cal
        self.say(f"  {WALK_HOW}")
        self.ask("  Press Enter to start: ")
        truth = self._truth()
        self._act(ex.move("forward", self.steps * config.STEP_METERS))
        now = self._truth()
        if truth and now:
            real = math.hypot(now[0] - truth[0], now[1] - truth[1])
            self.say(f"  (Simulator: it really moved {real * 100:.1f} cm.)")
        text = self.ask("  How far did it move, in cm? (Enter = skip): ").strip().replace(",", ".")
        try:
            err = float(text) - cm
        except ValueError:
            return
        verdict = "good" if abs(err) <= 5 else "more than 5 cm off: run the calibration again"
        self.say(f"  {err:+.1f} cm from {cm:.0f} cm: {verdict}.")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="scripts/calibrate.sh",
                                     description="Measure how the Go2 really walks on this floor.")
    parser.add_argument("--interface", help="network interface to the robot, e.g. en7 (auto by default)")
    parser.add_argument("--steps", type=int, default=4, choices=range(2, 9), metavar="{2..8}",
                        help="steps per walk (1 step = 25 cm), default 4")
    parser.add_argument("--only", help="comma-separated moves to measure: " + ",".join(MOVE_KINDS))
    parser.add_argument("--output", type=Path,
                        help=f"calibration file (default {calibration.default_path()})")
    parser.add_argument("--mock", action="store_true", help="rehearse with the simulated robot")
    parser.add_argument("--no-check", action="store_true", help="skip the check walk after saving")
    args = parser.parse_args(argv)
    kinds = MOVE_KINDS
    if args.only:
        kinds = tuple(k.strip() for k in args.only.split(",") if k.strip())
        unknown = [k for k in kinds if k not in MOVE_KINDS]
        if unknown:
            parser.error(f"unknown move(s) {', '.join(unknown)}; choose from {', '.join(MOVE_KINDS)}")

    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(name)s: %(message)s")
    if args.mock:
        # A simulated robot whose odometry over-counts distance by 5%, to make the rehearsal real.
        driver: RobotDriver = MockDriver(pose="lying", odom_scale=1.05)
    else:
        from .drivers.go2_sdk import Go2SdkDriver
        driver = Go2SdkDriver(interface=args.interface)
    return Calibrator(driver, steps=args.steps, kinds=kinds, output=args.output,
                      check=not args.no_check).run()


if __name__ == "__main__":
    sys.exit(main())
