"""scripts/calibrate.sh end to end on the simulator, answering like an adult with a tape measure."""

import math
import os
import signal
import threading

import pytest

from go2bridge import calibration
from go2bridge.calibrate import Calibrator
from go2bridge.drivers.mock import MockDriver


class Adult:
    """Answers the prompts by 'measuring' the simulated robot's true position."""

    def __init__(self, robot, save="y", check="y", trust_gyro=False):
        self.robot = robot
        self.answers = {"Save to": save, "Check the new values": check}
        self.trust_gyro = trust_gyro
        self.start = None
        self.said: list[str] = []

    def truth(self):
        self.robot.odometry()
        return self.robot.x, self.robot.y, self.robot._yaw_total

    def ask(self, prompt):
        if "Press Enter to start" in prompt:
            self.start = self.truth()
            return ""
        if "really move" in prompt or "How far did it move" in prompt:
            (x0, y0, _), (x, y, _) = self.start, self.truth()
            return f"{math.hypot(x - x0, y - y0) * 100:.1f}"
        if "really ended" in prompt:            # the turn prompt
            if self.trust_gyro:
                return ""
            turned = math.degrees(abs(self.truth()[2] - self.start[2]))
            return f"{turned - 360:+.1f}"
        for key, answer in self.answers.items():
            if key in prompt:
                return answer
        return ""


def test_calibration_measures_the_robot_and_saves(tmp_path):
    # Odometry over-counts distance by 10% and under-counts turns by 3%; coasting is 0.15 s.
    robot = MockDriver(virtual_time=True, pose="lying", odom_scale=1.1, yaw_scale=0.97,
                       response_s=0.15)
    out = tmp_path / "calibration.json"
    adult = Adult(robot)
    assert Calibrator(robot, output=out, ask=adult.ask, say=adult.said.append).run() == 0

    cal = calibration.load(out)
    assert cal.calibrated
    for kind in ("forward", "backward", "left", "right"):
        assert cal.get(kind).scale == pytest.approx(1 / 1.1, rel=0.02), kind
    for kind in ("turn_left", "turn_right"):
        assert cal.get(kind).scale == pytest.approx(1 / 0.97, rel=0.02), kind
    for kind in calibration.MOVE_KINDS:
        assert cal.get(kind).stop_lag == pytest.approx(0.15, abs=0.04), kind
    verdict = [s for s in adult.said if "cm from" in s][-1]
    assert "good" in verdict, verdict
    assert robot._vel == (0.0, 0.0, 0.0)


def test_only_some_moves_keeps_the_others(tmp_path):
    out = tmp_path / "calibration.json"
    robot = MockDriver(virtual_time=True, pose="standing", odom_scale=1.1)
    adult = Adult(robot, check="n")
    assert Calibrator(robot, kinds=("forward",), output=out, ask=adult.ask,
                      say=adult.said.append).run() == 0
    cal = calibration.load(out)
    assert cal.get("forward").measured and not cal.calibrated
    assert cal.get("left") == calibration.MoveCal()     # untouched defaults
    assert any("Still using defaults" in s for s in adult.said)


def test_declining_to_save_writes_nothing(tmp_path):
    robot = MockDriver(virtual_time=True, pose="standing")
    adult = Adult(robot, save="n")
    assert Calibrator(robot, kinds=("turn_left",), output=tmp_path / "c.json", ask=adult.ask,
                      say=adult.said.append).run() == 0
    assert not (tmp_path / "c.json").exists()


def test_ctrl_c_during_a_walk_stops_the_robot(tmp_path):
    robot = MockDriver(time_scale=10.0, pose="standing")
    adult = Adult(robot)
    real_ask = adult.ask

    def ask(prompt):
        if "Press Enter to start" in prompt:     # press Ctrl+C 0.1 s into the walk
            threading.Timer(0.1, os.kill, (os.getpid(), signal.SIGINT)).start()
        return real_ask(prompt)

    code = Calibrator(robot, steps=8, output=tmp_path / "c.json", ask=ask,
                      say=adult.said.append).run()
    assert code == 130
    assert robot._vel == (0.0, 0.0, 0.0)
    assert robot.x < 1.5, "the walk must have been cut short"
    assert not (tmp_path / "c.json").exists()


def test_robot_not_ready_is_explained(tmp_path):
    robot = MockDriver(time_scale=40.0, battery=4.0)        # under the 5% floor
    adult = Adult(robot)
    assert Calibrator(robot, output=tmp_path / "c.json", ask=adult.ask,
                      say=adult.said.append).run() == 1
    assert any("battery" in s for s in adult.said)


def test_enter_at_the_turn_prompt_trusts_the_gyro(tmp_path):
    """Pressing Enter must not assume exactly 360°: the uncompensated trial coasts past it."""
    robot = MockDriver(virtual_time=True, pose="standing", yaw_scale=1.0)
    adult = Adult(robot, check="n", trust_gyro=True)
    assert Calibrator(robot, kinds=("turn_left", "turn_right"), output=tmp_path / "c.json",
                      ask=adult.ask, say=adult.said.append).run() == 0
    cal = calibration.load(tmp_path / "c.json")
    assert cal.get("turn_left").scale == pytest.approx(1.0, abs=1e-9)
    assert cal.get("turn_right").scale == pytest.approx(1.0, abs=1e-9)
    assert any("past the start direction" in s for s in adult.said)


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGHUP])
def test_closing_the_terminal_during_a_walk_stops_the_robot(tmp_path, sig):
    robot = MockDriver(time_scale=10.0, pose="standing")
    adult = Adult(robot)
    real_ask = adult.ask

    def ask(prompt):
        if "Press Enter to start" in prompt:
            threading.Timer(0.1, os.kill, (os.getpid(), sig)).start()
        return real_ask(prompt)

    previous = signal.getsignal(sig)
    code = Calibrator(robot, steps=8, output=tmp_path / "c.json", ask=ask,
                      say=adult.said.append).run()
    assert code == 130
    assert robot._vel == (0.0, 0.0, 0.0) and robot.commands[-1][1] == "StopMove"
    assert robot.x < 1.5
    assert signal.getsignal(sig) == previous, "signal handlers must be restored"


def test_signal_while_waiting_at_a_prompt_still_cleans_up(tmp_path):
    robot = MockDriver(time_scale=40.0, pose="standing")

    def ask(prompt):
        if "Press Enter to start" in prompt:
            os.kill(os.getpid(), signal.SIGTERM)    # e.g. `kill` while the adult measures
        return ""

    assert Calibrator(robot, output=tmp_path / "c.json", ask=ask, say=lambda _s: None).run() == 130
    assert robot.commands[-1][1] == "StopMove"


def test_ctrl_c_during_cleanup_cannot_escape(tmp_path):
    class ImpatientRobot(MockDriver):
        """Every StopMove after the session is answered by another Ctrl+C."""
        finished = False

        async def stop(self):
            await super().stop()
            if self.finished:
                os.kill(os.getpid(), signal.SIGINT)
                await self.sleep(0.05)

    robot = ImpatientRobot(time_scale=40.0, pose="standing")

    def ask(prompt):
        if "Save to" in prompt:
            robot.finished = True
            return "n"
        return ""       # start the walk, then skip the tape measurement

    code = Calibrator(robot, kinds=("forward",), output=tmp_path / "c.json", ask=ask,
                      say=lambda _s: None).run()
    assert code == 0
