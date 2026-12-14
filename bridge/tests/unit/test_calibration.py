import json
import math

import pytest

from go2bridge import calibration, config
from go2bridge.calibrate import TrialResult, compute
from go2bridge.calibration import MOVE_KINDS, Calibration, MoveCal
from go2bridge.diagnostics import calibration_check
from go2bridge.drivers.mock import MockDriver
from go2bridge.executor import MoveResult


def measured_all(scale=0.95, lag=0.12):
    return Calibration({k: MoveCal(scale, lag, True) for k in MOVE_KINDS}, source="file")


def test_missing_file_gives_uncalibrated_defaults(tmp_path):
    cal = calibration.load(tmp_path / "nope.json")
    assert cal.source == "default" and not cal.calibrated
    assert cal.missing == list(MOVE_KINDS)
    assert cal.get("forward") == MoveCal(1.0, config.DEFAULT_STOP_LAG_S, False)


def test_save_and_load_roundtrip(tmp_path):
    path = tmp_path / "sub" / "calibration.json"
    calibration.save(measured_all(), path)
    assert not list(path.parent.glob("*.tmp")), "temporary file must be renamed into place"
    cal = calibration.load(path)
    assert cal.source == "file" and cal.calibrated and cal.created
    assert cal.get("turn_right") == MoveCal(0.95, 0.12, True)


def test_partly_measured_file_is_not_calibrated(tmp_path):
    moves = {k: MoveCal(1.0, 0.15, k == "forward") for k in MOVE_KINDS}
    path = calibration.save(Calibration(moves, source="file"), tmp_path / "c.json")
    cal = calibration.load(path)
    assert not cal.calibrated
    assert "forward" not in cal.missing and "turn_left" in cal.missing


@pytest.mark.parametrize("content", ["{not json", "[]", '{"format": "other"}',
                                     '{"format": "go2-blocks-calibration", "formatVersion": 99}',
                                     '{"format": "go2-blocks-calibration", "formatVersion": 1}'])
def test_broken_file_is_ignored(tmp_path, content):
    path = tmp_path / "c.json"
    path.write_text(content)
    cal = calibration.load(path)
    assert cal.source == "default" and not cal.calibrated


@pytest.mark.parametrize("scale,lag", [(5.0, 0.1), (0.1, 0.1), (1.0, -1), (1.0, 3.0),
                                       ("1.0", 0.1), (True, 0.1), (float("nan"), 0.1)])
def test_out_of_range_values_fall_back_to_defaults(tmp_path, scale, lag):
    data = measured_all().to_json()
    data["moves"]["forward"] = {"scale": scale, "stopLag": lag, "measured": True}
    path = tmp_path / "c.json"
    path.write_text(json.dumps(data))
    cal = calibration.load(path)
    fwd = cal.get("forward")
    assert calibration.scale_ok(fwd.scale) and calibration.stop_lag_ok(fwd.stop_lag)
    assert not fwd.measured and not cal.calibrated
    assert cal.get("backward") == MoveCal(0.95, 0.12, True)


def test_save_refuses_values_outside_the_limits(tmp_path):
    bad = Calibration({**measured_all().moves, "left": MoveCal(2.0, 0.1, True)}, source="file")
    with pytest.raises(ValueError):
        calibration.save(bad, tmp_path / "c.json")
    assert not (tmp_path / "c.json").exists()


def test_env_var_overrides_the_default_path(tmp_path, monkeypatch):
    monkeypatch.setenv("GO2_CALIBRATION", str(tmp_path / "x.json"))
    assert calibration.default_path() == tmp_path / "x.json"


def test_simulator_is_exactly_calibrated_to_its_own_physics():
    robot = MockDriver(response_s=0.2)
    assert robot.calibration.calibrated
    assert robot.calibration.get("left") == MoveCal(1.0, 0.2, True)


def test_diagnostics_warn_when_not_calibrated():
    class Driver:
        calibration = Calibration()
    check = calibration_check(Driver())
    assert (check["status"], check["hintKey"]) == ("warn", "hint_not_calibrated")
    Driver.calibration = measured_all()
    assert calibration_check(Driver())["status"] == "pass"


# --- turning trial measurements into a calibration ------------------------------------

def result(kind, *, final, at_stop, speed, measured, start_delay=0.3, settle=0.4):
    move = MoveResult(target=at_stop, at_stop=at_stop, speed_at_stop=speed, final=final,
                      start_delay=start_delay, settle_time=settle)
    return TrialResult(kind, move, measured)


def test_compute_scale_and_stop_lag():
    # Odometry said 1.045 m in total, 0.045 m of it coasting at 0.3 m/s; the tape said 0.95 m.
    cal, notes = compute([result("forward", final=1.045, at_stop=1.0, speed=0.3, measured=0.95)],
                         Calibration())
    fwd = cal.get("forward")
    assert fwd.scale == pytest.approx(0.95 / 1.045)
    assert fwd.stop_lag == pytest.approx(0.15)
    assert fwd.measured and notes == []


def test_compute_keeps_moves_that_were_not_run():
    base = measured_all(scale=0.9, lag=0.1)
    cal, _ = compute([result("forward", final=1.03, at_stop=1.0, speed=0.3, measured=1.0)], base)
    assert cal.get("turn_left") == MoveCal(0.9, 0.1, True)
    assert cal.get("forward").scale == pytest.approx(1.0 / 1.03)


def test_compute_notes_unreliable_measurements():
    base = Calibration()
    cal, notes = compute([
        result("left", final=1.0, at_stop=0.99, speed=0.05, measured=None),       # slow at stop
        result("turn_left", final=math.tau, at_stop=6.0, speed=0.8, measured=math.tau,
               start_delay=1.4, settle=config.SETTLE_MAX_S),                       # slow start, noisy
    ], base)
    assert cal.get("left").stop_lag == base.get("left").stop_lag
    assert not cal.get("left").measured, "no tape measurement => distance not corrected"
    text = " ".join(notes)
    assert "not at full speed" in text and "not measured" in text
    assert "STALL_START_GRACE_S" in text and "SETTLE_SPEED" in text


def test_compute_limits_an_implausible_coasting_time():
    cal, notes = compute([result("forward", final=1.5, at_stop=1.0, speed=0.3, measured=1.4)],
                         Calibration())
    assert cal.get("forward").stop_lag == config.CAL_STOP_LAG_RANGE[1]
    assert any("outside" in n for n in notes)


@pytest.mark.parametrize("content", [
    '{"format": "go2-blocks-calibration", "formatVersion": 1, "moves": {"forward": {"scale": 1'
    + "0" * 400 + '}}}',                                         # OverflowError in isfinite
    "[" * 100_000 + "]" * 100_000,                              # RecursionError in json
])
def test_pathological_files_fall_back_to_defaults(tmp_path, content):
    path = tmp_path / "c.json"
    path.write_text(content)
    cal = calibration.load(path)
    assert cal.get("forward").scale == 1.0 and not cal.get("forward").measured


def test_drivers_must_report_odometry_age():
    from go2bridge.drivers.base import RobotDriver

    class Forgetful(RobotDriver):
        def status(self): ...
        def odometry(self): ...
        async def stand_up(self): ...
        async def lie_down(self): ...
        async def sit(self): ...
        async def rise(self): ...
        async def trick(self, name): ...
        async def move_velocity(self, vx, vy, vyaw): ...
        async def stop(self): ...

    with pytest.raises(TypeError):
        Forgetful()     # no odometry_age(): must not silently count as always fresh
