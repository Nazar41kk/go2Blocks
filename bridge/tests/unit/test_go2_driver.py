"""Go2SdkDriver state handling, fed with fake DDS messages (no SDK or robot needed)."""

import math
from types import SimpleNamespace

import pytest

from go2bridge import calibration, config
from go2bridge.calibration import MOVE_KINDS, Calibration, MoveCal
from go2bridge.drivers.go2_sdk import Go2SdkDriver


def low(soc=77):
    return SimpleNamespace(bms_state=SimpleNamespace(soc=soc))


def sport(x=1.0, y=2.0, yaw=0.5, mode=1, error_code=0):
    return SimpleNamespace(mode=mode, error_code=error_code, position=[x, y, 0.0],
                           imu_state=SimpleNamespace(rpy=[0.0, 0.0, yaw]))


@pytest.fixture
def driver(tmp_path, monkeypatch):
    monkeypatch.setenv("GO2_CALIBRATION", str(tmp_path / "calibration.json"))
    return Go2SdkDriver(interface="en7")


def test_not_connected_before_the_sdk_starts(driver):
    st = driver.status()
    assert (st.connection, st.note) == ("disconnected", "not_connected")
    assert driver.odometry_age() == math.inf


def test_connected_needs_motion_data_not_just_battery(driver):
    driver._client = object()
    driver._on_low(low())
    st = driver.status()
    assert (st.connection, st.note) == ("connecting", "no_motion_data")

    driver._on_sport(sport())
    st = driver.status()
    assert st.connection == "connected" and st.note is None
    assert st.battery_percent == 77
    assert st.odom == {"x": 1.0, "y": 2.0, "yaw": 0.5}
    assert driver.odometry() == (1.0, 2.0, 0.5)
    assert driver.odometry_age() < 0.5


def test_motion_data_stopping_is_detected(driver):
    driver._client = object()
    driver._on_low(low())
    driver._on_sport(sport())
    driver._last_sport -= config.STATE_STALE_S + 0.1     # motion data stops, battery continues
    assert driver.status().note == "no_motion_data"
    assert driver.odometry_age() > config.ODOM_STALE_S
    driver._last_low -= config.STATE_STALE_S + 0.1       # then everything stops
    assert driver.status().note == "no_robot_data"


def test_uses_the_calibration_file(driver, tmp_path):
    assert not driver.calibration.calibrated
    cal = Calibration({k: MoveCal(0.97, 0.18, True) for k in MOVE_KINDS}, source="file")
    calibration.save(cal, tmp_path / "calibration.json")
    again = Go2SdkDriver(interface="en7")
    assert again.calibration.calibrated
    assert again.calibration.get("forward") == MoveCal(0.97, 0.18, True)


def test_damping_is_its_own_pose(driver):
    """Our Go2 (controller "normal") reported mode 7 after StandDown (2026-11-04). Damping does
    not block a new run; during a run, the executor stops on damping it did not cause."""
    from go2bridge.safety import can_run
    driver._client = object()
    driver._on_low(low())
    driver._on_sport(sport(mode=7))      # 7 = damping (Unitree's mode list)
    st = driver.status()
    assert st.pose == "damping"
    assert can_run(st) == (True, None)


def test_missing_battery_data_blocks_runs(driver):
    """Without LowState the 20% battery floor could not be enforced (review finding)."""
    from go2bridge.safety import can_run
    driver._client = object()
    driver._on_sport(sport())
    st = driver.status()
    assert (st.connection, st.note) == ("connecting", "no_battery_data")
    assert can_run(st) == (False, "no_battery_data")


def test_stop_and_move_share_one_thread_in_order(driver):
    """Move and StopMove must reach the robot in the order they were sent."""
    import asyncio
    import threading

    class Client:
        def __init__(self):
            self.calls = []

        def Move(self, *a):
            self.calls.append(("Move", threading.current_thread().name))
            return 0

        def StopMove(self):
            self.calls.append(("StopMove", threading.current_thread().name))
            return 3104                  # an error code: must be logged, not ignored

    async def go():
        driver._client = client = Client()
        await asyncio.gather(driver.move_velocity(0.3, 0, 0), driver.stop(),
                             driver.move_velocity(0.3, 0, 0))
        return client.calls

    calls = asyncio.run(go())
    assert [c for c, _ in calls] == ["Move", "StopMove", "Move"]
    assert len({t for _, t in calls}) == 1 and calls[0][1].startswith("go2-motion")


# --- tricks, stunts, gaits, firmware (research.md R13) ----------------------------------

import asyncio  # noqa: E402

from go2bridge import actions  # noqa: E402
from go2bridge.drivers.base import ActionRefused  # noqa: E402
from go2bridge.drivers.go2_sdk import DEFAULT_ROBOT_VOLUME, _SportCalls  # noqa: E402
from go2bridge.safety import can_run  # noqa: E402


class FakeSport:
    """Records SportClient calls; `codes` makes a method answer with an error code."""

    def __init__(self, codes=None):
        self.calls = []
        self.codes = codes or {}

    def __getattr__(self, method):
        def call(*args):
            self.calls.append((method, *args))
            return self.codes.get(method, 0)
        return call


@pytest.fixture
def fast(monkeypatch):
    """Short action durations, so the tests do not wait for real seconds."""
    import dataclasses

    def quick(a):
        return dataclasses.replace(
            a, seconds=0.05, keyframes=tuple((pose, 0.06) for pose, _s in a.keyframes),
            older=a.older and quick(a.older), mcf=a.mcf and quick(a.mcf))

    for table in (actions.TRICKS, actions.STUNTS):
        for name, a in list(table.items()):
            monkeypatch.setitem(table, name, quick(a))
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.STREAM_RESEND_S", 0.01)
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.STUNT_SETTLE_S", 0.0)


class FakeSwitcher:
    """The motion switcher: CheckMode reports `mode`; a SelectMode shows after `lag` checks."""

    def __init__(self, mode="normal", lag=1, select_code=0, check_code=0):
        self.mode, self.lag, self.calls = mode, lag, []
        self.select_code, self.check_code = select_code, check_code
        self.pending = None

    def CheckMode(self):
        self.calls.append("CheckMode")
        if self.check_code:
            return self.check_code, None
        if self.pending:
            name, left = self.pending
            if left <= 0:
                self.mode, self.pending = name, None
            else:
                self.pending = (name, left - 1)
        return 0, {"form": "0", "name": self.mode}

    def SelectMode(self, name):
        self.calls.append(("SelectMode", name))
        if not self.select_code:
            self.pending = (name, self.lag)
        return self.select_code, None


@pytest.fixture
def quick_modes(monkeypatch):
    """Mode switches settle in a moment instead of 5-10 s."""
    from go2bridge.drivers import go2_sdk
    monkeypatch.setattr(go2_sdk, "MODE_SETTLE_S", {"ai": 0.05, "normal": 0.05})
    monkeypatch.setattr(go2_sdk, "MODE_POLL_S", 0.01)
    monkeypatch.setattr(go2_sdk, "MODE_SWITCH_TIMEOUT_S", 0.3)


def connected(driver, firmware="mcf", codes=None):
    """A connected driver with fake clients: (short-timeout client, long-timeout client)."""
    driver._client, driver._long = FakeSport(codes), FakeSport(codes)
    driver.firmware_mode = firmware
    driver._on_low(low())
    driver._on_sport(sport(mode=0 if firmware == "mcf" else 1,
                           error_code=1013 if firmware == "mcf" else 0))
    return driver._client, driver._long


def test_tricks_and_one_shot_stunts_use_the_long_timeout_client(driver, fast):
    """They reply when they are done: Dance2 takes about 37 s, the default timeout is 5 s."""
    short, long = connected(driver)
    asyncio.run(driver.trick("heart"))
    asyncio.run(driver.trick("bow"))
    asyncio.run(driver.stunt("front_jump"))
    assert long.calls == [("Heart",), ("Scrape",), ("FrontJump",)]
    assert short.calls == [("BalanceStand",)], "only the stand-still before the stunt"
    assert config.ACTION_TIMEOUT_S > max(a.seconds for a in actions.TRICKS.values()) + 10


@pytest.mark.parametrize("code,reason", [(3203, "move_not_supported"), (3104, "robot_refused")])
def test_an_error_code_is_raised_not_ignored(driver, fast, code, reason):
    connected(driver, codes={"BackFlip": code})
    with pytest.raises(ActionRefused) as e:
        asyncio.run(driver.stunt("back_flip"))
    assert (e.value.code, e.value.reason) == (code, reason)


def test_a_held_stunt_is_always_ended_again(driver, fast, monkeypatch):
    short, _ = connected(driver)
    asyncio.run(driver.stunt("handstand"))
    assert short.calls == [("BalanceStand",), ("HandStand", True), ("HandStand", False)]

    # Cancelled halfway (STOP): still back on four legs.
    monkeypatch.setitem(actions.STUNTS, "hop",
                        actions.Action("FreeJump", 5.0, on=(True,), off=(False,)))
    short.calls.clear()

    async def cancel_midway():
        task = asyncio.create_task(driver.stunt("hop"))
        await asyncio.sleep(0.05)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(cancel_midway())
    assert short.calls == [("BalanceStand",), ("FreeJump", True), ("FreeJump", False)]


def test_a_refused_held_stunt_is_not_ended_twice(driver, fast):
    short, _ = connected(driver, codes={"HandStand": 3203})
    with pytest.raises(ActionRefused):
        asyncio.run(driver.stunt("handstand"))
    assert short.calls == [("BalanceStand",), ("HandStand", True)]


def test_a_look_is_streamed_like_move_and_levelled_again(driver, fast):
    short, _ = connected(driver)
    asyncio.run(driver.trick("look_up"))
    tilt = actions.TRICKS["look_up"].on
    assert short.calls[0] == ("BalanceStand",)
    assert short.calls[1:-1] and all(c == ("Euler", *tilt) for c in short.calls[1:-1])
    assert len(short.calls) >= 4, "re-sent while held"
    assert short.calls[-1] == ("Euler", 0.0, 0.0, 0.0)


def test_euler_and_freewalk_are_sent_the_way_the_cpp_sdk_does():
    import json as _json

    class Sdk:
        def __init__(self):
            self.sent = []
            self.registered = set()

        def _RegistApi(self, api, priority):
            self.registered.add(api)

        def _CallNoReply(self, api, param):
            self.sent.append(("no-reply", api, _json.loads(param)))
            return 0

        def _Call(self, api, param):
            self.sent.append(("reply", api, _json.loads(param)))
            return 0, None

    sdk = Sdk()
    calls = _SportCalls(sdk)
    assert calls.Euler(0.1, -0.2, 0.3) == 0 and calls.FreeWalk() == 0
    assert sdk.sent == [("no-reply", 1007, {"x": 0.1, "y": -0.2, "z": 0.3}),
                        ("reply", 2045, {"data": True})]

    # The older firmware's calls that the vendored SDK dropped (research.md R14).
    assert {1011, 1013, 1014, 1019, 1021, 1033} <= sdk.registered
    sdk.sent.clear()
    calls.WiggleHips(), calls.SwitchGait(2), calls.ContinuousGait(True), calls.BodyHeight(-0.12)
    assert sdk.sent == [("reply", 1033, {}), ("reply", 1011, {"data": 2}),
                        ("reply", 1019, {"data": True}), ("reply", 1013, {"data": -0.12})]
    # Older firmware's AI mode (research.md R15).
    # Unitree's SDK before firmware 1.1.6 (research.md R17); not the community table's 13xx.
    assert {1039, 1040, 1042, 1044, 1046, 1047, 1050, 1051} <= sdk.registered
    assert not {1037, 1038} & sdk.registered, "Dance3/4: 3203 on our robot (2026-11-05)"
    assert not {1302, 1304} & sdk.registered
    sdk.sent.clear()
    calls.BackFlipAi(True), calls.HandStandAi(False)
    assert sdk.sent == [("reply", 1044, {"data": True}), ("reply", 1039, {"data": False})]


def test_running_selects_the_gait_once_and_raises_the_speed_cap(driver):
    short, _ = connected(driver)
    assert asyncio.run(driver.set_style("run")) is True
    assert asyncio.run(driver.set_style("run")) is False
    assert short.calls == [("TrotRun",)]
    assert driver.status().style == "run"

    asyncio.run(driver.move_velocity(5.0, 5.0, 5.0))
    assert short.calls[-1] == ("Move", config.RUN_MAX_VX, config.RUN_MAX_VY, config.MAX_VYAW)
    asyncio.run(driver.set_style("walk"))
    asyncio.run(driver.move_velocity(5.0, 5.0, 5.0))
    assert short.calls[-1] == ("Move", config.MAX_VX, config.MAX_VY, config.MAX_VYAW)
    assert driver.status().style == "walk"


def test_stopmove_and_actions_make_the_gait_be_selected_again(driver, fast):
    short, _ = connected(driver)
    asyncio.run(driver.set_style("run"))
    asyncio.run(driver.stop())
    assert driver.status().style is None
    asyncio.run(driver.set_style("run"))
    asyncio.run(driver.trick("hello"))
    asyncio.run(driver.set_style("run"))
    assert [c for c in short.calls if c == ("TrotRun",)] == [("TrotRun",)] * 3


def test_older_firmware_walks_and_runs_with_switchgait(driver):
    """Our Go2 (older firmware) answers 3203 to StaticWalk/TrotRun; SwitchGait is its way."""
    short, _ = connected(driver, firmware="older")
    assert asyncio.run(driver.set_style("run")) is True
    assert short.calls == [("SwitchGait", 2)] and driver.status().style == "run"
    assert asyncio.run(driver.set_style("walk")) is True
    assert short.calls[-1] == ("SwitchGait", 1)
    with pytest.raises(ActionRefused) as e:              # no AI gait on older firmware
        asyncio.run(driver.set_style("ai"))
    assert e.value.reason == "move_not_supported"


def test_unknown_firmware_falls_back_to_switchgait(driver):
    short, _ = connected(driver, firmware=None, codes={"TrotRun": 3203})
    assert asyncio.run(driver.set_style("run")) is True
    assert short.calls == [("TrotRun",), ("SwitchGait", 2)]


def test_a_firmware_without_any_gait_call_still_walks(driver):
    short, _ = connected(driver, firmware=None, codes={"StaticWalk": 3203, "SwitchGait": 3203})
    assert asyncio.run(driver.set_style("walk")) is False
    assert asyncio.run(driver.set_style("walk")) is False
    assert short.calls == [("StaticWalk",), ("SwitchGait", 1)], "asked once, then its own gait"


@pytest.mark.parametrize("firmware,kind,name", [("mcf", "trick", "crouch"),
                                                ("mcf", "trick", "squats"),
                                                ("mcf", "trick", "wallow"),
                                                ("mcf", "stunt", "hop_spin_left"),
                                                ("mcf", "stunt", "hop_spin_right")])
def test_a_move_the_firmware_lacks_is_refused_without_trying(driver, fast, firmware, kind, name):
    short, long = connected(driver, firmware=firmware)
    driver._switcher = FakeSwitcher()
    with pytest.raises(ActionRefused) as e:
        asyncio.run(getattr(driver, kind)(name))
    assert e.value.reason == "move_not_supported"
    assert short.calls == [] and long.calls == []
    assert not [c for c in driver._switcher.calls if c != "CheckMode"], "no mode switch"


def test_wiggle_hips_on_mcf_is_our_own_tilting(driver, fast):
    short, long = connected(driver)
    asyncio.run(driver.trick("wiggle_hips"))
    methods = {c[0] for c in short.calls + long.calls}
    assert methods == {"BalanceStand", "Euler"}, "no WiggleHips call: the robot does not have it"
    sent = [c[1:] for c in short.calls if c[0] == "Euler"]
    assert (0.18, 0.0, 0.25) in sent and (-0.18, 0.0, -0.25) in sent, "roll against yaw, both ways"
    assert short.calls[-1] == ("Euler", 0.0, 0.0, 0.0), "level again"


def test_march_on_mcf_steps_forward_and_back_without_the_gait_call(driver, fast, monkeypatch):
    short, long = connected(driver)
    monkeypatch.setitem(actions.TRICKS, "march", __import__("dataclasses").replace(
        actions.TRICKS["march"].mcf, seconds=2.2))
    monkeypatch.setattr(config, "CONTROL_HZ", 20.0)
    asyncio.run(driver.trick("march"))
    methods = {c[0] for c in short.calls + long.calls}
    assert "ContinuousGait" not in methods
    speeds = {c[1] for c in short.calls if c[0] == "Move" and c[1] != 0.0}
    assert speeds == {config.MARCH_SPEED, -config.MARCH_SPEED}, "forward, then back: stays put"
    assert short.calls[-1] == ("Move", 0.0, 0.0, 0.0)


def _spy_states(driver):
    """Fake clients that note the robot's reported state (error_code) at every call."""
    seen = []

    class Spy(FakeSport):
        def __getattr__(self, method):
            inner = super().__getattr__(method)

            def call(*args):
                seen.append((method, int(driver._sport.error_code)))
                return inner(*args)
            return call
    driver._client, driver._long = Spy(), Spy()
    return seen


def test_a_tilt_waits_until_the_robot_is_in_balance_stand(driver, fast):
    """The first lean of a program did nothing: Euler went out while the robot was still
    changing from its FreeWalk gait (state 100) to balance stand (1013)."""
    connected(driver)
    seen = _spy_states(driver)
    driver._on_sport(sport(mode=0, error_code=100))

    async def scenario():
        async def settle():
            await asyncio.sleep(0.2)
            driver._on_sport(sport(mode=0, error_code=1013))
        task = asyncio.create_task(settle())
        await driver.trick("lean_left")
        await task
    asyncio.run(scenario())
    first_tilt = next(state for method, state in seen if method == "Euler")
    assert first_tilt == 1013, "no tilt before the robot was in balance stand"


def test_a_robot_that_never_shows_balance_stand_is_waited_for_once(driver, fast, monkeypatch):
    import time
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.BALANCE_WAIT_S", 0.3)
    connected(driver)
    driver._on_sport(sport(mode=0, error_code=100))
    t0 = time.monotonic()
    asyncio.run(driver.trick("lean_left"))
    first = time.monotonic() - t0
    assert first >= 0.3 and driver._balance_unseen
    t0 = time.monotonic()
    asyncio.run(driver.trick("lean_left"))
    assert time.monotonic() - t0 < 0.25, "the second one does not wait again"


@pytest.mark.parametrize("name", ["back_flip", "handstand"])
def test_ai_moves_without_a_motion_switcher_are_refused(driver, fast, name):
    """Older firmware does them only in its AI mode, which needs the motion switcher."""
    short, long = connected(driver, firmware="older")
    with pytest.raises(ActionRefused) as e:
        asyncio.run(driver.stunt(name))
    assert e.value.reason == "move_not_supported"
    assert short.calls == [] and long.calls == []


def test_older_firmware_moves_on_older_firmware(driver, fast):
    short, long = connected(driver, firmware="older")
    asyncio.run(driver.trick("wiggle_hips"))
    asyncio.run(driver.trick("crouch"))
    asyncio.run(driver.trick("march"))
    assert long.calls == [("WiggleHips",)]
    assert short.calls[:3] == [("BodyHeight", -0.12), ("BodyHeight", 0.0), ("ContinuousGait", True)]
    # March: the continuous gait shows only while stepping, so tiny Move commands keep it going.
    steps = short.calls[3:-2]
    assert steps and all(c == ("Move", config.MARCH_SPEED, 0.0, 0.0) for c in steps)
    assert short.calls[-2:] == [("ContinuousGait", False), ("Move", 0.0, 0.0, 0.0)]


def test_an_animation_streams_its_poses_in_order_then_levels(driver, fast):
    short, _ = connected(driver)
    asyncio.run(driver.trick("nod"))
    assert short.calls[0] == ("BalanceStand",) and short.calls[-1] == ("Euler", 0.0, 0.0, 0.0)
    sent = [c[1:] for c in short.calls[1:-1]]
    poses = [pose for pose, _s in actions.TRICKS["nod"].keyframes]
    order = [p for i, p in enumerate(sent) if i == 0 or p != sent[i - 1]]
    assert order == poses, "each pose in turn"
    assert len(sent) > len(poses), "re-sent while held"


@pytest.mark.parametrize("code,pose", [(1013, "standing"), (100, "standing"), (1002, "standing"),
                                       (1001, "damping"), (1004, "lying"), (2006, "lying"),
                                       (1007, "sitting"), (1006, "moving"), (2011, "moving")])
def test_mcf_firmware_reports_its_state_in_error_code(driver, code, pose):
    """On firmware 1.1.6+ error_code is the state (research.md R13), not an error: reading it
    as an error would refuse every run, and the remote's damp would go unnoticed."""
    connected(driver)
    driver._on_sport(sport(mode=0, error_code=code))
    st = driver.status()
    assert (st.pose, st.error_code) == (pose, 0)
    assert can_run(st) == (True, None)


def test_an_unknown_mcf_code_is_treated_as_an_error(driver, monkeypatch):
    monkeypatch.setattr(config, "ERROR_PERSIST_S", 0.0)
    connected(driver)
    driver._on_sport(sport(mode=0, error_code=4321))
    st = driver.status()
    assert (st.pose, st.error_code) == ("unknown", 4321)
    assert can_run(st) == (False, "robot_error")


def test_mcf_is_recognised_without_the_motion_switcher(driver, monkeypatch):
    monkeypatch.setattr(config, "ERROR_PERSIST_S", 0.0)
    connected(driver, firmware=None)
    driver._on_sport(sport(mode=0, error_code=1001))
    assert driver.status().pose == "damping"
    driver._on_sport(sport(mode=7, error_code=0))       # older firmware: mode is the state
    assert driver.status().pose == "damping" and driver.status().error_code == 0
    driver._on_sport(sport(mode=1, error_code=5))
    assert driver.status().error_code == 5


def test_stand_up_falls_back_to_recovery_stand_when_still_down(driver, monkeypatch):
    """Our robot reports damping after lying down; if StandUp does not get it up from there,
    RecoveryStand (get up from any position) is tried."""
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.POSE_SECONDS",
                        {k: 0.01 for k in ("stand_up", "lie_down", "sit", "rise", "recover")})
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.STAND_CHECK_S", 0.01)
    short, _ = connected(driver, firmware="normal")
    driver._on_sport(sport(mode=7))                     # still damped after StandUp
    asyncio.run(driver.stand_up())
    assert short.calls == [("StandUp",), ("BalanceStand",), ("RecoveryStand",), ("BalanceStand",)]

    short.calls.clear()
    driver._on_sport(sport(mode=1))                     # standing: no fallback
    asyncio.run(driver.stand_up())
    assert short.calls == [("StandUp",), ("BalanceStand",)]


def test_an_error_code_flicker_is_not_a_fault(driver, monkeypatch):
    """Our Go2 reports error_code 2 for an instant when it starts walking (2026-11-04). That
    ended a run with "The robot has a problem". Only a code that lasts counts."""
    from go2bridge.safety import can_run
    monkeypatch.setattr(config, "ERROR_PERSIST_S", 0.2)
    connected(driver, firmware="normal")
    driver._on_sport(sport(mode=3, error_code=2))
    assert driver.status().error_code == 0 and can_run(driver.status()) == (True, None)
    driver._on_sport(sport(mode=3, error_code=0))     # gone again 50 ms later
    driver._err_since -= 1.0
    assert driver.status().error_code == 0

    driver._on_sport(sport(mode=3, error_code=7))     # a code that stays
    driver._err_since -= 0.3
    driver._on_sport(sport(mode=3, error_code=7))
    assert driver.status().error_code == 7
    assert can_run(driver.status()) == (False, "robot_error")


@pytest.mark.parametrize("answer,firmware", [((3203, None), "older"), ((0, True), "mcf")])
def test_the_firmware_is_asked_again_until_the_robot_answers(driver, monkeypatch, answer, firmware):
    """Right after connecting the robot may not answer yet (3102/3104). Our Go2 answers 3203:
    older firmware, without the combined mcf controller (2026-11-04)."""
    monkeypatch.setattr(config, "FIRMWARE_RETRY_S", 0.01)

    class Client:
        answers = [(3102, None), (3104, None), answer]

        def AutoRecoveryGet(self):
            return self.answers.pop(0)

    driver._client = Client()
    asyncio.run(driver._detect_firmware())
    assert driver.firmware_mode == firmware



def test_an_action_right_after_a_walk_waits_until_the_robot_stands_still(driver, fast):
    """Jump forward straight after walking was refused with 4201 (2026-11-04): the robot was
    still in locomotion (mode 3). Wait for balance stand (mode 1) first."""
    short, long = connected(driver, firmware="older")
    driver._on_sport(sport(mode=3))                     # still walking

    async def scenario():
        async def settle():
            await asyncio.sleep(0.3)
            driver._on_sport(sport(mode=1))             # stands still
        settled = asyncio.create_task(settle())
        await driver.stunt("front_jump")
        await settled

    t0 = __import__("time").monotonic()
    asyncio.run(scenario())
    assert __import__("time").monotonic() - t0 >= 0.3
    assert short.calls[0] == ("BalanceStand",) and long.calls == [("FrontJump",)]


def test_a_busy_robot_is_asked_again(driver, fast, monkeypatch):
    monkeypatch.setattr("asyncio.sleep", _quick_sleep)
    short, long = connected(driver, firmware="older")
    answers = iter([4201, 4201, 0])
    long.codes = {}
    original = long.__getattr__

    def front_jump(*args):
        long.calls.append(("FrontJump", *args))
        return next(answers)

    long.FrontJump = front_jump
    asyncio.run(driver.stunt("front_jump"))
    assert long.calls == [("FrontJump",)] * 3


def test_a_robot_that_stays_busy_ends_the_run(driver, fast, monkeypatch):
    monkeypatch.setattr("asyncio.sleep", _quick_sleep)
    connected(driver, firmware="older", codes={"FrontJump": 4201})
    with pytest.raises(ActionRefused) as e:
        asyncio.run(driver.stunt("front_jump"))
    assert e.value.code == 4201 and e.value.reason == "robot_refused"


_real_sleep = asyncio.sleep


async def _quick_sleep(seconds, *a, **k):
    await _real_sleep(min(seconds, 0.001))


def test_stop_during_a_march_sends_no_move_after_stopmove(driver, fast, monkeypatch):
    import dataclasses
    monkeypatch.setitem(actions.TRICKS, "march",
                        dataclasses.replace(actions.TRICKS["march"], seconds=5.0))
    short, _ = connected(driver, firmware="older")
    driver._motion = None       # run motion calls inline for the test

    async def scenario():
        task = asyncio.create_task(driver.trick("march"))
        await asyncio.sleep(0.15)
        task.cancel()
        await driver.stop()
        with pytest.raises(asyncio.CancelledError):
            await task

    monkeypatch.setattr(type(driver), "_call", _inline_call)
    asyncio.run(scenario())
    names = [c[0] for c in short.calls]
    assert "StopMove" in names
    assert "Move" not in names[names.index("StopMove"):]
    assert ("ContinuousGait", False) in short.calls


async def _inline_call(self, method, *args, motion=False, long=False):
    client = self._long if long else self._client
    return getattr(client, method)(*args) or 0


def test_lights_and_photo_use_the_vui_and_camera_services(driver):
    class Vui:
        def __init__(self):
            self.levels = []

        def SetBrightness(self, level):
            self.levels.append(level)
            return 0

    class Camera:
        def GetImageSample(self):
            return 0, list(b"\xff\xd8jpeg")

    connected(driver)
    driver._vui, driver._camera = Vui(), Camera()
    asyncio.run(driver.set_lights(10))
    assert driver._vui.levels == [10] and driver.status().lights == 10
    data, media = asyncio.run(driver.photo())
    assert media == "image/jpeg" and data.startswith(b"\xff\xd8")

    driver._vui = driver._camera = None             # the services did not start
    with pytest.raises(ActionRefused):
        asyncio.run(driver.set_lights(3))
    with pytest.raises(ActionRefused):
        asyncio.run(driver.photo())


def _wav_with_peak(peak, path):
    import array
    import wave
    samples = array.array("h", [0, peak, -peak, peak // 2] * 100)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(44100)
        w.writeframes(samples.tobytes())


def test_loud_music_is_lowered_for_the_robot_and_quiet_music_is_not(tmp_path):
    import array
    import io
    import wave
    from go2bridge.drivers.go2_sdk import ROBOT_MAX_PEAK, _robot_wav

    def peak_of(data):
        with wave.open(io.BytesIO(data), "rb") as w:
            samples = array.array("h")
            samples.frombytes(w.readframes(w.getnframes()))
            return max(abs(x) for x in samples), w.getframerate(), w.getnchannels()

    loud, quiet = tmp_path / "loud.wav", tmp_path / "quiet.wav"
    _wav_with_peak(29000, loud)
    _wav_with_peak(8000, quiet)
    peak, rate, channels = peak_of(_robot_wav(loud))
    assert abs(peak - ROBOT_MAX_PEAK * 32768) < 40 and (rate, channels) == (44100, 1)
    assert peak_of(_robot_wav(quiet))[0] == 8000, "a quiet file is left as it is"


def test_music_goes_over_the_webrtc_link_on_the_cable_and_falls_back_to_dds(driver, monkeypatch):
    from go2bridge.drivers import go2_sdk, webrtc_link

    class FakeLink:
        fail = False
        connected = True

        def __init__(self, ip):
            self.ip, self.closed = ip, False

        def connect(self, timeout=None):
            if FakeLink.fail:
                raise webrtc_link.LinkError("no")

        def close(self):
            self.closed = True

    monkeypatch.setattr(go2_sdk.webrtc_link, "WebRtcLink", FakeLink)
    connected(driver)
    dds = object()
    driver.transport, driver._audio = "ethernet", dds
    asyncio.run(driver._prefer_audio_link())
    assert driver._audio is not dds and driver._audio_dds is dds
    assert driver._audio_link.ip == driver.robot_ip

    driver._audio_link.connected = False            # the link drops: DDS again
    asyncio.run(driver._audio_call(go2_sdk.AUDIO_LIST, {}))
    assert driver._audio is dds and driver._audio_link is None

    FakeLink.fail = True                            # no link: DDS stays
    asyncio.run(driver._prefer_audio_link())
    assert driver._audio is dds and driver._audio_link is None
    FakeLink.fail = False
    driver.transport = "wifi"                       # Wi-Fi already is a WebRTC link
    asyncio.run(driver._prefer_audio_link())
    assert driver._audio is dds and driver._audio_link is None


def test_the_robot_speaker_is_put_at_full_volume_unless_it_is_full_already(driver):
    class Vui:
        def __init__(self, volume, code=0):
            self.volume, self.code, self.set = volume, code, []

        def GetVolume(self):
            return self.code, self.volume

        def SetVolume(self, level):
            self.set.append(level)
            return 0

    connected(driver)
    for start, expected in ((0, [DEFAULT_ROBOT_VOLUME]), (3, [DEFAULT_ROBOT_VOLUME]), (10, [])):
        driver._vui = Vui(start)
        asyncio.run(driver._ensure_robot_volume())
        assert driver._vui.set == expected
    driver._vui = Vui(None, code=3102)              # unreadable: set it (it may be 0)
    asyncio.run(driver._ensure_robot_volume())
    assert driver._vui.set == [DEFAULT_ROBOT_VOLUME]


def test_walking_goes_through_obstacle_avoidance_and_control_comes_back_before_a_pose(driver):
    class Avoid:
        def __init__(self, refuse=0):
            self.calls, self.refuse = [], refuse

        def SwitchSet(self, on):
            self.calls.append(("switch", on))
            return self.refuse

        def UseRemoteCommandFromApi(self, on):
            self.calls.append(("remote", on))
            return 0

        def Move(self, vx, vy, vyaw):
            self.calls.append(("move", vx))
            return 0

    connected(driver)
    driver._avoid = Avoid()
    asyncio.run(driver.move_velocity(0.0, 0.0, 0.0))        # nothing to steer: not switched on
    assert driver._avoid.calls == []
    asyncio.run(driver.move_velocity(0.2, 0.0, 0.0))
    assert driver._avoid.calls == [("switch", True), ("remote", True), ("move", 0.2)]
    asyncio.run(driver._release_avoidance())
    assert driver._avoid.calls[-2:] == [("move", 0.0), ("remote", False)]
    driver._avoid = Avoid()
    asyncio.run(driver.set_avoidance(False))                 # the block: a plain Move
    asyncio.run(driver.move_velocity(0.2, 0.0, 0.0))
    assert driver._avoid.calls == []
    driver._avoid, driver._avoid_wanted = Avoid(refuse=3203), True
    asyncio.run(driver.move_velocity(0.2, 0.0, 0.0))         # refused: walks without it
    assert driver._avoid_broken and driver._avoid_on is False


def test_slow_mode_shares_the_walking_gait_but_not_its_name(driver):
    short, _ = connected(driver, firmware="older")
    asyncio.run(driver.set_style("walk"))
    assert asyncio.run(driver.set_style("slow")) is False, "same gait: nothing to switch"
    assert driver.status().style == "slow" and short.calls == [("SwitchGait", 1)]


def _services(driver, monkeypatch, *, missing=(), mode=(0, {"form": "0", "name": "normal"}),
              brightness=(0, 4)):
    """Fake extras for the connect-time service check; `missing` are never found by DDS."""
    import time

    from go2bridge.drivers import go2_sdk

    class Switcher:
        def CheckMode(self):
            return mode

    class Vui:
        def GetBrightness(self):
            return brightness

    monkeypatch.setattr(config, "SERVICE_PROBE_S", 0.6)
    monkeypatch.setattr(config, "FIRMWARE_RETRY_S", 0.01)
    driver._client = SimpleNamespace(_sdk=SimpleNamespace(name="sport"))
    driver._vui, driver._switcher = Vui(), Switcher()
    driver._camera = SimpleNamespace(name="camera")
    names = {id(driver._client._sdk): "sport", id(driver._vui): "lights",
             id(driver._camera): "camera", id(driver._switcher): "mode switcher"}
    monkeypatch.setattr(go2_sdk, "_matched", lambda c: names[id(c)] not in missing)
    driver._dds_started = time.monotonic()


def test_the_connect_check_finds_the_services_and_reads_mode_and_lights(driver, monkeypatch):
    """Read-only, at connect (research.md R15): which services DDS found, the switcher's mode,
    and the lights' brightness, so "blink" puts them back as they were."""
    _services(driver, monkeypatch)
    asyncio.run(driver._probe_services())
    assert set(driver.services) == {"sport", "lights", "camera", "mode switcher"}
    assert driver.motion_mode == "normal"
    assert driver._lights == 4


def test_the_connect_check_names_services_it_cannot_find(driver, monkeypatch, caplog):
    """In the packaged app the motion switcher once stayed unfound for 50 s (3102)."""
    import logging

    _services(driver, monkeypatch, missing=("mode switcher", "lights"), mode=(3102, None),
              brightness=(3102, None))
    with caplog.at_level(logging.INFO, logger="go2bridge.drivers.go2_sdk"):
        asyncio.run(driver._probe_services())
    assert set(driver.services) == {"sport", "camera"}
    assert "not found in 1 s: lights, mode switcher" in caplog.text
    assert driver.motion_mode is None and driver._lights is None


def selects(switcher):
    return [c[1] for c in switcher.calls if c != "CheckMode"]


def test_older_firmware_walks_the_ai_way_in_its_ai_mode(driver, quick_modes):
    """Older firmware has no FreeWalk (3203, seen 2026-11-04): AI walking is its AI mode,
    chosen through the motion switcher (research.md R15)."""
    short, _ = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("normal")
    assert asyncio.run(driver.set_style("ai")) is True
    assert selects(switcher) == ["ai"] and driver.motion_mode == "ai"
    assert driver.status().style == "ai"
    assert asyncio.run(driver.set_style("ai")) is False, "already in AI mode"
    asyncio.run(driver.stop())                           # StopMove keeps the motion mode
    assert asyncio.run(driver.set_style("ai")) is False
    assert selects(switcher) == ["ai"]

    assert asyncio.run(driver.set_style("walk")) is True  # back to normal mode, then its gait
    assert selects(switcher) == ["ai", "normal"] and short.calls[-1] == ("SwitchGait", 1)
    assert ("FreeWalk",) not in short.calls


def test_older_firmware_does_ai_stunts_in_ai_mode_and_tricks_in_normal_mode(driver, fast,
                                                                           quick_modes):
    short, long = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("normal")
    asyncio.run(driver.stunt("back_flip"))
    assert selects(switcher) == ["ai"] and long.calls == [("BackFlipAi", True)]
    asyncio.run(driver.stunt("handstand"))               # held: on, then off again
    asyncio.run(driver.stunt("side_flip"))
    asyncio.run(driver.stunt("hop"))
    assert selects(switcher) == ["ai"], "no switch while in AI mode"
    assert [c for c in short.calls if c[0] == "HandStandAi"] == [("HandStandAi", True),
                                                                ("HandStandAi", False)]
    assert [c for c in short.calls if c[0] == "FreeJumpAi"] == [("FreeJumpAi", True),
                                                               ("FreeJumpAi", False)]
    assert long.calls[-1] == ("LeftFlipAi", True)

    asyncio.run(driver.trick("hello"))                   # a normal-mode trick: switch back
    assert selects(switcher) == ["ai", "normal"] and long.calls[-1] == ("Hello",)
    asyncio.run(driver.stunt("front_flip"))              # works in normal mode (2026-11-04)
    assert selects(switcher) == ["ai", "normal"] and long.calls[-1] == ("FrontFlip",)


def test_the_robot_left_in_ai_mode_is_switched_back_for_tricks(driver, fast, quick_modes):
    """The mode is asked before each move: the remote or Unitree's app may have changed it."""
    _, long = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("ai")
    asyncio.run(driver.trick("dance1"))
    assert selects(switcher) == ["normal"] and long.calls == [("Dance1",)]


def test_an_unknown_mode_counts_as_normal(driver, fast, quick_modes):
    """If the switcher does not answer, normal moves go ahead without switching; AI moves
    are refused once the switch cannot be confirmed."""
    _, long = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher(check_code=3104)
    asyncio.run(driver.trick("hello"))
    assert long.calls == [("Hello",)] and selects(switcher) == []
    with pytest.raises(ActionRefused) as e:
        asyncio.run(driver.stunt("back_flip"))
    assert e.value.code == 3104 and e.value.reason == "robot_refused"
    assert selects(switcher) == ["ai"] and long.calls == [("Hello",)], "no flip unconfirmed"


def test_a_refused_mode_switch_ends_the_move(driver, fast, quick_modes):
    _, long = connected(driver, firmware="older")
    driver._switcher = FakeSwitcher(select_code=3203)
    with pytest.raises(ActionRefused) as e:
        asyncio.run(driver.stunt("back_flip"))
    assert e.value.reason == "move_not_supported" and long.calls == []


def test_stop_during_a_mode_switch_leaves_the_mode_to_be_asked_again(driver, fast, quick_modes):
    _, long = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("normal", lag=10_000)   # never confirms

    async def stop_midway():
        task = asyncio.create_task(driver.stunt("cross_step"))
        await asyncio.sleep(0.05)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(stop_midway())
    assert driver.motion_mode is None and long.calls == []
    switcher.pending, switcher.mode = None, "ai"       # it did switch after all
    asyncio.run(driver.stunt("cross_step"))
    assert selects(switcher) == ["ai"], "asked, not switched again"


def test_mcf_firmware_never_switches_modes(driver, fast, quick_modes):
    short, long = connected(driver, firmware="mcf")
    driver._switcher = switcher = FakeSwitcher("mcf")
    asyncio.run(driver.set_style("ai"))
    asyncio.run(driver.stunt("back_flip"))
    assert switcher.calls == [] and short.calls == [("FreeWalk",), ("BalanceStand",)]
    assert long.calls == [("BackFlip",)]


def test_a_mode_switch_that_answers_late_is_confirmed_by_the_mode(driver, fast, quick_modes):
    """SelectMode may reply only after the switch, later than the client's 3 s (3104)."""
    _, long = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("normal")
    select = switcher.SelectMode

    def late(name):
        select(name)
        return 3104, None

    switcher.SelectMode = late
    asyncio.run(driver.stunt("back_flip"))
    assert driver.motion_mode == "ai" and long.calls == [("BackFlipAi", True)]


@pytest.fixture
def quick_poses(monkeypatch):
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.POSE_SECONDS",
                        {k: 0.01 for k in ("stand_up", "lie_down", "sit", "rise", "recover")})
    monkeypatch.setattr("go2bridge.drivers.go2_sdk.STAND_CHECK_S", 0.01)


@pytest.mark.parametrize("pose,method", [("sit", "Sit"), ("rise", "RiseSit"),
                                         ("lie_down", "StandDown"), ("stand_up", "StandUp"),
                                         ("recover", "RecoveryStand")])
def test_a_refused_pose_is_raised_not_ignored(driver, quick_poses, pose, method):
    """Sit answered 4201 while the robot was lying, and the program went on as if it sat
    (2026-11-05). Now the refusal ends the run with a message."""
    connected(driver, firmware="older", codes={method: 4201})
    with pytest.raises(ActionRefused) as e:
        asyncio.run(getattr(driver, pose)())
    assert (e.value.code, e.value.reason) == (4201, "robot_refused")


def test_sitting_waits_until_the_robot_stands_still(driver, quick_poses):
    """Right after a walk the robot is still in locomotion and refuses with 4201."""
    short, _ = connected(driver, firmware="older")
    driver._on_sport(sport(mode=3))                     # still walking

    async def scenario():
        async def settle():
            await asyncio.sleep(0.2)
            driver._on_sport(sport(mode=1))
        settled = asyncio.create_task(settle())
        await driver.sit()
        await settled

    asyncio.run(scenario())
    assert short.calls[:2] == [("BalanceStand",), ("Sit",)]


def test_a_pose_the_ai_mode_does_not_know_is_asked_again_in_normal_mode(driver, quick_poses,
                                                                       quick_modes):
    _, _ = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("ai")
    driver.motion_mode = "ai"

    class ModeAware(FakeSport):
        def __getattr__(self, method):
            def call(*args):
                self.calls.append((method, *args))
                return 3203 if method == "StandDown" and switcher.mode == "ai" else 0
            return call

    driver._client = short = ModeAware()
    asyncio.run(driver.lie_down())
    assert [c for c in short.calls if c == ("StandDown",)] == [("StandDown",)] * 2
    assert selects(switcher) == ["normal"] and driver.motion_mode == "normal"


def test_older_firmware_tries_its_own_ids_then_the_newer_ones(driver, fast, quick_modes):
    """In AI mode, the ID from Unitree's SDK before firmware 1.1.6 first; if the robot does not
    know it (3203), the 2041-2051 call (research.md R17)."""
    short, long = connected(driver, firmware="older", codes={
        "BackFlipAi": 3203, "HandStandAi": 3203, "FreeBoundAi": 3203, "FreeBound": 3203})
    driver._switcher = FakeSwitcher("normal")
    asyncio.run(driver.stunt("back_flip"))
    assert long.calls == [("BackFlipAi", True), ("BackFlip",)]
    asyncio.run(driver.stunt("handstand"))
    assert short.calls[-3:] == [("HandStandAi", True), ("HandStand", True),
                                ("HandStand", False)], "the refused call is not ended"
    with pytest.raises(ActionRefused) as e:              # neither: it does not know it
        asyncio.run(driver.stunt("bound"))
    assert e.value.reason == "move_not_supported"
    assert short.calls[-2:] == [("FreeBoundAi", True), ("FreeBound", True)]


def test_the_undocumented_hop_spins_run_in_normal_mode(driver, fast, quick_modes):
    """Unitree's SDK before 1.1.6. HopSpinLeft shares 1039 with the AI mode's handstand, so it
    must be sent in normal mode."""
    short, long = connected(driver, firmware="older")
    driver._switcher = switcher = FakeSwitcher("ai")
    asyncio.run(driver.stunt("hop_spin_left"))
    assert selects(switcher) == ["normal"] and long.calls == [("HopSpinLeft",)]
    asyncio.run(driver.stunt("hop_spin_right"))
    assert long.calls[1:] == [("HopSpinRight",)]


def test_mcf_firmware_never_tries_the_older_ids(driver, fast):
    _, long = connected(driver, firmware="mcf", codes={"BackFlip": 3203})
    with pytest.raises(ActionRefused):
        asyncio.run(driver.stunt("back_flip"))
    assert long.calls == [("BackFlip",)]


def test_squats_set_the_body_height_down_and_up(driver, fast):
    short, _ = connected(driver, firmware="older")
    asyncio.run(driver.trick("squats"))
    heights = [c[1] for c in short.calls if c[0] == "BodyHeight"]
    assert heights == [-0.12, 0.0, -0.12, 0.0, -0.12, 0.0, 0.0], "no resends: not streamed"


# --- our dances (research.md R18) -------------------------------------------------------------

class FakeVui:
    def __init__(self):
        self.levels = []

    def SetBrightness(self, level):
        self.levels.append(level)
        return 0


SHORT_DANCE = actions.Action("Dance", 0.3, dance=(
    ("lights", 10, 0.0), ("pose", (0.0, 0.2, 0.0), 0.06), ("step", (0.0, 0.25, 0.0), 0.06),
    ("pose", (0.1, 0.0, 0.0), 0.06)))


def test_a_dance_streams_poses_and_steps_and_ends_level(driver, fast, monkeypatch):
    short, _ = connected(driver, firmware="older")
    driver._vui, driver._lights = FakeVui(), 0
    monkeypatch.setitem(actions.TRICKS, "dance3", SHORT_DANCE)
    asyncio.run(driver.trick("dance3"))
    kinds = [c[0] for c in short.calls]
    assert kinds[0] == "BalanceStand"
    first_move, last_move = kinds.index("Move"), len(kinds) - 1 - kinds[::-1].index("Move")
    assert set(short.calls[1:first_move]) == {("Euler", 0.0, 0.2, 0.0)}
    assert short.calls[last_move] == ("Move", 0.0, 0.0, 0.0), "halt before the next pose"
    assert short.calls[last_move + 1] == ("BalanceStand",)
    assert short.calls[-1] == ("Euler", 0.0, 0.0, 0.0), "ends level"
    assert ("Euler", 0.1, 0.0, 0.0) in short.calls[last_move + 2:]
    assert driver._vui.levels == [10, 0], "the lights as they were"


def test_stop_during_a_dance_sends_no_move_after_it(driver, fast, monkeypatch):
    short, _ = connected(driver, firmware="older")
    driver._vui, driver._lights = FakeVui(), 3
    monkeypatch.setitem(actions.TRICKS, "dance4", actions.Action("Dance", 5.0, dance=(
        ("lights", 10, 0.0), ("step", (0.3, 0.0, 0.0), 5.0))))

    async def stop_midway():
        task = asyncio.create_task(driver.trick("dance4"))
        await asyncio.sleep(0.1)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(stop_midway())
    assert short.calls[-1] == ("Euler", 0.0, 0.0, 0.0)
    assert ("Move", 0.0, 0.0, 0.0) not in short.calls, "no Move after STOP"
    assert driver._vui.levels == [10, 3]


def test_a_robot_without_lights_still_dances(driver, fast, monkeypatch):
    short, _ = connected(driver, firmware="older")
    monkeypatch.setitem(actions.TRICKS, "dance3", SHORT_DANCE)
    asyncio.run(driver.trick("dance3"))                  # no VuiClient: lights are skipped
    assert ("Euler", 0.1, 0.0, 0.0) in short.calls


def test_dance4_ends_with_a_wave(driver, fast):
    _, long = connected(driver, firmware="older")
    dance = actions.TRICKS["dance4"]
    assert dance.dance[-1] == ("trick", "hello", 0.0)
    assert dance.firmware == "any" and dance.mode is None, "normal mode: Euler"


# --- the dances' music (research.md R19) -----------------------------------------------------------

def test_the_music_starts_when_the_dance_itself_starts(driver, fast, monkeypatch):
    short, long = connected(driver, firmware="older")
    order = []

    async def started():
        order.append(("music",) + (tuple(long.calls[-1:]) or ("-",)))

    asyncio.run(driver.trick("dance1", on_start=started))   # the robot's own: before its call
    assert order == [("music", "-")] and long.calls == [("Dance1",)]
    order.clear()
    monkeypatch.setitem(actions.TRICKS, "dance3", actions.Action(
        "Dance", 0.1, dance=(("pose", (0.0, 0.2, 0.0), 0.06),), music="dance3"))
    short.calls.clear()

    async def started_ours():
        order.append(list(short.calls))

    asyncio.run(driver.trick("dance3", on_start=started_ours))   # ours: after BalanceStand
    assert order == [[("BalanceStand",)]]


def test_a_move_tried_twice_starts_its_music_once():
    from go2bridge.drivers.go2_sdk import _once
    calls = []

    async def started():
        calls.append(1)

    once = _once(started)
    asyncio.run(once())
    asyncio.run(once())
    assert calls == [1] and _once(None) is None


def test_the_robots_beat_is_found_from_its_motion():
    """A body that turns fastest twice a second: 120 beats a minute, from 0.5 s on."""
    import math as m

    from go2bridge.drivers.go2_sdk import motion_tempo
    samples = [(t / 100, 0.0 if t < 50 else abs(m.sin(m.pi * 2 * (t - 50) / 100)) * 2.0)
               for t in range(0, 1700, 2)]
    bpm, strength, moving = motion_tempo(samples)
    assert bpm == pytest.approx(120, abs=4) and strength > 0.5 and 0.45 < moving < 0.75
    assert motion_tempo(samples[:50]) is None, "too short to tell"
    assert motion_tempo([(t / 50, 0.0) for t in range(400)]) is None, "no motion"


def test_slow_lights_do_not_hold_the_dance_up(driver, fast, monkeypatch):
    """SetBrightness once took over 3 s (3104) during dance 4 (2026-11-05) and held the dance
    up: the lights now change in the background, and are left alone after one fails."""
    import time as clock

    class SlowVui:
        def __init__(self):
            self.calls = 0

        def SetBrightness(self, level):
            self.calls += 1
            clock.sleep(0.3)
            return 3104

    connected(driver, firmware="older")
    driver._vui, driver._lights = SlowVui(), 0
    monkeypatch.setitem(actions.TRICKS, "dance3", actions.Action("Dance", 0.3, dance=(
        ("lights", 10, 0.0), ("pose", (0.0, 0.2, 0.0), 0.1), ("lights", 0, 0.0),
        ("pose", (0.0, -0.05, 0.0), 0.1), ("lights", 10, 0.0), ("pose", (0.1, 0.0, 0.0), 0.1))))
    started = clock.monotonic()
    asyncio.run(driver.trick("dance3"))
    took = clock.monotonic() - started
    assert took < 0.3 + 0.3 + 0.2, "the poses kept their time; only the end waits for lights"
    assert driver._vui.calls == 2, "one failed try during the dance, one to put them back"

