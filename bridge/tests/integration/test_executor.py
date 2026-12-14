import asyncio
import math

import pytest

from go2bridge.drivers.mock import MockDriver
from go2bridge.executor import Executor, RunEnded


def prog(*body):
    return {"version": 1, "body": list(body)}


async def run(driver, program, time_cap=300.0):
    events = []

    async def emit(e):
        events.append(e)

    await Executor(driver, emit, "run1", time_cap=time_cap).run(program)
    return events


def started(events):
    return [e["blockId"] for e in events if e["type"] == "block_started"]


@pytest.fixture
def robot():
    return MockDriver(virtual_time=True)    # exact and repeatable (see "closed-loop moves")


async def test_blocks_run_in_order_and_auto_stand(robot):
    events = await run(robot, prog(
        {"op": "trick", "id": "a", "trick": "hello"},
        {"op": "pose", "id": "b", "pose": "sit"},
        {"op": "pose", "id": "c", "pose": "lie_down"},
    ))
    assert started(events) == ["a", "b", "c"]
    # Lying down from sitting gets up first: the robot lies down from standing.
    assert robot.calls == ["stand_up", "trick:hello", "sit", "rise", "lie_down"]
    assert robot.pose == "lying"


async def test_move_distance(robot):
    await run(robot, prog({"op": "move", "id": "m", "direction": "forward", "steps": 4}))
    assert robot.x == pytest.approx(1.0, abs=0.08)
    assert abs(robot.y) < 0.01
    assert robot._vel == (0.0, 0.0, 0.0), "must stop after moving"


async def test_square_returns_near_start(robot):
    events = await run(robot, prog({"op": "repeat", "id": "r", "times": 4, "body": [
        {"op": "move", "id": "m", "direction": "forward", "steps": 2},
        {"op": "turn", "id": "t", "direction": "right", "degrees": 90},
    ]}))
    assert started(events).count("t") == 4
    assert math.hypot(robot.x, robot.y) < 0.25
    assert abs(robot.yaw) < math.radians(15)


async def test_forever_hits_time_cap(robot):
    with pytest.raises(RunEnded) as e:
        await run(robot, prog({"op": "forever", "id": "f", "body": [
            {"op": "wait", "id": "w", "seconds": 1}]}), time_cap=0.05)
    assert e.value.reason == "time_limit"


async def test_disconnect_mid_run_fails_and_stops():
    robot = MockDriver(time_scale=200.0)    # real clock: the cable is pulled 20 ms into the walk

    async def unplug():
        await asyncio.sleep(0.02)
        robot.connected = False

    asyncio.create_task(unplug())
    with pytest.raises(RunEnded) as e:
        await run(robot, prog({"op": "move", "id": "m", "direction": "forward", "steps": 8}))
    assert e.value.reason == "not_connected"
    assert robot._vel == (0.0, 0.0, 0.0)


async def test_if_battery_low(robot):
    robot.battery = 25
    events = await run(robot, prog({"op": "if_battery_low", "id": "i", "body": [
        {"op": "pose", "id": "s", "pose": "sit"}]}))
    assert "s" in started(events)
    robot.battery = 80
    events = await run(robot, prog({"op": "if_battery_low", "id": "i", "body": [
        {"op": "pose", "id": "s", "pose": "sit"}]}))
    assert "s" not in started(events)


# --- closed-loop moves (research.md R7) ------------------------------------------------
# Accuracy tests use the simulator's virtual clock: it only moves when the code sleeps, so the
# results are exactly repeatable. With a sped-up real clock, a 22 ms pause of the test process
# (garbage collection) became 0.2 s of robot time and a 6.7 cm error, and tests were flaky.

from go2bridge import config  # noqa: E402
from go2bridge.calibration import MOVE_KINDS, Calibration, MoveCal  # noqa: E402


def move(direction, steps, id="m"):
    return {"op": "move", "id": id, "direction": direction, "steps": steps}


def turn(direction, degrees, id="t"):
    return {"op": "turn", "id": id, "direction": direction, "degrees": degrees}


def repeat(times, *body):
    return {"op": "repeat", "id": "r", "times": times, "body": list(body)}


def precise(**kw):
    return MockDriver(virtual_time=True, pose="standing", **kw)


async def at_rest(robot):
    """Let any coasting finish, then bring the simulation up to date."""
    await robot.sleep(1.0)
    robot.odometry()


@pytest.mark.parametrize("direction,steps,axis,sign", [
    ("forward", 1, "x", 1), ("forward", 8, "x", 1), ("backward", 4, "x", -1),
    ("left", 2, "y", 1), ("right", 4, "y", -1)])
async def test_moves_end_on_target_despite_coasting(direction, steps, axis, sign):
    robot = precise()
    await run(robot, prog(move(direction, steps)))
    await at_rest(robot)
    assert getattr(robot, axis) * sign == pytest.approx(steps * config.STEP_METERS, abs=0.005)


async def test_without_stopping_early_the_robot_overshoots():
    robot = precise()
    robot.calibration = Calibration.uniform(stop_lag=0.0, source="neutral")
    await run(robot, prog(move("forward", 4)))
    await at_rest(robot)
    assert robot.x - 1.0 > 0.03, "coasting after StopMove should carry it past the target"


@pytest.mark.parametrize("direction,sign", [("left", 1), ("right", -1)])
async def test_turn_ends_on_target(direction, sign):
    robot = precise()
    await run(robot, prog(turn(direction, 90)))
    await at_rest(robot)
    assert robot._yaw_total == pytest.approx(sign * math.radians(90), abs=math.radians(0.5))


async def test_repeated_moves_do_not_count_coasting_twice():
    robot = precise()
    await run(robot, prog(repeat(4, turn("right", 90))))
    await at_rest(robot)
    assert -math.degrees(robot._yaw_total) == pytest.approx(360, abs=2)    # was ~25° short

    robot = precise()
    await run(robot, prog(repeat(4, move("forward", 1))))
    await at_rest(robot)
    # was ~17 cm short. What is left: after each walk the robot still creeps a few mm below
    # SETTLE_SPEED, which the next walk counts (-0.5 cm over four walks).
    assert robot.x == pytest.approx(1.0, abs=0.01)


async def test_back_and_forth_returns_to_start():
    robot = precise()
    await run(robot, prog(repeat(5, move("forward", 1, "f"), move("backward", 1, "b"))))
    await at_rest(robot)
    assert abs(robot.x) < 0.01


async def test_moving_from_lying_is_not_mistaken_for_stuck():
    robot = MockDriver(virtual_time=True, pose="lying")
    await run(robot, prog(move("forward", 1)))
    assert robot.calls[0] == "stand_up"


async def test_frozen_odometry_stops_the_robot_quickly():
    robot = precise(fault="frozen_odometry")
    t0 = robot.now()
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 8)))
    assert (e.value.status, e.value.reason) == ("failed", "robot_stuck")
    assert robot._vel == (0.0, 0.0, 0.0)
    assert robot.now() - t0 < config.STALL_WINDOW_S + config.STALL_START_GRACE_S + 0.3
    assert robot.x < 0.5, "before the stall check, a frozen reading walked on for ~4.3 m"


async def test_odometry_freezing_mid_move_stops_soon_after():
    robot = precise()

    async def freeze_at_half_a_metre():
        for _ in range(100_000):
            if robot.odometry()[0] >= 0.5:
                robot.freeze_odometry()
                return
            await asyncio.sleep(0)          # one look per control tick (virtual clock)

    freezer = asyncio.create_task(freeze_at_half_a_metre())
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 8)))
    await freezer
    assert e.value.reason == "robot_stuck"
    # At most one stall window at full speed, plus the coasting after StopMove.
    assert robot.x - 0.5 < config.STALL_WINDOW_S * config.SPEED_FORWARD + 0.1


async def test_blocked_robot_is_reported_stuck():
    robot = precise(fault="blocked")
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 4)))
    assert e.value.reason == "robot_stuck"
    assert abs(robot.x) < 0.01


async def test_turn_with_frozen_yaw_is_reported_stuck():
    robot = precise(fault="frozen_odometry")
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(turn("left", 360)))
    assert e.value.reason == "robot_stuck"
    assert math.degrees(robot._yaw_total) < 90, "before the stall check it spun for ~16 s"


async def test_turning_the_wrong_way_is_reported_stuck():
    robot = precise(yaw_scale=-1.0)    # odometry reports turns with the opposite sign
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(turn("left", 90)))
    assert e.value.reason == "robot_stuck"


async def test_odometry_that_stops_arriving_stops_the_robot():
    robot = precise(fault="silent_odometry")
    t0 = robot.now()
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 8)))
    assert (e.value.status, e.value.reason) == ("failed", "no_robot_data")
    assert robot.now() - t0 < config.ODOM_STALE_S + 0.3
    assert robot._vel == (0.0, 0.0, 0.0)


async def test_very_slow_progress_ends_at_the_timeout():
    robot = MockDriver(virtual_time=True, pose="standing", fault="slow_floor")   # 35% of speed
    t0 = robot.now()
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 8)))
    timeout = 2.0 / config.SPEED_FORWARD * config.MOVE_TIMEOUT_FACTOR + 1.0
    assert e.value.reason == "robot_stuck"
    assert robot.now() - t0 >= timeout, "35% of speed must pass the stall check, then time out"
    assert 1.0 < robot.x < 2.0


async def test_calibration_corrects_an_odometry_scale_error():
    robot = precise(odom_scale=1.1)     # odometry over-counts by 10%: the robot falls short
    await run(robot, prog(move("forward", 4)))
    await at_rest(robot)
    assert robot.x == pytest.approx(1.0 / 1.1, abs=0.005)

    robot = precise(odom_scale=1.1)
    robot.calibration = Calibration({k: MoveCal(1 / 1.1, robot.response_s, True) for k in MOVE_KINDS},
                                    source="file")
    await run(robot, prog(move("forward", 4)))
    await at_rest(robot)
    assert robot.x == pytest.approx(1.0, abs=0.005)


# --- outside stops: the remote, low battery lie-down (review findings) ---------------------

def wait(seconds, id="w"):
    return {"op": "wait", "id": id, "seconds": seconds}


def trick(name="hello", id="k"):
    return {"op": "trick", "id": id, "trick": name}


async def later(seconds, action):
    await asyncio.sleep(seconds)
    action()


async def test_damping_with_the_remote_stops_the_run_and_never_restands():
    robot = MockDriver(time_scale=20.0, pose="standing")
    asyncio.create_task(later(0.05, lambda: setattr(robot, "pose", "damping")))  # during the trick
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(trick(), move("forward", 2)))
    assert (e.value.status, e.value.reason) == ("stopped", "robot_damped")
    assert "stand_up" not in robot.calls and robot.x == 0.0


async def test_a_damped_robot_can_start_and_is_stood_up_first():
    """Our robot's firmware reports damping after every lie-down (2026-11-04): a new run must
    be able to stand it up, or nothing works until an adult uses the remote."""
    from go2bridge.safety import can_run
    robot = MockDriver(virtual_time=True, pose="damping")
    assert can_run(robot.status()) == (True, None)
    await run(robot, prog(move("forward", 1)))
    assert robot.calls == ["stand_up"] and robot.x > 0.2


class DampsWhenLyingDown(MockDriver):
    """Like our Go2 (controller "normal"): after StandDown it reports damping (mode 7)."""

    async def lie_down(self):
        await super().lie_down()
        self.pose = "damping"


async def test_lie_down_then_stand_up_again_on_a_robot_that_damps_when_lying():
    robot = DampsWhenLyingDown(virtual_time=True, pose="standing")
    await run(robot, prog(move("forward", 1), {"op": "pose", "id": "l", "pose": "lie_down"},
                          wait(1), {"op": "pose", "id": "u", "pose": "stand_up"},
                          move("forward", 1, "m2"), trick()))
    assert robot.calls == ["lie_down", "stand_up", "trick:hello"]
    # ...and walking straight after lying down stands it up by itself, as from lying.
    robot = DampsWhenLyingDown(virtual_time=True, pose="standing")
    await run(robot, prog({"op": "pose", "id": "l", "pose": "lie_down"}, move("forward", 1)))
    assert robot.calls == ["lie_down", "stand_up"]


async def test_lying_down_by_itself_during_a_wait_stops_the_run():
    robot = MockDriver(time_scale=20.0, pose="standing")
    asyncio.create_task(later(0.02, lambda: setattr(robot, "pose", "lying")))
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 1), wait(2), move("forward", 2, "m2")))
    assert (e.value.status, e.value.reason) == ("stopped", "pose_changed")
    assert robot.calls.count("stand_up") == 0


async def test_lying_down_during_a_trick_is_not_undone_by_the_next_walk():
    robot = MockDriver(time_scale=20.0, pose="standing")
    asyncio.create_task(later(0.05, lambda: setattr(robot, "pose", "lying")))   # during "hello"
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 1), trick(), move("forward", 2, "m2")))
    assert e.value.reason == "pose_changed"
    assert "stand_up" not in robot.calls


async def test_the_program_may_still_lie_down_and_stand_up_again():
    robot = MockDriver(time_scale=50.0, pose="standing")
    await run(robot, prog(move("forward", 1), {"op": "pose", "id": "p", "pose": "lie_down"},
                          wait(0.5), move("forward", 1, "m2"),
                          {"op": "pose", "id": "s", "pose": "sit"}, trick()))
    assert robot.calls == ["lie_down", "stand_up", "sit", "rise", "trick:hello"]


async def test_lying_at_the_start_still_stands_up():
    robot = MockDriver(time_scale=50.0, pose="lying")
    await run(robot, prog(wait(0.2), move("forward", 1)))
    assert robot.calls == ["stand_up"]


@pytest.mark.parametrize("start,target,calls,end", [
    ("lying", "sit", ["stand_up", "sit"], "sitting"),          # seen failing 2026-11-05
    ("damping", "sit", ["stand_up", "sit"], "sitting"),        # our robot after lying down
    ("lying", "rise", ["stand_up"], "standing"),               # RiseSit was refused too
    ("sitting", "stand_up", ["rise"], "standing"),
    ("sitting", "lie_down", ["rise", "lie_down"], "lying"),
    ("standing", "sit", ["sit"], "sitting"),
    ("standing", "lie_down", ["lie_down"], "lying"),
    ("lying", "recover", ["recover"], "standing"),
    ("standing", "stand_up", [], "standing"),                  # already there: nothing to do
    ("sitting", "sit", [], "sitting"),
    ("lying", "lie_down", [], "lying"),
    ("standing", "recover", [], "standing"),
])
async def test_poses_start_from_a_pose_they_can_start_from(start, target, calls, end):
    """Like walks, which stand a lying robot up first. The robot sits and lies down from
    standing, and RiseSit gets it up only from sitting."""
    robot = MockDriver(virtual_time=True, pose=start)
    await run(robot, prog({"op": "pose", "id": "p", "pose": target}))
    assert robot.calls == calls and robot.pose == end


async def test_a_refused_pose_ends_the_run_instead_of_going_on():
    robot = MockDriver(virtual_time=True, pose="standing")
    robot.refuse["Sit"] = 4201
    with pytest.raises(RunEnded) as e:
        await run(robot, prog({"op": "pose", "id": "p", "pose": "sit"}, trick()))
    assert (e.value.status, e.value.reason) == ("failed", "robot_refused")
    assert "trick:hello" not in robot.calls


async def test_the_practice_robot_refuses_like_the_real_one():
    """Sent while lying, Sit and RiseSit were refused (4201) on our Go2 (2026-11-05)."""
    from go2bridge.drivers.base import ActionRefused
    for method in ("sit", "rise"):
        robot = MockDriver(virtual_time=True, pose="lying")
        with pytest.raises(ActionRefused) as e:
            await getattr(robot, method)()
        assert e.value.code == 4201 and robot.pose == "lying"


# --- odometry that is not a number ---------------------------------------------------------

class GlitchyOdometry(MockDriver):
    """Returns `bad` instead of the real odometry while `glitch(n)` is true (n = read count)."""

    def __init__(self, glitch, bad=(math.nan, math.nan, math.nan), **kw):
        super().__init__(**kw)
        self.glitch, self.bad, self.reads = glitch, bad, 0

    def odometry(self):
        real = super().odometry()
        self.reads += 1
        return self.bad if self.glitch(self.reads) else real


async def test_single_bad_readings_are_skipped():
    robot = GlitchyOdometry(lambda n: n % 15 == 0, virtual_time=True, pose="standing")
    await run(robot, prog(turn("left", 180)))
    await at_rest(robot)
    assert math.degrees(robot._yaw_total) == pytest.approx(180, abs=1)


async def test_bad_odometry_at_the_start_does_not_move_the_robot():
    robot = GlitchyOdometry(lambda n: True, virtual_time=True, pose="standing")
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 4)))
    assert e.value.reason == "no_robot_data"
    assert not any(kind == "Move" for _t, kind in robot.commands)


@pytest.mark.parametrize("bad", [(math.inf, 0.0, 0.0), (math.nan, math.nan, math.nan)])
async def test_lasting_bad_odometry_mid_move_stops_the_robot(bad):
    robot = GlitchyOdometry(lambda n: n > 20, bad=bad, virtual_time=True, pose="standing")
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(move("forward", 8)))
    assert e.value.reason == "no_robot_data", "an infinite reading must not count as arrived"
    assert robot._vel == (0.0, 0.0, 0.0)
    assert robot.x < 1.0


# --- slow starts -------------------------------------------------------------------------

async def test_raising_the_start_grace_helps_short_moves(monkeypatch):
    monkeypatch.setattr(config, "STALL_START_GRACE_S", 1.5)
    robot = MockDriver(virtual_time=True, pose="standing", start_delay_s=1.4)
    await run(robot, prog(turn("left", 15)))        # timeout used to be 1.65 s, below the delay
    await at_rest(robot)
    # The shortest turns end while still speeding up, so they come out ~1° long (R7).
    assert math.degrees(robot._yaw_total) == pytest.approx(15, abs=1.5)


class ReportsCode2WhileMoving(MockDriver):
    """Like our Go2 (older firmware, recorded 2026-11-04): error_code is 2 while it walks."""

    async def move_velocity(self, vx, vy, vyaw):
        await super().move_velocity(vx, vy, vyaw)
        self.error_code = 2 if (vx or vy or vyaw) else 0


async def test_a_walking_state_code_does_not_end_the_run():
    """Every walk and turn ended after 0.5 s with "The robot has a problem" (robot_error)."""
    robot = ReportsCode2WhileMoving(virtual_time=True, pose="standing")
    await run(robot, prog(move("forward", 4), turn("left", 90), move("forward", 2, "m2")))
    await at_rest(robot)
    assert robot.x == pytest.approx(1.0, abs=0.01)
    assert robot.y == pytest.approx(0.5, abs=0.01)
    assert math.degrees(robot.yaw) == pytest.approx(90, abs=1)


async def test_a_lasting_error_code_still_blocks_the_start():
    from go2bridge.safety import can_run
    robot = MockDriver(pose="standing")
    robot.error_code = 7
    assert can_run(robot.status()) == (False, "robot_error")
    assert can_run(robot.status(), running=True) == (True, None)
