"""Walking along y = f(x): the practice robot's path must stay on the curve."""

import math

import pytest

from go2bridge import config
from go2bridge.drivers.mock import MockDriver
from go2bridge.executor import Executor, RunEnded
from go2bridge.program import prepare

X = {"v": "x"}
SIN = {"v": "fn", "fn": "sinr", "a": X}


def curve(fn, lo=0, hi=10, id="c"):
    return {"op": "curve", "id": id, "fn": fn, "from": lo, "to": hi}


async def walk(program_fn, robot=None, **kw):
    robot = robot or MockDriver(virtual_time=True, pose="standing", **kw)
    path, events = [], []
    real = robot.move_velocity

    async def spy(vx, vy, w):
        path.append((robot.x, robot.y, vx, vy))
        await real(vx, vy, w)
    robot.move_velocity = spy

    async def emit(e):
        events.append(e)
    await Executor(robot, emit, "r").run(prepare({"version": 1, "body": [program_fn]})[0])
    await robot.sleep(1.0)
    robot.odometry()
    return robot, path, events


def worst_error(path, f, lo=0.0):
    """How far (metres) the robot was from the curve, over the walk."""
    return max(abs(y - f(lo + x / config.STEP_METERS) * config.STEP_METERS) for x, y, _vx, _vy in path)


async def test_sine_from_0_to_10_stays_on_the_curve():
    robot, path, _ = await walk(curve(SIN))
    assert robot.x == pytest.approx(10 * config.STEP_METERS, abs=0.06)
    assert abs(robot.y - math.sin(10) * config.STEP_METERS) < 0.05
    assert worst_error(path, math.sin) < 0.05
    assert max(abs(vy) for *_xy, vy in [(p[0], p[1], p[3]) for p in path]) <= config.SPEED_SIDE + 1e-9
    assert robot._vel == (0.0, 0.0, 0.0)


async def test_a_straight_slanted_line():
    robot, path, _ = await walk(curve({"v": "op", "op": "mul", "a": 0.5, "b": X}, 0, 6))
    assert worst_error(path, lambda x: 0.5 * x) < 0.05
    assert robot.y == pytest.approx(0.5 * 6 * config.STEP_METERS, abs=0.05)


async def test_a_steep_curve_makes_the_robot_slow_down_not_slide():
    _, path, _ = await walk(curve({"v": "op", "op": "mul", "a": 3, "b": SIN}, 0, 6))
    forward = {round(p[2], 3) for p in path}
    assert min(forward) < config.SPEED_FORWARD            # slower than a plain walk
    assert all(abs(p[3]) <= config.SPEED_SIDE + 1e-9 for p in path)


async def test_curve_values_are_held_to_the_limit():
    wave = {"v": "op", "op": "mul", "a": 6, "b": {"v": "fn", "fn": "sinr", "a": {"v": "op", "op": "div", "a": X, "b": 3}}}
    robot, path, _ = await walk(curve(wave, 0, 5))                 # would reach 6 steps; held to 4
    assert max(abs(y) for _x, y, *_ in path) <= config.CURVE_MAX_Y * config.STEP_METERS + 0.05
    assert max(abs(y) for _x, y, *_ in path) > 0.9                # and it did go out to the limit


async def test_the_shape_starts_where_the_robot_stands():
    """cos x is 1 at x = 0: the robot must not lunge sideways, it walks the shape of cos x."""
    cos = {"v": "fn", "fn": "cosr", "a": X}
    robot, path, _ = await walk(curve(cos, 0, 6))
    assert max(abs(y) for _x, y, *_ in path[:5]) < 0.02
    assert worst_error(path, lambda x: math.cos(x) - 1) < 0.05


async def test_a_curve_that_jumps_sideways_at_once_cannot_be_followed():
    with pytest.raises(RunEnded) as e:
        await walk(curve({"v": "op", "op": "mul", "a": 100, "b": SIN}, 0, 4))
    assert e.value.reason == "robot_stuck"


async def test_it_walks_along_a_start_direction_that_is_not_zero():
    robot = MockDriver(virtual_time=True, pose="standing")
    robot.yaw = robot._yaw_total = math.radians(90)         # the robot faces the world's +y
    robot, path, _ = await walk(curve(SIN, 0, 6), robot=robot)
    assert robot.y == pytest.approx(6 * config.STEP_METERS, abs=0.06)       # it went "forward" = +y
    assert abs(robot.x - (-math.sin(6) * config.STEP_METERS)) < 0.06         # and sideways was -x


async def test_too_long_a_walk_is_shortened_with_a_message():
    robot, _, events = await walk(curve(SIN, 0, 40))
    assert robot.x == pytest.approx(config.CURVE_MAX_STEPS * config.STEP_METERS, abs=0.06)
    warn = next(e for e in events if e["type"] == "warning")
    assert warn["detail"] == {"field": "to", "from": 40, "to": 12}


async def test_nothing_happens_for_an_empty_range():
    robot, path, _ = await walk(curve(SIN, 5, 5))
    assert path == [] and robot.x == 0


async def test_a_robot_that_cannot_follow_is_stopped():
    with pytest.raises(RunEnded) as e:
        await walk(curve(SIN), fault="blocked")
    assert e.value.reason == "robot_stuck"
    with pytest.raises(RunEnded) as e:
        await walk(curve(SIN), fault="frozen_odometry")
    assert e.value.reason == "robot_stuck"


async def test_the_function_can_use_variables_and_the_x_reads_zero_outside():
    robot = MockDriver(virtual_time=True, pose="standing")
    program = {"version": 1, "body": [
        {"op": "set_var", "id": "s", "name": "amp", "value": 2},
        curve({"v": "op", "op": "mul", "a": {"v": "var", "name": "amp"}, "b": SIN}, 0, 3)]}
    ex = Executor(robot, lambda e: __import__("asyncio").sleep(0), "r")
    await ex.run(prepare(program)[0])
    assert ex.scope.curve_x == 0.0


async def test_inverse_proportion_from_1_to_6_can_be_followed():
    inverse = {"v": "op", "op": "div", "a": 3, "b": X}
    robot, path, _ = await walk(curve(inverse, 1, 6))
    f = lambda x: 3 / x - 3                                    # the shape, from where the robot stands
    assert worst_error(path, lambda x: f(1 + x), lo=0) < 0.06
    assert robot.y == pytest.approx((3 / 6 - 3) * config.STEP_METERS, abs=0.06)


async def test_inverse_proportion_through_zero_cannot_be_followed():
    with pytest.raises(RunEnded) as e:
        await walk(curve({"v": "op", "op": "div", "a": 3, "b": X}, -2, 2))
    assert e.value.reason == "robot_stuck"
