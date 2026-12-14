"""Variables, operators and sound blocks in the executor (the iPad core has the same tests)."""

import math

import pytest

from go2bridge import config
from go2bridge.drivers.mock import MockDriver
from go2bridge.executor import Executor, RunEnded, SoundPort
from go2bridge.program import ProgramError, prepare


class FakeSounds(SoundPort):
    def __init__(self):
        self.log = []

    async def play(self, sound, until_done):
        self.log.append(("play", sound, until_done))

    async def stop(self):
        self.log.append(("stop",))

    async def set_volume(self, percent):
        self.log.append(("volume", percent))

    async def set_effect(self, effect, value):
        self.log.append(("effect", effect, value))

    async def clear_effects(self):
        self.log.append(("clear",))


def prog(*body):
    return {"version": 1, "body": list(body)}


async def run(program, robot=None, sounds=None, rnd=None, safe=True):
    robot = robot or MockDriver(virtual_time=True, pose="standing")
    events = []

    async def emit(e):
        events.append(e)

    ex = Executor(robot, emit, "r", sounds=sounds)
    if rnd is not None:
        ex.random.random = rnd
    await ex.run(prepare(program)[0] if safe else program)
    return robot, events, ex


def move(steps, id="m"):
    return {"op": "move", "id": id, "direction": "forward", "steps": steps}


def setv(name, value, id="s"):
    return {"op": "set_var", "id": id, "name": name, "value": value}


async def test_a_computed_number_drives_a_block():
    robot, _, _ = await run(prog(setv("n", {"v": "op", "op": "add", "a": 1, "b": 1}), move({"v": "var", "name": "n"})))
    await robot.sleep(1.0)
    robot.odometry()
    assert robot.x == pytest.approx(0.5, abs=0.01)         # 2 steps of 25 cm


async def test_a_computed_number_is_clamped_with_a_warning():
    robot, events, _ = await run(prog(move({"v": "op", "op": "mul", "a": 100, "b": 100})))
    await robot.sleep(1.0)
    robot.odometry()
    assert robot.x == pytest.approx(8 * config.STEP_METERS, abs=0.05)       # the limit is 8 steps
    warning = next(e for e in events if e["type"] == "warning")
    assert warning["blockId"] == "m" and warning["detail"] == {"field": "steps", "from": 10000, "to": 8}


async def test_typed_numbers_are_clamped_by_prepare_as_before():
    _, warnings = prepare(prog(move(99)))
    assert warnings[0]["detail"] == {"field": "steps", "from": 99, "to": 8}


async def test_repeat_with_a_computed_count():
    _, events, _ = await run(prog({"op": "repeat", "id": "r", "times": {"v": "random", "from": 2, "to": 4},
                                   "body": [{"op": "wait", "id": "w", "seconds": 0.1}]}), rnd=lambda: 0.99)
    assert [e["blockId"] for e in events if e["type"] == "block_started"].count("w") == 4


async def test_change_variable_and_if_with_a_comparison():
    robot, events, ex = await run(prog(
        setv("score", 1),
        {"op": "change_var", "id": "c", "name": "score", "by": 4},
        {"op": "if", "id": "i", "cond": {"kind": "cmp", "op": "gt", "a": {"v": "var", "name": "score"}, "b": 3},
         "body": [{"op": "pose", "id": "p", "pose": "sit"}], "else": []}))
    assert ex._variables["score"] == 5 and robot.pose == "sitting"


async def test_variables_start_at_zero_in_every_run():
    _, _, ex = await run(prog(setv("a", 5)))
    assert ex._variables == {"a": 5}
    await ex.run(prepare(prog({"op": "wait", "id": "w", "seconds": 0.1}))[0])
    assert ex._variables == {}


async def test_and_or_mix_robot_checks_and_values():
    cond = {"kind": "and", "a": {"kind": "pose", "pose": "standing"},
            "b": {"kind": "cmp", "op": "eq", "a": 1, "b": 1}}
    _, events, _ = await run(prog({"op": "if", "id": "i", "cond": cond, "body": [setv("x", 1, "yes")], "else": []}))
    assert "yes" in [e["blockId"] for e in events if e["type"] == "block_started"]


async def test_chance_takes_a_value():
    cond = {"kind": "chance", "percent": {"v": "op", "op": "mul", "a": 50, "b": 2}}      # 100 %
    _, events, _ = await run(prog({"op": "if", "id": "i", "cond": cond, "body": [setv("x", 1, "yes")], "else": []}))
    assert "yes" in [e["blockId"] for e in events if e["type"] == "block_started"]


async def test_sound_blocks_reach_the_port_in_range():
    sounds = FakeSounds()
    await run(prog(
        {"op": "sound_play", "id": "a", "sound": "dog"},
        {"op": "sound_play_done", "id": "b", "sound": "cat"},
        {"op": "sound_set_volume", "id": "c", "value": 150},
        {"op": "sound_change_volume", "id": "d", "value": -30},
        {"op": "sound_set_effect", "id": "e", "effect": "pitch", "value": 1000},
        {"op": "sound_change_effect", "id": "f", "effect": "pan", "value": -50},
        {"op": "sound_clear_effects", "id": "g"},
        {"op": "sound_stop", "id": "h"}), sounds=sounds)
    assert sounds.log == [("volume", 100.0), ("clear",), ("play", "dog", False), ("play", "cat", True),
                          ("volume", 100.0), ("volume", 70.0), ("effect", "pitch", 360.0),
                          ("effect", "pan", -50.0), ("clear",), ("stop",)]


async def test_play_until_done_waits_and_stop_ends_it():
    import asyncio

    class Slow(FakeSounds):
        async def play(self, sound, until_done):
            self.log.append(("play", sound))
            if until_done:
                await asyncio.sleep(30)

    robot = MockDriver(virtual_time=True, pose="standing")
    task = asyncio.create_task(Executor(robot, lambda e: asyncio.sleep(0), "r", sounds=Slow()).run(
        prepare(prog({"op": "sound_play_done", "id": "a", "sound": "x"}))[0]))
    await asyncio.sleep(0.05)
    assert not task.done()
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task


async def test_sound_blocks_do_nothing_without_a_sound_port():
    await run(prog({"op": "sound_play", "id": "a", "sound": "dog"}))


def test_too_deep_or_too_many_variables_are_refused():
    expr: object = 1
    for _ in range(9):
        expr = {"v": "op", "op": "add", "a": expr, "b": 1}
    with pytest.raises(ProgramError) as e:
        prepare(prog(setv("x", expr)))
    assert e.value.key == "program_too_deep"
    with pytest.raises(ProgramError) as e:
        prepare(prog(*[setv(f"v{i}", 1, f"s{i}") for i in range(51)]))
    assert e.value.key == "program_too_big"


def test_bad_programs_are_refused_by_the_schema():
    for bad in (setv("", 1), setv("x", {"v": "nope"}), {"op": "sound_play", "id": "a"},
                {"op": "sound_set_effect", "id": "a", "effect": "reverb", "value": 1},
                {"op": "if", "id": "i", "cond": {"kind": "cmp", "op": "ge", "a": 1, "b": 2}, "body": []}):
        with pytest.raises(ProgramError):
            prepare(prog(bad))


async def test_walk_until_stops_where_the_check_comes_true_and_at_3_m_otherwise():
    until = lambda cond: {"op": "walk_until", "id": "w", "direction": "forward", "cond": cond}
    calls = [0]

    def rnd():
        calls[0] += 1
        return 0.1 if calls[0] > 30 else 0.9

    robot = MockDriver(virtual_time=True, pose="standing")
    await run(prog(until({"kind": "chance", "percent": 50})), robot=robot, rnd=rnd)
    await robot.sleep(1)
    robot.odometry()
    assert 0.1 < robot.x < 1.5
    robot = MockDriver(virtual_time=True, pose="standing")
    await run(prog(until({"kind": "bool", "value": False})), robot=robot)
    await robot.sleep(1)
    robot.odometry()
    assert abs(robot.x - 3.0) < 0.1


class _LidarRobot(MockDriver):
    near = staticmethod(lambda t: False)

    async def obstacle_ahead(self):
        return 0.5 if self.near(self.now()) else math.inf


async def _ran_inside(robot, within=1):
    events = []

    async def emit(e):
        events.append(e)

    ex = Executor(robot, emit, "r", 300, None, True, None)
    program = prog({"op": "if", "id": "i", "cond": {"kind": "obstacle_ahead", "meters": within},
                    "body": [{"op": "wait", "id": "inside", "seconds": 0.1}]})
    await ex.run(prepare(program)[0])
    return "inside" in [e["blockId"] for e in events if e["type"] == "block_started"]


async def test_something_ahead_must_stay_there_to_count():
    stays = _LidarRobot(virtual_time=True, pose="standing")
    stays.near = lambda t: True
    assert await _ran_inside(stays) is True
    runs_across = _LidarRobot(virtual_time=True, pose="standing")
    t0 = runs_across.now()
    runs_across.near = lambda t: t - t0 < 0.25          # there for 0.25 s only
    assert await _ran_inside(runs_across) is False
    far = _LidarRobot(virtual_time=True, pose="standing")
    far.near = lambda t: True                            # 0.5 m
    assert await _ran_inside(far, within=0.3) is False


async def test_walk_until_something_ahead_stops_for_one_that_stays_not_for_one_that_runs_across():
    walk = prog({"op": "walk_until", "id": "w", "direction": "forward",
                 "cond": {"kind": "obstacle_ahead", "meters": 1}})
    stays = _LidarRobot(virtual_time=True, pose="standing")
    t0 = stays.now()
    stays.near = lambda t: t - t0 > 1.0
    await run(walk, robot=stays)
    stays.odometry()
    assert 0.2 < stays.x < 1.0
    crosses = _LidarRobot(virtual_time=True, pose="standing")
    c0 = crosses.now()
    crosses.near = lambda t: 1.0 < t - c0 < 1.2
    await run(walk, robot=crosses)
    crosses.odometry()
    assert crosses.x > 2.5

