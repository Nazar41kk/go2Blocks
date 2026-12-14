"""More of the robot's actions: tricks, looks, stunts, and walking / running / AI mode (R13).

Runs on the simulator, which follows the robot's rules from research.md R13: StopMove puts the
robot back in its default gait, and tricks may too, so the executor selects the gait again
before a move when needed.
"""

import asyncio
import json
import math
import re
from pathlib import Path

import pytest

from go2bridge import actions, config
from go2bridge.drivers.mock import MockDriver
from go2bridge.executor import Executor, RunEnded
from go2bridge.program import prepare

REPO = Path(__file__).resolve().parents[3]


def prog(*body):
    return {"version": 1, "body": list(body)}


def move(direction, steps, id="m"):
    return {"op": "move", "id": id, "direction": direction, "steps": steps}


def trick(name, id="k"):
    return {"op": "trick", "id": id, "trick": name}


def stunt(name, id="s"):
    return {"op": "stunt", "id": id, "stunt": name}


def style(name, id="y"):
    return {"op": "style", "id": id, "style": name}


def pose(name, id="p"):
    return {"op": "pose", "id": id, "pose": name}


async def run(driver, program):
    events = []

    async def emit(e):
        events.append(e)

    await Executor(driver, emit, "run1").run(program)
    return events


def precise(**kw):
    return MockDriver(virtual_time=True, pose="standing", **kw)


async def at_rest(robot):
    await robot.sleep(1.0)
    robot.odometry()


# --- one list of actions everywhere ----------------------------------------------------

def _ui_list(name):
    ui = (REPO / "ui/src/actions.ts").read_text()
    listed = re.search(rf"export const {name} = \[(.*?)\] as const", ui, re.S).group(1)
    return re.findall(r'"(\w+)"', listed)


def test_actions_match_the_program_schema_and_the_ui():
    schema = json.loads((REPO / "bridge/src/go2bridge/program.schema.json").read_text())
    enums = {v["properties"]["op"]["const"]: v["properties"]
             for v in schema["$defs"]["statement"]["oneOf"]}
    assert enums["trick"]["trick"]["enum"] == list(actions.TRICKS)
    assert enums["stunt"]["stunt"]["enum"] == list(actions.STUNTS)
    assert enums["style"]["style"]["enum"] == list(actions.STYLES)
    assert enums["pose"]["pose"]["enum"] == _ui_list("POSES")
    assert _ui_list("TRICKS") + _ui_list("LOOKS") == list(actions.TRICKS)
    assert _ui_list("STUNTS") == list(actions.STUNTS)
    assert _ui_list("STYLES") == list(actions.STYLES)


def test_every_action_has_a_kid_facing_label():
    en = json.loads((REPO / "ui/src/locales/en.json").read_text())
    keys = ([f"trick_{k}" for k in actions.TRICKS] + [f"stunt_{k}" for k in actions.STUNTS]
            + [f"style_{k}" for k in actions.STYLES] + [f"pose_{k}" for k in _ui_list("POSES")]
            + [f"style_label_{k}" for k in actions.STYLES if k != actions.DEFAULT_STYLE])
    assert [k for k in keys if k not in en] == []


def test_program_validation_knows_the_new_blocks():
    p = prog(style("run"), trick("heart"), trick("look_up", "k2"), pose("recover"),
             stunt("front_jump"), {"op": "repeat", "id": "r", "times": 2,
                                   "body": [stunt("hop", "h")]})
    safe, warnings = prepare(p)
    assert safe == p and warnings == []
    for bad in (stunt("moonwalk"), style("fly"), trick("front_flip"), pose("roll_over"),
                {"op": "stunt", "id": "s", "stunt": "front_jump", "times": 50}):
        with pytest.raises(Exception):
            prepare(prog(bad))


# --- tricks and looks ----------------------------------------------------------------------

async def test_new_tricks_run_like_the_old_ones():
    robot = precise()
    await run(robot, prog(trick("heart"), trick("bow", "k2"), trick("happy", "k3")))
    assert robot.calls == ["trick:heart", "trick:bow", "trick:happy"]


async def test_looks_and_held_stunts_are_ended_again():
    robot = precise()
    await run(robot, prog(trick("look_left"), stunt("hop"), stunt("handstand", "s2")))
    assert robot.calls == ["trick:look_left", "trick:look_left:off", "stunt:hop",
                           "stunt:hop:off", "stunt:handstand", "stunt:handstand:off"]


async def test_new_animations_and_tricks_run_and_end_level():
    robot = precise()
    await run(robot, prog(trick("nod"), trick("shake_head", "k2"), trick("wag", "k3"),
                          trick("look_around", "k4"), trick("march", "k5"),
                          trick("wiggle_hips", "k6"), trick("crouch", "k7")))
    assert robot.calls == ["trick:nod", "trick:nod:off", "trick:shake_head", "trick:shake_head:off",
                           "trick:wag", "trick:wag:off", "trick:look_around",
                           "trick:look_around:off", "trick:march", "trick:march:off",
                           "trick:wiggle_hips", "trick:crouch", "trick:crouch:off"]


async def test_after_rolling_on_the_floor_the_next_walk_stands_up_first():
    robot = precise()
    await run(robot, prog(trick("wallow"), move("forward", 1)))
    assert robot.calls == ["trick:wallow", "stand_up"]
    await at_rest(robot)
    assert robot.x == pytest.approx(0.25, abs=0.01)


async def test_get_up_after_a_fall_then_walk():
    robot = MockDriver(virtual_time=True, pose="lying")
    await run(robot, prog(pose("recover"), move("forward", 1)))
    assert robot.calls == ["recover"] and robot.pose == "standing"
    await at_rest(robot)
    assert robot.x == pytest.approx(0.25, abs=0.005)


# --- walking, running and AI mode ------------------------------------------------------------

async def walk_time(style_name):
    robot = precise()
    body = ([style(style_name)] if style_name else []) + [move("forward", 4)]
    await run(robot, prog(*body))
    t0 = robot.now()
    await run(robot, prog(*body))       # second run: the gait is already selected
    return robot.now() - t0, robot


async def test_running_mode_walks_faster_and_still_ends_on_target():
    walking, _ = await walk_time(None)
    running, robot = await walk_time("run")
    assert running < 0.7 * walking, (running, walking)
    await at_rest(robot)
    assert robot.x == pytest.approx(2 * 4 * config.STEP_METERS, abs=0.01)


async def test_running_speed_stays_within_the_running_limit():
    robot = precise()
    top = 0.0
    original = robot.move_velocity

    async def watch(vx, vy, vyaw):
        nonlocal top
        top = max(top, abs(vx), abs(vy))
        await original(vx, vy, vyaw)

    robot.move_velocity = watch
    await run(robot, prog(style("run"), move("forward", 8), move("left", 2, "m2")))
    assert top == pytest.approx(config.RUN_SPEED_FORWARD)
    assert top <= config.RUN_MAX_VX


async def test_running_mode_lasts_for_every_move_of_the_run():
    """Walks end with zero velocity, not StopMove, which would put the robot back in its
    default gait after the first walk (research.md R13)."""
    robot = precise()
    await run(robot, prog(style("run"), move("forward", 2), move("backward", 2, "m2"),
                          move("left", 2, "m3")))
    assert robot.gait_calls == ["run"]
    assert [k for _t, k in robot.commands].count("StopMove") == 0


async def test_the_gait_is_selected_again_after_stopmove_or_a_trick():
    robot = precise()
    await run(robot, prog(style("run"), move("forward", 1), trick("hello"), move("forward", 1, "m2")))
    assert robot.gait_calls == ["run", "run"]
    await robot.stop()                  # STOP, or the end of a run in main.Hub
    assert robot.status().style is None
    await run(robot, prog(style("run"), move("forward", 1)))
    assert robot.gait_calls == ["run", "run", "run"]


async def test_every_run_starts_in_walking_mode():
    robot = precise()
    await run(robot, prog(style("run"), move("forward", 1)))
    assert robot.style == "run"
    await run(robot, prog(move("forward", 1)))
    assert robot.style == "walk" and robot.gait_calls[-1] == "walk"


async def test_ai_mode_walks_in_the_ai_gait():
    robot = precise()
    await run(robot, prog(style("ai"), move("forward", 2)))
    assert robot.gait_calls == ["ai"] and robot.status().style == "ai"
    await at_rest(robot)
    assert robot.x == pytest.approx(0.5, abs=0.01)


# --- stunts --------------------------------------------------------------------------------

async def test_front_jump_carries_the_practice_robot_forward():
    robot = precise()
    await run(robot, prog(stunt("front_jump")))
    await at_rest(robot)
    assert robot.x == pytest.approx(actions.STUNTS["front_jump"].forward_m, abs=0.05)


async def test_stunts_run_like_any_other_block():
    """No unlock, no battery minimum for stunts, no stunt limit (user decision 2026-11-04)."""
    robot = precise(battery=config.BATTERY_MIN + 1)
    await run(robot, prog({"op": "repeat", "id": "r", "times": 15, "body": [stunt("back_flip")]}))
    assert robot.calls.count("stunt:back_flip") == 15


@pytest.mark.parametrize("code,reason", [(3203, "move_not_supported"), (3104, "robot_refused")])
async def test_a_refused_action_ends_the_run_with_a_reason(code, reason):
    robot = precise()
    robot.refuse["BackFlip"] = code
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(stunt("back_flip"), move("forward", 1)))
    assert (e.value.status, e.value.reason) == ("failed", reason)
    assert robot.x == 0.0, "nothing after a refused action may run"


async def test_a_refused_gait_ends_the_run():
    robot = precise()
    robot.refuse["TrotRun"] = 3203
    with pytest.raises(RunEnded) as e:
        await run(robot, prog(style("run"), move("forward", 1)))
    assert e.value.reason == "move_not_supported" and robot.x == 0.0


async def test_stop_during_a_handstand_brings_the_robot_back_down():
    robot = MockDriver(time_scale=20.0, pose="standing")
    task = asyncio.create_task(run(robot, prog(stunt("handstand"), move("forward", 2))))
    await asyncio.sleep(0.05)               # 1 s into the 4 s handstand
    assert robot.calls == ["stunt:handstand"]
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert robot.calls == ["stunt:handstand", "stunt:handstand:off"]
    assert robot._vel == (0.0, 0.0, 0.0) and robot.x == 0.0



# --- conditions, loops, lights, photos, circles (research.md R15) ------------------------------

def cond(kind, **kw):
    return {"kind": kind, **kw}


async def test_if_else_follows_the_condition():
    robot = precise(battery=25)
    await run(robot, prog({"op": "if", "id": "i", "cond": cond("battery_low"),
                           "body": [trick("hello")], "else": [trick("bow", "k2")]}))
    assert robot.calls == ["trick:hello"]
    robot = precise(battery=90)
    await run(robot, prog({"op": "if", "id": "i", "cond": cond("not", cond=cond("battery_low")),
                           "body": [trick("bow", "k2")]}))
    assert robot.calls == ["trick:bow"]


async def test_chance_and_repeat_until():
    robot = precise()
    events = []

    async def emit(e):
        events.append(e)

    ex = Executor(robot, emit, "r")
    ex.random.seed(7)
    await ex.run(prog({"op": "repeat_until", "id": "u", "cond": cond("chance", percent=20),
                       "body": [trick("wag", "w")]}))
    wags = robot.calls.count("trick:wag")
    assert 1 <= wags < 50
    always = precise()
    await run(always, prog({"op": "repeat_until", "id": "u", "cond": cond("chance", percent=100),
                            "body": [trick("wag", "w")]}))
    assert always.calls == [], "100 % chance is true at once"


async def test_wait_until_the_robot_is_standing():
    """E.g. wait until an adult has stood it up with the remote. (Waiting for it to lie down
    does not work: lying down by itself during a run stops the run, research.md R8.)"""
    robot = MockDriver(time_scale=50.0, pose="lying")

    async def later():
        await asyncio.sleep(0.05)
        robot.pose = "standing"

    asyncio.create_task(later())
    await run(robot, prog({"op": "wait_until", "id": "w", "cond": cond("pose", pose="standing")},
                          trick("hello")))
    assert robot.calls == ["trick:hello"]


async def test_lights_and_blinking():
    robot = precise()
    await run(robot, prog({"op": "lights", "id": "l", "level": "dim"},
                          {"op": "blink", "id": "b", "times": 2}))
    assert robot.calls == ["lights:3", "lights:10", "lights:0", "lights:10", "lights:0", "lights:3"]
    assert robot.status().lights == 3


async def test_a_photo_is_saved_and_shown():
    robot = precise()
    events, saved = [], []

    async def emit(e):
        events.append(e)

    async def on_photo(data, media_type):
        saved.append((data, media_type))
        return "/api/photos/x.svg"

    await Executor(robot, emit, "r", on_photo=on_photo).run(prog({"op": "photo", "id": "p"}))
    assert saved and saved[0][1] == "image/svg+xml" and b"Practice photo" in saved[0][0]
    assert {"type": "photo", "runId": "r", "blockId": "p", "url": "/api/photos/x.svg"} in events


async def test_a_refused_camera_ends_the_run():
    """With its own message: "The robot said no to this move" did not fit a camera."""
    robot = precise()
    robot.refuse["GetImageSample"] = 3104
    with pytest.raises(RunEnded) as e:
        await run(robot, prog({"op": "photo", "id": "p"}))
    assert e.value.reason == "camera_unavailable"


@pytest.mark.parametrize("direction", ["left", "right"])
async def test_a_circle_ends_where_it_started(direction):
    robot = precise()
    await run(robot, prog({"op": "circle", "id": "c", "direction": direction}))
    await at_rest(robot)
    assert math.hypot(robot.x, robot.y) < 0.06
    assert abs(math.degrees(robot._yaw_total)) == pytest.approx(360, abs=3)


async def test_slow_mode_walks_at_half_speed():
    robot = precise()
    t0 = robot.now()
    await run(robot, prog(style("slow"), move("forward", 2)))
    slow = robot.now() - t0
    t0 = robot.now()
    await run(robot, prog(move("forward", 2)))
    assert slow > 1.6 * (robot.now() - t0)


def test_conditions_and_new_blocks_validate():
    p = prog({"op": "if", "id": "i", "cond": cond("chance", percent=150), "body": [],
              "else": [{"op": "blink", "id": "b", "times": 99}]},
             {"op": "wait_until", "id": "w", "cond": cond("not", cond=cond("pose", pose="sitting"))},
             {"op": "repeat_until", "id": "u", "cond": cond("sees_color", color="blue"),
              "body": []},
             {"op": "photo", "id": "p"}, {"op": "circle", "id": "c", "direction": "left"},
             {"op": "lights", "id": "l", "level": "bright"})
    safe, warnings = prepare(p)
    assert safe["body"][0]["cond"]["percent"] == 100
    assert safe["body"][0]["else"][0]["times"] == 10
    assert {w["detail"]["field"] for w in warnings} == {"percent", "times"}
    for bad in ({"op": "if", "id": "i", "cond": {"kind": "smell"}, "body": []},
                {"op": "if", "id": "i", "cond": cond("sees_color", color="pink"), "body": []},
                {"op": "if", "id": "i", "cond": cond("sees_color"), "body": []},
                {"op": "lights", "id": "l", "level": "disco"},
                {"op": "wait_until", "id": "w"}):
        with pytest.raises(Exception):
            prepare(prog(bad))


# --- colour recognition (research.md R16) ---------------------------------------------------

async def test_the_robot_sees_the_colour_card_held_up_to_it():
    robot = precise()
    robot.show_color("green")
    events = await run(robot, prog({"op": "if", "id": "i", "cond": cond("sees_color", color="green"),
                                    "body": [trick("hello")], "else": [trick("bow", "k2")]},
                                   {"op": "if", "id": "j", "cond": cond("sees_color", color="red"),
                                    "body": [trick("wag", "k3")]}))
    assert robot.calls == ["trick:hello"]
    assert [e["colors"] for e in events if e["type"] == "seen"] == [["green"]], "sent once"


async def test_wait_until_the_robot_sees_a_colour():
    robot = MockDriver(time_scale=20.0, pose="standing")    # real clock: the card comes later

    async def hold_up_later():
        await asyncio.sleep(0.1)
        robot.show_color("red")

    asyncio.create_task(hold_up_later())
    events = await run(robot, prog({"op": "wait_until", "id": "w",
                                    "cond": cond("sees_color", color="red")}, trick("hello")))
    assert robot.calls == ["trick:hello"]
    assert [e["colors"] for e in events if e["type"] == "seen"] == [[], ["red"]]


async def test_a_camera_that_does_not_answer_ends_a_colour_check():
    robot = precise()
    robot.refuse["GetImageSample"] = 3104
    with pytest.raises(RunEnded) as e:
        await run(robot, prog({"op": "if", "id": "i", "cond": cond("sees_color", color="blue"),
                               "body": [trick("hello")]}))
    assert e.value.reason == "camera_unavailable" and robot.calls == []


async def test_a_practice_photo_shows_the_card_held_up():
    robot = precise()
    robot.show_color("blue")
    data, media_type = await robot.photo()
    assert media_type == "image/svg+xml" and b"#1e88e5" in data


# --- body moves (research.md R14, R17) ------------------------------------------------------

def test_every_body_move_stays_within_the_robots_tilt_limits():
    """Euler takes roll and pitch within ±0.75 rad and yaw within ±0.6 rad. Every pose of every
    look, lean and animation stays inside them, and an animation lasts as long as its poses."""
    for name, a in actions.TRICKS.items():
        if a.sdk != "Euler":
            continue
        poses = [p for p, _s in a.keyframes] or [a.on]
        for roll, pitch, yaw in poses:
            assert abs(roll) <= 0.75 and abs(pitch) <= 0.75 and abs(yaw) <= 0.6, name
        if a.keyframes:
            assert a.seconds == pytest.approx(sum(s for _p, s in a.keyframes)), name
        assert a.off == (0.0, 0.0, 0.0), f"{name} must end level"


def test_the_twist_goes_round_in_a_circle():
    twist = actions.TRICKS["twist"]
    radii = [math.hypot(roll, pitch) for (roll, pitch, _yaw), _s in twist.keyframes]
    assert all(r == pytest.approx(0.2, abs=0.002) for r in radii) and len(radii) == 16


async def test_the_new_body_moves_run_on_the_practice_robot():
    robot = precise()
    names = ["tilt_head", "sniff", "play_bow", "twist", "peekaboo", "shiver", "squats"]
    t0 = robot.now()
    await run(robot, prog(*[trick(n, f"k{i}") for i, n in enumerate(names)]))
    # Each ends level again (held, then "off"), like the other animations.
    assert robot.calls == [c for n in names for c in (f"trick:{n}", f"trick:{n}:off")]
    assert robot.now() - t0 == pytest.approx(sum(actions.TRICKS[n].seconds for n in names), abs=0.5)


# --- our dances (research.md R18) -------------------------------------------------------------

def test_the_dances_stay_within_the_robots_limits():
    for name in ("dance3", "dance4"):
        dance = actions.TRICKS[name]
        for kind, value, seconds in dance.dance:
            if kind == "pose":
                roll, pitch, yaw = value
                assert abs(roll) <= 0.75 and abs(pitch) <= 0.75 and abs(yaw) <= 0.6, name
            elif kind == "step":
                vx, vy, vyaw = value
                assert abs(vx) <= config.MAX_VX and abs(vy) <= config.MAX_VY, name
                assert abs(vyaw) <= config.MAX_VYAW, name
            elif kind == "trick":
                assert value in actions.TRICKS and not actions.TRICKS[value].dance
        steps = [v for kind, v, _s in dance.dance if kind == "step"]
        assert all(abs(sum(v[i] for v in steps)) < 1e-9 for i in range(3)), \
            f"{name}: the steps cancel out"
        assert 10 < dance.seconds < 25, name


async def test_the_dances_on_the_practice_robot_end_where_they_started():
    robot = precise()
    robot.lights = 3
    t0 = robot.now()
    await run(robot, prog(trick("dance3"), trick("dance4", "k2")))
    await at_rest(robot)
    assert robot.calls == ["trick:dance3", "trick:dance4"]
    assert math.hypot(robot.x, robot.y) < 0.15 and abs(robot.yaw) < math.radians(15)
    assert robot.lights == 3, "the lights as they were"
    expected = actions.TRICKS["dance3"].seconds + actions.TRICKS["dance4"].seconds
    assert robot.now() - t0 == pytest.approx(expected, abs=1.5)


# --- the dances' music (research.md R19) -----------------------------------------------------------

async def test_a_dance_starts_its_music_on_the_first_beat_and_ends_it():
    robot = precise()
    events = await run(robot, prog(trick("dance3"), trick("hello", "k2"), trick("dance1", "k3")))
    music = [(e["blockId"], e["track"], e["action"]) for e in events if e["type"] == "music"]
    assert music == [("k", "dance3", "play"), ("k", "dance3", "stop"),
                     ("k3", "dance1", "play"), ("k3", "dance1", "stop")], "none for hello"
    # "play" comes once the dance itself starts, after its block started
    kinds = [(e["type"], e.get("blockId")) for e in events]
    assert kinds.index(("block_started", "k")) < kinds.index(("music", "k"))


def test_every_dance_has_music_and_the_editor_loads_it():
    with_music = [name for name, a in actions.TRICKS.items() if a.music]
    assert with_music == ["dance1", "dance2", "dance3", "dance4"]
    assert _ui_list("MUSIC_TRACKS") == [actions.TRICKS[n].music for n in with_music]
    assert all((REPO / "music" / f"{actions.TRICKS[n].music}.mp3").is_file() for n in with_music)

