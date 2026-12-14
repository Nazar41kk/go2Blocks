import json
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from go2bridge.drivers.mock import MockDriver
from go2bridge.main import create_app

REPO = Path(__file__).resolve().parents[3]
FOREVER = {"version": 1, "body": [{"op": "forever", "id": "f", "body": [
    {"op": "move", "id": "m", "direction": "forward", "steps": 1},
    {"op": "move", "id": "b", "direction": "backward", "steps": 1}]}]}


def make_client(tmp_path, robot=None, **kw):
    robot = robot or MockDriver(time_scale=50.0, pose="standing")
    app = create_app(robot, MockDriver(time_scale=50.0), projects_dir=tmp_path,
                     examples_dir=REPO / "examples", status_interval=0.02, **kw)
    return TestClient(app), robot


def recv(ws, kind, limit=500):
    for _ in range(limit):
        msg = ws.receive_json()
        if msg["type"] == kind:
            return msg
    raise AssertionError(f"no {kind}")


def test_schema_matches_spec_contract():
    pkg = json.loads((REPO / "bridge/src/go2bridge/program.schema.json").read_text())
    spec = json.loads((REPO / "specs/001-go2-block-programming/contracts/program.schema.json").read_text())
    assert pkg == spec


def test_run_to_completion(tmp_path):
    client, robot = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        status = recv(ws, "status")
        assert status["canRun"] and status["inControl"]
        ws.send_json({"type": "run", "program": {"version": 1, "body": [
            {"op": "trick", "id": "a", "trick": "hello"},
            {"op": "move", "id": "b", "direction": "forward", "steps": 99}]}})
        assert recv(ws, "run_started")["runId"]
        warn = recv(ws, "warning")
        assert warn["detail"] == {"field": "steps", "from": 99, "to": 8}
        assert recv(ws, "block_started")["blockId"] == "a"
        ended = recv(ws, "run_ended", limit=5000)
        assert (ended["status"], ended["reason"]) == ("finished", None)


def test_stop_ends_forever_run(tmp_path):
    client, robot = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "run", "program": FOREVER})
        recv(ws, "block_started")
        ws.send_json({"type": "stop"})
        ended = recv(ws, "run_ended")
        assert (ended["status"], ended["reason"]) == ("stopped", "user")
        assert robot._vel == (0.0, 0.0, 0.0)


def test_watchdog_stops_without_heartbeat(tmp_path):
    client, robot = make_client(tmp_path, heartbeat_timeout=0.2)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "run", "program": FOREVER})
        start = time.monotonic()
        ended = recv(ws, "run_ended", limit=10000)
        assert ended["reason"] == "heartbeat_lost"
        assert time.monotonic() - start < 1.5
        assert robot._vel == (0.0, 0.0, 0.0)


def test_cannot_run_on_low_battery(tmp_path):
    client, robot = make_client(tmp_path, robot=MockDriver(battery=4))
    with client, client.websocket_connect("/ws") as ws:
        assert recv(ws, "status")["reason"] == "battery_too_low"
        ws.send_json({"type": "run", "program": {"version": 1, "body": []}})
        err = recv(ws, "error")
        assert err["key"] == "cannot_run" and err["detail"]["reason"] == "battery_too_low"


def test_second_client_is_view_only_but_can_stop(tmp_path):
    client, robot = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as a, client.websocket_connect("/ws") as b:
        assert recv(b, "status")["inControl"] is False
        b.send_json({"type": "run", "program": FOREVER})
        assert recv(b, "error")["key"] == "not_in_control"
        a.send_json({"type": "run", "program": FOREVER})
        recv(a, "run_started")
        b.send_json({"type": "stop"})
        assert recv(a, "run_ended")["status"] == "stopped"


STUNT_SHOW = {"version": 1, "body": [{"op": "style", "id": "y", "style": "run"},
                                     {"op": "trick", "id": "k", "trick": "bow"},
                                     {"op": "stunt", "id": "s", "stunt": "front_jump"}]}


def test_stunts_run_on_the_robot_like_any_other_block(tmp_path):
    client, robot = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        status = recv(ws, "status")
        assert "stuntsAllowed" not in status and status["style"] is None
        ws.send_json({"type": "run", "program": STUNT_SHOW})
        ended = recv(ws, "run_ended", limit=5000)
        assert (ended["status"], ended["reason"]) == ("finished", None)
        assert robot.calls == ["trick:bow", "stunt:front_jump"]
        assert robot.gait_calls == ["run"]


def test_a_hidden_window_gets_longer_between_pings(tmp_path):
    """A covered or minimised window's timers run about once a second; that ended runs with
    "lost contact" (2026-11-04). While hidden, the watchdog allows longer."""
    client, robot = make_client(tmp_path, heartbeat_timeout=0.2, hidden_heartbeat_timeout=1.5)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "visibility", "hidden": True})
        ws.send_json({"type": "run", "program": FOREVER})
        recv(ws, "run_started")
        time.sleep(0.6)                          # no pings: longer than 0.2, shorter than 1.5
        ws.send_json({"type": "ping"})
        ws.send_json({"type": "visibility", "hidden": False})
        ws.send_json({"type": "stop"})
        ended = recv(ws, "run_ended", limit=10000)
        assert ended["reason"] == "user", "hidden: still running after 0.6 s without pings"

        ws.send_json({"type": "run", "program": FOREVER})
        recv(ws, "run_started")
        ended = recv(ws, "run_ended", limit=10000)
        assert ended["reason"] == "heartbeat_lost", "visible again: the short limit"


def test_a_photo_is_saved_served_and_announced(tmp_path):
    client, robot = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "set_mode", "mode": "practice"})
        ws.send_json({"type": "run", "program": {"version": 1, "body": [{"op": "photo", "id": "p"}]}})
        photo = recv(ws, "photo", limit=5000)
        assert photo["blockId"] == "p" and photo["url"].startswith("/api/photos/Go2 photo ")
        recv(ws, "run_ended", limit=5000)
    res = client.get(photo["url"])
    assert res.status_code == 200 and b"Practice photo" in res.content
    assert client.get("/api/photos/..%2F..%2Fsecret.txt").status_code == 404
    assert list((tmp_path / "photos").iterdir())


def test_a_colour_card_can_be_held_up_to_the_practice_robot(tmp_path):
    client, robot = make_client(tmp_path)
    practice = client.app.state.hub.drivers["practice"]
    with client, client.websocket_connect("/ws") as ws:
        recv(ws, "status")
        ws.send_json({"type": "show_color", "color": "yellow"})
        ws.send_json({"type": "set_mode", "mode": "practice"})
        ws.send_json({"type": "run", "program": {"version": 1, "body": [
            {"op": "wait_until", "id": "w", "cond": {"kind": "sees_color", "color": "yellow"}}]}})
        assert recv(ws, "seen", limit=5000)["colors"] == ["yellow"]
        recv(ws, "run_ended", limit=5000)
        ws.send_json({"type": "show_color", "color": "purple"})
        assert recv(ws, "error")["key"] == "bad_color"
        ws.send_json({"type": "show_color", "color": None})
        ws.send_json({"type": "ping"})
        recv(ws, "pong")
    assert practice.shown_color is None and robot.shown_color is None, "the real robot: camera"


def test_the_dances_music_is_served_and_your_own_wins(tmp_path):
    ours, yours = tmp_path / "ours", tmp_path / "yours"
    ours.mkdir()
    yours.mkdir()
    (ours / "dance1.mp3").write_bytes(b"ours-1")
    (ours / "dance2.mp3").write_bytes(b"ours-2")
    (yours / "dance2.m4a").write_bytes(b"yours-2")
    client, _ = make_client(tmp_path, music_dir=ours, user_music_dir=yours)
    with client:
        one, two = client.get("/api/music/dance1"), client.get("/api/music/dance2")
        assert one.content == b"ours-1" and one.headers["content-type"] == "audio/mpeg"
        assert two.content == b"yours-2" and two.headers["content-type"] == "audio/mp4"
        for bad in ("dance9", "..%2Fsecret", "Dance1"):
            assert client.get(f"/api/music/{bad}").status_code == 404


def test_stuck_robot_ends_run_with_reason(tmp_path):
    client, robot = make_client(tmp_path, robot=MockDriver(time_scale=50.0, pose="standing",
                                                           fault="blocked"))
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "run", "program": {"version": 1, "body": [
            {"op": "move", "id": "m", "direction": "forward", "steps": 8}]}})
        ended = recv(ws, "run_ended", limit=5000)
        assert (ended["status"], ended["reason"]) == ("failed", "robot_stuck")
        assert robot._vel == (0.0, 0.0, 0.0)


def test_diagnostics_include_calibration(tmp_path):
    client, _ = make_client(tmp_path)
    with client:
        checks = {c["key"]: c for c in client.get("/api/diagnostics").json()["checks"]}
    assert checks["movement_calibrated"]["status"] == "pass"     # the simulator is exact


def test_invalid_program_rejected(tmp_path):
    client, _ = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "run", "program": {"version": 1, "body": [{"op": "backflip", "id": "x"}]}})
        assert recv(ws, "error")["key"] == "invalid_program"


def test_projects_roundtrip_and_examples(tmp_path):
    client, _ = make_client(tmp_path)
    project = {"format": "go2-blocks", "formatVersion": 1, "name": "My Dance",
               "workspace": {"blocks": {"languageVersion": 0, "blocks": []}}}
    with client:
        assert client.put("/api/projects/My Dance.go2.json", json=project).status_code == 200
        assert client.get("/api/projects/My Dance.go2.json").json() == project
        assert client.put("/api/projects/..%2Fevil.go2.json", json=project).status_code in (400, 404)
        examples = client.get("/api/examples").json()
        assert len(examples) >= 3
        assert client.put(f"/api/examples/{examples[0]['file']}", json=project).status_code == 405


def test_examples_are_listed_in_number_order(tmp_path):
    client, _ = make_client(tmp_path)
    with client:
        files = [item["file"] for item in client.get("/api/examples").json()]
    numbers = [int(f.split(" ")[0]) for f in files]
    assert numbers == sorted(numbers) and numbers[-1] >= 10, files


@pytest.mark.parametrize("path", sorted((REPO / "examples").glob("*.go2.json")))
def test_example_files_are_valid_projects(path):
    data = json.loads(path.read_text())
    assert data["format"] == "go2-blocks" and data["formatVersion"] == 1
    assert data["workspace"]["blocks"]["blocks"][0]["type"] == "go2_when_go"


def test_every_reason_the_bridge_sends_has_a_message():
    """The UI shows 'Something went wrong' for unknown keys, so a missing string is a silent bug."""
    en = json.loads((REPO / "ui/src/locales/en.json").read_text())
    notes = ["not_connected", "no_interface", "sdk_missing", "sdk_init_failed", "no_robot_data",
             "no_motion_data", "no_battery_data"]                # RobotStatus.note (drivers)
    failed = notes + ["robot_error", "battery_too_low",              # safety.can_run
                      "robot_stuck", "internal_error",           # executor / hub
                      "move_not_supported", "robot_refused",     # drivers.base.ActionRefused
                      "camera_unavailable"]                      # executor: photo, colours
    stopped = ["user", "heartbeat_lost", "disconnected", "time_limit", "shutdown",
               "robot_damped", "pose_changed"]
    poses = ["standing", "lying", "sitting", "moving", "damping"]
    checks = ["interface_found", "robot_ping", "dds_state_received", "movement_calibrated",
              "firmware_all_moves"]
    hints = ["interface", "ping", "dds", "not_calibrated", "firmware"] + [
        n for n in notes if n not in ("not_connected", "no_interface")]
    missing = ([f"reason_{r}" for r in failed if f"reason_{r}" not in en]
               + [f"end_stopped_{r}" for r in stopped if f"end_stopped_{r}" not in en]
               + [f"check_{c}" for c in checks if f"check_{c}" not in en]
               + [f"hint_{h}" for h in hints if f"hint_{h}" not in en])
    assert not missing, missing


async def test_stop_is_never_followed_by_a_move_even_if_stopmove_is_slow():
    """STOP must cancel the run before waiting for StopMove's reply (review finding)."""
    import asyncio

    from go2bridge.main import Hub
    for reply in (0.02, 0.5, 2.0):
        robot = MockDriver(pose="standing", stop_reply_s=reply)
        hub = Hub(robot, MockDriver(), heartbeat_timeout=10, status_interval=0.1, time_cap=300)
        await hub.start_run(None, {"version": 1, "body": [
            {"op": "move", "id": "m", "direction": "forward", "steps": 8}]})
        await asyncio.sleep(1.0)
        robot.odometry()
        x_at_stop = robot.x
        await hub.stop("user")
        await asyncio.sleep(0.5)
        robot.odometry()
        kinds = [k for _t, k in robot.commands]
        first_stop = kinds.index("StopMove")
        assert "Move" not in kinds[first_stop:], f"reply {reply}s: Move after StopMove"
        assert robot.x - x_at_stop < 0.08, "only the normal coasting after STOP"


def test_closing_the_terminal_shuts_the_bridge_down_cleanly(tmp_path):
    """SIGHUP (Terminal window closed) must run the normal shutdown, which stops the robot."""
    import signal
    import socket
    import subprocess
    import sys
    import urllib.request

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    proc = subprocess.Popen([sys.executable, "-m", "go2bridge", "--mock", "--port", str(port)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        for _ in range(100):
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/api/health", timeout=0.5)
                break
            except OSError:
                time.sleep(0.1)
        proc.send_signal(signal.SIGHUP)
        out, _ = proc.communicate(timeout=15)
    finally:
        proc.kill()
    assert "Shutting down: stopping the robot" in out


def test_play_sound_until_done_waits_for_the_editor(tmp_path):
    client, _ = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "run", "program": {"version": 1, "body": [
            {"op": "sound_play_done", "id": "a", "sound": "dog"},
            {"op": "set_var", "id": "b", "name": "x", "value": 1}]}})
        play = recv(ws, "sound")
        while play["action"] != "play":
            play = recv(ws, "sound")
        assert (play["sound"], play["untilDone"]) == ("dog", True)
        # Not done yet: the next block must not have started.
        time.sleep(0.2)
        ws.send_json({"type": "ping"})
        seen = []
        while True:
            msg = ws.receive_json()
            seen.append(msg)
            if msg["type"] == "pong":
                break
        assert not any(m["type"] == "block_started" and m["blockId"] == "b" for m in seen)
        ws.send_json({"type": "sound_done", "token": play["token"]})
        assert recv(ws, "block_started")["blockId"] == "b"
        assert recv(ws, "run_ended", limit=500)["status"] == "finished"


def test_stop_ends_a_sound_that_is_playing(tmp_path):
    client, _ = make_client(tmp_path)
    with client, client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "run", "program": {"version": 1, "body": [
            {"op": "sound_play_done", "id": "a", "sound": "dog"}]}})
        play = recv(ws, "sound")
        while play["action"] != "play":
            play = recv(ws, "sound")
        ws.send_json({"type": "stop"})
        stop = recv(ws, "sound")
        while stop["action"] != "stop":
            stop = recv(ws, "sound")
        assert recv(ws, "run_ended")["status"] in ("stopped", "finished")
