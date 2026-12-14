"""Tablet pairing (pairing.py): other devices need the code, this computer does not."""

import pytest
from fastapi.testclient import TestClient

from go2bridge.drivers.mock import MockDriver
from go2bridge.main import create_app
from go2bridge.pairing import MAX_WRONG, Pairing


def make(tmp_path, client_host):
    app = create_app(MockDriver(time_scale=50.0), MockDriver(time_scale=50.0),
                     projects_dir=tmp_path / "p", examples_dir=tmp_path / "e")
    return TestClient(Pairing(app, "1234"), client=(client_host, 50000))


def test_loopback_needs_no_code(tmp_path):
    with make(tmp_path, "127.0.0.1") as c:
        assert c.get("/api/health").status_code == 200


def test_tablet_is_refused_without_code(tmp_path):
    with make(tmp_path, "192.168.1.50") as c:
        assert c.get("/api/health").status_code == 401
        page = c.get("/")
        assert page.status_code == 200 and 'name="pin"' in page.text
        with pytest.raises(Exception):
            with c.websocket_connect("/ws") as ws:
                ws.receive_json()


def test_wrong_code_locks_and_right_code_pairs(tmp_path):
    with make(tmp_path, "192.168.1.50") as c:
        for _ in range(MAX_WRONG):
            assert c.post("/pair", data={"pin": "0000"}, follow_redirects=False).status_code == 403
        assert c.post("/pair", data={"pin": "1234"}, follow_redirects=False).status_code == 429
    with make(tmp_path, "192.168.1.51") as c:
        r = c.post("/pair", data={"pin": "1234"}, follow_redirects=False)
        assert r.status_code == 303 and "go2pin=" in r.headers["set-cookie"]
        assert c.get("/api/health").status_code == 200


def test_stale_controller_hands_over_to_a_returning_tablet(tmp_path):
    """A locked tablet leaves a silent socket behind; the tablet coming back must get control."""
    app = create_app(MockDriver(time_scale=50.0), MockDriver(time_scale=50.0),
                     projects_dir=tmp_path / "p", examples_dir=tmp_path / "e",
                     hidden_heartbeat_timeout=0.3)
    with TestClient(app) as c:
        hub = app.state.hub
        with c.websocket_connect("/ws") as old:
            old.receive_json()                      # in control, but never pings again
            import time
            time.sleep(1.0)
            with c.websocket_connect("/ws") as new:
                while True:
                    msg = new.receive_json()
                    if msg["type"] == "status":
                        break
                assert msg["inControl"] is True
                assert len(hub.clients) == 1
