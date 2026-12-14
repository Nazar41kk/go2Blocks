"""The "Connect to a robot" screen's API (robot_picker.py) and the driver's pick / let go."""

import asyncio
import time

import pytest
from fastapi.testclient import TestClient

from go2bridge import robot_picker, wifi
from go2bridge.drivers.base import RobotStatus
from go2bridge.drivers.go2_sdk import Go2SdkDriver
from go2bridge.drivers.mock import MockDriver
from go2bridge.main import create_app


class PickableRobot(MockDriver):
    """The practice robot, plus the real driver's Wi-Fi pick (enough for the API)."""

    def __init__(self):
        super().__init__(time_scale=50.0, transport="ethernet")
        self.picked: str | None = None
        self.calls: list[str] = []

    async def use_wifi(self, name):
        self.calls.append(f"use {name}")
        self.picked = name

    async def drop_wifi(self):
        self.calls.append("drop")
        self.picked = None

    def status(self) -> RobotStatus:
        st = super().status()
        st.robot_name = self.picked
        return st


class FakeWifi:
    def __init__(self, monkeypatch):
        self.networks = [wifi.Network("Go2-1", -50), wifi.Network("Go2-2", -70)]
        self.saved = {"Go2-1": "11111111"}
        self.joined: list[tuple[str, str]] = []
        self.join_error: str | None = None
        self.current: str | None = None
        self.cable = False
        self.scans = 0
        for name in ("permission", "scan", "current_ssid", "robot_address", "known_networks",
                     "saved_password", "save_password", "forget_password", "join"):
            monkeypatch.setattr(wifi, name, getattr(self, name))
        monkeypatch.setattr(robot_picker, "find_robot_interface",
                            lambda: "en7" if self.cable else None)

    def permission(self):
        return "allowed"

    def scan(self):
        self.scans += 1
        return list(self.networks), 3

    def current_ssid(self):
        return self.current

    def robot_address(self):
        return "192.168.12.20" if self.current else None

    def known_networks(self):
        return set(self.saved)

    def saved_password(self, ssid):
        return self.saved.get(ssid)

    def save_password(self, ssid, password):
        self.saved[ssid] = password

    def forget_password(self, ssid):
        self.saved.pop(ssid, None)

    def join(self, ssid, password):
        if self.join_error:
            raise wifi.WifiError(self.join_error)
        self.joined.append((ssid, password))
        self.current = ssid


@pytest.fixture
def setup(tmp_path, monkeypatch):
    fake = FakeWifi(monkeypatch)
    robot = PickableRobot()
    asked = []
    app = create_app(robot, MockDriver(time_scale=50.0), projects_dir=tmp_path,
                     examples_dir=tmp_path, request_location=lambda: asked.append(1))
    with TestClient(app) as client:
        yield client, robot, fake, asked


def scanned(client, query=""):
    """The list once the background scanner has looked (it starts with the app)."""
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        data = client.get(f"/api/robots{query}").json()
        if data["scannedAt"] is not None:
            return data
        time.sleep(0.02)
    raise AssertionError("the scanner never looked")


def test_lists_robot_networks(setup):
    client, _robot, fake, _ = setup
    fake.current = "Go2-2"
    data = scanned(client)
    assert data["available"] and data["permission"] == "allowed" and data["canAsk"]
    assert data["networks"] == [
        {"ssid": "Go2-1", "bars": 4, "known": True, "current": False},
        {"ssid": "Go2-2", "bars": 2, "known": False, "current": True},
    ]
    assert data["hidden"] == 3 and data["cable"] is False


def test_saved_password_connects_with_one_click(setup):
    client, robot, fake, _ = setup
    assert client.post("/api/robots/connect", json={"ssid": "Go2-1"}).json()["ok"]
    assert fake.joined == [("Go2-1", "11111111")]
    assert robot.calls == ["drop", "use Go2-1"]
    assert robot.status().robot_name == "Go2-1"


def test_unknown_robot_asks_for_the_password(setup):
    client, robot, fake, _ = setup
    res = client.post("/api/robots/connect", json={"ssid": "Go2-2"}).json()
    assert res == {"ok": False, "error": "password_needed"}
    assert fake.joined == [] and robot.calls == []


def test_typed_password_is_remembered_after_it_worked(setup):
    client, _robot, fake, _ = setup
    assert client.post("/api/robots/connect",
                       json={"ssid": "Go2-2", "password": "22222222"}).json()["ok"]
    assert fake.saved["Go2-2"] == "22222222"


def test_typed_password_not_remembered_when_asked_not_to(setup):
    client, _robot, fake, _ = setup
    client.post("/api/robots/connect", json={"ssid": "Go2-2", "password": "2", "remember": False})
    assert "Go2-2" not in fake.saved


def test_wrong_saved_password_is_forgotten(setup):
    client, robot, fake, _ = setup
    fake.join_error = "wrong_password"
    res = client.post("/api/robots/connect", json={"ssid": "Go2-1"}).json()
    assert res["error"] == "wrong_password"
    assert "Go2-1" not in fake.saved
    assert "use Go2-1" not in robot.calls


def test_wrong_typed_password_keeps_nothing(setup):
    client, _robot, fake, _ = setup
    fake.join_error = "wrong_password"
    res = client.post("/api/robots/connect", json={"ssid": "Go2-2", "password": "x"}).json()
    assert res["error"] == "wrong_password" and "Go2-2" not in fake.saved


def test_already_on_that_network_is_not_joined_again(setup):
    client, robot, fake, _ = setup
    fake.current = "Go2-1"
    assert client.post("/api/robots/connect", json={"ssid": "Go2-1"}).json()["ok"]
    assert fake.joined == [] and robot.calls[-1] == "use Go2-1"


def test_only_robot_networks(setup):
    client, _robot, fake, _ = setup
    res = client.post("/api/robots/connect", json={"ssid": "School-WiFi", "password": "x"}).json()
    assert res["error"] == "not_robot" and fake.joined == []


def test_cable_wins(setup):
    client, _robot, fake, _ = setup
    fake.cable = True
    res = client.post("/api/robots/connect", json={"ssid": "Go2-1"}).json()
    assert res["error"] == "cable_in_use" and fake.joined == []


def test_disconnect_lets_go(setup):
    client, robot, _fake, _ = setup
    client.post("/api/robots/connect", json={"ssid": "Go2-1"})
    assert client.post("/api/robots/disconnect").json()["ok"]
    assert robot.status().robot_name is None


def test_permission_question_goes_to_the_app(setup):
    client, _robot, _fake, asked = setup
    assert client.post("/api/robots/permission").json()["ok"]
    assert asked == [1]


def test_mock_robot_has_no_picker(tmp_path):
    app = create_app(MockDriver(), MockDriver(), projects_dir=tmp_path, examples_dir=tmp_path)
    with TestClient(app) as client:
        assert client.get("/api/robots").json() == {"available": False}


def test_status_carries_the_robot_name(setup):
    client, _robot, _fake, _ = setup
    client.post("/api/robots/connect", json={"ssid": "Go2-1"})
    with client.websocket_connect("/ws") as ws:
        msg = ws.receive_json()
        while msg.get("type") != "status":
            msg = ws.receive_json()
    assert msg["robotName"] == "Go2-1"


# --- the real driver's pick and let go ---------------------------------------------
@pytest.fixture
def driver(tmp_path, monkeypatch):
    monkeypatch.setenv("GO2_CALIBRATION", str(tmp_path / "calibration.json"))
    return Go2SdkDriver()


async def test_use_wifi_wakes_the_connect_loop(driver, monkeypatch):
    from go2bridge.drivers import go2_sdk, webrtc_link
    monkeypatch.setattr(go2_sdk, "find_robot_interface", lambda: None)
    monkeypatch.setattr(webrtc_link, "reachable", lambda ip, timeout=1.0: True)
    connected = asyncio.Event()

    async def connect_wifi():
        driver._client, driver.transport = object(), "wifi"
        connected.set()
        return True
    monkeypatch.setattr(driver, "_connect_wifi", connect_wifi)
    await driver.start()
    await asyncio.sleep(0.05)
    assert driver.status().note == "choose_robot"
    await driver.use_wifi("Go2-2")
    await asyncio.wait_for(connected.wait(), 1)       # not after the loop's 3 s pause
    assert driver.robot_name == "Go2-2"
    driver._connect_task.cancel()


async def test_drop_wifi_forgets_the_robot(driver, monkeypatch):
    from types import SimpleNamespace

    from go2bridge.drivers import go2_sdk
    monkeypatch.setattr(go2_sdk, "find_robot_interface", lambda: None)
    closed = []
    driver._link = SimpleNamespace(close=lambda: closed.append(1), connected=True)
    driver.transport, driver.robot_name, driver._wifi_wanted = "wifi", "Go2-1", True
    driver._client = None          # stop() does nothing without a client
    driver.firmware_mode, driver._lights, driver._music = "mcf", 5, {"dance1": "id"}
    await driver.drop_wifi()
    assert closed == [1]
    assert (driver.transport, driver.robot_name, driver.firmware_mode) == ("ethernet", None, None)
    assert driver._lights is None and driver._music == {}
    assert driver.status().robot_name is None
    driver._connect_task.cancel()


# --- the background scanner ---------------------------------------------------------
def wait_for(cond, seconds=2.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_robots_appear_and_go_by_themselves(setup, monkeypatch):
    client, _robot, fake, _ = setup
    scanned(client)
    fake.networks = [wifi.Network("Go2-7", -50)]
    client.get("/api/robots?watching=1")            # the screen opens: look now
    assert wait_for(lambda: [n["ssid"] for n in client.get("/api/robots").json()["networks"]]
                    == ["Go2-7"])


def test_no_scanning_while_connected_over_wifi_unless_the_screen_is_open(setup, monkeypatch):
    client, robot, fake, _ = setup
    scanned(client)
    monkeypatch.setattr(robot_picker, "SCAN_INTERVAL_S", 0.05)
    real_status = robot.status

    def wifi_connected():
        st = real_status()
        st.transport, st.connection = "wifi", "connected"
        return st
    monkeypatch.setattr(robot, "status", wifi_connected)
    time.sleep(0.2)                                 # let a pending scan finish
    before = fake.scans
    time.sleep(0.4)
    assert fake.scans == before                     # robot link left alone
    client.get("/api/robots?watching=1")
    assert wait_for(lambda: fake.scans > before)


def test_saving_a_password_marks_the_robot_saved_at_once(setup):
    client, _robot, _fake, _ = setup
    scanned(client)
    client.post("/api/robots/connect", json={"ssid": "Go2-2", "password": "22222222"})
    nets = {n["ssid"]: n["known"] for n in client.get("/api/robots").json()["networks"]}
    assert nets["Go2-2"] is True
