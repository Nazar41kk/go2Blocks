"""The robot's Wi-Fi link (webrtc_link.py) and the driver's Wi-Fi transport, without a robot."""

import asyncio
import base64
import json
import os
import struct
import threading
import time
from types import SimpleNamespace

import pytest

from go2bridge import config, diagnostics
from go2bridge.drivers import webrtc_link as W
from go2bridge.drivers.go2_sdk import Go2SdkDriver


# --- sign-in -----------------------------------------------------------------------
def test_validation_answer_matches_what_our_robot_accepted():
    # Key sent by our Go2 on 2026-11-19; this answer got "Validation Ok.".
    assert W.validation_answer("97ovwbDkwQMcC5Buu9J") == "waNdRhd/5CY1SqsB5l1uww=="


def test_path_ending_reads_the_letters_as_digits():
    assert W._path_ending("x" * 20 + "aBcAdJeEfC") == "10942"


def test_aes_ecb_round_trip():
    key = "26a663562a6f4dfbbbbf2b50c1a278cb"
    secret = W._aes_ecb(key, b'{"sdp": "v=0"}')
    assert len(secret) % 16 == 0
    assert W._aes_ecb(key, secret, decrypt=True) == b'{"sdp": "v=0"}'


def test_rsa_encrypts_long_data_in_pieces():
    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric import padding, rsa
    private = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    public_b64 = base64.b64encode(private.public_key().public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)).decode()
    data = os.urandom(600)                      # more than one piece (245 bytes each)
    secret = base64.b64decode(W._rsa_encrypt(public_b64, data))
    assert len(secret) == 3 * 256
    plain = b"".join(private.decrypt(secret[i:i + 256], padding.PKCS1v15())
                     for i in range(0, len(secret), 256))
    assert plain == data


def test_shared_key_decrypts_data2_2():
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    nonce = os.urandom(12)
    sealed = AESGCM(W._SHARED_GCM_KEY).encrypt(nonce, b"0123456789KEY0123456789", None)
    body, tag = sealed[:-16], sealed[-16:]
    data1 = base64.b64encode(body + nonce + tag).decode()   # the robot's layout
    assert W._gcm_decrypt(data1, W._SHARED_GCM_KEY) == "0123456789KEY0123456789"


def test_binary_message_carries_the_picture():
    header = json.dumps({"type": "res", "topic": "rt/api/videohub/request",
                         "data": {"header": {"identity": {"id": 5}}}}).encode()
    raw = struct.pack("<HH", len(header), 0) + header + b"\xff\xd8JPEG"
    message = W.WebRtcLink._decode(raw)
    assert message["data"]["data"] == b"\xff\xd8JPEG"
    assert message["data"]["header"]["identity"]["id"] == 5


def test_state_message_reads_like_the_sdks():
    s = W.to_namespace({"mode": 0, "error_code": 100, "position": [1.0, 2.0, 0.3],
                        "imu_state": {"rpy": [0.0, 0.1, 0.5]}})
    assert (s.error_code, s.position[1], s.imu_state.rpy[2]) == (100, 2.0, 0.5)


# --- the link, with a fake data channel -------------------------------------------------
class FakeChannel:
    readyState = "open"

    def __init__(self):
        self.sent = []

    def send(self, text):
        self.sent.append(json.loads(text))

    def _setReadyState(self, state):
        self.readyState = state


@pytest.fixture
def link():
    link = W.WebRtcLink("192.0.2.1")
    link._channel = FakeChannel()
    link._pc = SimpleNamespace(connectionState="connected")
    yield link
    link._loop.call_soon_threadsafe(link._loop.stop)


def on_loop(link, fn, *args):
    done = threading.Event()

    def run():
        fn(*args)
        done.set()
    link._loop.call_soon_threadsafe(run)
    assert done.wait(2)


def test_validation_handshake(link):
    on_loop(link, link._on_message, json.dumps({"type": "validation", "data": "abc"}))
    assert link._channel.sent[-1] == {"type": "validation", "topic": "",
                                      "data": W.validation_answer("abc")}
    assert not link._validated
    on_loop(link, link._on_message, json.dumps({"type": "validation", "data": "Validation Ok."}))
    assert link._validated and link.connected


def test_rtt_probe_is_sent_back(link):
    info = {"req_type": "rtt_probe_send_from_mechine", "uuid": "u1"}
    on_loop(link, link._on_message, json.dumps({"type": "rtc_inner_req", "info": info}))
    assert link._channel.sent[-1] == {"type": "rtc_inner_req", "topic": "", "data": info}


def test_request_gets_its_own_answer(link):
    link._validated = True
    result = {}
    caller = threading.Thread(target=lambda: result.update(
        answer=link.request("rt/api/sport/request", 1004, "{}", timeout=2)))
    caller.start()
    deadline = time.monotonic() + 2
    while not link._channel.sent and time.monotonic() < deadline:
        time.sleep(0.01)
    request = link._channel.sent[-1]
    assert request["type"] == "req" and request["topic"] == "rt/api/sport/request"
    identity = request["data"]["header"]["identity"]
    assert identity["api_id"] == 1004
    other = {"type": "res", "topic": "rt/api/sport/request",
             "data": {"header": {"identity": {"id": identity["id"] + 1}, "status": {"code": 9}}}}
    mine = {"type": "res", "topic": "rt/api/sport/request",
            "data": {"header": {"identity": identity, "status": {"code": 0}}, "data": "ok"}}
    on_loop(link, link._on_message, json.dumps(other))
    on_loop(link, link._on_message, json.dumps(mine))
    caller.join(2)
    assert result["answer"] == (0, "ok")


def test_unanswered_request_times_out_like_the_sdk(link):
    link._validated = True
    assert link.request("rt/api/sport/request", 1004, "{}", timeout=0.2) \
        == (W.RPC_ERR_CLIENT_API_TIMEOUT, None)
    assert link._pending == {}


def test_nothing_is_sent_before_validation(link):
    assert link.request("rt/api/sport/request", 1004) == (W.RPC_ERR_CLIENT_SEND, None)
    assert link.send("rt/api/sport/request", 1008) == W.RPC_ERR_CLIENT_SEND
    assert link._channel.sent == []


def test_sdk_client_sends_through_the_link(link):
    """SportClient's own Move builds the request; the link carries it (Move: no reply)."""
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    link._validated = True
    sport = W.link_client(SportClient, link, "sport")
    assert sport.Move(0.3, 0.0, 0.5) == 0
    on_loop(link, lambda: None)                 # let the send run
    sent = link._channel.sent[-1]
    assert sent["topic"] == "rt/api/sport/request"
    assert sent["data"]["header"]["identity"]["api_id"] == 1008
    assert json.loads(sent["data"]["parameter"]) == {"x": 0.3, "y": 0.0, "z": 0.5}


def test_subscriptions_reach_their_callback(link):
    got = []
    link.subscribe("rt/lf/sportmodestate", got.append)
    on_loop(link, link._on_message, json.dumps({"type": "msg", "topic": "rt/lf/sportmodestate",
                                                "data": {"mode": 0}}))
    assert got == [{"mode": 0}]


def test_quiet_link_counts_as_lost(link):
    link._validated = True
    link._last_message = time.monotonic() - W.LINK_QUIET_S - 0.1
    assert not link.connected


# --- the driver over Wi-Fi ----------------------------------------------------------
IFCONFIG = """en0: flags=8863<UP,BROADCAST,SMART,RUNNING> mtu 1500
\tinet 10.0.0.5 netmask 0xffffff00 broadcast 10.0.0.255
\tstatus: active
en7: flags=8863<UP,BROADCAST,SMART,RUNNING> mtu 1500
\tinet 192.168.123.51 netmask 0xffff0000 broadcast 192.168.255.255
\tstatus: {status}
"""


def test_unplugged_cable_does_not_count():
    assert diagnostics.robot_interface_in(IFCONFIG.format(status="active")) == "en7"
    assert diagnostics.robot_interface_in(IFCONFIG.format(status="inactive")) is None


def test_linux_listing_has_no_status():
    out = "3: eth1    inet 192.168.123.99/24 brd 192.168.123.255 scope global eth1\n"
    assert diagnostics.robot_interface_in(out) == "eth1"


@pytest.fixture
def driver(tmp_path, monkeypatch):
    monkeypatch.setenv("GO2_CALIBRATION", str(tmp_path / "calibration.json"))
    return Go2SdkDriver()


async def test_picked_robot_connects_over_wifi(driver, monkeypatch):
    from go2bridge.drivers import go2_sdk
    driver._wifi_wanted = True
    monkeypatch.setattr(go2_sdk, "find_robot_interface", lambda: None)
    monkeypatch.setattr(W, "reachable", lambda ip, timeout=1.0: ip == "192.168.12.1")
    tried = []

    async def connect_wifi():
        tried.append(driver.wifi_ip)
        driver._client = object()
        return True
    monkeypatch.setattr(driver, "_connect_wifi", connect_wifi)
    monkeypatch.setattr(driver, "_init_sdk", lambda iface: pytest.fail("DDS without a cable"))
    await asyncio.wait_for(driver._connect_loop(), 2)
    assert tried == ["192.168.12.1"]


async def test_without_a_pick_wifi_is_never_tried(driver, monkeypatch):
    """The Mac may still be on the robot network the last group used: no automatic connect."""
    from go2bridge.drivers import go2_sdk
    monkeypatch.setattr(go2_sdk, "find_robot_interface", lambda: None)
    monkeypatch.setattr(W, "reachable", lambda *a, **k: pytest.fail("tried Wi-Fi"))
    task = asyncio.create_task(driver._connect_loop())
    await asyncio.sleep(0.1)
    task.cancel()
    assert driver.status().note == "choose_robot"


async def test_picked_robot_not_answering_says_so(driver, monkeypatch):
    from go2bridge.drivers import go2_sdk
    driver._wifi_wanted = True
    monkeypatch.setattr(go2_sdk, "find_robot_interface", lambda: None)
    monkeypatch.setattr(W, "reachable", lambda ip, timeout=1.0: False)
    task = asyncio.create_task(driver._connect_loop())
    await asyncio.sleep(0.1)
    task.cancel()
    assert driver.status().note == "wifi_not_found"


async def test_a_given_interface_never_tries_wifi(tmp_path, monkeypatch):
    from go2bridge.drivers import go2_sdk
    monkeypatch.setenv("GO2_CALIBRATION", str(tmp_path / "calibration.json"))
    d = Go2SdkDriver(interface="en7")
    monkeypatch.setattr(W, "reachable", lambda *a, **k: pytest.fail("tried Wi-Fi"))
    inits = []
    monkeypatch.setattr(d, "_init_sdk", lambda iface: (inits.append(iface),
                                                       setattr(d, "_client", object())))
    monkeypatch.setattr(d, "_detect_firmware", lambda: asyncio.sleep(0))
    monkeypatch.setattr(d, "_probe_services", lambda: asyncio.sleep(0))
    monkeypatch.setattr(go2_sdk, "find_robot_interface", lambda: None)
    await asyncio.wait_for(d._connect_loop(), 2)
    assert inits == ["en7"]


def wifi_connected(driver):
    driver._client = object()
    driver.transport = "wifi"
    driver._link = SimpleNamespace(connected=True)
    driver._on_low(SimpleNamespace(bms_state=SimpleNamespace(soc=80)))
    driver._on_sport(SimpleNamespace(mode=0, error_code=100, position=[0.0, 0.0, 0.3],
                                     imu_state=SimpleNamespace(rpy=[0.0, 0.0, 0.0])))


def test_lost_wifi_link_stops_at_once(driver):
    """The executor stops a move when odometry is older than ODOM_STALE_S; over Wi-Fi a lost
    link is known at once, so its last state must not look fresh for another 0.5-1.5 s."""
    wifi_connected(driver)
    assert driver.status().connection == "connected"
    assert driver.odometry_age() < config.ODOM_STALE_S
    driver._link.connected = False
    assert driver.status().connection == "connecting"
    assert driver.odometry_age() == float("inf")


def test_robot_cooldown_is_reported_as_reconnecting(monkeypatch):
    import urllib.error
    monkeypatch.setattr(W, "port_open", lambda ip, port, timeout=1.0: port == W.SIGNAL_PORT)

    def busy(*a, **k):
        raise urllib.error.HTTPError("http://x", 429, "Too Many Requests", None, None)
    monkeypatch.setattr(W, "_post", busy)
    with pytest.raises(W.LinkError) as e:
        W.exchange_offer("192.0.2.1", "{}")
    assert e.value.note == "wifi_reconnecting"


def test_wifi_battery_data_once_a_second_is_fresh_enough(driver):
    driver._client = object()
    driver.transport = "wifi"
    driver._link = SimpleNamespace(connected=True)
    driver._on_low(SimpleNamespace(bms_state=SimpleNamespace(soc=80)))
    driver._on_sport(SimpleNamespace(mode=0, error_code=100, position=[0.0, 0.0, 0.3],
                                     imu_state=SimpleNamespace(rpy=[0.0, 0.0, 0.0])))
    driver._last_low -= config.STATE_STALE_S + 0.5          # 2 s: normal over Wi-Fi
    assert driver.status().connection == "connected"
    driver._last_low -= config.WIFI_LOW_STALE_S             # really gone
    assert driver.status().note == "no_battery_data"


async def test_diagnostics_over_wifi(driver, monkeypatch):
    pinged = []

    async def ping(host):
        pinged.append(host)
        return True
    monkeypatch.setattr(diagnostics, "ping", ping)
    driver.transport, driver.robot_ip = "wifi", "192.168.12.1"
    checks = {c["key"]: c for c in await diagnostics.run_diagnostics(driver)}
    assert checks["interface_found"]["status"] == "pass"
    assert checks["interface_found"]["detail"] == "wifi"
    assert pinged == ["192.168.12.1"]


async def test_diagnostics_explain_a_busy_robot(driver, monkeypatch):
    monkeypatch.setattr(diagnostics, "find_robot_interface", lambda: None)
    driver._note = "wifi_busy"
    checks = {c["key"]: c for c in await diagnostics.run_diagnostics(driver)}
    assert checks["interface_found"]["hintKey"] == "hint_wifi_busy"


def test_every_wifi_note_has_a_hint():
    from pathlib import Path
    en = json.loads((Path(__file__).resolve().parents[3] / "ui/src/locales/en.json").read_text())
    notes = {"wifi_busy", "wifi_failed", "wifi_reconnecting", "wifi_needs_key", "wifi_missing",
             "wifi_not_found"}
    assert {f"hint_{n}" for n in notes} <= set(en)
