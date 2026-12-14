"""The robot's Wi-Fi connection: WebRTC, the way Unitree's phone app talks to the Go2.

Over Ethernet the driver speaks DDS (unitree_sdk2py). Over Wi-Fi the robot only takes WebRTC:
the same services (sport, vui, videohub, motion_switcher, audiohub), the same request ids and
the same state fields, carried as JSON on a WebRTC data channel (research.md R20). This module
is that carrier, and `link_client` makes an SDK client (SportClient, VuiClient...) send its
requests through it, so the driver's moves, checks and firmware handling stay one code.

Sign-in (from the open-source unitree_webrtc_connect, read 2026-11-19; checked on our robot):
  1. POST http://<robot>:9991/con_notify -> base64 JSON {data1, data2}. data2 = 2: data1 is
     AES-GCM encrypted with a key that is the same on every robot; data2 = 3 (Go2 firmware
     1.1.15+) needs a per-robot key from Unitree's cloud, which this app does not have.
     Firmware before 1.1.11 has no port 9991 and takes the offer in plain text on :8081/offer.
  2. Our SDP offer, AES-ECB encrypted with a fresh key; that key RSA encrypted with the public
     key inside data1. POST to :9991/con_ing_<path>, the path read from data1's last 10 chars.
  3. On the data channel the robot sends a validation key; we answer base64(md5("UnitreeGo2_"
     + key)) and it says "Validation Ok.". After that: heartbeats every 2 s, requests, and
     subscriptions.

aiortc 1.10+ offers several certificate fingerprints; the Go2 then switches to a data-channel
format aiortc does not speak, and the channel never opens (the robot ignores our SCTP INIT,
seen 2026-11-19). Offering only sha-256, as unitree_webrtc_connect does, fixes it.

After a connection ends, the robot answers sign-ins with HTTP 429 for about 10 s.

Only one WebRTC client at a time: while the Unitree phone app is connected, the robot answers
the offer with "reject" (RobotBusy).

The link runs on a thread of its own with its own asyncio loop, so a slow app loop never holds
up a STOP, and the driver can call it from its worker threads like the DDS SDK.
"""

from __future__ import annotations

import asyncio
import base64
import concurrent.futures
import hashlib
import itertools
import json
import logging
import socket
import struct
import threading
import time
import urllib.error
import urllib.request
import uuid
from types import SimpleNamespace
from typing import Callable

log = logging.getLogger(__name__)

ROBOT_WIFI_IP = "192.168.12.1"      # the robot's own Wi-Fi network (its hotspot)
SIGNAL_PORT, LEGACY_PORT = 9991, 8081
CONNECT_TIMEOUT_S = 20.0            # offer, answer, ICE, DTLS, validation
HEARTBEAT_S = 2.0
LINK_QUIET_S = 3.0                  # no message at all for this long: the link is lost

# unitree_sdk2py's RPC error codes, so the driver handles both transports alike.
RPC_ERR_CLIENT_SEND = 3102
RPC_ERR_CLIENT_API_TIMEOUT = 3104

# data2 = 2: the key Unitree's app uses for every robot (unitree_webrtc_connect).
_SHARED_GCM_KEY = bytes([232, 86, 130, 189, 22, 84, 155, 0, 142, 4, 166, 104, 43, 179, 235, 227])


class LinkError(Exception):
    """The Wi-Fi connection could not be made. `note` is the app's hint key suffix."""

    def __init__(self, message: str, note: str = "wifi_failed") -> None:
        super().__init__(message)
        self.note = note


class RobotBusy(LinkError):
    def __init__(self) -> None:
        super().__init__("Another app (the Unitree phone app?) is connected to the robot",
                         "wifi_busy")


def _offer_sha256_only() -> None:
    """See the module's docstring: the Go2 needs an offer with only the sha-256 fingerprint."""
    import aiortc.rtcdtlstransport as dtls
    from cryptography.hazmat.primitives import hashes
    dtls.X509_DIGEST_ALGORITHMS = {"sha-256": hashes.SHA256()}


# --- sign-in --------------------------------------------------------------------
def _gcm_decrypt(data1: str, key: bytes) -> str:
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    raw = base64.b64decode(data1)
    nonce, tag, body = raw[-28:-16], raw[-16:], raw[:-28]
    return AESGCM(key).decrypt(nonce, body + tag, None).decode()


def _path_ending(data1: str) -> str:
    """The con_ing_<path> of step 2: of the last 10 characters, the second of each pair is a
    letter A-J standing for a digit."""
    tail = data1[-10:]
    return "".join(str("ABCDEFGHIJ".index(tail[i + 1])) for i in range(0, len(tail) - 1, 2)
                   if tail[i + 1] in "ABCDEFGHIJ")


def _aes_ecb(key: str, data: bytes, decrypt: bool = False) -> bytes:
    from cryptography.hazmat.primitives import padding
    from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
    cipher = Cipher(algorithms.AES(key.encode()), modes.ECB())
    if decrypt:
        dec = cipher.decryptor()
        padded = dec.update(data) + dec.finalize()
        unpad = padding.PKCS7(128).unpadder()
        return unpad.update(padded) + unpad.finalize()
    pad = padding.PKCS7(128).padder()
    enc = cipher.encryptor()
    return enc.update(pad.update(data) + pad.finalize()) + enc.finalize()


def _rsa_encrypt(public_key_b64: str, data: bytes) -> str:
    from cryptography.hazmat.primitives.asymmetric import padding
    from cryptography.hazmat.primitives.serialization import load_der_public_key
    key = load_der_public_key(base64.b64decode(public_key_b64))
    size = key.key_size // 8 - 11                   # PKCS#1 v1.5, in pieces
    return base64.b64encode(b"".join(key.encrypt(data[i:i + size], padding.PKCS1v15())
                                     for i in range(0, len(data), size))).decode()


def validation_answer(key: str) -> str:
    return base64.b64encode(hashlib.md5(f"UnitreeGo2_{key}".encode()).digest()).decode()


def _post(url: str, body: bytes | None, content_type: str | None, timeout: float) -> str:
    request = urllib.request.Request(url, data=body if body is not None else b"", method="POST")
    if content_type:
        request.add_header("Content-Type", content_type)
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return response.read().decode()


def port_open(ip: str, port: int, timeout: float = 1.0) -> bool:
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def reachable(ip: str = ROBOT_WIFI_IP, timeout: float = 1.0) -> bool:
    """Is a Go2 answering on its Wi-Fi sign-in port at `ip`?"""
    return port_open(ip, SIGNAL_PORT, timeout) or port_open(ip, LEGACY_PORT, timeout)


def exchange_offer(ip: str, offer: str, timeout: float = 5.0) -> str:
    """Send our SDP offer (JSON text) and return the robot's answer (JSON text). Blocking."""
    try:
        if port_open(ip, SIGNAL_PORT):
            notify = json.loads(base64.b64decode(
                _post(f"http://{ip}:{SIGNAL_PORT}/con_notify", None, None, timeout)))
            data1, kind = notify.get("data1", ""), notify.get("data2")
            if kind == 2:
                data1 = _gcm_decrypt(data1, _SHARED_GCM_KEY)
            elif kind == 3:
                raise LinkError("This robot's software (1.1.15+) needs a key from Unitree's "
                                "cloud for Wi-Fi", "wifi_needs_key")
            aes_key = uuid.uuid4().hex                  # 32 characters: AES-256
            body = json.dumps({"data1": base64.b64encode(_aes_ecb(aes_key, offer.encode())).decode(),
                               "data2": _rsa_encrypt(data1[10:-10], aes_key.encode())})
            answer = _post(f"http://{ip}:{SIGNAL_PORT}/con_ing_{_path_ending(data1)}",
                           body.encode(), "application/x-www-form-urlencoded", timeout)
            return _aes_ecb(aes_key, base64.b64decode(answer), decrypt=True).decode()
        if port_open(ip, LEGACY_PORT):
            return _post(f"http://{ip}:{LEGACY_PORT}/offer", offer.encode(),
                         "application/json", timeout)
    except LinkError:
        raise
    except urllib.error.HTTPError as e:
        if e.code == 429:
            # After a connection ends the robot refuses new ones for about 10 s, however often
            # it is asked (seen 2026-11-19).
            raise LinkError("The robot takes a new connection about 10 s after the last one "
                            "ended", "wifi_reconnecting") from e
        raise LinkError(f"Wi-Fi sign-in failed: {e}") from e
    except (OSError, ValueError, urllib.error.URLError) as e:
        raise LinkError(f"Wi-Fi sign-in failed: {e}") from e
    raise LinkError(f"No Go2 answers at {ip}", "wifi_not_found")


def to_namespace(value):
    """A state message (JSON) as an object like the SDK's: msg.imu_state.rpy[2]."""
    if isinstance(value, dict):
        return SimpleNamespace(**{k: to_namespace(v) for k, v in value.items()})
    if isinstance(value, list):
        return [to_namespace(v) for v in value]
    return value


# --- the link ---------------------------------------------------------------------
class WebRtcLink:
    """One WebRTC connection to the robot, on its own thread. Thread-safe."""

    def __init__(self, ip: str = ROBOT_WIFI_IP) -> None:
        self.ip = ip
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, name="go2-wifi",
                                        daemon=True)
        self._thread.start()
        self._pc = None
        self._channel = None
        self._validated = False
        self._last_message = 0.0
        self._heartbeat: asyncio.Task | None = None
        self._pending: dict[int, concurrent.futures.Future] = {}
        self._subscriptions: dict[str, Callable[[dict], None]] = {}
        self._ids = itertools.count(int(time.time() * 1000) % 2_000_000_000)
        self._lock = threading.Lock()

    # Connecting -------------------------------------------------------------------
    def connect(self, timeout: float = CONNECT_TIMEOUT_S) -> None:
        """Sign in and wait for the validated data channel. Blocking; raises LinkError."""
        future = asyncio.run_coroutine_threadsafe(self._connect(timeout), self._loop)
        try:
            future.result(timeout + 5)
        except concurrent.futures.TimeoutError as e:
            future.cancel()
            raise LinkError("The robot's Wi-Fi connection did not open in time") from e

    async def _connect(self, timeout: float) -> None:
        from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
        _offer_sha256_only()
        await self._close_pc()
        # No STUN server: the robot is on the local network, and asking a public server took
        # 5 s and put the school's public address in the offer.
        pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        self._pc, self._validated = pc, False
        channel = pc.createDataChannel("data")
        self._channel = channel
        # Audio, then video: the order of Unitree's app.
        pc.addTransceiver("audio", direction="sendrecv")
        pc.addTransceiver("video", direction="recvonly")
        channel.on("message", self._on_message)
        await pc.setLocalDescription(await pc.createOffer())
        offer = json.dumps({"id": "", "sdp": pc.localDescription.sdp,
                            "type": pc.localDescription.type, "token": ""})
        answer = json.loads(await asyncio.to_thread(exchange_offer, self.ip, offer))
        if answer.get("sdp") == "reject":
            await self._close_pc()
            raise RobotBusy()
        await pc.setRemoteDescription(RTCSessionDescription(sdp=answer["sdp"], type=answer["type"]))
        deadline = time.monotonic() + timeout
        while not self._validated:
            if time.monotonic() > deadline or pc.connectionState in ("failed", "closed"):
                state = f"peer {pc.connectionState}, channel {channel.readyState}"
                await self._close_pc()
                raise LinkError(f"The robot's Wi-Fi connection did not open ({state})")
            await asyncio.sleep(0.05)
        self._last_message = time.monotonic()
        self._heartbeat = asyncio.create_task(self._beat())
        for topic in self._subscriptions:
            self._send_now({"type": "subscribe", "topic": topic})

    def close(self) -> None:
        if self._loop.is_closed():
            return
        try:
            asyncio.run_coroutine_threadsafe(self._close_pc(), self._loop).result(3)
        except Exception:
            log.debug("Closing the Wi-Fi link", exc_info=True)
        self._loop.call_soon_threadsafe(self._loop.stop)

    async def _close_pc(self) -> None:
        self._validated = False
        if self._heartbeat is not None:
            self._heartbeat.cancel()
            self._heartbeat = None
        pc, self._pc, self._channel = self._pc, None, None
        if pc is not None:
            await pc.close()
        self._fail_pending()

    def _fail_pending(self) -> None:
        with self._lock:
            pending, self._pending = self._pending, {}
        for future in pending.values():
            if not future.done():
                future.set_result((RPC_ERR_CLIENT_SEND, None))

    @property
    def connected(self) -> bool:
        """Validated, and the robot has said something lately (it sends state many times a
        second, and answers heartbeats)."""
        return (self._validated and self._pc is not None
                and self._pc.connectionState not in ("failed", "closed")
                and time.monotonic() - self._last_message < LINK_QUIET_S)

    def reconnect(self, timeout: float = CONNECT_TIMEOUT_S) -> None:
        self.connect(timeout)

    # Messages ---------------------------------------------------------------------
    async def _beat(self) -> None:
        while True:
            await asyncio.sleep(HEARTBEAT_S)
            now = time.time()
            self._send_now({"type": "heartbeat", "topic": "",
                            "data": {"timeInStr": time.strftime("%Y-%m-%d %H:%M:%S",
                                                                time.localtime(now)),
                                     "timeInNum": int(now)}})

    def _send_now(self, message: dict) -> bool:
        channel = self._channel
        if channel is None or channel.readyState != "open":
            return False
        channel.send(json.dumps(message))
        return True

    def _on_message(self, raw) -> None:
        self._last_message = time.monotonic()
        try:
            message = self._decode(raw)
        except (ValueError, struct.error):
            log.debug("Unreadable message from the robot", exc_info=True)
            return
        kind = message.get("type")
        if kind == "validation":
            if message.get("data") == "Validation Ok.":
                self._validated = True
                log.info("Wi-Fi link to the robot validated")
            else:
                self._validation_key = message.get("data", "")
                # The robot sends this before aiortc has marked the channel open.
                self._channel._setReadyState("open")
                self._send_now({"type": "validation", "topic": "",
                                "data": validation_answer(self._validation_key)})
        elif kind == "err" and message.get("info") == "Validation Needed.":
            self._send_now({"type": "validation", "topic": "",
                            "data": validation_answer(getattr(self, "_validation_key", ""))})
        elif kind == "rtc_inner_req" and (message.get("info") or {}).get("req_type") \
                == "rtt_probe_send_from_mechine":
            # The robot measures the round trip: send the probe straight back.
            self._send_now({"type": "rtc_inner_req", "topic": "", "data": message["info"]})
        elif kind == "res":
            self._on_response(message)
        elif kind == "msg":
            callback = self._subscriptions.get(message.get("topic", ""))
            if callback is not None:
                try:
                    callback(message.get("data") or {})
                except Exception:
                    log.exception("Handling %s failed", message.get("topic"))
        elif kind in ("errors", "add_error", "rm_error"):
            log.info("Robot reports %s: %s", kind, message.get("data"))

    @staticmethod
    def _decode(raw) -> dict:
        if isinstance(raw, str):
            return json.loads(raw)
        # Binary: 2 bytes JSON length, 2 bytes reserved, the JSON, then the binary part
        # (a camera picture). Lidar uses another layout; the app does not ask for it.
        (length,) = struct.unpack_from("<H", raw, 0)
        message = json.loads(raw[4:4 + length].decode())
        data = message.setdefault("data", {})
        if isinstance(data, dict):
            data["data"] = bytes(raw[4 + length:])
        return message

    def _on_response(self, message: dict) -> None:
        data = message.get("data") or {}
        header = data.get("header") or {}
        request_id = (header.get("identity") or {}).get("id")
        with self._lock:
            future = self._pending.pop(request_id, None)
        if future is None or future.done():
            return
        code = (header.get("status") or {}).get("code", 0)
        future.set_result((code, data.get("data")))

    # The SDK's calls ----------------------------------------------------------------
    def _request_message(self, topic: str, api_id: int, parameter: str) -> tuple[int, dict]:
        request_id = next(self._ids)
        return request_id, {"type": "req", "topic": topic,
                            "data": {"header": {"identity": {"id": request_id, "api_id": api_id}},
                                     "parameter": parameter}}

    def request(self, topic: str, api_id: int, parameter: str = "",
                timeout: float = 5.0) -> tuple[int, object]:
        """Send a request and wait for its answer: (code, data). Not from the link's thread."""
        if not self._validated:
            return RPC_ERR_CLIENT_SEND, None
        request_id, message = self._request_message(topic, api_id, parameter)
        future: concurrent.futures.Future = concurrent.futures.Future()
        with self._lock:
            self._pending[request_id] = future
        sent = asyncio.run_coroutine_threadsafe(self._send_async(message), self._loop)
        try:
            if not sent.result(timeout):
                return RPC_ERR_CLIENT_SEND, None
            return future.result(timeout)
        except concurrent.futures.TimeoutError:
            return RPC_ERR_CLIENT_API_TIMEOUT, None
        finally:
            with self._lock:
                self._pending.pop(request_id, None)

    def send(self, topic: str, api_id: int, parameter: str = "") -> int:
        """Send a request without waiting for an answer (Move, Euler). Requests sent from one
        thread reach the robot in the order they were sent."""
        if not self._validated:
            return RPC_ERR_CLIENT_SEND
        _id, message = self._request_message(topic, api_id, parameter)
        self._loop.call_soon_threadsafe(self._send_now, message)
        return 0

    async def _send_async(self, message: dict) -> bool:
        return self._send_now(message)

    def publish(self, topic: str, data) -> bool:
        """Publish a message on a topic (the lidar's switch)."""
        if not self._validated:
            return False
        self._loop.call_soon_threadsafe(self._send_now, {"type": "msg", "topic": topic, "data": data})
        return True

    def subscribe(self, topic: str, callback: Callable[[dict], None]) -> None:
        """`callback(data)` for every message on `topic`, on the link's thread. Kept across
        reconnects."""
        self._subscriptions[topic] = callback
        if self._validated:
            self._loop.call_soon_threadsafe(self._send_now, {"type": "subscribe", "topic": topic})


class _RpcOverLink:
    """What the SDK's Client offers its subclasses, sent over the Wi-Fi link instead of DDS."""

    def __init__(self, link: WebRtcLink, topic: str) -> None:
        self._link, self._topic, self._timeout = link, topic, 5.0

    def SetTimeout(self, timeout: float) -> None:
        self._timeout = float(timeout)

    def Init(self) -> None:
        pass

    def _RegistApi(self, api_id: int, priority: int) -> None:
        pass

    def _SetApiVerson(self, version: str) -> None:
        pass

    def _Call(self, api_id: int, parameter: str):
        code, data = self._link.request(self._topic, api_id, parameter, self._timeout)
        if data is not None and not isinstance(data, (str, bytes)):
            data = json.dumps(data)         # the SDK's callers json.loads it
        return code, data

    def _CallNoReply(self, api_id: int, parameter: str) -> int:
        return self._link.send(self._topic, api_id, parameter)

    def _CallBinary(self, api_id: int, parameter: list):
        code, data = self._link.request(self._topic, api_id, "", self._timeout)
        return code, (list(data) if isinstance(data, (bytes, bytearray)) else data)


def link_client(sdk_class: type, link: WebRtcLink, service: str):
    """An SDK client (e.g. SportClient) whose methods send through `link`: every method of
    `sdk_class` builds its request as usual and calls _Call / _CallNoReply / _CallBinary."""
    methods = {name: value for name, value in vars(sdk_class).items()
               if callable(value) and not name.startswith("__") and name != "Init"}
    cls = type(f"{sdk_class.__name__}OverWifi", (_RpcOverLink,), methods)
    return cls(link, f"rt/api/{service}/request")


def rpc_client(link: WebRtcLink, service: str) -> _RpcOverLink:
    """A bare client for a service the SDK has no class for (the audio player)."""
    return _RpcOverLink(link, f"rt/api/{service}/request")
