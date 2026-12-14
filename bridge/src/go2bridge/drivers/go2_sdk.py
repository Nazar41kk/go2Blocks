"""Real Unitree Go2 EDU driver using unitree_sdk2_python (research.md R1-R3, R13), over Ethernet
(DDS) or the robot's own Wi-Fi (WebRTC, webrtc_link.py, research.md R20).

Transport: a network port on the robot's cable subnet (192.168.123.x) means Ethernet. Without
one, the driver looks for the robot's Wi-Fi sign-in at 192.168.12.1 (the Mac joined the robot's
own network, "Go2Edu-..."). Over Wi-Fi the same SDK clients send their requests through the
WebRTC link, so every move works the same; state arrives 20 times a second (battery once).

NOT YET VERIFIED ON HARDWARE. Items to confirm with the robot are marked "HW-CHECK".
Moves are closed-loop on SportModeState (executor.py). The field names match the vendored
SDK's IDL; whether ``position`` and ``imu_state.rpy[2]`` behave as odometry on the robot is
part of the hardware checklist (quickstart.md V13-V16).

Firmware (R13): the vendored SDK's newer calls (gaits, hopping, the flips and handstand) need
the combined "mcf" controller of firmware 1.1.6 and later; older firmware answers 3203. mcf
firmware also reports the robot's state in SportModeState.error_code, with .mode reading 0,
so status() reads the state from whichever field the firmware uses. Older firmware has a
separate AI mode, chosen through the motion switcher, for AI walking and its flips, handstand
and cross-stepping; the driver switches between it and the normal mode (R15).
"""

from __future__ import annotations

import array
import asyncio
import base64
import hashlib
import io
import json
import logging
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import wave
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from .. import calibration, config, lidar, vision
from ..actions import DEFAULT_STYLE, STUNTS, STYLES, TRICKS, Action
from ..diagnostics import find_robot_interface
from . import webrtc_link
from .base import (API_NOT_IMPLEMENTED, SPORT_BUSY, ActionRefused, OnStart, RobotDriver,
                   RobotStatus)

RPC_TIMEOUT = 3104          # unitree_sdk2py RPC_ERR_CLIENT_API_TIMEOUT

log = logging.getLogger(__name__)

# HW-CHECK: durations to wait for the poses (these calls return at once). Tricks and stunts
# have theirs in actions.py.
POSE_SECONDS = {"stand_up": 1.5, "lie_down": 1.5, "sit": 2.5, "rise": 1.5, "recover": 3.0}
# Older firmware's motion modes (research.md R15). HW-CHECK: how long a switch takes; Unitree
# community examples wait 10 s after choosing "ai" and 5 s after "normal" (it stands up).
# The robot's audio player ("audiohub"): request ids from the open-source unitree_webrtc_connect,
# checked on our robot 2026-11-05 (list, upload, play, pause, delete; research.md R19).
AUDIO_LIST, AUDIO_PLAY, AUDIO_PAUSE, AUDIO_SET_MODE = 1001, 1002, 1003, 1007
AUDIO_DELETE, AUDIO_GET_MODE, AUDIO_UPLOAD = 1009, 1010, 2001
UPLOAD_PIECE = 61440        # base64 characters per upload request (the robot took 61440)
# The robot's own speaker volume (VUI, 0-10): full from the start. A robot left at 0 plays the
# dances' music in silence with no error (seen 2026-12-14). The robot beeps at every volume it
# is given, so at connect the volume is set only when it is not full already.
DEFAULT_ROBOT_VOLUME = 10
MODE_SETTLE_S = {"ai": 10.0, "normal": 5.0}
MODE_SWITCH_TIMEOUT_S = 20.0    # the motion switcher must report the new mode by then
MODE_POLL_S = 0.5
STREAM_RESEND_S = 0.2       # HW-CHECK: a held tilt (Euler) is re-sent this often, like Move
STAND_CHECK_S = 0.5         # HW-CHECK: after BalanceStand, wait this long before checking the pose
STUNT_SETTLE_S = 0.5        # standing still in balance before a stunt (research.md R17)
# mcf firmware: BalanceStand is answered at once, but the robot comes from its FreeWalk gait
# (state 100) and takes a moment to get into balance stand (state 1013). A tilt (Euler) sent
# before that is ignored: the first lean of a program did nothing (seen 2026-12-02).
MCF_BALANCE_STATE = 1013
BALANCE_WAIT_S = 3.0

# Firmware before 1.1.6: SportModeState.mode -> kid-facing pose. HW-CHECK. Unitree's list:
# 0 idle, 1 balance stand, 2 pose, 3 locomotion, 5 lie down, 6 joint lock, 7 damping,
# 8 recovery stand, 10 sit. Damping (motors limp, normally the remote's emergency stop) is its
# own pose: the app never moves a damped robot (safety.can_run).
_MODE_POSE = {0: "standing", 1: "standing", 2: "standing", 3: "moving",
              5: "lying", 6: "lying", 7: "damping", 8: "moving", 10: "sitting"}

# mcf firmware (1.1.6+): SportModeState.error_code is the robot's state, not an error. HW-CHECK:
# from three community state tables that agree (research.md R13). A code that is not in this
# table is treated as a real error, so the app does not move a robot in a state it does not know.
_MCF_POSE = {
    100: "standing",                    # FreeWalk, the default gait
    1001: "damping",
    1002: "standing",                   # joints locked after StandUp
    1004: "lying", 2006: "lying",
    1006: "moving",                     # a trick (Hello, Stretch, a dance, Scrape, Heart, Content)
    1007: "sitting",
    1008: "moving", 1009: "moving",     # FrontJump, FrontPounce
    1013: "standing",                   # BalanceStand
    1015: "standing", 1016: "standing", 1017: "standing",   # StaticWalk, TrotRun, endurance
    1091: "standing",                   # Pose
    2007: "standing",                   # FreeAvoid
    2008: "moving", 2009: "moving",     # FreeBound, FreeJump
    2010: "standing",                   # ClassicWalk
    2011: "moving", 2012: "moving", 2013: "moving", 2014: "moving",  # HandStand, the flips
    2016: "moving", 2017: "moving",     # CrossStep, WalkUpright
}



# Calls that older firmware has but the vendored SDK (written for mcf firmware) dropped: API
# id, from Unitree's earlier SDK (research.md R14). Each takes {"data": value} or nothing.
_OLDER_CALLS = {"SwitchGait": 1011, "BodyHeight": 1013, "FootRaiseHeight": 1014,
                "ContinuousGait": 1019, "Wallow": 1021, "WiggleHips": 1033,
                # Unitree's SDK before firmware 1.1.6 (removed in commit 0953c60, research.md
                # R17): the AI mode's moves, and two undocumented normal-mode ones. 1039 is
                # HopSpinLeft in normal mode and the handstand in AI mode (Unitree's AI docs,
                # "StandOut"). HW-CHECK: which of them our robot has.
                "LeftFlipAi": 1042, "BackFlipAi": 1044, "FreeBoundAi": 1046,
                "FreeJumpAi": 1047, "WalkUprightAi": 1050, "CrossStepAi": 1051,
                "HandStandAi": 1039, "HopSpinLeft": 1039, "HopSpinRight": 1040}


class _SportCalls:
    """A SportClient, with the calls where the Python SDK differs from Unitree's C++ SDK made
    the C++ way (research.md R13), and the older firmware's calls added back (R14)."""

    def __init__(self, client) -> None:
        self._sdk = client
        for api_id in _OLDER_CALLS.values():
            client._RegistApi(api_id, 0)

    def __getattr__(self, name: str):
        if name in _OLDER_CALLS:
            def call(*args):
                payload = {} if not args else {"data": args[0]}
                code, _ = self._sdk._Call(_OLDER_CALLS[name], json.dumps(payload))
                return code
            return call
        return getattr(self._sdk, name)

    def Euler(self, roll: float, pitch: float, yaw: float) -> int:
        # The C++ SDK sends it like Move, without waiting for a reply that may never come.
        from unitree_sdk2py.go2.sport.sport_api import SPORT_API_ID_EULER
        return self._sdk._CallNoReply(SPORT_API_ID_EULER,
                                      json.dumps({"x": roll, "y": pitch, "z": yaw}))

    def FreeWalk(self) -> int:
        # The C++ SDK sends {"data": true}; the Python SDK sends {}.
        from unitree_sdk2py.go2.sport.sport_api import SPORT_API_ID_FREEWALK
        code, _ = self._sdk._Call(SPORT_API_ID_FREEWALK, json.dumps({"data": True}))
        return code


# The robot's speaker cuts a loud file off after about a second and says nothing (seen
# 2026-12-14: our dance music, peak 0.89 of full scale, played 1 s; the same file at half the
# level, peak 0.44, played to the end). So what goes to the robot peaks at this fraction of
# full scale, the level that was heard to play through. Quieter files are left as they are.
ROBOT_MAX_PEAK = 0.45
AUDIO_LINK_TIMEOUT_S = 15.0     # the WebRTC link for the music on the cable


def _quiet_for_robot(wav: bytes) -> bytes:
    """`wav` (16-bit PCM) with its level lowered so it peaks at ROBOT_MAX_PEAK at most."""
    try:
        with wave.open(io.BytesIO(wav), "rb") as w:
            params, frames = w.getparams(), w.readframes(w.getnframes())
        if params.sampwidth != 2:
            return wav
        samples = array.array("h")
        samples.frombytes(frames)
        if sys.byteorder == "big":
            samples.byteswap()
        peak = max((abs(x) for x in samples), default=0)
        factor = ROBOT_MAX_PEAK * 32768 / peak if peak else 1.0
        if factor >= 1.0:
            return wav
        quiet = array.array("h", (int(x * factor) for x in samples))
        if sys.byteorder == "big":
            quiet.byteswap()
        out = io.BytesIO()
        with wave.open(out, "wb") as w:
            w.setparams(params)
            w.writeframes(quiet.tobytes())
        return out.getvalue()
    except (wave.Error, EOFError):
        return wav


def _robot_wav(source: Path) -> bytes | None:
    """The music as the robot's player takes it: a 16-bit WAV at 44.1 kHz, at a level its
    speaker can play (ROBOT_MAX_PEAK). Anything else (MP3, another WAV) is converted with
    macOS's afconvert, to mono (research.md R19)."""
    data = _robot_wav_unscaled(source)
    return None if data is None else _quiet_for_robot(data)


def _robot_wav_unscaled(source: Path) -> bytes | None:
    try:
        with wave.open(str(source), "rb") as w:
            if w.getsampwidth() == 2 and w.getframerate() == 44100 and w.getnchannels() in (1, 2):
                return Path(source).read_bytes()
    except (wave.Error, EOFError, OSError):
        pass
    afconvert = shutil.which("afconvert")
    if afconvert is None or not Path(source).is_file():
        return None
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "music.wav"
        done = subprocess.run([afconvert, "-f", "WAVE", "-d", "LEI16@44100", "-c", "1",
                               str(source), str(out)], capture_output=True, timeout=120)
        return out.read_bytes() if done.returncode == 0 and out.is_file() else None


def _current_wifi() -> str | None:
    """The Mac's Wi-Fi network, if macOS lets the app see its name."""
    try:
        from .. import wifi
        return wifi.current_ssid()
    except Exception:
        return None


def _once(fn: OnStart | None) -> OnStart | None:
    """`fn`, but only the first call does anything (a move tried twice starts its music once)."""
    if fn is None:
        return None
    done = False

    async def once() -> None:
        nonlocal done
        if not done:
            done = True
            await fn()
    return once


def motion_tempo(samples: list[tuple[float, float]]) -> tuple[float, float, float] | None:
    """The beat of a dance from how fast the body turns ((time, speed) samples): the strongest
    repeat between 0.4 and 1.0 s, 60-150 beats a minute (research.md R19). Returns (beats a
    minute, strength 0-1, when it started moving) or None if there is too little to tell."""
    if len(samples) < 150:
        return None
    step, t0, t1 = 0.02, samples[0][0], samples[-1][0]
    grid, j, t = [], 0, t0
    while t <= t1:                              # an even 50 a second
        while j + 1 < len(samples) - 1 and samples[j + 1][0] < t:
            j += 1
        (ta, a), (tb, b) = samples[j], samples[j + 1]
        grid.append(a if tb <= ta else a + (b - a) * min(1.0, max(0.0, (t - ta) / (tb - ta))))
        t += step
    peak = max(grid)
    if peak <= 0:
        return None
    moving = t0 + step * next(i for i, v in enumerate(grid) if v > 0.3 * peak)
    mean = sum(grid) / len(grid)
    y = [v - mean for v in grid]
    energy = sum(v * v for v in y)
    if energy <= 0:
        return None
    strength, lag = max((sum(y[i] * y[i + lag] for i in range(len(y) - lag)) / energy, lag)
                        for lag in range(20, 51))
    return 60.0 / (lag * step), strength, moving


def _matched(client) -> bool | None:
    """Has DDS matched this SDK client's requests with the robot's service yet? Until then
    every call answers 3102 (RPC_ERR_CLIENT_SEND). None: the SDK's internals changed."""
    try:
        writer = client._ClientBase__stub._ClientStub__sendChannel._Channel__writer
        return writer._Writer__publication_matched_count > 0
    except AttributeError:
        return None


class Go2SdkDriver(RobotDriver):
    transport = "ethernet"

    def __init__(self, interface: str | None = None, calibration_path: Path | None = None,
                 wifi_ip: str | None = None) -> None:
        self.interface = interface
        # The robot's Wi-Fi address; None: Ethernet only. Not tried when an interface is given.
        self.wifi_ip = wifi_ip if wifi_ip is not None else os.environ.get(
            "GO2_WIFI_IP", webrtc_link.ROBOT_WIFI_IP)
        self.robot_ip = config.ROBOT_IP
        # Wi-Fi is used only for the robot a person picked on the "Connect to a robot" screen
        # (use_wifi, research.md R21): several robots' networks can be in range, and the Mac
        # may still be on the one the last group used.
        self._wifi_wanted = False
        self.robot_name: str | None = None      # the picked robot's network, e.g. "Go2-2"
        self._link: webrtc_link.WebRtcLink | None = None
        self._wifi_task: asyncio.Task | None = None
        self._wake: asyncio.Event | None = None     # wakes the connect loop at once
        self.calibration = calibration.load(calibration_path)
        self._note: str | None = None
        self._connect_task: asyncio.Task | None = None
        self._firmware_task: asyncio.Task | None = None
        self._probe_task: asyncio.Task | None = None
        self._music_sources: dict = {}              # track -> file (prepare_music)
        self._music_task: asyncio.Task | None = None
        self._subs = []
        self._reset_robot_state()
        # Move and StopMove share one thread, so they reach the robot in the order they were
        # sent. With a thread each, a Move sent just before STOP could overtake StopMove.
        self._motion = ThreadPoolExecutor(max_workers=1, thread_name_prefix="go2-motion")

    def _reset_robot_state(self) -> None:
        """Everything learnt from one robot: cleared when another robot is picked."""
        self._client = None         # 5 s timeout: Move, StopMove, poses, gaits, held actions
        self._long = None           # tricks and one-shot stunts: they reply when they are done
        self._vui = None            # head lights (VuiClient)
        self._avoid = None          # ObstaclesAvoidClient: the robot's lidar steering
        self._lidar_link = None     # the link the lidar's map and pose are subscribed on
        self._lidar_map = None      # (VoxelMap, time) of the latest map
        self._lidar_pose = None     # (Pose, time) of the latest pose
        self._avoid_wanted = True   # the "obstacle avoidance" block (on at every run's start)
        self._avoid_on = False      # the robot is taking its walking from the avoidance service
        self._avoid_broken = False  # the robot refused it: walk without
        self._camera = None         # VideoClient
        self._switcher = None       # MotionSwitcherClient: only read (CheckMode), at connect
        self._audio = None          # the robot's audio player (audiohub): the dances' music
        self._audio_dds = None      # on the cable: the DDS audio client, kept if the link fails
        self._audio_link: webrtc_link.WebRtcLink | None = None  # on the cable: music goes here
        self._music: dict[str, str] = {}            # track -> its UNIQUE_ID on the robot
        self._music_playing = False
        self._play_mode_before: str | None = None   # the player's mode, put back at close
        # The robot's services, each found by DDS on its own: seconds from starting DDS until
        # it was found (research.md R15). And the motion mode the switcher reported.
        self.services: dict[str, float] = {}
        self.motion_mode: str | None = None
        self._dds_started = 0.0
        self._lights: int | None = None
        self._looked: dict[str, float] | None = None    # the last colour reading, and when
        self._looked_at = 0.0
        # The robot's controller: "mcf" on firmware 1.1.6+ (it knows every move), "older"
        # before (None: not known yet). Found by _detect_firmware (R13).
        self.firmware_mode: str | None = None
        self._balance_unseen = False    # BalanceStand never showed state 1013: stop waiting for it
        self._gait: str | None = None   # gait the app selected (None: the robot's default)
        self._style: str | None = None  # the style the app chose (walk and slow share a gait)
        self._no_gaits = False          # older firmware has no gait calls (3203)
        self._caps = STYLES[DEFAULT_STYLE].max_speeds   # speed caps of the current style
        self._low = None
        self._sport = None
        self._last_low = 0.0        # time.monotonic() of the last message on each topic
        self._last_sport = 0.0
        self._err_code = 0          # robot error code (after reading mcf states) and since when
        self._err_since = 0.0
        self._err_seen: set[int] = set()

    # --- connection -------------------------------------------------------
    async def start(self) -> None:
        self._wake = asyncio.Event()
        self._connect_task = asyncio.create_task(self._connect_loop())

    # --- picking a robot over Wi-Fi (the "Connect to a robot" screen) -----------------
    async def use_wifi(self, name: str) -> None:
        """Connect over Wi-Fi to the robot whose network the Mac has just joined. Another
        robot connected over Wi-Fi is let go first."""
        await self.drop_wifi()
        self.robot_name, self._wifi_wanted = name, True
        self._note = "wifi_connecting"
        log.info("Robot picked: %s", name)
        self._kick()

    async def drop_wifi(self) -> None:
        """Let go of the Wi-Fi robot: stop it, close the link, forget what was learnt from it.
        A robot on the cable is kept (DDS cannot be restarted in a running app)."""
        self._wifi_wanted = False
        if self.transport != "wifi":
            self.robot_name = None
            return
        log.info("Letting go of %s", self.robot_name)
        await self.stop()
        if self._play_mode_before:
            await self._audio_call(AUDIO_SET_MODE, {"play_mode": self._play_mode_before})
        for task in (self._wifi_task, self._firmware_task, self._probe_task, self._music_task):
            if task:
                task.cancel()
        link, self._link = self._link, None
        if link is not None:
            await asyncio.to_thread(link.close)
        self._reset_robot_state()
        self.transport, self.robot_ip, self.robot_name = "ethernet", config.ROBOT_IP, None
        self._note = None
        if self._connect_task is None or self._connect_task.done():
            self._connect_task = asyncio.create_task(self._connect_loop())

    def _kick(self) -> None:
        if self._wake is not None:
            self._wake.set()
        if self._connect_task is None or self._connect_task.done():
            self._connect_task = asyncio.create_task(self._connect_loop())

    async def close(self) -> None:
        await self.stop()
        if self._play_mode_before:
            await self._audio_call(AUDIO_SET_MODE, {"play_mode": self._play_mode_before})
        for task in (self._connect_task, self._firmware_task, self._probe_task, self._music_task,
                     self._wifi_task):
            if task:
                task.cancel()
        if self._link is not None:
            await asyncio.to_thread(self._link.close)
        if self._audio_link is not None:
            await asyncio.to_thread(self._audio_link.close)
        self._motion.shutdown(wait=False)

    async def _connect_loop(self) -> None:
        while self._client is None:
            iface = self.interface or find_robot_interface()
            if not iface and self._wifi_wanted and self.wifi_ip and not self.interface:
                if await asyncio.to_thread(webrtc_link.reachable, self.wifi_ip):
                    if await self._connect_wifi():
                        return
                else:
                    self._note = "wifi_not_found"
            elif not iface:
                # No cable: a person picks a robot on the "Connect to a robot" screen.
                self._note = "no_interface" if self.interface or not self.wifi_ip \
                    else "choose_robot"
            else:
                try:
                    await asyncio.to_thread(self._init_sdk, iface)
                    self._note = None
                    log.info("Go2 SDK initialised on %s", iface)
                    self._firmware_task = asyncio.create_task(self._detect_firmware())
                    self._probe_task = asyncio.create_task(self._probe_services())
                    return
                except ImportError:
                    self._note = "sdk_missing"
                    log.exception("unitree_sdk2py not installed")
                    return
                except Exception:
                    self._note = "sdk_init_failed"
                    log.exception("SDK init failed on %s", iface)
            if self._wake is None:
                await asyncio.sleep(3)
                continue
            try:
                await asyncio.wait_for(self._wake.wait(), 3)
            except asyncio.TimeoutError:
                pass
            self._wake.clear()

    async def _connect_wifi(self) -> bool:
        """Connect over the robot's Wi-Fi. True when connected; else the note says why."""
        try:
            await asyncio.to_thread(self._init_wifi)
        except ImportError:
            self._note = "wifi_missing"
            log.exception("The Wi-Fi connection needs aiortc (pip install aiortc)")
            return False
        except webrtc_link.LinkError as e:
            self._note = e.note
            log.warning("Wi-Fi connection to %s failed: %s", self.wifi_ip, e)
            return False
        except Exception:
            self._note = "wifi_failed"
            log.exception("Wi-Fi connection to %s failed", self.wifi_ip)
            return False
        self._note = None
        log.info("Connected to the robot over its Wi-Fi (%s)", self.wifi_ip)
        self._firmware_task = asyncio.create_task(self._detect_firmware())
        self._probe_task = asyncio.create_task(self._probe_services())
        self._wifi_task = asyncio.create_task(self._watch_wifi())
        return True

    def _init_wifi(self) -> None:
        """The SDK's clients, sending through the WebRTC link (runs in a thread)."""
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient)
        from unitree_sdk2py.go2.sport.sport_client import SportClient
        from unitree_sdk2py.go2.video.video_client import VideoClient
        from unitree_sdk2py.go2.vui.vui_client import VuiClient
        from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient

        link = self._link or webrtc_link.WebRtcLink(self.wifi_ip)
        self._link = link
        link.connect()
        self._dds_started = time.monotonic()
        # The robot sends these over Wi-Fi ("lf": 20 a second; the full-rate topics stay silent).
        link.subscribe("rt/lf/lowstate", lambda d: self._on_low(webrtc_link.to_namespace(d)))
        link.subscribe("rt/lf/sportmodestate",
                       lambda d: self._on_sport(webrtc_link.to_namespace(d)))
        clients = []
        for timeout in (5.0, config.ACTION_TIMEOUT_S):
            client = webrtc_link.link_client(SportClient, link, "sport")
            client.SetTimeout(timeout)
            clients.append(_SportCalls(client))
        for name, cls, service in (("_vui", VuiClient, "vui"), ("_camera", VideoClient, "videohub"),
                                   ("_avoid", ObstaclesAvoidClient, "obstacles_avoid"),
                                   ("_switcher", MotionSwitcherClient, "motion_switcher")):
            extra = webrtc_link.link_client(cls, link, service)
            extra.SetTimeout(3.0)
            setattr(self, name, extra)
        audio = webrtc_link.rpc_client(link, "audiohub")
        audio.SetTimeout(5.0)
        self._audio = audio
        self.transport, self.robot_ip = "wifi", self.wifi_ip
        self._long = clients[1]
        self._client = clients[0]
        self._avoid_on = self._avoid_broken = False     # a new link: the robot forgot it

    async def _watch_wifi(self) -> None:
        """Wi-Fi comes and goes: when the link is lost, connect again. Meanwhile no state
        arrives, so status() says "connecting" and a run stops (its odometry goes stale)."""
        lost_at: float | None = None
        while True:
            await asyncio.sleep(1.0)
            if self._link is None or self._link.connected:
                continue
            if lost_at is None:
                lost_at = time.monotonic()
                log.warning("Wi-Fi link to the robot lost: connecting again")
                self._note = "wifi_reconnecting"
            on = await asyncio.to_thread(_current_wifi)
            if on is not None and on != self.robot_name:
                # The Mac is on another network now (perhaps another robot's): 192.168.12.1
                # would be that robot. Let go; a person picks again.
                log.warning("The Mac left %s for %s: letting go of the robot", self.robot_name, on)
                asyncio.create_task(self.drop_wifi())
                return
            try:
                await asyncio.to_thread(self._link.reconnect)
                self._note = None
                log.info("Wi-Fi link to the robot back after %.1f s", time.monotonic() - lost_at)
                lost_at = None
            except webrtc_link.LinkError as e:
                self._note = e.note
                (log.info if e.note == "wifi_reconnecting" else log.warning)(
                    "Wi-Fi reconnect: %s", e)
                await asyncio.sleep(2.0)
            except Exception:
                log.exception("Wi-Fi reconnect failed")
                await asyncio.sleep(2.0)

    def _init_sdk(self, iface: str) -> None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.go2.sport.sport_client import SportClient
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_

        trace = os.environ.get("GO2_DDS_TRACE")
        if trace:
            # For adults chasing network trouble: CycloneDDS writes its discovery steps to this
            # file (the SDK's own log, /tmp/cdds.LOG, only has the settings).
            import unitree_sdk2py.core.channel as channel
            channel.ChannelConfigHasInterface = channel.ChannelConfigHasInterface.replace(
                "<Verbosity>config</Verbosity>",
                "<Category>fatal,error,warning,info,config,discovery</Category>").replace(
                "/tmp/cdds.LOG", trace)
        self._dds_started = time.monotonic()
        ChannelFactoryInitialize(0, iface)
        low = ChannelSubscriber("rt/lowstate", LowState_)
        low.Init(self._on_low, 10)
        sport = ChannelSubscriber("rt/sportmodestate", SportModeState_)
        sport.Init(self._on_sport, 10)
        self._subs = [low, sport]
        clients = []
        for timeout in (5.0, config.ACTION_TIMEOUT_S):
            # Two clients, because the timeout is per client. Each matches replies to its own
            # requests (by request id), so they can share the connection.
            client = SportClient()
            client.SetTimeout(timeout)
            client.Init()
            clients.append(_SportCalls(client))
        for name, module, cls in (("_vui", "unitree_sdk2py.go2.vui.vui_client", "VuiClient"),
                                  ("_avoid", "unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client",
                                   "ObstaclesAvoidClient"),
                                  ("_camera", "unitree_sdk2py.go2.video.video_client",
                                   "VideoClient"),
                                  ("_switcher",
                                   "unitree_sdk2py.comm.motion_switcher.motion_switcher_client",
                                   "MotionSwitcherClient")):
            try:        # extras: the robot walks without them
                import importlib
                extra = getattr(importlib.import_module(module), cls)()
                extra.SetTimeout(3.0)
                extra.Init()
                setattr(self, name, extra)
            except Exception:
                log.exception("%s unavailable", cls)
        try:                # the robot's audio player: the dances play their music on it (R19)
            from unitree_sdk2py.rpc.client import Client
            audio = Client("audiohub", False)
            audio._SetApiVerson("1.0.0.1")
            for api_id in (AUDIO_LIST, AUDIO_PLAY, AUDIO_PAUSE, AUDIO_SET_MODE, AUDIO_DELETE,
                           AUDIO_GET_MODE, AUDIO_UPLOAD):
                audio._RegistApi(api_id, 0)
            audio.SetTimeout(5.0)
            self._audio = audio
        except Exception:
            log.exception("The robot's audio player is unavailable")
        self._long = clients[1]
        self._client = clients[0]

    async def _detect_firmware(self, attempts: int = 10) -> None:
        """Which controller does the robot run? AutoRecoveryGet, a getter (no motion) of the
        combined mcf controller, answers 0 on firmware 1.1.6+ and 3203 before. (The motion
        switcher's CheckMode says it by name, but in the packaged app it never answered:
        research.md R13.) Until this is known, status() recognises mcf states by their codes."""
        for _ in range(attempts):
            try:
                code, _data = await asyncio.to_thread(self._client.AutoRecoveryGet)
            except Exception:
                log.exception("AutoRecoveryGet failed")
                code = None
            if code in (0, API_NOT_IMPLEMENTED):
                self.firmware_mode = "mcf" if code == 0 else "older"
                log.info("Robot controller: %s", self.firmware_mode)
                return
            await asyncio.sleep(config.FIRMWARE_RETRY_S)
        log.warning("Robot controller unknown: AutoRecoveryGet did not answer")

    async def _probe_services(self) -> None:
        """Read-only, once at connect: when does DDS find each of the robot's services, which
        mode does the motion switcher report, how bright are the lights? Each service is a
        process of its own on the robot. In the packaged app the motion switcher once stayed
        unfound for 50 s while the sport service worked; from a script it answers in 0.03 s
        (research.md R15). Logged, and kept for the connection check."""
        clients = {"sport": getattr(self._client, "_sdk", None), "lights": self._vui,
                   "camera": self._camera, "mode switcher": self._switcher}
        clients = {name: c for name, c in clients.items() if c is not None}
        unknown = [name for name, c in clients.items() if _matched(c) is None]
        while True:
            now = time.monotonic()
            for name, client in clients.items():
                if name not in self.services and _matched(client):
                    self.services[name] = round(now - self._dds_started, 2)
            waiting = [n for n in clients if n not in self.services and n not in unknown]
            if not waiting or now - self._dds_started >= config.SERVICE_PROBE_S:
                break
            await asyncio.sleep(0.25)
        found = ", ".join(f"{name} {t:.1f} s" for name, t in self.services.items()) or "none"
        log.info("Robot services found (seconds after starting DDS): %s%s", found,
                 f"; not found in {config.SERVICE_PROBE_S:.0f} s: {', '.join(waiting)}"
                 if waiting else "")
        if self._switcher is not None:
            # Asked until it answers: in the first launch after installing a new build, macOS
            # holds the app's network traffic for 8-24 s (R15).
            codes = []
            while True:
                code, name = await self._check_mode()
                codes.append(code)
                if code == 0 or time.monotonic() - self._dds_started >= config.SERVICE_PROBE_S:
                    break
                await asyncio.sleep(config.FIRMWARE_RETRY_S)
            if code == 0:
                self.motion_mode = name
            log.info("Motion switcher: mode %s, %.1f s after starting DDS (answers: %s)",
                     name, time.monotonic() - self._dds_started, codes)
        if self._vui is not None:
            try:
                code, level = await asyncio.to_thread(self._vui.GetBrightness)
            except Exception:
                log.exception("GetBrightness failed")
                code, level = None, None
            if code == 0 and isinstance(level, int) and self._lights is None:
                self._lights = level            # so "blink" puts the lights back as they were
            log.info("Lights: GetBrightness answered %s, brightness %s", code, level)
            await self._ensure_robot_volume()
        self._start_music_upload()

    async def _ensure_robot_volume(self) -> None:
        """The robot's speaker at full volume (DEFAULT_ROBOT_VOLUME), set only if it is not."""
        try:
            code, volume = await asyncio.to_thread(self._vui.GetVolume)
            if code == 0 and volume == DEFAULT_ROBOT_VOLUME:
                log.info("Robot volume: %s", volume)
                return
            code = await asyncio.to_thread(self._vui.SetVolume, DEFAULT_ROBOT_VOLUME)
            log.info("Robot volume was %s: set to %s, answered %s", volume, DEFAULT_ROBOT_VOLUME,
                     code)
        except Exception:
            log.exception("The robot's volume could not be checked")

    # --- the dances' music on the robot's speaker (research.md R19) -----------------------
    def prepare_music(self, sources: dict) -> None:
        self._music_sources = dict(sources)
        self._start_music_upload()

    def _start_music_upload(self) -> None:
        if (self._audio is not None and self._music_sources
                and (self._music_task is None or self._music_task.done())):
            self._music_task = asyncio.create_task(self._upload_music())

    async def obstacle_ahead(self) -> float | None:
        """How far ahead of the robot the nearest thing is (lidar.py). Asked for the first time,
        it switches the lidar on and listens for its map and pose. They come over a WebRTC
        link: the Wi-Fi one, or on the cable the one the audio uses. The lidar is never
        switched off: obstacle avoidance needs it."""
        link = self._link if self.transport == "wifi" else None
        if link is None:
            await self._prefer_audio_link()
            link = self._audio_link
        if link is None or not link.connected:
            return None
        if self._lidar_link is not link:
            self._lidar_link = link
            self._lidar_map = self._lidar_pose = None
            link.subscribe("rt/utlidar/voxel_map_compressed", self._on_lidar_map)
            link.subscribe("rt/utlidar/robot_pose", self._on_lidar_pose)
            link.publish("rt/utlidar/switch", "on")
        deadline = time.monotonic() + config.LIDAR_WAIT_S

        def fresh(item) -> bool:
            return item is not None and time.monotonic() - item[1] < config.LIDAR_FRESH_S

        while not (fresh(self._lidar_map) and fresh(self._lidar_pose)):
            if time.monotonic() > deadline:
                return None
            await asyncio.sleep(0.1)
        return await asyncio.to_thread(lidar.distance_ahead, self._lidar_map[0], self._lidar_pose[0])

    def _on_lidar_map(self, d: dict) -> None:
        m = lidar.parse_voxel_map(d)
        if m is not None:
            self._lidar_map = (m, time.monotonic())

    def _on_lidar_pose(self, d: dict) -> None:
        pose = lidar.parse_pose(d)
        if pose is not None:
            self._lidar_pose = (pose, time.monotonic())

    async def _prefer_audio_link(self) -> None:
        """On the cable, the robot's player stops a track about a second after a play request
        that came over DDS (measured with a microphone, 2026-12-14: 1 s over DDS, the whole
        8 s over the WebRTC link, same track, same robot). So on the cable the audio requests
        go over a WebRTC link to the robot (the one Wi-Fi uses; it answers on the cable too),
        and DDS audio stays as the fallback if that link cannot be made."""
        if self.transport != "ethernet" or self._audio_link is not None or self._audio is None:
            return
        link = webrtc_link.WebRtcLink(self.robot_ip)
        try:
            await asyncio.to_thread(link.connect, AUDIO_LINK_TIMEOUT_S)
        except Exception as e:
            log.info("Robot music: no WebRTC link for the audio (%s): using DDS, which may "
                     "cut a track short", e)
            await asyncio.to_thread(link.close)
            return
        audio = webrtc_link.rpc_client(link, "audiohub")
        audio.SetTimeout(5.0)
        self._audio_link, self._audio_dds, self._audio = link, self._audio, audio
        log.info("Robot music: audio requests go over the WebRTC link")

    async def _audio_call(self, api_id: int, parameter: dict) -> tuple[int | None, str | None]:
        if self._audio is None:
            return None, None
        if self._audio_link is not None and not self._audio_link.connected:
            log.info("Robot music: the WebRTC link is gone: back to DDS")
            self._audio, self._audio_dds = self._audio_dds, None
            link, self._audio_link = self._audio_link, None
            await asyncio.to_thread(link.close)
            if self._audio is None:
                return None, None
        try:
            return await asyncio.to_thread(self._audio._Call, api_id, json.dumps(parameter))
        except Exception:
            log.exception("The robot's audio player failed (%s)", api_id)
            return None, None

    async def _audio_list(self) -> list | None:
        code, data = await self._audio_call(AUDIO_LIST, {})
        try:
            return json.loads(data).get("audio_list", []) if code == 0 and data else None
        except (ValueError, AttributeError):
            return None

    async def _upload_music(self) -> None:
        """Put each dance's music on the robot's audio player, once. A file is named
        go2blocks_<track>_<first 8 of its MD5>: if it is there already it is used, a changed
        file is uploaded anew and the old one deleted. Until a track is on the robot, the
        editor plays it on the computer."""
        await self._prefer_audio_link()
        items = await self._audio_list()
        if items is None:
            log.info("Robot music: the robot's audio player does not answer")
            return
        code, data = await self._audio_call(AUDIO_GET_MODE, {})
        try:
            mode = json.loads(data).get("play_mode") if code == 0 and data else None
        except (ValueError, AttributeError):
            mode = None
        if mode and mode != "no_cycle":         # play once: never on and on if a pause is lost
            if (await self._audio_call(AUDIO_SET_MODE, {"play_mode": "no_cycle"}))[0] == 0:
                self._play_mode_before = mode
        for track, source in self._music_sources.items():
            data = await asyncio.to_thread(_robot_wav, source)
            if data is None:
                log.info("Robot music: %s cannot be made into a WAV for the robot", source)
                continue
            name = f"go2blocks_{track}_{hashlib.md5(data).hexdigest()[:8]}"
            found = next((a for a in items if a.get("CUSTOM_NAME") == name), None)
            if found is None:
                started = time.monotonic()
                if not await asyncio.to_thread(self._upload_wav, name, data):
                    continue
                items = await self._audio_list() or []
                found = next((a for a in items if a.get("CUSTOM_NAME") == name), None)
                if found is None:
                    log.warning("Robot music: %s uploaded but not listed", name)
                    continue
                log.info("Robot music: %s uploaded (%d KB in %.1f s)", track, len(data) // 1024,
                         time.monotonic() - started)
            else:
                log.info("Robot music: %s is on the robot already", track)
            self._music[track] = found["UNIQUE_ID"]
            for old in items:                   # earlier versions of ours
                old_name = old.get("CUSTOM_NAME", "")
                if old_name.startswith(f"go2blocks_{track}_") and old_name != name:
                    await self._audio_call(AUDIO_DELETE, {"unique_id": old["UNIQUE_ID"]})

    def _upload_wav(self, name: str, data: bytes) -> bool:
        """Upload a WAV in pieces of base64, as the robot's player takes it (runs in a thread)."""
        text = base64.b64encode(data).decode()
        pieces = [text[i:i + UPLOAD_PIECE] for i in range(0, len(text), UPLOAD_PIECE)]
        md5 = hashlib.md5(data).hexdigest()
        for i, piece in enumerate(pieces, 1):
            parameter = {"file_name": name, "file_type": "wav", "file_size": len(data),
                         "current_block_index": i, "total_block_number": len(pieces),
                         "block_content": piece, "current_block_size": len(piece),
                         "file_md5": md5, "create_time": int(time.time() * 1000)}
            code, _ = self._audio._Call(AUDIO_UPLOAD, json.dumps(parameter))
            if code:
                log.warning("Robot music: uploading %s, piece %d of %d answered %s", name, i,
                            len(pieces), code)
                return False
        return True

    async def play_music(self, track: str) -> bool:
        uid = self._music.get(track)
        if uid is None:
            return False
        code, _ = await self._audio_call(AUDIO_PLAY, {"unique_id": uid})
        if code != 0:
            log.info("Robot music: playing %s answered %s", track, code)
            return False
        self._music_playing = True
        return True

    async def stop_music(self) -> None:
        if self._music_playing:
            self._music_playing = False
            await self._audio_call(AUDIO_PAUSE, {})

    async def _check_mode(self) -> tuple[int | None, str | None]:
        """The motion switcher's mode: (code, name), e.g. (0, "normal"), (0, "ai"), (0, "mcf")."""
        if self._switcher is None:
            return None, None
        try:
            code, data = await asyncio.to_thread(self._switcher.CheckMode)
        except Exception:
            log.exception("CheckMode failed")
            return None, None
        name = data.get("name") if code == 0 and isinstance(data, dict) else None
        return code, name or None

    async def _use_mode(self, name: str) -> bool:
        """Older firmware does AI walking and its AI moves in a separate AI mode, and every
        other move in the normal mode (research.md R15). Switch the robot to the mode `name`
        if it is in the other one. Returns True if it switched. mcf firmware has one mode."""
        if self.firmware_mode != "older":
            return False
        code, current = await self._check_mode()
        if code == 0:
            self.motion_mode = current
        current = self.motion_mode
        if current == name or (current is None and name == "normal"):
            # Not known: the robot starts in normal mode, and the app only leaves it on request.
            return False
        if self._switcher is None:
            raise ActionRefused("SelectMode", API_NOT_IMPLEMENTED)
        log.info("Switching the robot from %s to %s mode", current, name)
        self._gait = self._style = None
        self.motion_mode = None             # not known until the switcher reports it
        started = time.monotonic()
        code, _ = await asyncio.to_thread(self._switcher.SelectMode, name)
        if code == RPC_TIMEOUT:
            # HW-CHECK: it may answer only once the switch is done, after our 3 s: the mode
            # the switcher reports decides.
            log.info("SelectMode(%s) did not answer within the timeout: waiting for the mode", name)
        elif code:
            raise ActionRefused("SelectMode", code)
        while (await self._check_mode())[1] != name:
            if time.monotonic() - started > MODE_SWITCH_TIMEOUT_S:
                log.warning("The robot did not report %s mode within %.0f s", name,
                            MODE_SWITCH_TIMEOUT_S)
                raise ActionRefused("SelectMode", RPC_TIMEOUT)
            await asyncio.sleep(MODE_POLL_S)
        self.motion_mode = name
        rest = MODE_SETTLE_S[name] - (time.monotonic() - started)
        if rest > 0:
            await asyncio.sleep(rest)       # HW-CHECK: the robot settles in the new mode
        return True

    # DDS callbacks run on CycloneDDS threads. Each stores one complete message object, so a
    # reader always sees position and yaw from the same message.
    def _on_low(self, msg) -> None:
        self._low = msg
        self._last_low = time.monotonic()

    def _on_sport(self, msg) -> None:
        now = time.monotonic()
        _pose, err = self._state(msg)
        if err != self._err_code:           # when did this error code start?
            self._err_code, self._err_since = err, now
            if err and err not in self._err_seen:
                self._err_seen.add(err)
                log.info("Robot reports error_code %s (blocks a start only if it lasts %.1f s)",
                         err, config.ERROR_PERSIST_S)
        self._sport = msg
        self._last_sport = now

    async def _call(self, method: str, *args, motion: bool = False, long: bool = False) -> int:
        """Call a SportClient method. Returns its code; an error code is only logged."""
        client = self._long if long else self._client
        if client is None:
            raise ConnectionError("robot not connected")
        fn = getattr(client, method)
        if method not in ("Move", "StopMove") and self._avoid_on:
            await self._release_avoidance()         # poses and tricks are the sport service's
        if motion:
            code = await asyncio.get_running_loop().run_in_executor(self._motion, fn, *args)
        else:
            # Not on the motion thread: an action's reply can take seconds, and StopMove must
            # never wait behind it.
            code = await asyncio.to_thread(fn, *args)
        if code not in (None, 0):
            log.warning("SportClient.%s%s returned %s", method, args or "", code)
        return code or 0

    async def _balance(self) -> None:
        """BalanceStand, then (mcf firmware) wait until the robot reports being in it: poses and
        dances tilt the body, which the robot ignores while it is still changing over."""
        started = time.monotonic()
        code = await self._call("BalanceStand")
        answered = time.monotonic() - started
        if self.firmware_mode != "mcf" or self._balance_unseen:
            return
        deadline = started + BALANCE_WAIT_S
        while self._sport is not None and int(self._sport.error_code) != MCF_BALANCE_STATE \
                and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        state = int(self._sport.error_code) if self._sport is not None else None
        waited = time.monotonic() - started
        if state == MCF_BALANCE_STATE:
            log.info("BalanceStand answered %s after %.2f s; the robot was in balance stand "
                     "after %.2f s", code, answered, waited)
        else:
            self._balance_unseen = True
            log.warning("BalanceStand answered %s after %.2f s but the robot still reports "
                        "state %s after %.2f s: not waiting for it again", code, answered, state,
                        waited)

    async def _act(self, method: str, *args, long: bool = False) -> None:
        """Like _call, but a trick, stunt or gait switch that the robot refuses ends the run."""
        code = await self._call(method, *args, long=long)
        if code:
            raise ActionRefused(method, code)

    # --- RobotDriver --------------------------------------------------------
    def status(self) -> RobotStatus:
        # "Connected" needs motion data (SportModeState): without odometry the robot cannot be
        # moved safely, even if battery data (LowState) still arrives.
        # Battery data (LowState) is needed too: the battery floor must not be skipped.
        now = time.monotonic()
        # Over Wi-Fi a lost link is known at once: its last state counts as old.
        link_up = self._wifi_link_up()
        sport_fresh = link_up and self._sport is not None \
            and now - self._last_sport < config.STATE_STALE_S
        # Over Wi-Fi the robot sends battery data once a second.
        low_stale = config.WIFI_LOW_STALE_S if self.transport == "wifi" else config.STATE_STALE_S
        low_fresh = link_up and self._low is not None and now - self._last_low < low_stale
        st = RobotStatus(transport=self.transport, note=self._note,
                         robot_name=self.robot_name if self._wifi_wanted
                         or self.transport == "wifi" else None)
        if self._client is None or not (sport_fresh and low_fresh):
            st.connection = "connecting" if self._client is not None else "disconnected"
            if self._client is None:
                st.note = self._note or "not_connected"
            elif sport_fresh:
                st.note = self._note or "no_battery_data"
            else:
                st.note = self._note or ("no_motion_data" if low_fresh else "no_robot_data")
            return st
        st.connection = "connected"
        st.battery_percent = float(self._low.bms_state.soc)
        st.pose, err = self._state(self._sport)
        if err and err == self._err_code and now - self._err_since >= config.ERROR_PERSIST_S:
            st.error_code = err             # a real fault, not a flicker
        x, y, yaw = self.odometry()
        st.odom = {"x": x, "y": y, "yaw": yaw}
        st.style = self._style
        st.lights = self._lights
        return st

    def _state(self, s) -> tuple[str, int]:
        """(pose, real error code) from a SportModeState, for either kind of firmware."""
        code, mode = int(s.error_code), int(s.mode)
        mcf = (self.firmware_mode == "mcf" if self.firmware_mode is not None
               else mode == 0 and code in _MCF_POSE)        # no answer: recognise the codes
        if mcf:
            return _MCF_POSE.get(code, "unknown"), (0 if code in _MCF_POSE else code)
        return _MODE_POSE.get(mode, "unknown"), code

    def odometry(self) -> tuple[float, float, float]:
        s = self._sport
        if s is None:
            return 0.0, 0.0, 0.0
        return float(s.position[0]), float(s.position[1]), float(s.imu_state.rpy[2])

    def odometry_age(self) -> float:
        if self._sport is None or not self._wifi_link_up():
            return math.inf                 # a move stops at once (executor: ODOM_STALE_S)
        return time.monotonic() - self._last_sport

    def _wifi_link_up(self) -> bool:
        return self.transport != "wifi" or (self._link is not None and self._link.connected)

    async def stand_up(self) -> None:
        # StandUp locks joints; BalanceStand is needed before walking.
        await self._pose_call("StandUp")
        await asyncio.sleep(POSE_SECONDS["stand_up"])
        await self._call("BalanceStand")
        await asyncio.sleep(STAND_CHECK_S)
        pose = self.status().pose
        if pose in ("lying", "damping"):
            # HW-CHECK: our robot reports damping after lying down (research.md R8). If
            # StandUp does not get it up from there, RecoveryStand gets up from any position.
            log.warning("StandUp left the robot %s: trying RecoveryStand", pose)
            await self.recover()
        self._log_pose("StandUp")

    async def lie_down(self) -> None:
        await self._ready()             # not while it is still walking (4201)
        await self._pose_call("StandDown")
        await asyncio.sleep(POSE_SECONDS["lie_down"])
        self._log_pose("StandDown")

    async def sit(self) -> None:
        await self._ready()
        await self._pose_call("Sit")
        await asyncio.sleep(POSE_SECONDS["sit"])
        self._log_pose("Sit")

    async def rise(self) -> None:
        await self._pose_call("RiseSit")
        await asyncio.sleep(POSE_SECONDS["rise"])
        self._log_pose("RiseSit")

    async def recover(self) -> None:
        await self._pose_call("RecoveryStand")
        await asyncio.sleep(POSE_SECONDS["recover"])
        await self._call("BalanceStand")
        self._log_pose("RecoveryStand")

    async def _pose_call(self, method: str) -> None:
        """A pose command. The robot's refusal ends the run (it went unnoticed before: Sit
        answered 4201 while lying and the program went on, 2026-11-05). On older firmware in
        AI mode, a pose the AI mode does not know (3203) is asked again in normal mode
        (HW-CHECK which poses AI mode knows)."""
        code = await self._call(method)
        if code == API_NOT_IMPLEMENTED and self.firmware_mode == "older" \
                and self.motion_mode == "ai":
            await self._use_mode("normal")
            code = await self._call(method)
        if code:
            raise ActionRefused(method, code)

    def _log_pose(self, method: str) -> None:
        log.info("%s done: the robot reports %s", method, self.status().pose)

    async def trick(self, name: str, on_start: OnStart | None = None) -> None:
        if name not in TRICKS:
            raise ValueError(name)
        await self._perform(TRICKS[name], on_start=on_start)

    async def stunt(self, name: str) -> None:
        if name not in STUNTS:
            raise ValueError(name)
        await self._perform(STUNTS[name], settle=True)

    async def _perform(self, action: Action, settle: bool = False,
                       on_start: OnStart | None = None) -> None:
        if action.mcf is not None and self.firmware_mode == "mcf":
            action = action.mcf             # our own version of a move the new firmware dropped
        if action.firmware != "any" and self.firmware_mode not in (None, action.firmware):
            # This robot's firmware does not have it (R13): say so without trying.
            raise ActionRefused(action.sdk, API_NOT_IMPLEMENTED)
        await self._use_mode(action.mode or "normal")
        await self._ready()
        if settle:
            # Stand still in balance before a big move, as an open-source Go2 dance project
            # does before flips; the AI mode's handstand needs it too (research.md R17).
            await self._call("BalanceStand")
            await asyncio.sleep(STUNT_SETTLE_S)
        self._gait = self._style = None   # HW-CHECK: an action may change the gait
        first, second = action, action.older
        if self.firmware_mode == "older" and action.older is not None:
            first, second = action.older, action    # its own (pre-1.1.6) IDs first (R17)
        on_start = _once(on_start)
        try:
            await self._do(first, on_start)
        except ActionRefused as e:
            if e.code != API_NOT_IMPLEMENTED or second is None or self.firmware_mode == "mcf":
                raise
            log.info("%s is not known here (3203): trying %s", first.sdk, second.sdk)
            await self._do(second, on_start)

    async def _do(self, action: Action, on_start: OnStart | None = None) -> None:
        """One move: a dance, an animation, a march, a one-shot move or a held one."""
        if action.dance:
            await self._dance(action, on_start)
            return
        if on_start is not None:
            await on_start()                    # the move starts now: its music too (R19)
        if action.keyframes:
            await self._animate(action)
            return
        if action.stepping:
            await self._march(action)
            return
        if not action.held:
            # The call returns when the robot has finished (research.md R13). Wait the rest of
            # the usual time anyway, in case a firmware answers as soon as it starts.
            started = time.monotonic()
            motion: list = []                   # a dance with music: find the robot's beat
            sampler = asyncio.create_task(self._sample_motion(motion)) if action.music else None
            try:
                for attempt in range(config.ACTION_BUSY_RETRIES + 1):
                    code = await self._call(action.sdk, *action.on, long=True)
                    if code != SPORT_BUSY or attempt == config.ACTION_BUSY_RETRIES:
                        break
                    log.info("%s: robot busy (4201), trying again", action.sdk)
                    await self._call("BalanceStand")
                    await asyncio.sleep(1.0)
            finally:
                if sampler is not None:
                    sampler.cancel()
            log.info("%s%s answered %s after %.1f s", action.sdk, action.on or "", code,
                     time.monotonic() - started)
            if sampler is not None and not code:
                self._log_tempo(action.sdk, motion, started)
            if code:
                raise ActionRefused(action.sdk, code)
            rest = action.seconds - (time.monotonic() - started)
            if rest > 0:
                await asyncio.sleep(rest)
            return
        if action.stream:
            await self._balance()               # HW-CHECK: tilting needs the balance stand
        await self._act(action.sdk, *action.on)
        log.info("%s%s accepted: holding %.1f s", action.sdk, action.on, action.seconds)
        try:
            if action.stream:
                end = time.monotonic() + action.seconds
                while time.monotonic() < end:
                    await asyncio.sleep(STREAM_RESEND_S)
                    await self._call(action.sdk, *action.on)
            else:
                await asyncio.sleep(action.seconds)
        finally:
            # Ended, also when STOP cancelled the run halfway: back on four legs, or level.
            try:
                await self._call(action.sdk, *action.off)
            except Exception:
                log.exception("%s%s failed", action.sdk, action.off)

    async def _ready(self) -> None:
        """Wait until the robot stands still in balance stand. Right after a walk it stays in
        locomotion for 1-2 s, and then refused a jump with 4201 (seen 2026-11-04)."""
        deadline = time.monotonic() + config.ACTION_READY_TIMEOUT_S
        asked = False
        while self.status().pose == "moving" and time.monotonic() < deadline:
            if not asked:
                await self._call("BalanceStand")
                asked = True
            await asyncio.sleep(0.1)

    async def _march(self, action: Action) -> None:
        """The continuous gait only shows while the robot walks: switch it on, keep the robot
        stepping with a tiny Move, then off and stand still (HW-CHECK). Without the gait call
        (mcf firmware has none: sdk is empty) the tiny Move goes forward and back, one second
        each, so the robot stays where it is."""
        if action.sdk:
            await self._act(action.sdk, *action.on)
        period = 1.0 / config.CONTROL_HZ
        finished = False
        try:
            start = time.monotonic()
            end = start + action.seconds
            while (now := time.monotonic()) < end:
                sign = 1.0 if action.sdk or int(now - start) % 2 == 0 else -1.0
                await self._sport_move(sign * config.MARCH_SPEED, 0.0, 0.0)
                await asyncio.sleep(period)
            finished = True
        finally:
            try:
                if action.sdk:
                    await self._call(action.sdk, *action.off)
                if finished:        # after STOP, StopMove has stopped it: no Move after that
                    await self.halt()
            except Exception:
                log.exception("%s%s failed", action.sdk, action.off)

    async def set_lights(self, level: int) -> None:
        if self._vui is None:
            raise ActionRefused("SetBrightness", API_NOT_IMPLEMENTED)
        code = await asyncio.to_thread(self._vui.SetBrightness, int(level))
        if code:
            raise ActionRefused("SetBrightness", code)
        self._lights = int(level)

    async def photo(self) -> tuple[bytes, str]:
        if self._camera is None:
            raise ActionRefused("GetImageSample", API_NOT_IMPLEMENTED)
        code, data = await asyncio.to_thread(self._camera.GetImageSample)
        if code or not data:
            raise ActionRefused("GetImageSample", code or -1)
        return bytes(data), "image/jpeg"

    async def look(self) -> dict[str, float]:
        """Colour recognition on a camera picture (vision.py). A picture is used again for
        config.VISION_MAX_AGE_S, so a loop that checks a colour asks the camera at most about
        5 times a second."""
        if self._looked is not None \
                and time.monotonic() - self._looked_at < config.VISION_MAX_AGE_S:
            return self._looked
        data, _ = await self.photo()
        try:
            shares = await asyncio.to_thread(vision.analyze, data)
        except Exception as e:
            log.exception("The camera picture could not be read")
            raise ActionRefused("GetImageSample", -1) from e
        self._looked, self._looked_at = shares, time.monotonic()
        return shares

    async def _sample_motion(self, samples: list) -> None:
        """How fast the body turns, 50 times a second, while one of the robot's own dances runs:
        its beat, for the music (research.md R19)."""
        while True:
            gyro = getattr(getattr(self._sport, "imu_state", None), "gyroscope", None)
            if gyro is not None:
                samples.append((time.monotonic(),
                                math.sqrt(sum(float(g) ** 2 for g in list(gyro)[:3]))))
            await asyncio.sleep(0.02)

    def _log_tempo(self, name: str, samples: list, started: float) -> None:
        found = motion_tempo(samples)
        if found is None:
            log.info("%s motion: too little data to find its beat", name)
            return
        bpm, strength, moving = found
        log.info("%s motion: about %.0f beats a minute (strength %.2f), moving %.1f s after "
                 "the command", name, bpm, strength, moving - started)

    async def _dance(self, action: Action, on_start: OnStart | None = None) -> None:
        """One of our dances (actions.py, research.md R18): body poses streamed like the
        animations, small steps streamed like walking, the head lights, a built-in trick. The
        robot stands still in balance before a pose that follows steps. It ends level, with the
        lights as they were; after STOP no Move is sent (StopMove has stopped it).

        Each step ends at its place on the beat, counted from the first beat, so small delays
        do not add up and the dance stays with its music (R19). The lights change in the
        background: a slow answer (SetBrightness once took over 3 s, 2026-11-05) must not hold
        the dance up, and after one that fails they are left alone for the rest of the dance."""
        lights_before = self._lights
        wanted: list[int] = []
        lights_task: asyncio.Task | None = None
        lights_off = False                      # a lights call failed: stop trying

        async def lights_worker() -> None:
            nonlocal lights_off
            while wanted and not lights_off:
                level = wanted.pop()
                wanted.clear()                  # only the latest level matters
                lights_off = not await self._dance_lights(level)

        def lights(level: int) -> None:
            nonlocal lights_task
            if lights_off:
                return
            wanted.append(level)
            if lights_task is None or lights_task.done():
                lights_task = asyncio.create_task(lights_worker())

        walking = finished = False
        asked = time.monotonic()
        await self._balance()
        balanced = time.monotonic() - asked
        if on_start is not None:
            await on_start()                    # the first beat: the music starts (R19)
        log.info("%s: first beat %.2f s after the start (balance stand %.2f s, music %.2f s)",
                 action.sdk, time.monotonic() - asked, balanced,
                 time.monotonic() - asked - balanced)
        beat = time.monotonic()                 # where the current step must end
        try:
            for kind, value, seconds in action.dance:
                if kind == "lights":
                    lights(value)
                    continue
                if kind != "step" and walking:
                    await self.halt()
                    await self._balance()               # HW-CHECK: back in balance for a pose
                    walking = False
                if kind == "trick":
                    await self._do(TRICKS[value])
                    beat = time.monotonic()
                    continue
                beat += seconds
                while (left := beat - time.monotonic()) > 0.02:
                    if kind == "step":
                        await self._sport_move(*value)
                        walking = True
                        await asyncio.sleep(min(1.0 / config.CONTROL_HZ, left))
                    else:
                        await self._call("Euler", *value)
                        await asyncio.sleep(min(STREAM_RESEND_S, left))
            finished = True
        finally:
            try:
                await self._call("Euler", 0.0, 0.0, 0.0)        # level again
                if finished and walking:
                    await self.halt()
                if lights_task is not None:
                    lights_task.cancel()
                if wanted or lights_task is not None:
                    # The lights as they were, waiting at most a moment for the answer.
                    await asyncio.wait_for(self._dance_lights(lights_before or 0), 1.0)
            except (Exception, asyncio.TimeoutError):
                log.info("Ending the dance: the lights did not answer in time")

    async def _dance_lights(self, level: int) -> bool:
        """Lights in a dance are a bonus: a robot without them still dances. True if they
        changed."""
        try:
            await self.set_lights(level)
            return True
        except ActionRefused as e:
            log.info("Dance lights unavailable: %s", e)
            return False

    async def _animate(self, action: Action) -> None:
        """Stream each keyframe pose for its time, like Move, then level again (R14)."""
        await self._balance()                   # HW-CHECK: tilting needs the balance stand
        try:
            for pose, seconds in action.keyframes:
                end = time.monotonic() + seconds
                await self._act(action.sdk, *pose)
                while (left := end - time.monotonic()) > 0:
                    await asyncio.sleep(min(STREAM_RESEND_S, left))
                    if action.stream and end - time.monotonic() > 0.02:
                        await self._call(action.sdk, *pose)     # Euler is sent like Move
        finally:
            try:
                await self._call(action.sdk, *action.off)
            except Exception:
                log.exception("%s%s failed", action.sdk, action.off)

    async def set_style(self, style: str) -> bool:
        wanted = STYLES[style]
        self._caps = wanted.max_speeds
        switched = False
        if self.firmware_mode == "older":
            # Older firmware walks the AI way only in its AI mode, and the other gaits only in
            # the normal mode (R15).
            switched = await self._use_mode("ai" if style == "ai" else "normal")
            if style == "ai":
                self._style = style
                return switched
        walking_gait = wanted.gait == STYLES[DEFAULT_STYLE].gait    # walk and slow
        if self._gait == wanted.gait or (walking_gait and self._no_gaits):
            self._style = style
            return switched
        older = self.firmware_mode == "older"
        code = API_NOT_IMPLEMENTED if older else await self._call(wanted.gait)
        if code == API_NOT_IMPLEMENTED and wanted.older_gait is not None:
            # Older firmware: the same gait through SwitchGait (1 walk, 2 run), R14.
            code = await self._call("SwitchGait", wanted.older_gait)
        if code == API_NOT_IMPLEMENTED and walking_gait:
            # No gait calls at all. Walk in the gait the robot is in.
            log.warning("No gait call for %s on this firmware: walking in the robot's own gait",
                        style)
            self._no_gaits = True
            self._style = style
            return switched
        if code:
            raise ActionRefused(wanted.gait, code)
        self._gait, self._style = wanted.gait, style
        return True

    async def move_velocity(self, vx: float, vy: float, vyaw: float) -> None:
        max_vx, max_vy, max_vyaw = self._caps
        vx = max(-max_vx, min(max_vx, vx))
        vy = max(-max_vy, min(max_vy, vy))
        vyaw = max(-max_vyaw, min(max_vyaw, vyaw))
        if await self._avoid_move(vx, vy, vyaw):
            return
        await self._sport_move(vx, vy, vyaw)

    async def _sport_move(self, vx: float, vy: float, vyaw: float) -> None:
        """A plain sport Move (the dances' steps and the march use it: they are not steered)."""
        if self._avoid_on:
            await self._release_avoidance()
        max_vx, max_vy, max_vyaw = self._caps
        await self._call("Move", max(-max_vx, min(max_vx, vx)), max(-max_vy, min(max_vy, vy)),
                         max(-max_vyaw, min(max_vyaw, vyaw)), motion=True)

    # The robot's own obstacle avoidance (obstacles_avoid, from its lidar): walking through it
    # makes the robot stop or go around a wall or a person, where a plain sport Move walks into
    # them. The service takes velocity commands in place of the sport service while "remote
    # commands from the API" are on; they are switched off before a pose, a trick or a stop.
    async def set_avoidance(self, on: bool) -> None:
        self._avoid_wanted = on
        if not on:
            await self._release_avoidance()

    async def _avoid_move(self, vx: float, vy: float, vyaw: float) -> bool:
        if not self._avoid_wanted or self._avoid_broken or self._avoid is None:
            return False
        run = asyncio.get_running_loop().run_in_executor
        if not self._avoid_on:
            if vx == 0.0 and vy == 0.0 and vyaw == 0.0:
                return False                        # nothing to steer
            code = await asyncio.to_thread(self._avoid.SwitchSet, True)
            if not code:
                code = await asyncio.to_thread(self._avoid.UseRemoteCommandFromApi, True)
            if code:
                self._avoid_broken = True
                log.warning("Obstacle avoidance refused (%s): walking without it", code)
                return False
            self._avoid_on = True
        await run(self._motion, self._avoid.Move, vx, vy, vyaw)
        return True

    async def _release_avoidance(self) -> None:
        if not self._avoid_on or self._avoid is None:
            return
        self._avoid_on = False
        try:
            await asyncio.get_running_loop().run_in_executor(self._motion, self._avoid.Move,
                                                             0.0, 0.0, 0.0)
            await asyncio.to_thread(self._avoid.UseRemoteCommandFromApi, False)
        except Exception:
            log.exception("Obstacle avoidance could not be released")

    async def stop(self) -> None:
        # StopMove also ends a trick halfway and puts the robot back in its default gait
        # (research.md R13). It waits for the robot's reply (up to 5 s); the request itself
        # goes out at once. main.py cancels the run before calling this, so no Move can follow.
        if self._client is None:
            return
        self._gait = self._style = None
        if self._avoid_on and self._avoid is not None:
            await asyncio.get_running_loop().run_in_executor(self._motion, self._avoid.Move,
                                                             0.0, 0.0, 0.0)
        try:
            await self._call("StopMove", motion=True)
        except Exception:
            log.exception("StopMove failed")
        await self._release_avoidance()
        await self.stop_music()                 # a dance's music ends with it
