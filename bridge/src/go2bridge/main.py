"""Bridge app: HTTP API, WebSocket hub, run manager and safety watchdog (contracts/bridge-api.md)."""

from __future__ import annotations

import asyncio
import logging
import re
import time
import uuid
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from . import __version__, config, vision
from .actions import TRICKS
from .diagnostics import run_diagnostics
from .drivers.base import RobotDriver
from .executor import Executor, RunEnded, SoundPort
from .program import ProgramError, prepare
from .projects import ProjectStore
from .safety import can_run, status_payload

log = logging.getLogger(__name__)


class HubSounds(SoundPort):
    """The sound blocks over the WebSocket: the editor plays, and says when a sound is done."""

    def __init__(self, hub: "Hub") -> None:
        self.hub = hub
        self.pending: dict[str, asyncio.Future] = {}

    async def play(self, sound: str, until_done: bool) -> None:
        token = uuid.uuid4().hex
        future = asyncio.get_running_loop().create_future()
        if until_done:
            self.pending[token] = future
        await self.hub.broadcast({"type": "sound", "action": "play", "sound": sound,
                                  "token": token, "untilDone": until_done})
        if not until_done:
            return
        try:
            await asyncio.wait_for(future, config.SOUND_WAIT_CAP_S)
        except asyncio.TimeoutError:
            pass                # nobody answered (the screen is gone): go on
        finally:
            self.pending.pop(token, None)

    def done(self, token: object) -> None:
        future = self.pending.get(token) if isinstance(token, str) else None
        if future is not None and not future.done():
            future.set_result(None)

    async def stop(self) -> None:
        for future in list(self.pending.values()):
            if not future.done():
                future.set_result(None)
        await self.hub.broadcast({"type": "sound", "action": "stop"})

    async def set_volume(self, percent: float) -> None:
        await self.hub.broadcast({"type": "sound", "action": "volume", "value": percent})

    async def set_effect(self, effect: str, value: float) -> None:
        await self.hub.broadcast({"type": "sound", "action": "effect", "effect": effect, "value": value})

    async def clear_effects(self) -> None:
        await self.hub.broadcast({"type": "sound", "action": "clear_effects"})


class Hub:
    """Connected clients, the active run, and the safety loops."""

    def __init__(self, robot: RobotDriver, practice: RobotDriver, *,
                 heartbeat_timeout: float, status_interval: float, time_cap: float,
                 photos_dir: Path | None = None,
                 hidden_heartbeat_timeout: float = config.HEARTBEAT_HIDDEN_TIMEOUT_S,
                 music: dict | None = None) -> None:
        self.drivers = {"robot": robot, "practice": practice}
        self.music = music or {}        # track -> the file the robot plays (music_sources)
        self.music_on = True            # the editor's 🔊 button (message "music_setting")
        self.sounds = HubSounds(self)   # the sound blocks
        self.mode = "robot"
        self.clients: list[WebSocket] = []
        self.heartbeat_timeout = heartbeat_timeout
        # While the controlling screen says its window is hidden, its timers are slowed down
        # (about one ping a second), so the watchdog allows longer (config, R8).
        self.hidden_heartbeat_timeout = max(heartbeat_timeout, hidden_heartbeat_timeout)
        self.hidden = False
        self.photos_dir = photos_dir
        self.status_interval = status_interval
        self.time_cap = time_cap
        self.run_task: asyncio.Task | None = None
        self.run_id: str | None = None
        self._stop_reason: str | None = None
        self._last_ping = 0.0
        self._loop_task: asyncio.Task | None = None
        self._extra: list = []          # background jobs started with the hub (add_task)
        self._extra_tasks: list[asyncio.Task] = []

    def add_task(self, job) -> None:
        """Run `job()` (a coroutine function) in the background from start() to shutdown()."""
        self._extra.append(job)

    @property
    def driver(self) -> RobotDriver:
        return self.drivers[self.mode]

    @property
    def running(self) -> bool:
        return self.run_task is not None and not self.run_task.done()

    def _now(self) -> float:
        return asyncio.get_running_loop().time()

    # --- lifecycle --------------------------------------------------------------
    async def start(self) -> None:
        self.drivers["robot"].prepare_music(self.music)     # onto the robot's speaker (R19)
        for d in self.drivers.values():
            await d.start()
        self._loop_task = asyncio.create_task(self._status_loop())
        self._extra_tasks = [asyncio.create_task(job()) for job in self._extra]

    async def shutdown(self) -> None:
        log.info("Shutting down: stopping the robot")
        await self.stop("shutdown")
        if self._loop_task:
            self._loop_task.cancel()
        for task in self._extra_tasks:
            task.cancel()
        for d in self.drivers.values():
            await d.close()

    # --- messaging ----------------------------------------------------------
    async def _send(self, ws: WebSocket, msg: dict) -> None:
        try:
            await ws.send_json(msg)
        except Exception:
            pass

    async def broadcast(self, msg: dict) -> None:
        for ws in list(self.clients):
            await self._send(ws, msg)

    async def _status_loop(self) -> None:
        while True:
            try:
                limit = self.hidden_heartbeat_timeout if self.hidden else self.heartbeat_timeout
                if self.running and self._now() - self._last_ping > limit:
                    log.warning("Heartbeat lost - stopping robot")
                    await self.stop("heartbeat_lost")
                payload = status_payload(self.driver.status())
                for i, ws in enumerate(list(self.clients)):
                    await self._send(ws, {"type": "status", **payload, "mode": self.mode,
                                          "running": self.running, "inControl": i == 0})
            except Exception:
                log.exception("status loop error")
            await asyncio.sleep(self.status_interval)

    # --- clients ------------------------------------------------------------
    async def connect(self, ws: WebSocket) -> None:
        # A tablet that was locked or put in the bag leaves a socket behind that the server only
        # notices much later, and that stale screen would stay in control while the tablet came
        # back as a second screen. The controller pings every 0.25 s, so one that has been silent
        # longer than the hidden limit is gone: let the newcomer take over (never mid-run).
        if (self.clients and not self.running
                and self._now() - self._last_ping > self.hidden_heartbeat_timeout):
            for old in list(self.clients):
                self.clients.remove(old)
                try:
                    await old.close()
                except Exception:
                    pass
        self.clients.append(ws)
        if len(self.clients) == 1:
            self._last_ping = self._now()
            self.hidden = False

    async def disconnect(self, ws: WebSocket) -> None:
        was_controller = bool(self.clients) and self.clients[0] is ws
        if ws in self.clients:
            self.clients.remove(ws)
        if was_controller:
            if self.running:
                await self.stop("disconnected")
            self._last_ping = self._now()
            self.hidden = False

    async def handle(self, ws: WebSocket, msg: dict) -> None:
        kind = msg.get("type") if isinstance(msg, dict) else None
        in_control = bool(self.clients) and self.clients[0] is ws

        if kind == "ping":
            if in_control:
                self._last_ping = self._now()
            await self._send(ws, {"type": "pong"})
        elif kind == "visibility":
            if in_control:
                self.hidden = msg.get("hidden") is True
                self._last_ping = self._now()
        elif kind == "sound_done":      # the editor finished a "play sound until done"
            if in_control:
                self.sounds.done(msg.get("token"))
        elif kind == "stop":            # anyone may stop the robot
            await self.stop("user")
        elif kind == "run":
            if not in_control:
                return await self._send(ws, {"type": "error", "key": "not_in_control"})
            await self.start_run(ws, msg.get("program"))
        elif kind == "music_setting":   # the editor's 🔊 button: the robot's speaker too (R19)
            if in_control:              # a second screen sends it on connect too: no error
                self.music_on = msg.get("on") is not False
                if not self.music_on:
                    await self.driver.stop_music()
        elif kind == "show_color":      # practice: the colour card a kid holds up (research R16)
            color = msg.get("color")
            if not in_control:
                return await self._send(ws, {"type": "error", "key": "not_in_control"})
            if color is not None and color not in vision.COLORS:
                return await self._send(ws, {"type": "error", "key": "bad_color"})
            self.drivers["practice"].show_color(color)
        elif kind == "set_mode":
            mode = msg.get("mode")
            if not in_control:
                return await self._send(ws, {"type": "error", "key": "not_in_control"})
            if self.running:
                return await self._send(ws, {"type": "error", "key": "run_in_progress"})
            if mode not in self.drivers:
                return await self._send(ws, {"type": "error", "key": "bad_mode"})
            self.mode = mode
        else:
            await self._send(ws, {"type": "error", "key": "unknown_message"})

    # --- runs ---------------------------------------------------------------
    async def start_run(self, ws: WebSocket, program: object) -> None:
        if self.running:
            return await self._send(ws, {"type": "error", "key": "run_in_progress"})
        ok, reason = can_run(self.driver.status())
        if not ok:
            return await self._send(ws, {"type": "error", "key": "cannot_run",
                                         "detail": {"reason": reason}})
        try:
            safe, warnings = prepare(program)
        except ProgramError as e:
            return await self._send(ws, {"type": "error", "key": e.key, "detail": e.detail})

        self.run_id = run_id = str(uuid.uuid4())
        self._stop_reason = None
        self._last_ping = self._now()
        await self.broadcast({"type": "run_started", "runId": run_id})
        for w in warnings:
            await self.broadcast({"type": "warning", "runId": run_id, **w})
        self.run_task = asyncio.create_task(self._run(run_id, safe, self.driver))

    async def save_photo(self, data: bytes, media_type: str) -> str:
        """Keep a photo from the "take a photo" block; returns the URL the editor shows."""
        if self.photos_dir is None:
            return ""
        ext = {"image/jpeg": ".jpg", "image/svg+xml": ".svg", "image/png": ".png"}.get(
            media_type, ".jpg")
        name = time.strftime("Go2 photo %Y-%m-%d %H-%M-%S") + f" {uuid.uuid4().hex[:4]}{ext}"
        self.photos_dir.mkdir(parents=True, exist_ok=True)
        await asyncio.to_thread((self.photos_dir / name).write_bytes, data)
        log.info("Photo saved: %s", self.photos_dir / name)
        return f"/api/photos/{name}"

    async def _run(self, run_id: str, program: dict, driver: RobotDriver) -> None:
        status, reason = "finished", None
        try:
            await Executor(driver, self.broadcast, run_id, self.time_cap,
                           on_photo=self.save_photo, music_on=self.music_on,
                           sounds=self.sounds).run(program)
        except asyncio.CancelledError:
            status, reason = "stopped", self._stop_reason or "user"
        except RunEnded as e:
            status, reason = e.status, e.reason
        except Exception:
            log.exception("run failed")
            status, reason = "failed", "internal_error"
        finally:
            await driver.stop()
            if status != "finished":           # like Scratch: a sound plays out when the program
                await self.sounds.stop()        # finishes; the stop sign (or a failed run) cuts it
            await self.broadcast({"type": "run_ended", "runId": run_id,
                                  "status": status, "reason": reason})

    async def stop(self, reason: str) -> None:
        task = self.run_task
        if task is not None and not task.done():
            self._stop_reason = reason
            # Cancel first: StopMove can take a while to be confirmed (up to the SDK timeout),
            # and a run that kept going meanwhile would send Move() again after StopMove.
            task.cancel()
            await self.driver.stop()          # then stop motion at once
            try:
                await task
            except asyncio.CancelledError:
                pass
        else:
            for d in self.drivers.values():
                await d.stop()


_PHOTO_NAME = re.compile(r"^Go2 photo [0-9 -]+ [0-9a-f]{4}\.(jpg|svg|png)$")
_MUSIC_NAME = re.compile(r"^[a-z0-9_]{1,32}$")
# The dances' music (research.md R19): your own file of that name wins over ours.
_MUSIC_TYPES = {".mp3": "audio/mpeg", ".m4a": "audio/mp4", ".wav": "audio/wav",
                ".ogg": "audio/ogg"}


def music_sources(music_dir: Path | None, user_music_dir: Path | None) -> dict:
    """The file each dance's music comes from, for the robot's speaker: the user's own song if
    there is one, else ours made for the robot (music/robot/*.wav), else the computer's one."""
    sources = {}
    for track in [a.music for a in TRICKS.values() if a.music]:
        candidates = ([user_music_dir / f"{track}{ext}" for ext in _MUSIC_TYPES]
                      if user_music_dir else [])
        if music_dir is not None:
            candidates += [music_dir / "robot" / f"{track}.wav", music_dir / f"{track}.mp3"]
        found = next((c for c in candidates if c.is_file()), None)
        if found is not None:
            sources[track] = found
    return sources


def create_app(robot: RobotDriver, practice: RobotDriver, *,
               projects_dir: Path, examples_dir: Path, ui_dir: Path | None = None,
               photos_dir: Path | None = None,
               music_dir: Path | None = None, user_music_dir: Path | None = None,
               heartbeat_timeout: float = config.HEARTBEAT_TIMEOUT_S,
               hidden_heartbeat_timeout: float = config.HEARTBEAT_HIDDEN_TIMEOUT_S,
               status_interval: float = config.STATUS_INTERVAL_S,
               time_cap: float = config.RUN_TIME_CAP_S,
               request_location=None) -> FastAPI:
    photos_dir = photos_dir or projects_dir / "photos"
    hub = Hub(robot, practice, heartbeat_timeout=heartbeat_timeout,
              hidden_heartbeat_timeout=hidden_heartbeat_timeout,
              status_interval=status_interval, time_cap=time_cap, photos_dir=photos_dir,
              music=music_sources(music_dir, user_music_dir))
    projects = ProjectStore(projects_dir)
    examples = ProjectStore(examples_dir, read_only=True)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        await hub.start()
        try:
            yield
        finally:
            await hub.shutdown()

    app = FastAPI(title="Go2 Blocks bridge", version=__version__, lifespan=lifespan)
    app.state.hub = hub

    @app.get("/api/health")
    async def health():
        return {"ok": True, "version": __version__,
                "driver": "mock" if robot.transport == "mock" else "go2_sdk"}

    @app.get("/api/diagnostics")
    async def diagnostics():
        return {"checks": await run_diagnostics(hub.driver)}

    def _store_routes(prefix: str, store: ProjectStore) -> None:
        @app.get(f"/api/{prefix}")
        async def list_items():
            return store.list()

        @app.get(f"/api/{prefix}/{{file}}")
        async def get_item(file: str):
            try:
                return store.load(file)
            except (ValueError, FileNotFoundError):
                raise HTTPException(404, "not_found")

        if not store.read_only:
            @app.put(f"/api/{prefix}/{{file}}")
            async def put_item(file: str, project: dict):
                try:
                    store.save(file, project)
                except ValueError as e:
                    raise HTTPException(400, str(e))
                return {"ok": True}

    _store_routes("projects", projects)
    _store_routes("examples", examples)
    from .robot_picker import add_robot_routes
    add_robot_routes(app, hub, request_location)

    @app.get("/api/photos/{file}")
    async def get_photo(file: str):
        if not _PHOTO_NAME.match(file) or not (photos_dir / file).is_file():
            raise HTTPException(404, "not_found")
        return FileResponse(photos_dir / file)

    @app.get("/api/music/{track}")
    async def get_music(track: str):
        """A dance's music: music/<track>.mp3 in the user's folder if there is one, else ours."""
        if _MUSIC_NAME.match(track):
            for folder in (user_music_dir, music_dir):
                for ext, media_type in _MUSIC_TYPES.items():
                    if folder is not None and (folder / f"{track}{ext}").is_file():
                        return FileResponse(folder / f"{track}{ext}", media_type=media_type)
        raise HTTPException(404, "not_found")

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        await hub.connect(ws)
        try:
            while True:
                try:
                    msg = await ws.receive_json()
                except (ValueError, KeyError):
                    await hub._send(ws, {"type": "error", "key": "bad_json"})
                    continue
                await hub.handle(ws, msg)
        except WebSocketDisconnect:
            pass
        finally:
            await hub.disconnect(ws)

    if ui_dir and (ui_dir / "index.html").is_file():
        app.mount("/assets", StaticFiles(directory=ui_dir / "assets"), name="assets")

        @app.get("/")
        async def index():
            return FileResponse(ui_dir / "index.html")

    return app
