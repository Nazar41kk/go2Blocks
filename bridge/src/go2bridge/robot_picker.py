"""HTTP routes of the "Connect to a robot" screen (research.md R21).

GET  /api/robots             the latest scan: robot networks in range, which have a saved
                             password, the Mac's network, the Location permission, the robot
                             connection. ?watching=1: the screen is open (scan even when a
                             robot is connected over Wi-Fi)

A scanner runs in the background, like Thymio Suite's robot list (research.md R21): every
SCAN_INTERVAL_S while no robot is connected over Wi-Fi, so robots appear and disappear by
themselves. Never during a run, and with a robot connected over Wi-Fi only while the screen is
open: a scan takes the Mac's Wi-Fi off the robot's channel for a moment.
POST /api/robots/connect     {ssid, password?, remember?}: join the robot's Wi-Fi, connect to it
POST /api/robots/disconnect  let go of the Wi-Fi robot (the next group picks again)
POST /api/robots/forget      {ssid}: delete the saved password
POST /api/robots/permission  show macOS's Location question (the packaged app only)
POST /api/robots/settings    open System Settings at Location Services
"""

from __future__ import annotations

import asyncio
import logging
import time
from typing import Callable

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel

from . import wifi
from .diagnostics import find_robot_interface

log = logging.getLogger(__name__)

SCAN_INTERVAL_S = 8.0
WATCH_S = 15.0              # the screen counts as open this long after it last asked


class ConnectRequest(BaseModel):
    ssid: str
    password: str | None = None
    remember: bool = True


class ForgetRequest(BaseModel):
    ssid: str


def add_robot_routes(app: FastAPI, hub, request_location: Callable[[], None] | None) -> None:
    robot = hub.drivers["robot"]
    available = hasattr(robot, "use_wifi")      # the real driver; not --mock
    lock = asyncio.Lock()                       # one join at a time
    seen: dict = {"networks": [], "hidden": 0, "error": None, "at": None, "scanning": False}
    watch = {"until": 0.0}
    wake = asyncio.Event()

    def wifi_robot_connected() -> bool:
        st = robot.status()
        return st.transport == "wifi" and st.connection == "connected"

    def may_scan() -> bool:
        if hub.running or lock.locked():
            return False
        return not wifi_robot_connected() or time.monotonic() < watch["until"]

    async def scanner() -> None:
        while True:
            if may_scan():
                seen["scanning"] = True
                try:
                    networks, hidden = await asyncio.to_thread(wifi.scan)
                    known = await asyncio.to_thread(wifi.known_networks)
                    seen.update(networks=[(n, n.ssid in known) for n in networks],
                                hidden=hidden, error=None, at=time.time())
                except wifi.WifiError as e:
                    seen.update(networks=[], error=e.code, at=time.time())
                except Exception:
                    log.exception("Wi-Fi scan failed")
                finally:
                    seen["scanning"] = False
            try:
                await asyncio.wait_for(wake.wait(), SCAN_INTERVAL_S)
            except asyncio.TimeoutError:
                pass
            wake.clear()

    if available:
        hub.add_task(scanner)

    def connection() -> dict:
        st = robot.status()
        return {"connection": st.connection, "transport": st.transport, "name": st.robot_name,
                "note": st.note}

    @app.get("/api/robots")
    async def robots(watching: bool = False):
        if not available:
            return {"available": False}
        if watching:
            first = time.monotonic() >= watch["until"]
            watch["until"] = time.monotonic() + WATCH_S
            if first:
                wake.set()                      # the screen just opened: look now

        def look() -> dict:
            current = wifi.current_ssid()
            return {"permission": wifi.permission(), "current": current,
                    "cable": find_robot_interface() is not None}
        data = await asyncio.to_thread(look)
        return {"available": True, "canAsk": request_location is not None,
                "running": hub.running, "robot": connection(),
                "scanning": seen["scanning"], "scannedAt": seen["at"],
                "error": seen["error"], "hidden": seen["hidden"],
                "networks": [{"ssid": n.ssid, "bars": n.bars, "known": known,
                              "current": n.ssid == data["current"]}
                             for n, known in seen["networks"]],
                **data}

    @app.post("/api/robots/connect")
    async def connect(req: ConnectRequest):
        if not available:
            raise HTTPException(400, "unavailable")
        if hub.running:
            return {"ok": False, "error": "run_in_progress"}
        ssid = req.ssid.strip()
        if not wifi.is_robot_network(ssid):
            return {"ok": False, "error": "not_robot"}
        if await asyncio.to_thread(find_robot_interface):
            return {"ok": False, "error": "cable_in_use"}
        async with lock:
            typed = req.password
            password = typed or await asyncio.to_thread(wifi.saved_password, ssid)
            if not password:
                return {"ok": False, "error": "password_needed"}
            await robot.drop_wifi()
            already = await asyncio.to_thread(
                lambda: wifi.current_ssid() == ssid and wifi.robot_address() is not None)
            if not already:
                try:
                    await asyncio.to_thread(wifi.join, ssid, password)
                except wifi.WifiError as e:
                    log.warning("Joining %s failed: %s", ssid, e)
                    if e.code == "wrong_password" and not typed:
                        await asyncio.to_thread(wifi.forget_password, ssid)
                    return {"ok": False, "error": e.code, "detail": str(e)}
                except Exception as e:
                    log.exception("Joining %s failed", ssid)
                    return {"ok": False, "error": "join_failed", "detail": str(e)}
            if typed and req.remember:
                await asyncio.to_thread(wifi.save_password, ssid, typed)
                seen["networks"] = [(n, k or n.ssid == ssid) for n, k in seen["networks"]]
            hub.mode = "robot"
            await robot.use_wifi(ssid)
        return {"ok": True, "robot": connection()}

    @app.post("/api/robots/disconnect")
    async def disconnect():
        if not available:
            raise HTTPException(400, "unavailable")
        if hub.running:
            return {"ok": False, "error": "run_in_progress"}
        await robot.drop_wifi()
        return {"ok": True}

    @app.post("/api/robots/forget")
    async def forget(req: ForgetRequest):
        await asyncio.to_thread(wifi.forget_password, req.ssid)
        seen["networks"] = [(n, k and n.ssid != req.ssid) for n, k in seen["networks"]]
        return {"ok": True}

    @app.post("/api/robots/permission")
    async def permission():
        if request_location is None:
            return {"ok": False}
        request_location()
        return {"ok": True}

    @app.post("/api/robots/scan")
    async def scan_now():
        """Look now (after the permission was given): the next GET has the names."""
        wake.set()
        return {"ok": True}

    @app.post("/api/robots/settings")
    async def settings():
        await asyncio.to_thread(wifi.open_permission_settings)
        return {"ok": True}
