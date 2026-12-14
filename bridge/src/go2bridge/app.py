"""Go2 Blocks desktop app: a native window around the editor, with the robot bridge inside.

The bridge runs on a private 127.0.0.1 port in a background thread. Closing the window
shuts the bridge down, which stops the robot.
"""

from __future__ import annotations

import argparse
import logging
import os
import signal
import socket
import sys
import threading
import time
from pathlib import Path

import uvicorn
import webview

from .drivers.mock import MockDriver
from .main import create_app

log = logging.getLogger("go2blocks")
APP_NAME = "Go2 Blocks"


def resource_root() -> Path:
    """Folder holding ui/dist and examples: the PyInstaller bundle, or the repo in development."""
    if getattr(sys, "frozen", False):
        return Path(getattr(sys, "_MEIPASS"))
    return Path(__file__).resolve().parents[3]


def user_data_dir() -> Path:
    """Where kids' projects are saved: ~/Documents/Go2 Blocks."""
    d = Path.home() / "Documents" / APP_NAME
    d.mkdir(parents=True, exist_ok=True)
    return d


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class NativeApi:
    """Exposed to the editor as window.pywebview.api: native file dialogs."""

    def __init__(self) -> None:
        # Private (underscore): pywebview walks every public attribute of the JS API object to
        # find functions, and it walked into the whole window and the Cocoa objects behind it
        # on every page load. Its properties wait for the window and call into Cocoa.
        self._window: webview.Window | None = None

    def save_file(self, suggested_name: str, content: str) -> str | None:
        result = self._window.create_file_dialog(
            webview.FileDialog.SAVE, directory=str(user_data_dir()), save_filename=suggested_name)
        if not result:
            return None
        path = Path(result if isinstance(result, str) else result[0])
        path.write_text(content, encoding="utf-8")
        return path.name

    def open_file(self) -> str | None:
        result = self._window.create_file_dialog(
            webview.FileDialog.OPEN, directory=str(user_data_dir()),
            file_types=("Go2 Blocks projects (*.json)",))
        if not result:
            return None
        return Path(result[0]).read_text(encoding="utf-8")


def on_exit_signal(callback) -> None:
    """Call `callback` on SIGTERM, SIGHUP or SIGINT (logout, `kill`, Ctrl+C in a terminal).

    The bridge runs in a thread, where uvicorn handles no signals, and Python runs signal
    handlers only between bytecodes, which may not happen while the Cocoa event loop owns the
    main thread. The C-level handler still writes to the wakeup fd, so a watcher thread sees
    the signal at once."""
    r, w = os.pipe()
    os.set_blocking(w, False)
    signal.set_wakeup_fd(w)
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, lambda *_: None)

    def watch() -> None:
        os.read(r, 1)
        callback()

    threading.Thread(target=watch, name="exit-signals", daemon=True).start()


def stay_awake() -> object | None:
    """Keep macOS from napping the app while its window is covered: the robot must keep
    getting commands, and the bridge must keep answering. Returns the activity token (keep it)."""
    try:
        from Foundation import NSProcessInfo
        user_initiated, latency_critical = 0x00FFFFFF, 0xFF00000000
        return NSProcessInfo.processInfo().beginActivityWithOptions_reason_(
            user_initiated | latency_critical, "Go2 Blocks is controlling a robot")
    except Exception:
        log.exception("could not keep the app awake")
        return None


def keep_editor_timers_running() -> None:
    """WebKit slows a covered or minimised window's timers to about once a second, and the
    editor's heartbeat runs on them (it stopped runs, 2026-11-04). Turn that off. Best effort:
    the bridge also allows longer while the editor says it is hidden (main.Hub.hidden)."""
    try:
        from PyObjCTools import AppHelper
        from webview.platforms.cocoa import BrowserView
    except Exception:
        log.exception("WebKit settings unavailable")
        return

    def apply() -> None:
        for view in list(BrowserView.instances.values()):
            prefs = view.webview.configuration().preferences()
            if prefs.respondsToSelector_(b"setInactiveSchedulingPolicy:"):
                prefs.setInactiveSchedulingPolicy_(2)       # WKInactiveSchedulingPolicyNone
            for key in ("hiddenPageDOMTimerThrottlingEnabled",
                        "pageVisibilityBasedProcessSuppressionEnabled"):
                try:
                    prefs.setValue_forKey_(False, key)
                except Exception:
                    log.info("WebKit has no setting %s", key)
        log.info("Editor timers keep running when the window is hidden")

    AppHelper.callAfter(apply)


def make_robot_driver(mock: bool, interface: str | None):
    if mock:
        return MockDriver(battery=85.0)
    try:
        from .drivers.go2_sdk import Go2SdkDriver
        return Go2SdkDriver(interface=interface)
    except Exception:
        log.exception("Robot driver unavailable; practice mode still works")
        return MockDriver(battery=0.0, transport="ethernet")


def ask_location() -> None:
    """macOS's Location question, on the main thread: Wi-Fi network names are hidden from the
    app without it (wifi.py, research.md R21)."""
    try:
        from PyObjCTools import AppHelper

        from . import wifi
        AppHelper.callAfter(wifi.request_permission)
    except Exception:
        log.exception("Could not ask for Location permission")


def _test_picture() -> bytes:
    """A small JPEG for the self-test."""
    import io

    from PIL import Image
    out = io.BytesIO()
    Image.new("RGB", (64, 48), (200, 30, 30)).save(out, "JPEG")
    return out.getvalue()

def main() -> None:
    parser = argparse.ArgumentParser(prog="go2blocks")
    parser.add_argument("--mock", action="store_true", default=os.environ.get("GO2_MOCK") == "1",
                        help="simulated robot instead of the real Go2")
    parser.add_argument("--interface", help="network interface to the robot, e.g. en7")
    parser.add_argument("--debug", action="store_true", help="enable the web inspector")
    parser.add_argument("--selftest", action="store_true", help="check the bundled robot SDK loads, then exit")
    args = parser.parse_args()

    if args.selftest:
        from unitree_sdk2py.go2.sport.sport_client import SportClient  # noqa: F401
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_  # noqa: F401

        from . import vision
        vision.analyze(_test_picture())         # colour recognition: Pillow and its JPEG decoder
        import aiortc  # noqa: F401 - the robot's Wi-Fi connection (webrtc_link.py)

        from . import wifi
        from .drivers import webrtc_link
        webrtc_link._offer_sha256_only()
        print(f"Location permission: {wifi.permission()}, Wi-Fi device: {wifi.device()}")
        print("selftest ok: Go2 SDK, CycloneDDS, colour recognition, Wi-Fi link and Wi-Fi "
              "picker load")
        return

    log_file = user_data_dir() / "go2blocks.log"
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s",
                        handlers=[logging.StreamHandler(), logging.FileHandler(log_file)])
    awake = stay_awake()        # noqa: F841 - the token must live as long as the app

    # Installed before anything starts, so a signal at any moment shuts down cleanly. (The
    # first launch of a new build can take several seconds before the window appears.)
    parts: dict = {"server": None, "thread": None, "window": None}

    def quit_on_signal() -> None:
        log.warning("Exit signal received: stopping the robot and closing")
        server, thread, window = parts["server"], parts["thread"], parts["window"]
        if server is not None:
            server.should_exit = True       # the bridge's shutdown sends StopMove
        if thread is not None:
            thread.join(timeout=8)
        if window is None:                  # nothing on screen yet
            os._exit(0)
        threading.Timer(3.0, os._exit, (0,)).start()   # if the window does not close by itself
        try:
            window.destroy()
        except Exception:
            log.exception("could not close the window")

    on_exit_signal(quit_on_signal)

    root = resource_root()
    app = create_app(make_robot_driver(args.mock, args.interface), MockDriver(battery=100.0),
                     projects_dir=user_data_dir(), examples_dir=root / "examples",
                     ui_dir=root / "ui" / "dist", photos_dir=user_data_dir() / "photos",
                     music_dir=root / "music", user_music_dir=user_data_dir() / "music",
                     request_location=ask_location)
    port = free_port()
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning"))
    thread = threading.Thread(target=server.run, name="bridge", daemon=True)
    parts.update(server=server, thread=thread)
    thread.start()
    while not server.started and thread.is_alive():
        time.sleep(0.05)

    api = NativeApi()
    window = webview.create_window(APP_NAME, f"http://127.0.0.1:{port}/", js_api=api,
                                   width=1400, height=900, min_size=(900, 600))
    api._window = window
    parts["window"] = window

    def stop_robot_before_closing() -> None:
        # Quit (Cmd+Q, the Dock) ends the process from inside Cocoa, so webview.start() never
        # returns and the shutdown below would not run: a dance or a handstand would go on.
        # pywebview runs this first, on the main thread, for Quit and for closing the window.
        log.info("Window closing: stopping the robot")
        server.should_exit = True           # the bridge's shutdown sends StopMove
        thread.join(timeout=8)

    window.events.closing += stop_robot_before_closing
    window.events.shown += keep_editor_timers_running
    webview.start(debug=args.debug)

    # Window closed: stop the robot and shut the bridge down.
    server.should_exit = True
    thread.join(timeout=5)


if __name__ == "__main__":
    main()
