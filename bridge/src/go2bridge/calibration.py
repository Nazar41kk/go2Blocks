"""Per-robot movement calibration, written by scripts/calibrate.sh (research.md R7).

Each kind of move gets two corrections:

- ``scale``: real distance / distance the robot's odometry reports. It is measured with a
  tape measure, because leg odometry over- or under-counts depending on the floor.
- ``stop_lag``: how many seconds the robot keeps going after it is told to stop. The executor stops
  this much early, so the robot coasts onto the target instead of past it.

The file is per robot and per floor: re-run the calibration after changing either.
"""

from __future__ import annotations

import json
import logging
import math
import os
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

from . import config

log = logging.getLogger(__name__)

MOVE_KINDS = ("forward", "backward", "left", "right", "turn_left", "turn_right")
FILE_FORMAT = "go2-blocks-calibration"
FILE_VERSION = 1


def default_path() -> Path:
    """~/.go2blocks/calibration.json, or $GO2_CALIBRATION."""
    env = os.environ.get("GO2_CALIBRATION")
    return Path(env).expanduser() if env else Path.home() / ".go2blocks" / "calibration.json"


def scale_ok(value: object) -> bool:
    return _in_range(value, *config.CAL_SCALE_RANGE)


def stop_lag_ok(value: object) -> bool:
    return _in_range(value, *config.CAL_STOP_LAG_RANGE)


def _in_range(value: object, lo: float, hi: float) -> bool:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        value = float(value)            # a huge int raises OverflowError here
    except OverflowError:
        return False
    return math.isfinite(value) and lo <= value <= hi


@dataclass(frozen=True)
class MoveCal:
    scale: float = 1.0
    stop_lag: float = config.DEFAULT_STOP_LAG_S
    measured: bool = False      # True once scripts/calibrate.sh measured this move on the robot


def _default_moves() -> dict[str, MoveCal]:
    return {k: MoveCal() for k in MOVE_KINDS}


@dataclass(frozen=True)
class Calibration:
    moves: dict[str, MoveCal] = field(default_factory=_default_moves)
    source: str = "default"          # default | file | mock | neutral
    created: str | None = None       # ISO timestamp of the calibration run
    path: str | None = None

    @property
    def calibrated(self) -> bool:
        """True when every move was measured (file) or the values are exact (simulator)."""
        if self.source == "mock":
            return True
        return self.source == "file" and all(self.get(k).measured for k in MOVE_KINDS)

    @property
    def missing(self) -> list[str]:
        """Moves that still use the defaults."""
        return [k for k in MOVE_KINDS if not self.get(k).measured]

    def get(self, kind: str) -> MoveCal:
        return self.moves.get(kind) or MoveCal()

    @classmethod
    def uniform(cls, *, stop_lag: float, scale: float = 1.0, source: str) -> Calibration:
        exact = source == "mock"
        return cls({k: MoveCal(scale, stop_lag, exact) for k in MOVE_KINDS}, source=source)

    def to_json(self) -> dict:
        return {
            "format": FILE_FORMAT,
            "formatVersion": FILE_VERSION,
            "created": self.created or datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "moves": {k: {"scale": round(m.scale, 4), "stopLag": round(m.stop_lag, 3),
                          "measured": m.measured}
                      for k, m in self.moves.items()},
        }


def from_json(data: object, path: str | None = None) -> Calibration:
    """Parse a calibration file. Values outside the sanity limits fall back to defaults."""
    if not isinstance(data, dict) or data.get("format") != FILE_FORMAT:
        raise ValueError("not a Go2 Blocks calibration file")
    if data.get("formatVersion") != FILE_VERSION:
        raise ValueError(f"unsupported calibration version {data.get('formatVersion')!r}")
    raw = data.get("moves")
    if not isinstance(raw, dict):
        raise ValueError("calibration file has no moves")
    moves: dict[str, MoveCal] = {}
    for kind in MOVE_KINDS:
        entry = raw.get(kind)
        entry = entry if isinstance(entry, dict) else {}
        scale = entry.get("scale", 1.0)
        lag = entry.get("stopLag", config.DEFAULT_STOP_LAG_S)
        measured = entry.get("measured") is True
        if not scale_ok(scale):
            log.warning("calibration %s: scale %r is outside %s, using 1.0", kind, scale,
                        config.CAL_SCALE_RANGE)
            scale, measured = 1.0, False
        if not stop_lag_ok(lag):
            log.warning("calibration %s: stopLag %r is outside %s, using %.2f", kind, lag,
                        config.CAL_STOP_LAG_RANGE, config.DEFAULT_STOP_LAG_S)
            lag, measured = config.DEFAULT_STOP_LAG_S, False
        moves[kind] = MoveCal(float(scale), float(lag), measured)
    created = data.get("created")
    return Calibration(moves, source="file", created=created if isinstance(created, str) else None,
                       path=path)


def load(path: Path | None = None) -> Calibration:
    """Load the calibration file. A missing or broken file gives the (uncalibrated) defaults."""
    path = path or default_path()
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        cal = from_json(data, str(path))
    except FileNotFoundError:
        log.info("No movement calibration at %s, using defaults (run scripts/calibrate.sh)", path)
        return Calibration()
    except Exception as e:      # any broken file (bad JSON, too deeply nested, ...) => defaults
        log.warning("Ignoring movement calibration %s (%s: %s), using defaults", path,
                    type(e).__name__, e)
        return Calibration()
    log.info("Movement calibration loaded from %s (created %s)", path, cal.created)
    return cal


def save(cal: Calibration, path: Path | None = None) -> Path:
    """Write the file atomically, so a crash never leaves half a calibration behind."""
    path = path or default_path()
    for kind, m in cal.moves.items():
        if not (scale_ok(m.scale) and stop_lag_ok(m.stop_lag)):
            raise ValueError(f"calibration for {kind} is outside the sanity limits: {m}")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(cal.to_json(), indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return path
