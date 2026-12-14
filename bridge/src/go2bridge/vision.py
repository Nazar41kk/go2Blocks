"""Colour recognition for the "robot sees <colour>" check (research.md R16).

A picture from the robot's front camera (JPEG, 1920x1080) is decoded at 1/8 size, the middle
of the picture is cut out, and each of its pixels is sorted by hue. A colour counts as seen
when enough of the middle is that colour, and strongly so: a coloured card held up in front of
the robot, not a pale wall, skin or a wooden floor. Simple colours only, far apart in hue.

HW-CHECK: the thresholds in config.py (VISION_*), with the robot's camera, the room's light
and the cards the class uses (quickstart.md V34).
"""

from __future__ import annotations

import io
from functools import cache

from . import config

COLORS = ("red", "yellow", "green", "blue")

# Hue ranges in degrees (0-360) for each colour; red wraps around 0. The gaps between them
# (orange, cyan, purple) count as no colour, so a card of an in-between colour is not mistaken
# for its neighbour, and skin tones (orange, about 20-35 degrees) never count.
HUES: dict[str, tuple[tuple[int, int], ...]] = {
    "red": ((345, 360), (0, 12)),
    "yellow": ((42, 70),),
    "green": ((80, 165),),
    "blue": ((190, 255),),
}

SAMPLE = (64, 48)       # the middle of the picture is looked at in this many pixels


@cache
def _hue_table() -> tuple[str | None, ...]:
    """Pillow's hue (0-255 for 0-360 degrees) -> colour name, or None between the colours."""
    table = []
    for h in range(256):
        degrees = h * 360 / 256
        table.append(next((name for name, ranges in HUES.items()
                           if any(lo <= degrees < hi for lo, hi in ranges)), None))
    return tuple(table)


def analyze(picture: bytes) -> dict[str, float]:
    """Share (0-1) of the middle of a camera picture that is each colour, strongly."""
    from PIL import Image

    img = Image.open(io.BytesIO(picture))
    img.draft("RGB", (img.width // 8, img.height // 8))     # JPEG: decode small, much faster
    img = img.convert("RGB")
    w, h = img.size
    share_w, share_h = config.VISION_MIDDLE
    box = (round(w * (1 - share_w) / 2), round(h * (1 - share_h) / 2),
           round(w * (1 + share_w) / 2), round(h * (1 + share_h) / 2))
    hsv = img.crop(box).resize(SAMPLE).convert("HSV").tobytes()
    s_min = round(config.VISION_MIN_SATURATION * 255)
    v_min = round(config.VISION_MIN_BRIGHTNESS * 255)
    table = _hue_table()
    counts = dict.fromkeys(COLORS, 0)
    for i in range(0, len(hsv), 3):
        if hsv[i + 1] >= s_min and hsv[i + 2] >= v_min:
            name = table[hsv[i]]
            if name is not None:
                counts[name] += 1
    pixels = SAMPLE[0] * SAMPLE[1]
    return {name: counts[name] / pixels for name in COLORS}


def seen(shares: dict[str, float]) -> list[str]:
    """The colours that count as seen, in COLORS order."""
    return [name for name in COLORS if shares.get(name, 0.0) >= config.VISION_MIN_SHARE]
