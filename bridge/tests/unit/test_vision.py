"""Colour recognition (vision.py, research.md R16) on made-up camera pictures."""

import io
import time

import pytest
from PIL import Image, ImageDraw

from go2bridge import config, vision

GREY = (128, 128, 128)
# Coloured cards as a camera sees them indoors: strong, but not pure.
CARDS = {"red": (205, 35, 40), "yellow": (235, 205, 40), "green": (45, 155, 70),
         "blue": (35, 85, 195)}


def picture(*cards, background=GREY, size=(1920, 1080)) -> bytes:
    """A JPEG like the robot's camera gives (1920x1080): a background and coloured cards, each
    (colour, (left, top, right, bottom)) in shares of the picture."""
    img = Image.new("RGB", size, background)
    draw = ImageDraw.Draw(img)
    w, h = size
    for fill, (left, top, right, bottom) in cards:
        draw.rectangle([left * w, top * h, right * w, bottom * h], fill=fill)
    out = io.BytesIO()
    img.save(out, "JPEG", quality=85)
    return out.getvalue()


HELD_UP = (0.38, 0.25, 0.62, 0.75)      # a card held up about half a metre in front


@pytest.mark.parametrize("name", vision.COLORS)
def test_a_card_held_up_in_the_middle_is_seen(name):
    shares = vision.analyze(picture((CARDS[name], HELD_UP)))
    assert vision.seen(shares) == [name]
    assert shares[name] > 2 * config.VISION_MIN_SHARE


def test_two_cards_are_both_seen():
    shares = vision.analyze(picture((CARDS["red"], (0.25, 0.25, 0.45, 0.75)),
                                    (CARDS["blue"], (0.55, 0.25, 0.75, 0.75))))
    assert vision.seen(shares) == ["red", "blue"]


@pytest.mark.parametrize("background", [
    GREY, (245, 245, 240),              # a white wall
    (230, 200, 200), (205, 225, 205),   # pale pink, pale green: not strong enough
    (224, 172, 105), (190, 140, 110),   # skin
    (150, 111, 51),                     # a wooden floor
    (250, 140, 20),                     # orange: between red and yellow
    (12, 18, 45),                       # dark blue in shadow: too dark to tell
])
def test_walls_skin_wood_and_in_between_colours_are_not_seen(background):
    assert vision.seen(vision.analyze(picture(background=background))) == []


def test_a_card_at_the_edge_of_the_picture_does_not_count():
    """Only the middle counts, where a card held up in front of the robot is."""
    shares = vision.analyze(picture((CARDS["green"], (0.0, 0.0, 0.18, 0.4))))
    assert vision.seen(shares) == []


def test_a_small_patch_does_not_count():
    shares = vision.analyze(picture((CARDS["red"], (0.48, 0.45, 0.52, 0.55))))
    assert 0 < shares["red"] < config.VISION_MIN_SHARE and vision.seen(shares) == []


def test_a_darker_card_still_counts():
    dark_blue = (25, 45, 110)           # a blue card out of the light
    assert vision.seen(vision.analyze(picture((dark_blue, HELD_UP)))) == ["blue"]


def test_analysis_is_quick():
    """The camera is asked up to 5 times a second while a program waits for a colour."""
    data = picture((CARDS["yellow"], HELD_UP))
    vision.analyze(data)
    started = time.perf_counter()
    for _ in range(5):
        vision.analyze(data)
    assert (time.perf_counter() - started) / 5 < 0.1


def test_every_hue_belongs_to_at_most_one_colour():
    table = vision._hue_table()
    assert len(table) == 256 and set(table) == {None, *vision.COLORS}
