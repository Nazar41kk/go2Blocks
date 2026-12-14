import base64
import json
import math
from pathlib import Path

from go2bridge import config, lidar
from go2bridge.lidar import Pose, VoxelMap


def lz4_literals(raw: bytes) -> bytes:
    """An LZ4 block of literals only (valid LZ4)."""
    n = len(raw)
    out = bytearray([min(n, 15) << 4])
    if n >= 15:
        n -= 15
        while n >= 255:
            out.append(255)
            n -= 255
        out.append(n)
    return bytes(out) + raw


def wall_map(wall_x: float) -> VoxelMap:
    """A 40 x 40 x 20 map with a wall at world x = wall_x, y -0.5..0.5, 15..45 cm high."""
    bits = bytearray(40 * 40 * 20 // 8)
    ix = math.floor((wall_x + 1) / 0.05)
    for iy in range(10, 30):
        for iz in range(13, 19):
            index = (iz * 40 + iy) * 40 + ix
            bits[index >> 3] |= 1 << (7 - (index & 7))
    return VoxelMap((-1.0, -1.0, -0.5), 0.05, (40, 40, 20), bytes(bits))


def test_lz4_with_a_repeating_match():
    assert lidar.lz4_block(lz4_literals(bytes([1, 2, 3, 4, 5])), 5) == bytes([1, 2, 3, 4, 5])
    assert lidar.lz4_block(bytes([0x12, 97, 1, 0]), 7) == b"aaaaaaa"


def test_the_nearest_thing_ahead_is_the_walls_distance():
    nose = config.LIDAR_FRONT_OFFSET_M      # the distance is from the robot's nose, not the pose
    assert abs(lidar.distance_ahead(wall_map(0.8), Pose(0, 0, 0.32, 0)) - (0.8 - nose)) < 0.1
    assert lidar.distance_ahead(wall_map(0.8), Pose(0, 0, 0.32, math.pi)) == math.inf
    assert lidar.distance_ahead(wall_map(0.8), Pose(0, 0, 0.32, math.pi / 2)) == math.inf
    assert abs(lidar.distance_ahead(wall_map(0.8), Pose(0.3, 0, 0.32, 0)) - (0.5 - nose)) < 0.1
    assert lidar.distance_ahead(wall_map(0.8), Pose(0, 0.9, 0.32, 0)) == math.inf   # beside it
    assert lidar.distance_ahead(wall_map(0.8), Pose(0, 0.7, 0.32, 0)) == math.inf   # 0.2 m past its end: not in the beam
    assert abs(lidar.distance_ahead(wall_map(0.8), Pose(0, 0.4, 0.32, 0)) - 0.5) < 0.1   # the beam hits its end


def test_the_floor_does_not_count():
    bits = bytearray(40 * 40 * 20 // 8)
    for iy in range(40):
        for ix in range(40):
            for iz in (9, 10):
                index = (iz * 40 + iy) * 40 + ix
                bits[index >> 3] |= 1 << (7 - (index & 7))
    floor = VoxelMap((-1.0, -1.0, -0.5), 0.05, (40, 40, 20), bytes(bits))
    assert lidar.distance_ahead(floor, Pose(0, 0, 0.32, 0)) == math.inf


def test_a_stray_voxel_is_not_an_obstacle_a_few_together_are():
    m = wall_map(0.8)
    bits = bytearray(len(m.bits))

    def set_voxel(ix, iy, iz):
        index = (iz * 40 + iy) * 40 + ix
        bits[index >> 3] |= 1 << (7 - (index & 7))

    set_voxel(30, 20, 15)
    stray = VoxelMap(m.origin, m.resolution, m.width, bytes(bits))
    assert lidar.distance_ahead(stray, Pose(0.01, 0.01, 0.32, 0)) == math.inf
    set_voxel(30, 21, 15)
    set_voxel(30, 19, 16)
    few = VoxelMap(m.origin, m.resolution, m.width, bytes(bits))
    assert abs(lidar.distance_ahead(few, Pose(0.01, 0.01, 0.32, 0)) - (0.49 - config.LIDAR_FRONT_OFFSET_M)) < 0.1


def _frame(name):
    f = json.loads((Path(__file__).parent.parent / "fixtures" / name).read_text())
    v = dict(f["voxel_map"], data=base64.b64decode(f["voxel_map"]["data_b64"]))
    return lidar.distance_ahead(lidar.parse_voxel_map(v), lidar.parse_pose(f["pose"]))


def test_real_frames_a_wall_23_cm_from_the_camera_and_an_earlier_one():
    assert 0.15 < _frame("lidar_wall_23cm.json") < 0.26     # tape measure: 0.23 m; near side
    assert 0.08 < _frame("lidar_wall.json") < 0.22          # the cloud put it 0.16 m from the nose


def test_garbage_is_not_a_map():
    assert lidar.parse_voxel_map({}) is None
    assert lidar.parse_voxel_map({"data": b"\x01\x02", "origin": [0, 0, 0], "width": [1, 1, 1],
                                  "resolution": 0.05, "src_size": 99}) is None
    assert lidar.parse_pose({"pose": {}}) is None
