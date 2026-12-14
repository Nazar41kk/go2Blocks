"""The robot's lidar, as the Wi-Fi link gives it: a 3-D occupancy map around the robot
("rt/utlidar/voxel_map_compressed", about 7 a second) and the robot's pose in the same frame
("rt/utlidar/robot_pose"). The map is a bitmap of 5 cm voxels, LZ4-compressed; its layout was
found by laying it over the real point cloud the robot sends on the cable (98 % of the points
fell in set voxels): bits most-significant first, z the slowest axis, then y, then x.
"Something ahead" looks in a corridor straight in front of the robot, at body height, so the
floor and things above the robot do not count. Port: ui/src/core/lidar.ts (keep in step)."""
from __future__ import annotations

import math
from dataclasses import dataclass

from . import config


def lz4_block(src: bytes, size: int) -> bytes:
    """LZ4 block decompression (no frame header), to exactly `size` bytes."""
    out = bytearray()
    i, n = 0, len(src)
    while i < n and len(out) < size:
        token = src[i]
        i += 1
        lit = token >> 4
        if lit == 15:
            while True:
                b = src[i]
                i += 1
                lit += b
                if b != 255:
                    break
        out += src[i:i + lit]
        i += lit
        if i >= n or len(out) >= size:
            break
        offset = src[i] | (src[i + 1] << 8)
        i += 2
        length = token & 15
        if length == 15:
            while True:
                b = src[i]
                i += 1
                length += b
                if b != 255:
                    break
        length += 4
        if offset == 0 or offset > len(out):
            raise ValueError("bad lz4 data")
        for _ in range(length):
            out.append(out[-offset])
    return bytes(out[:size])


@dataclass
class VoxelMap:
    origin: tuple[float, float, float]
    resolution: float
    width: tuple[int, int, int]
    bits: bytes


@dataclass
class Pose:
    x: float
    y: float
    z: float
    yaw: float


def parse_voxel_map(d: dict) -> VoxelMap | None:
    """A voxel-map message as the link delivers it (fields, with the binary part in `data`)."""
    try:
        data, origin, width = d["data"], d["origin"], d["width"]
        resolution = float(d["resolution"])
        if not isinstance(data, (bytes, bytearray)) or resolution <= 0:
            return None
        bits = lz4_block(bytes(data), int(d["src_size"]))
        if len(bits) * 8 < width[0] * width[1] * width[2]:
            return None
        return VoxelMap(tuple(origin), resolution, tuple(width), bits)
    except (KeyError, TypeError, ValueError, IndexError):
        return None


def parse_pose(d: dict) -> Pose | None:
    try:
        p, q = d["pose"]["position"], d["pose"]["orientation"]
        yaw = math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2))
        pose = Pose(float(p["x"]), float(p["y"]), float(p["z"]), yaw)
    except (KeyError, TypeError, ValueError):
        return None
    return pose if all(math.isfinite(v) for v in (pose.x, pose.y, pose.z, pose.yaw)) else None


def _occupied(m: VoxelMap, ix: int, iy: int, iz: int) -> bool:
    w0, w1, w2 = m.width
    if ix < 0 or iy < 0 or iz < 0 or ix >= w0 or iy >= w1 or iz >= w2:
        return False
    index = (iz * w1 + iy) * w0 + ix
    return (m.bits[index >> 3] >> (7 - (index & 7))) & 1 == 1


def distance_ahead(m: VoxelMap, pose: Pose, max_range: float = config.LIDAR_MAX_RANGE_M) -> float:
    """How far ahead of the robot's nose the nearest thing is, in metres: inf if nothing within
    `max_range`. Only what is in the corridor counts (config.LIDAR_*), and a slab of it counts
    when it holds a few set voxels, not one. Against the cable's real point cloud: within about
    5 cm, on the near side."""
    step = m.resolution
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    z_low = max(pose.z - config.LIDAR_BELOW_M, config.LIDAR_FLOOR_M)
    z_high = pose.z + config.LIDAR_ABOVE_M
    f = 0.0
    while f <= max_range + config.LIDAR_FRONT_OFFSET_M:
        n = 0
        l = -config.LIDAR_HALF_WIDTH_M
        while l <= config.LIDAR_HALF_WIDTH_M + 1e-9:
            wx, wy = pose.x + f * c - l * s, pose.y + f * s + l * c
            ix = math.floor((wx - m.origin[0]) / step)
            iy = math.floor((wy - m.origin[1]) / step)
            z = z_low
            while z <= z_high:
                if _occupied(m, ix, iy, math.floor((z - m.origin[2]) / step)):
                    n += 1
                z += step
            l += step
        if n >= config.LIDAR_MIN_VOXELS:
            return max(0.0, f - config.LIDAR_FRONT_OFFSET_M)
        f += step
    return math.inf
