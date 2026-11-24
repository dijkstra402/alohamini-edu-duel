"""同步步进两个底盘，并为每个激光雷达提供另一辆车的几何回波。"""

import math
from collections import defaultdict

import numpy as np
import yaml
from alohamini_nav_sim.world import World
from PIL import Image

from .arena import BASE_RADIUS, ROBOT_IDS, Arena, segment_distance

HALF_WIDTH = 0.30


def _map_lidar_segments(arena, map_file):
    """返回栅格分辨率和场地坐标下的占用区域边缘。"""
    config = yaml.safe_load(map_file.read_bytes())
    if config.get("mode", "trinary") != "trinary":
        raise ValueError("从地图生成仿真雷达回波需要三值地图")
    resolution = config["resolution"]
    x, y, yaw = config["origin"]
    origin_x, origin_y = arena.local((x, y))
    c, s = math.cos(yaw - arena.origin[2]), math.sin(yaw - arena.origin[2])
    with Image.open(map_file.parent / config["image"]) as image:
        width, height = image.size
        pixels = image.convert("L").tobytes()
    if not config.get("negate", 0):
        pixels = bytes(255 - pixel for pixel in pixels)
    occupied = {
        (index % width, height - 1 - index // width)
        for index, pixel in enumerate(pixels)
        if pixel > 255 * config["occupied_thresh"]
    }
    horizontal, vertical = defaultdict(list), defaultdict(list)
    for x, y in occupied:
        if (x, y - 1) not in occupied:
            horizontal[y].append(x)
        if (x, y + 1) not in occupied:
            horizontal[y + 1].append(x)
        if (x - 1, y) not in occupied:
            vertical[x].append(y)
        if (x + 1, y) not in occupied:
            vertical[x + 1].append(y)

    def to_local(x, y):
        # Humble AMCL 把地图原点当作首格中心，格边位于中心两侧各半格。
        x, y = x - 0.5, y - 0.5
        return origin_x + (x * c - y * s) * resolution, origin_y + (x * s + y * c) * resolution

    segments = []
    # 合并相邻格边，限制每帧射线求交的开销。
    for along_x, edges in ((True, horizontal), (False, vertical)):
        for fixed, indices in edges.items():
            indices.sort()
            start = previous = indices[0]
            for index in (*indices[1:], math.inf):
                if index != previous + 1:
                    end = previous + 1
                    endpoints = ((start, fixed), (end, fixed)) if along_x else ((fixed, start), (fixed, end))
                    segments.append(tuple(to_local(*point) for point in endpoints))
                    start = index
                previous = index
    return resolution, tuple(segments)


class MapLidar:
    def __init__(self, arena, map_file):
        resolution, edges = _map_lidar_segments(arena, map_file)
        segments = np.asarray(edges, dtype=float).reshape(-1, 2, 2)
        self.half_cell = resolution / 2
        self.x, self.y = segments[:, 0].T
        self.dx, self.dy = (segments[:, 1] - segments[:, 0]).T

    def distances(self, sensor_x, sensor_y, yaw, count, maximum):
        angles = yaw + np.linspace(-math.pi, math.pi, count)
        ray_x, ray_y = np.cos(angles)[:, None], np.sin(angles)[:, None]
        offset_x, offset_y = self.x - sensor_x, self.y - sensor_y
        cross = ray_x * self.dy - ray_y * self.dx
        valid = np.abs(cross) >= 1e-9
        with np.errstate(divide="ignore", invalid="ignore"):
            distance = (offset_x * self.dy - offset_y * self.dx) / cross
            fraction = (offset_x * ray_y - offset_y * ray_x) / cross
        valid &= (distance >= 0) & (distance <= maximum) & (fraction >= 0) & (fraction <= 1)
        hits = np.where(valid, distance, math.inf)
        entry = np.min(hits, axis=1, initial=math.inf)
        # 格线上的回波经 float32 传输后可能落入相邻空闲格。用占用区间内的点代表墙面，
        # 最多进入半格，擦过薄边时取区间中点。
        leave = np.min(np.where(hits > entry[:, None] + 1e-9, hits, math.inf), axis=1, initial=math.inf)
        representative = np.minimum(entry + self.half_cell, (entry + leave) / 2)
        return np.where(representative <= maximum, representative, math.inf)


class SharedVehicle(World):
    opponent: "SharedVehicle"
    map_lidar: MapLidar | None = None

    def scan(self, xyz, rpy, count=360, maximum=8.0, *, dynamic_segments=()):
        opponent = self.opponent
        c, s = math.cos(opponent.yaw), math.sin(opponent.yaw)
        corners = [
            (
                opponent.x + HALF_WIDTH * (x * c - y * s),
                opponent.y + HALF_WIDTH * (x * s + y * c),
            )
            for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
        edges = list(zip(corners, corners[1:] + corners[:1], strict=True))
        ranges = super().scan(xyz, rpy, count, maximum, dynamic_segments=(*dynamic_segments, *edges))
        if self.map_lidar is None:
            return ranges
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        sensor_x = self.x + xyz[0] * c - xyz[1] * s
        sensor_y = self.y + xyz[0] * s + xyz[1] * c
        static = self.map_lidar.distances(sensor_x, sensor_y, self.yaw + rpy[2], count, maximum)
        return np.minimum(ranges, static).tolist()


class SharedDuelWorld:
    def __init__(self, arena: Arena, *, lidar_map=None):
        self.pair_collisions = 0
        self.vehicles = tuple(
            SharedVehicle(
                {
                    "bounds": (0.0, 0.0, *arena.size),
                    "obstacles": arena.obstacles,
                    "initial_pose": (*arena.local(pose[:2]), pose[2] - arena.origin[2]),
                    "robot_radius": BASE_RADIUS,
                }
            )
            for pose in (arena.starts[robot_id] for robot_id in ROBOT_IDS)
        )
        first, second = self.vehicles
        first.opponent, second.opponent = second, first
        if lidar_map is not None:
            # 地图回波用于定位对照，碰撞约束仍使用场地标定。
            first.map_lidar = second.map_lidar = MapLidar(arena, lidar_map)
            first.segments = second.segments = ()

    def step(self, commands, dt):
        first, second = self.vehicles
        previous = ((first.x, first.y), (second.x, second.y))
        feedback = tuple(
            vehicle.step(*command, dt)
            for vehicle, command in zip(self.vehicles, commands, strict=True)
        )
        start_delta = (previous[0][0] - previous[1][0], previous[0][1] - previous[1][1])
        end_delta = (first.x - second.x, first.y - second.y)
        if segment_distance(start_delta, end_delta, (0.0, 0.0)) <= 2 * BASE_RADIUS:
            self.pair_collisions += 1
            # 两车提案来源于同一时刻，检测相对扫掠后一起撤回平移。
            for vehicle, position in zip(self.vehicles, previous, strict=True):
                vehicle.x, vehicle.y = position
            return tuple((0.0, 0.0, velocity[2]) for velocity in feedback)
        return feedback
