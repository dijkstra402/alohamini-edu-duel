"""双车仿真的选招、虚拟道具交互和有限场地走位。"""

import math
from itertools import combinations

from alohamini.schema import BodyVelocity

from .arena import BASE_RADIUS, ROBOT_IDS
from .cmd_vel_arbiter import LOOKAHEAD, MAX_SPEED, STOP
from .peer_sync import LINK_STOP_TIMEOUT
from .status import MAX_POSE_AGE

ARRIVAL_TOLERANCE = 0.035
WALK_SPEED = 0.05
STOP_DISTANCE = 0.008
MIN_WALK_SPEED = 0.015
SLOWDOWN_GAIN = 1.0
LEFT, RIGHT, YIELD = "左", "右", "让开"


def attack_choice(previous):
    return RIGHT if previous and previous[-1][1] == LEFT else LEFT


def defense_choice(previous):
    if len(previous) >= 2 and previous[-2][0] != previous[-1][0]:
        return YIELD
    return previous[-1][0] if previous else LEFT


def virtual_prop_interaction(attack, defense) -> tuple[str, bool]:
    """双方采用同一套左右通道。防守方让开时，盾离开交互通道。"""
    if defense == YIELD:
        return "主动让开", False
    if attack == defense:
        return "格挡", True
    return "落空", False


def walking_positions(arena):
    """标定起点定义各自的走位区，检查所有往返组合的净空。"""
    positions = {}
    for index, robot in enumerate(ROBOT_IDS):
        x, y, yaw = arena.starts[robot]
        forward = math.cos(yaw), math.sin(yaw)
        lateral = -forward[1], forward[0]
        offsets = {LEFT: (0.24, 0.09), RIGHT: (0.24, -0.09)}
        if index == 1:
            # 双车朝向相对，左右名称统一使用 A 车视角。
            offsets = {LEFT: (0.24, -0.09), RIGHT: (0.24, 0.09), YIELD: (0.10, 0.12)}
        positions[robot] = {None: (x, y)} | {
            choice: (x + a * forward[0] + b * lateral[0], y + a * forward[1] + b * lateral[1])
            for choice, (a, b) in offsets.items()
        }
        # 覆盖沿线跟随误差，以及从实际停靠点离开时的偏差。
        if not all(
            arena.path_clear(start, goal, BASE_RADIUS + ARRIVAL_TOLERANCE)
            for start, goal in combinations(positions[robot].values(), 2)
        ):
            raise ValueError(f"{robot} 的自主走位区净空不足")

    first, second = (positions[robot] for robot in ROBOT_IDS)
    separation = (
        2 * (BASE_RADIUS + ARRIVAL_TOLERANCE)
        + MAX_SPEED * (LINK_STOP_TIMEOUT + MAX_POSE_AGE + LOOKAHEAD)
    )
    dx, dy = second[None][0] - first[None][0], second[None][1] - first[None][1]
    # 沿起点连线投影，两个区间之间的间隔是任意时刻实际中心距的下界。
    gap = min(x * dx + y * dy for x, y in second.values()) - max(
        x * dx + y * dy for x, y in first.values()
    )
    if gap <= separation * math.hypot(dx, dy):
        raise ValueError("两车自主走位区间距不足")
    return positions


def odometry_goal(anchor_map, anchor_odom, goal):
    """用停稳时同一时刻的地图位姿和里程计位姿冻结 map→odom 修正，把地图目标换算到里程计坐标系。

    回合内只按里程计走位，定位修正的跳变不会进入到位判断。
    """
    rotation = anchor_odom[2] - anchor_map[2]
    c, s = math.cos(rotation), math.sin(rotation)
    dx, dy = goal[0] - anchor_map[0], goal[1] - anchor_map[1]
    return anchor_odom[0] + c * dx - s * dy, anchor_odom[1] + s * dx + c * dy


def walk_towards(pose, goal):
    """末端按距离线性减速，停车阈值远小于到位预算，避免恒速时固定少走一截。

    最低速度高于轮速静止判据，保证减速段不会被误判为已停稳。
    """
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    distance = math.hypot(dx, dy)
    if distance <= STOP_DISTANCE:
        return STOP
    c, s = math.cos(pose[2]), math.sin(pose[2])
    speed = min(WALK_SPEED, max(MIN_WALK_SPEED, SLOWDOWN_GAIN * distance))
    scale = speed / distance
    return BodyVelocity((c * dx + s * dy) * scale, (c * dy - s * dx) * scale)
