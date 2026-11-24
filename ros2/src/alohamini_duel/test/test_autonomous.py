"""验证仿真走位及独立选择的几何约束。"""

import math
from dataclasses import replace
from pathlib import Path

import pytest

from alohamini_duel.arena import ROBOT_IDS, Arena
from alohamini_duel.autonomous import (
    ARRIVAL_TOLERANCE,
    LEFT,
    MIN_WALK_SPEED,
    RIGHT,
    STOP_DISTANCE,
    WALK_SPEED,
    YIELD,
    attack_choice,
    defense_choice,
    odometry_goal,
    virtual_prop_interaction,
    walk_towards,
    walking_positions,
)
from alohamini_duel.cmd_vel_arbiter import STOP


def test_choices_use_revealed_history():
    first = (attack_choice(()), defense_choice(()))
    second = (attack_choice((first,)), defense_choice((first,)))
    assert first == (LEFT, LEFT)
    assert second == (RIGHT, LEFT)
    assert defense_choice((first, second)) == YIELD
    assert defense_choice((second, second)) == RIGHT


@pytest.mark.parametrize(
    ("attack", "defense", "expected"),
    [
        (LEFT, LEFT, ("格挡", True)),
        (RIGHT, RIGHT, ("格挡", True)),
        (LEFT, RIGHT, ("落空", False)),
        (RIGHT, LEFT, ("落空", False)),
        (LEFT, YIELD, ("主动让开", False)),
        (RIGHT, YIELD, ("主动让开", False)),
    ],
)
def test_virtual_prop_follows_shared_lanes(attack, defense, expected):
    assert virtual_prop_interaction(attack, defense) == expected


def test_route_respects_each_vehicle_lane_and_rejects_overlapping_zones():
    config = Path(__file__).parents[1] / "config"
    arena = Arena.load(config / "arena_example.yaml", config / "duel_arena_map.yaml")
    first, second = ROBOT_IDS
    points = walking_positions(arena)
    assert points[second][YIELD] != points[second][LEFT]
    assert math.dist(points[first][None], points[first][LEFT]) > 0.20
    assert math.dist(points[second][None], points[second][RIGHT]) > 0.20
    crowded = replace(
        arena, obstacles=(), starts={first: (0.9, 1.5, 0), second: (2.1, 1.5, math.pi)},
    )
    with pytest.raises(ValueError, match="间距不足"):
        walking_positions(crowded)


def test_command_rotates_into_vehicle_frame_and_stops_at_target():
    command = walk_towards((1.0, 1.0, math.pi / 2), (2.0, 1.0))
    assert command.x_m_s == pytest.approx(0)
    assert command.y_m_s == pytest.approx(-WALK_SPEED)
    assert walk_towards((1.0, 1.0, 0.0), (1.0 + STOP_DISTANCE / 2, 1.0)) == STOP


def test_command_slows_down_near_target_but_stays_above_stationary_threshold():
    far = walk_towards((0.0, 0.0, 0.0), (0.20, 0.0))
    near = walk_towards((0.0, 0.0, 0.0), (0.03, 0.0))
    edge = walk_towards((0.0, 0.0, 0.0), (STOP_DISTANCE * 1.5, 0.0))
    assert far.x_m_s == pytest.approx(WALK_SPEED)
    assert MIN_WALK_SPEED < near.x_m_s < WALK_SPEED
    assert edge.x_m_s == pytest.approx(MIN_WALK_SPEED)
    # 减速段最低速度仍高于轮速静止判据，不会被误判为已停稳。
    assert MIN_WALK_SPEED > 0.01
    # 停车阈值必须远小于到位预算，给定位误差留出余量。
    assert STOP_DISTANCE < ARRIVAL_TOLERANCE / 3


def test_odometry_goal_keeps_identity_when_frames_agree():
    anchor = (1.2, 0.8, 0.3)
    assert odometry_goal(anchor, anchor, (1.5, 1.0)) == pytest.approx((1.5, 1.0))


def test_odometry_goal_applies_frozen_map_to_odom_correction():
    # 地图里车头朝 +y，里程计里车头朝 +x：地图前方 1 m 对应里程计前方 1 m。
    goal = odometry_goal((1.0, 1.0, math.pi / 2), (0.0, 0.0, 0.0), (1.0, 2.0))
    assert goal == pytest.approx((1.0, 0.0))
    # 校准起点偏离标称起点时，退回目标会把偏差修回到标称起点。
    back = odometry_goal((1.02, 1.0, math.pi / 2), (0.0, 0.0, 0.0), (1.0, 1.0))
    assert back == pytest.approx((0.0, 0.02))


@pytest.mark.parametrize("map_yaw", [0.0, math.pi / 2, -2.5, math.pi])
def test_walking_by_odometry_reaches_map_target_despite_frame_offset(map_yaw):
    anchor_map = (1.0, 1.5, map_yaw)
    anchor_odom = (0.3, -0.2, map_yaw + 0.7)
    target = (
        anchor_map[0] + 0.24 * math.cos(map_yaw) - 0.09 * math.sin(map_yaw),
        anchor_map[1] + 0.24 * math.sin(map_yaw) + 0.09 * math.cos(map_yaw),
    )
    goal = odometry_goal(anchor_map, anchor_odom, target)
    x, y, yaw = anchor_odom
    dt = 0.02
    for _ in range(2000):
        command = walk_towards((x, y, yaw), goal)
        if command == STOP:
            break
        c, s = math.cos(yaw), math.sin(yaw)
        x += (c * command.x_m_s - s * command.y_m_s) * dt
        y += (s * command.x_m_s + c * command.y_m_s) * dt
    else:
        pytest.fail("按里程计走位未能收敛到目标")
    assert math.dist((x, y), goal) <= ARRIVAL_TOLERANCE
    # 换回地图坐标系后，实际停靠点与地图目标的偏差同样不超过到位容差。
    reached = odometry_goal(anchor_odom, anchor_map, (x, y))
    assert math.dist(reached, target) <= ARRIVAL_TOLERANCE + 1e-9
