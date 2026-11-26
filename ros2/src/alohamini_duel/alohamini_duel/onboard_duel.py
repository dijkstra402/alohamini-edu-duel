"""树莓派端侧分布式击剑博弈与自动重定位引擎（零 PC 依赖，双屏按键同步开战 + 双向秒级急停）。

设计要点：
1. 每台树莓派只连接本机 ROS 2 回环域（零跨 Wi-Fi ROS 流量、零时钟漂移、零 VM 抖动）。
2. 两车通过 Wi-Fi UDP 5595 交换轻量 JSON 信令（< 600 B @ 20 Hz）+ 自动子网发现对方 IP：
   - 分布式全图自动重定位：双方各自算前 4 个激光候选模态，由 A 车做 4×4 互见激光消歧并同步 `/initialpose`。
   - 双屏握手开战：任意一侧点击「开始博弈」进入等待，两边都点击后触发 3-2-1 同步倒计时并同步使能开打。
   - 主从招式同步：A 车推进博弈状态机并 25 Hz 广播紧凑状态，A/B 各自在本机 50 Hz 闭环计算底盘平滑速度与双臂轨迹。
   - 双向硬件急停：任意一侧点「急停」立刻并发禁用本机 arbiter+bridge 并连发 10 帧 UDP 急停广播，双车 < 50 ms 刹停。
3. 本机暴露轻量 HTTP/JSON API（127.0.0.1:8765）供触屏 Tkinter 控制台实时查询与操控。
"""

from __future__ import annotations

import argparse
import json
import math
import random
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from alohamini.schema import BodyVelocity
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time as RosTime
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from .arena import ROBOT_IDS, Arena, segment_distance
from .auto_localize import (
    _load_map_grid,
    find_pose_modes,
    scan_to_base_points,
    select_consistent_pair,
    wall_fit_ratio,
)
from .cmd_vel_arbiter import STOP
from .live_match import (
    AGILE_BASE_RADIUS,
    AGILE_SPEED,
    AGILE_YAW_SPEED,
    CLASH_COOLDOWN_S,
    CLASH_DIST,
    ENGAGE_DIST,
    ESCAPE_DURATION_S,
    FEINT_1_SPAN,
    FEINT_2_SPAN,
    LEFT_ARM_JOINTS,
    LEFT_ARM_POSES,
    LEFT_SHIELD_ROLL_OFFSET,
    LEFT_SWORD_POSES,
    LUNGE_DIST,
    MIN_LUNGE_TRAVEL_M,
    MIN_SAFE_SEP,
    ORBIT_RADIUS_MAX,
    RETREAT_DIST,
    RIGHT_ARM_JOINTS,
    RIGHT_ARM_POSES,
    RIGHT_SHIELD_POSES,
    SWORD_HAND,
    WALL_SAFE_RADIUS,
    StallDetector,
    _arm_goal,
    _body_vel_to_goal,
    _clamp_safe_point,
    _escape_velocity,
    _ramp_velocity,
    _wall_clearance,
    _wrap_angle,
    _yaw_of,
    evaluate_clash,
)
from .status import scan_has_valid_ranges

A, B = ROBOT_IDS
PEER_STALE_S = 2.0
COUNTDOWN_S = 3.0
LIDAR_OPP_STALE_S = 1.2
# 无网单机 6 层硬安全常量（均在 base_link 坐标系校验）
SA_LOOKAHEAD_S = 0.25
SA_HARD_SEP_M = 0.88
SA_TOO_CLOSE_M = 0.82
SA_RAW_SELF_R = 0.32
SA_RAW_HARD_STOP_M = 0.46
SA_RAW_SLOW_M = 0.56
SA_RAW_INTRUSION_M = 0.40
SA_SCAN_TIMEOUT_S = 0.65
SA_POSE_TIMEOUT_S = 0.75
SA_MIN_FIT_PCT = 55.0
SA_FIT_DRIFT_GRACE_S = 1.5
SA_OPP_LOST_FINISH_S = 6.0
SA_MIN_START_VOLT = 10.2
SA_MIN_RUN_VOLT = 9.9
SA_OPP_STILL_RADIUS_M = 0.055
SA_OPP_STILL_STOP_S = 4.2

# 5 套实战剑盾连招（低力矩余弦 S 曲线节拍 + 0.96m 真实剑盾接触距 + 硬腕留足 >=16cm 空气净空）
SA_COMBOS: dict[str, list[tuple[float, str, str, float, float, str, bool]]] = {
    "overhead_cleave": [
        (0.68, "OVERHEAD_PREP", "GUARD", 1.10, +0.14, "高举蓄力！", False),
        (0.76, "OVERHEAD_CLEAVE", "GUARD", 0.96, 0.00, "力劈华山前劈！", True),
    ],
    "pierce_lunge": [
        (0.64, "PIERCE_PREP", "BLOCK_HIGH", 1.12, -0.12, "收肘瞄准！", False),
        (0.74, "PIERCE_THRUST", "SHIELD_BASH", 0.95, 0.00, "疾风直刺点盾！", True),
    ],
    "double_sweep": [
        (0.68, "SWEEP_RIGHT", "SHIELD_WIDE", 1.04, +0.10, "右翼展剑横拉！", False),
        (0.72, "SWEEP_LEFT", "SHIELD_WIDE", 0.96, -0.02, "左侧大横扫！", True),
        (0.72, "THRUST_RIGHT", "GUARD", 0.95, +0.02, "追身二连斜劈！", True),
    ],
    "bait_riposte": [
        (0.72, "HIGH_READY", "GUARD", 1.24, -0.18, "虚退一步诱敌深入！", False),
        (0.76, "PIERCE_THRUST", "GUARD", 0.95, 0.00, "回马枪猛然直刺！", True),
    ],
    "low_uppercut": [
        (0.64, "FEINT_LEFT", "GUARD", 1.08, -0.14, "左晃骗盾！", False),
        (0.64, "LOW_PREP", "SHIELD_WIDE", 1.04, +0.08, "沉剑切下路！", False),
        (0.74, "LOW_UPPERCUT", "GUARD", 0.96, 0.00, "低位撩剑上挑！", True),
    ],
}
# B 车偏重剑强攻连斩，A 车偏灵巧诱敌/撩刺/直刺
SA_COMBO_POOL = {
    B: ["overhead_cleave", "double_sweep", "pierce_lunge", "overhead_cleave", "low_uppercut"],
    A: ["bait_riposte", "pierce_lunge", "low_uppercut", "double_sweep", "overhead_cleave"],
}
COUNTER_POSES = ("PIERCE_THRUST", "OVERHEAD_CLEAVE", "SWEEP_LEFT", "LOW_UPPERCUT")


class ArmImpactDetector:
    """基于双臂舵机负载/电流高通突变的物理触盾/击剑碰撞检测器（零额外传感器）。"""

    _SHIELD_JOINTS = (
        "arm_left_shoulder_pan",
        "arm_left_shoulder_lift",
        "arm_left_elbow_flex",
        "arm_left_wrist_flex",
    )
    _SWORD_JOINTS = (
        "arm_right_shoulder_pan",
        "arm_right_shoulder_lift",
        "arm_right_elbow_flex",
        "arm_right_wrist_flex",
    )

    def __init__(self, *, spike_thresh: float = 165.0, cur_thresh: float = 45.0, cooldown_s: float = 0.65):
        self.spike_thresh = float(spike_thresh)
        self.cur_thresh = float(cur_thresh)
        self.cooldown_s = float(cooldown_s)
        self.ema: dict[str, float] = {}
        self.cur_ema: dict[str, float] = {}
        self.last_cmd_at: float = -math.inf
        self.last_hit_at: dict[str, float] = {"shield": -math.inf, "sword": -math.inf}

    def notify_arm_command(self, now: float) -> None:
        self.last_cmd_at = now

    def update(self, motors: dict, now: float, *, in_combat_range: bool) -> str | None:
        """更新负载与电流双基线 EMA；仅在稳定非起步瞬态且接敌时，用相对基线高通突变判定盾/剑碰撞脉冲。"""
        shield_spike = 0.0
        sword_spike = 0.0
        shield_cur_spike = 0.0
        sword_cur_spike = 0.0
        for side_tag, keys in (("shield", self._SHIELD_JOINTS), ("sword", self._SWORD_JOINTS)):
            for k in keys:
                m = motors.get(k)
                if not isinstance(m, dict):
                    continue
                ld = abs(float(m.get("load_raw", 0) or 0))
                cur = abs(float(m.get("current_raw", 0) or 0))
                prev = self.ema.get(k)
                prev_cur = self.cur_ema.get(k)
                if prev is None or prev_cur is None:
                    self.ema[k] = ld
                    self.cur_ema[k] = cur
                    continue
                spike = max(0.0, ld - prev)
                cur_spike = max(0.0, cur - prev_cur)
                # 缓慢追踪平稳运动基线（含举盾重力静态电流），仅让瞬间碰撞尖峰保留完整幅度
                alpha = 0.16 if spike < self.spike_thresh else 0.04
                alpha_c = 0.16 if cur_spike < self.cur_thresh else 0.04
                self.ema[k] = (1.0 - alpha) * prev + alpha * ld
                self.cur_ema[k] = (1.0 - alpha_c) * prev_cur + alpha_c * cur
                if side_tag == "shield":
                    shield_spike = max(shield_spike, spike)
                    shield_cur_spike = max(shield_cur_spike, cur_spike)
                else:
                    sword_spike = max(sword_spike, spike)
                    sword_cur_spike = max(sword_cur_spike, cur_spike)

        if not in_combat_range or (now - self.last_cmd_at < 0.38):
            return None
        if (shield_spike >= self.spike_thresh or shield_cur_spike >= self.cur_thresh) and (
            now - self.last_hit_at["shield"] >= self.cooldown_s
        ):
            self.last_hit_at["shield"] = now
            return "shield_block"
        if (sword_spike >= self.spike_thresh or sword_cur_spike >= self.cur_thresh) and (
            now - self.last_hit_at["sword"] >= self.cooldown_s
        ):
            self.last_hit_at["sword"] = now
            return "sword_hit"
        return None


def _detect_subnet_broadcast() -> str:
    """获取本机活动网卡的 /24 广播地址（无外网流量，断网自动返回空串）。"""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            ip = s.getsockname()[0]
        parts = ip.split(".")
        if len(parts) == 4 and parts[0] != "127":
            return f"{parts[0]}.{parts[1]}.{parts[2]}.255"
    except OSError:
        pass
    return ""


def apply_standalone_safety_gate(
    vel: BodyVelocity,
    arena: Arena,
    my_pose: tuple[float, float, float] | None,
    opp_xy: tuple[float, float] | None,
    raw_base_pts: tuple[np.ndarray, np.ndarray] | None,
    *,
    max_speed: float = AGILE_SPEED,
    max_yaw_speed: float = AGILE_YAW_SPEED,
    wall_radius: float = WALL_SAFE_RADIUS,
    lookahead_s: float = SA_LOOKAHEAD_S,
) -> tuple[BodyVelocity, str]:
    """无网单机底盘硬安全闸门（每帧 /cmd_vel 前必经，不可绕过）：
    1. 线速度/角速度硬限幅；
    2. 0.35s 前瞻线段电子围栏硬拦截（含雷达后向盲区防护，仅允许严格离墙脱离）；
    3. 0.35s 前瞻双车最小安全中心距硬拦截（仅允许严格拉大间距脱离）；
    4. 独立于 AMCL 的原始激光运动方向锥角（±50°）近障减速与硬截停。
    """
    vx = float(vel.x_m_s)
    vy = float(vel.y_m_s)
    wz = max(-float(max_yaw_speed), min(float(max_yaw_speed), float(vel.yaw_rad_s)))
    speed = math.hypot(vx, vy)
    if speed > max_speed:
        scale = max_speed / speed
        vx *= scale
        vy *= scale
        speed = max_speed

    if my_pose is None:
        return STOP, "定位缺失·安全停机"

    reason = "安全护盾正常"
    x, y, yaw = my_pose
    c, s = math.cos(yaw), math.sin(yaw)

    # 1) 独立于 AMCL 的原始激光运动方向近障保护（先按移动方向裁剪线速度）
    if speed > 0.01 and raw_base_pts is not None:
        bx, by = raw_base_pts
        if len(bx) > 0:
            move_ang = math.atan2(vy, vx)
            pt_ang = np.arctan2(by, bx)
            ang_diff = np.abs(np.arctan2(np.sin(pt_ang - move_ang), np.cos(pt_ang - move_ang)))
            cone = ang_diff <= math.radians(50.0)
            if np.any(cone):
                r_cone = np.hypot(bx[cone], by[cone])
                hard_hits = int(np.sum(r_cone < SA_RAW_HARD_STOP_M))
                if hard_hits >= 3:
                    vx, vy, speed = 0.0, 0.0, 0.0
                    reason = "原始激光近障(<0.52m)·截停线速度"
                else:
                    slow_pts = r_cone[r_cone < SA_RAW_SLOW_M]
                    if len(slow_pts) >= 3:
                        r_eff = float(np.sort(slow_pts)[2])
                        ratio = max(0.0, min(1.0, (r_eff - SA_RAW_HARD_STOP_M) / (SA_RAW_SLOW_M - SA_RAW_HARD_STOP_M)))
                        vx *= ratio
                        vy *= ratio
                        speed *= ratio
                        reason = f"原始激光减速({r_eff:.2f}m)"

    # 2) 0.35s 前瞻线段电子围栏硬拦截（覆盖雷达后向盲区，杜绝后退撞墙）
    if speed > 1e-4:
        vx_w = vx * c - vy * s
        vy_w = vx * s + vy * c
        start = (x, y)
        end = (x + vx_w * lookahead_s, y + vy_w * lookahead_s)
        arc_margin = speed * abs(wz) * (lookahead_s ** 2) / 2.0
        wall_margin = wall_radius + arc_margin
        if not arena.path_clear(start, end, wall_margin):
            ls, le = arena.local(start), arena.local(end)
            d_start = min(ls[0], arena.size[0] - ls[0], ls[1], arena.size[1] - ls[1])
            d_end = min(le[0], arena.size[0] - le[0], le[1], arena.size[1] - le[1])
            if not (arena.contains(end) and d_end > d_start + 0.002 and d_start >= 0.30):
                vx, vy, speed = 0.0, 0.0, 0.0
                reason = f"电子围栏硬拦截(距墙{d_start:.2f}m)"

    # 3) 0.35s 前瞻双车最小安全中心距硬拦截（仅允许拉大车距，严禁继续逼近）
    if speed > 1e-4 and opp_xy is not None:
        vx_w = vx * c - vy * s
        vy_w = vx * s + vy * c
        start = (x, y)
        end = (x + vx_w * lookahead_s, y + vy_w * lookahead_s)
        arc_margin = speed * abs(wz) * (lookahead_s ** 2) / 2.0
        sep_limit = SA_HARD_SEP_M + arc_margin
        if segment_distance(start, end, opp_xy) <= sep_limit:
            d_start = math.dist(start, opp_xy)
            d_end = math.dist(end, opp_xy)
            if not (d_start >= 0.65 and d_end > d_start + 0.005):
                vx, vy, speed = 0.0, 0.0, 0.0
                reason = f"双车距硬拦截({d_start:.2f}m)"

    return BodyVelocity(vx, vy, wz), reason


def detect_opponent_from_scan(
    arena: Arena,
    my_pose: tuple[float, float, float],
    bx: np.ndarray,
    by: np.ndarray,
    *,
    wall_band: float = 0.17,
    min_r: float = 0.36,
    max_r: float = 3.10,
    cluster_gap: float = 0.30,
    min_hits: int = 4,
    max_span: float = 0.95,
    chassis_offset: float = 0.22,
) -> tuple[float, float, int] | None:
    """无网纯激光雷达对手检测：剔除 3×3 围栏四面墙，聚类场内最大动态目标并沿射线补偿半车半径。"""
    if len(bx) == 0:
        return None
    mx, my, myaw = my_pose
    c, s = math.cos(myaw), math.sin(myaw)
    r2 = bx * bx + by * by
    mask = (r2 >= min_r * min_r) & (r2 <= max_r * max_r)
    if not np.any(mask):
        return None
    bx_f = bx[mask]
    by_f = by[mask]
    wx = mx + c * bx_f - s * by_f
    wy = my + s * bx_f + c * by_f

    sx, sy = arena.size
    pts: list[tuple[float, float]] = []
    for px, py in zip(wx.tolist(), wy.tolist()):
        lx, ly = arena.local((px, py))
        if wall_band <= lx <= sx - wall_band and wall_band <= ly <= sy - wall_band:
            pts.append((px, py))
    if len(pts) < min_hits:
        return None

    # 简单连通分量聚类（不依赖扫描顺序，天然兼容 0/2π 跨越与局部遮挡）
    n = len(pts)
    gap2 = cluster_gap * cluster_gap
    visited = [False] * n
    best_cluster: list[tuple[float, float]] = []
    for i in range(n):
        if visited[i]:
            continue
        comp: list[tuple[float, float]] = []
        stack = [i]
        visited[i] = True
        while stack:
            u = stack.pop()
            ux, uy = pts[u]
            comp.append((ux, uy))
            for v in range(n):
                if not visited[v]:
                    dx = pts[v][0] - ux
                    dy = pts[v][1] - uy
                    if dx * dx + dy * dy <= gap2:
                        visited[v] = True
                        stack.append(v)
        if len(comp) < min_hits:
            continue
        xs = [p[0] for p in comp]
        ys = [p[1] for p in comp]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if span <= max_span and len(comp) > len(best_cluster):
            best_cluster = comp

    if not best_cluster:
        return None
    cx = sum(p[0] for p in best_cluster) / len(best_cluster)
    cy = sum(p[1] for p in best_cluster) / len(best_cluster)
    ray_d = math.hypot(cx - mx, cy - my)
    if ray_d < 1e-4:
        return None
    ox = cx + chassis_offset * (cx - mx) / ray_d
    oy = cy + chassis_offset * (cy - my) / ray_d
    return (ox, oy, len(best_cluster))


class OnboardDuelEngine(Node):
    def __init__(self, args):
        super().__init__(f"duel_onboard_{args.robot_id}")
        self.args = args
        self.robot_id = args.robot_id
        self.peer_id = B if self.robot_id == A else A
        self.standalone = bool(getattr(args, "standalone", False))
        self.is_master = self.robot_id == A

        self.arena = Arena.load(args.arena, args.map)
        self.map_data = _load_map_grid(args.map)
        sa, sb = self.arena.starts[A], self.arena.starts[B]
        self.mid = ((sa[0] + sb[0]) / 2.0, (sa[1] + sb[1]) / 2.0)
        self.wall_margin = max(args.base_radius, 0.48) + 0.08
        self.rail_margin = max(args.base_radius, 0.48) + 0.03
        self.max_orbit_r = min(
            ORBIT_RADIUS_MAX, max(0.45, _wall_clearance(self.arena, self.mid) - self.wall_margin)
        )

        # 本机传感器/诊断状态
        self.lock = threading.Lock()
        self.local_pose: tuple[float, float, float] | None = None
        self.duel_online = False
        self.motion_enabled = False
        self.status_rx_at = -math.inf
        self.peer_pose_ros: tuple[float, float, float] | None = None
        self.peer_pose_ros_at = -math.inf
        self.last_scan: LaserScan | None = None
        self.scan_rx_at = -math.inf
        self.fit_pct = 0.0
        self._last_fit_at = -math.inf

        self.bridge_level = -1
        self.bridge_msg = "等待桥接上线"
        self.actuator_enabled = False
        self.stop_pending = False
        self.bridge_fault = ""
        self.host_idle = False
        self.bridge_obs_age = math.inf
        self.bridge_lift_ready = False
        self._fault_clear_at = -math.inf
        self._fault_disable_at = -math.inf
        self.battery_v = 0.0
        self._last_volt_at = -math.inf

        self.safe_speed: float | None = None
        self.safe_at = -math.inf

        # 机械臂、平滑轨迹与真碰撞检测
        self.arms_enabled = bool(args.arms)
        self._last_arms = (None, None)
        self.arm_commands = 0
        self.joint_positions: dict[str, float] = {}
        self.impact_det = ArmImpactDetector()
        self.last_impact_at: float = -math.inf
        self.last_impact_kind: str = ""
        self.impact_count: int = 0
        self._impact_seq: int = 0
        self.peer_impact_seq: int = 0
        self.peer_impact_kind: str = ""
        self.peer_impact_at: float = -math.inf
        self.right_arm = ActionClient(
            self, FollowJointTrajectory, "/right_arm_controller/follow_joint_trajectory"
        )
        self.left_arm = ActionClient(
            self, FollowJointTrajectory, "/left_arm_controller/follow_joint_trajectory"
        )

        # ROS 发布/订阅/服务（无网独立模式直发 /cmd_vel 过 collision_monitor 硬防撞，不依赖 duel_base 跨网心跳）
        cmd_topic = "/cmd_vel" if self.standalone else "/cmd_vel_duel"
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 1)
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.arbiter_cli = self.create_client(SetBool, "/alohamini_duel_base/command_enable")
        self.actuator_cli = self.create_client(SetBool, "/alohamini_lerobot_bridge/command_enable")
        self.amcl_update_cli = self.create_client(Empty, "/request_nomotion_update")

        self.tf_buf: Buffer | None = None
        self.tf_listener: TransformListener | None = None
        if self.standalone:
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, 10)
        else:
            self.create_subscription(String, "/duel/local_status", self._on_local_status, 10)
            self.create_subscription(PoseStamped, "/opponent/pose", self._on_opponent_pose, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(LaserScan, "/scan_filtered", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.create_subscription(String, "/alohamini_lerobot_bridge/state_json", self._on_state_json, 1)
        self.create_subscription(Twist, "/cmd_vel_safe", self._on_safe_vel, 10)

        # UDP 通信：无网独立模式绝不发心跳、绝不依赖联网，但尽力绑定非阻塞端口仅用于「顺带联动急停」（断网自动静默忽略）
        self.udp_port = int(args.udp_port)
        self.peer_ip: str = "" if self.standalone else (args.peer_ip or "")
        self.sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.bind(("0.0.0.0", self.udp_port))
            sock.setblocking(False)
            self.sock = sock
        except OSError:
            self.sock = None
        self._udp_seq = 0
        self._last_bcast_at = -math.inf
        self._subnet_bcast = _detect_subnet_broadcast()
        self._sa_tx_burst: tuple[dict, float, float] | None = None
        self._last_sa_start_id: int = 0
        self._last_sa_stop_id: int = 0

        # 无网纯激光雷达对手追踪、6 层硬安全护盾与独立反应式 AI 状态
        self.lidar_opp_xy: tuple[float, float] | None = None
        self.lidar_opp_hits = 0
        self.lidar_opp_at = -math.inf
        self.lidar_opp_v_close = 0.0
        self._prev_opp_dist: float | None = None
        self._prev_opp_at = -math.inf
        self._opp_still_xy: tuple[float, float] | None = None
        self._opp_still_since: float = -math.inf
        self._raw_base_pts: tuple[np.ndarray, np.ndarray] | None = None
        self._raw_min_r: float = math.inf
        self._raw_intrusion_frames: int = 0
        self._fit_low_since: float = -math.inf
        self._volt_low_since: float = -math.inf
        self._opp_lost_since: float = -math.inf
        self.safety_guard: str = "6层硬安全护盾就绪"
        self._sa_state = "orbit"  # orbit | combo | block | counter | reset
        self._sa_state_since = time.monotonic()
        self._sa_rng = random.Random(hash((self.robot_id, time.time_ns())))
        self._sa_next_attack_at = time.monotonic() + (1.1 if self.robot_id == B else 2.5)
        self._sa_feint_side = 1.0
        self._sa_orbit_dir = 1.0 if self.robot_id == B else 1.0
        self._sa_footwork = "flank_cut" if self.robot_id == B else "bait_pause"
        self._sa_footwork_until = time.monotonic() + 1.2
        self._sa_anchor_xy: tuple[float, float] | None = None
        self._sa_combo_name = "pierce_lunge"
        self._sa_combo_idx = 0
        self._sa_combo_step_since = time.monotonic()
        self._sa_counter_pose = "PIERCE_THRUST"
        self._sa_block_pose = "BLOCK_HIGH"
        self._sa_block_count = 0
        self._sa_attack_count = 0
        self._sa_auto_reloc_done = False

        # 对端镜像状态
        self.peer_rx_at = -math.inf
        self.peer_ready = False
        self.peer_armed = False
        self.peer_fit_pct = 0.0
        self.peer_bridge_ok = False
        self.peer_duel_online = False
        self.peer_pose_udp: tuple[float, float, float] | None = None
        self.peer_battery_v = 0.0
        self.peer_phase = "IDLE"

        # 分布式重定位状态
        self._reloc_req_id = 0
        self._reloc_handled_id = 0
        self._reloc_local_data = None
        self._reloc_peer_data = None
        self._reloc_started_at = -math.inf
        self._reloc_done_id = 0
        self._reloc_msg = ""

        # 高层博弈流程状态
        self.phase = "IDLE"  # IDLE | LOCALIZING | READY_WAIT | COUNTDOWN | ARMING | RAISING | FIGHTING | STOWING | FINISHED | ESTOP | ERROR
        self.local_ready = False
        self.last_event = "已就绪，点击「开始博弈」准备开战"
        self.error_msg = ""
        self.match_id = 0
        self.countdown_end = 0.0
        self.phase_since = time.monotonic()

        # 战斗同步状态（A 主控生成并广播，B 镜像执行）
        self.target_clashes = int(args.clashes)
        self.scores = {A: 0, B: 0}
        self.clash_count = 0
        self.attacker = B
        self.defender = A
        self.streak = 0
        self.duel_angle = 0.0
        self.orbit_dir = 1.0
        self.feint_side = 1.0
        self.def_dodge_side = 0.0
        self.def_lat_filtered = 0.0
        self.lunge_start_atk: tuple[float, float] | None = None
        self.last_clash_at = -math.inf
        self.combat_state = "circle"
        self.combat_state_since = time.monotonic()
        self.bash_until = -math.inf
        self.match_deadline = 0.0
        self.counter_slash_side = 1.0
        self._sync_counter_seq = 0
        self._applied_counter_seq = 0
        self._master_armed_sent = False
        self.combo_name = "pierce_lunge"
        self.combo_idx = 0
        self.combo_step_since = time.monotonic()
        self.aim_wait_since = -math.inf
        self.counter_pose = "PIERCE_THRUST"
        self.fw_modes = {A: "hold_bait", B: "flank_cut"}
        self.fw_dirs = {A: 1.0, B: -1.0}
        self.fw_anchors: dict[str, tuple[float, float] | None] = {A: None, B: None}
        self.fw_until = time.monotonic()
        self._rng = random.Random(hash((self.robot_id, time.time_ns())))

        # 本机运动平滑与脱困
        self.smoothed_vel = STOP
        self.stall_det = StallDetector()
        self.escape_until = -math.inf
        self.escape_reason = ""
        self._prev_tick_at = time.monotonic()
        self._last_sync_tx = -math.inf
        self._arm_req_sent_at = -math.inf
        self._arm_futs = []
        self._stop_futs = []

        # 50 Hz 主循环定时器
        self.create_timer(0.02, self._tick)

    # ---------------- ROS 回调 ----------------
    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        now = time.monotonic()
        with self.lock:
            self.local_pose = (float(p.x), float(p.y), _yaw_of(q))
            self.status_rx_at = now
            self.duel_online = True

    def _on_local_status(self, msg: String):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        with self.lock:
            p = d.get("pose")
            self.local_pose = (float(p[0]), float(p[1]), float(p[2])) if p else None
            self.duel_online = bool(d.get("online", False))
            self.motion_enabled = bool(d.get("motion_enabled", False))
            self.status_rx_at = time.monotonic()

    def _on_opponent_pose(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        with self.lock:
            self.peer_pose_ros = (float(p.x), float(p.y), _yaw_of(q))
            self.peer_pose_ros_at = time.monotonic()

    def _on_scan(self, msg: LaserScan):
        if scan_has_valid_ranges(msg):
            now = time.monotonic()
            with self.lock:
                self.last_scan = msg
                self.scan_rx_at = now
                pose = self.local_pose
            need_fit = pose is not None and (now - self._last_fit_at >= 0.45)
            if need_fit or self.standalone:
                bx, by = scan_to_base_points(msg, stride=2)
                if need_fit and pose is not None:
                    self._last_fit_at = now
                    fit = round(wall_fit_ratio(self.map_data, pose, bx, by) * 100.0, 1)
                    with self.lock:
                        self.fit_pct = fit
                if self.standalone:
                    # 独立于 AMCL 的原始激光底盘安全点云（无论位姿是否收敛均持续更新，剔除 r < 0.32m 自身噪声）
                    r_all = np.hypot(bx, by)
                    ext = r_all >= SA_RAW_SELF_R
                    bx_e, by_e, r_e = bx[ext], by[ext], r_all[ext]
                    intrusion_hits = int(np.sum(r_e < SA_RAW_INTRUSION_M))
                    raw_min = float(np.min(r_e)) if len(r_e) >= 3 else math.inf
                    det = detect_opponent_from_scan(self.arena, pose, bx, by) if pose is not None else None
                    with self.lock:
                        self._raw_base_pts = (bx_e, by_e)
                        self._raw_min_r = raw_min
                        if intrusion_hits >= 5:
                            self._raw_intrusion_frames += 1
                        else:
                            self._raw_intrusion_frames = 0
                        if det is not None:
                            ox, oy, hits = det
                            if (
                                self.lidar_opp_xy is not None
                                and now - self.lidar_opp_at < 0.8
                                and math.hypot(ox - self.lidar_opp_xy[0], oy - self.lidar_opp_xy[1]) < 0.55
                            ):
                                sx = 0.5 * self.lidar_opp_xy[0] + 0.5 * ox
                                sy = 0.5 * self.lidar_opp_xy[1] + 0.5 * oy
                            else:
                                sx, sy = ox, oy
                            dist_now = math.hypot(sx - pose[0], sy - pose[1])
                            if self._prev_opp_dist is not None and 0.04 <= now - self._prev_opp_at <= 0.6:
                                raw_vc = (self._prev_opp_dist - dist_now) / (now - self._prev_opp_at)
                                self.lidar_opp_v_close = 0.6 * self.lidar_opp_v_close + 0.4 * raw_vc
                            else:
                                self.lidar_opp_v_close = 0.0
                            self._prev_opp_dist = dist_now
                            self._prev_opp_at = now
                            self.lidar_opp_xy = (sx, sy)
                            self.lidar_opp_hits = hits
                            self.lidar_opp_at = now

    def _on_diagnostics(self, msg: DiagnosticArray):
        for s in msg.status:
            if s.name == "AlohaMini Host state bridge":
                lvl = int(s.level[0]) if isinstance(s.level, bytes) else int(s.level)
                vals = {kv.key: kv.value for kv in s.values}
                fault = vals.get("command_fault", "") or (s.message if lvl >= 2 else "")
                try:
                    obs_age = float(vals.get("observation_age_sec", "inf"))
                except Exception:
                    obs_age = math.inf
                lift_ready = vals.get("lift_command_ready") == "true"
                with self.lock:
                    self.bridge_level = lvl
                    self.bridge_msg = s.message
                    self.actuator_enabled = vals.get("command_enabled") == "true"
                    self.stop_pending = vals.get("stop_pending") == "true"
                    self.bridge_fault = fault
                    self.host_idle = vals.get("host_control_idle") == "true"
                    self.bridge_obs_age = obs_age
                    self.bridge_lift_ready = lift_ready

    def _on_joint_states(self, msg: JointState):
        if not msg.name or len(msg.name) != len(msg.position):
            return
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                if math.isfinite(pos):
                    self.joint_positions[name] = float(pos)

    def _on_state_json(self, msg: String):
        now = time.monotonic()
        try:
            d = json.loads(msg.data)
            motors = d.get("_motor_feedback", {}).get("motors", {})
            if not isinstance(motors, dict) or not motors:
                return
            with self.lock:
                my_p = self.local_pose
                opp_xy = (
                    self.lidar_opp_xy
                    if self.standalone
                    else (
                        self.peer_pose_ros[:2]
                        if (self.peer_pose_ros is not None and now - self.peer_pose_ros_at < 0.8)
                        else (self.peer_pose_udp[:2] if self.peer_pose_udp is not None else None)
                    )
                )
                in_fight = self.phase == "FIGHTING"
                in_combo = self.standalone or self.combat_state == "combo"
            in_range = (
                in_fight
                and in_combo
                and my_p is not None
                and opp_xy is not None
                and math.dist(my_p[:2], opp_xy) <= 1.15
            )
            hit_kind = self.impact_det.update(motors, now, in_combat_range=in_range)
            if hit_kind is not None:
                with self.lock:
                    self.last_impact_at = now
                    self.last_impact_kind = hit_kind
                    self.impact_count += 1
                    self._impact_seq += 1
            if now - self._last_volt_at >= 0.5:
                self._last_volt_at = now
                volts = [
                    m.get("voltage_raw", 0) / 10.0
                    for m in motors.values()
                    if isinstance(m, dict) and m.get("voltage_raw", 0) > 10
                ]
                if volts:
                    with self.lock:
                        self.battery_v = round(min(volts), 1)
        except Exception:
            pass

    def _on_safe_vel(self, msg: Twist):
        with self.lock:
            self.safe_speed = math.hypot(msg.linear.x, msg.linear.y)
            self.safe_at = time.monotonic()

    # ---------------- 底盘与双臂动作下发 ----------------
    def _send_vel(self, vel: BodyVelocity):
        m = Twist()
        m.linear.x = float(vel.x_m_s)
        m.linear.y = float(vel.y_m_s)
        m.angular.z = float(vel.yaw_rad_s)
        self.cmd_pub.publish(m)

    def _arms_ready(self) -> bool:
        return (
            self.arms_enabled
            and self.right_arm.server_is_ready()
            and self.left_arm.server_is_ready()
        )

    def _arm_start_snapshot(self, joint_names: tuple[str, ...]) -> list[float] | None:
        with self.lock:
            if all(j in self.joint_positions for j in joint_names):
                return [self.joint_positions[j] for j in joint_names]
        return None

    def _set_arms(self, sword_pose: str, shield_pose: str, duration_s: float = 0.65, *, force: bool = False):
        if not self._arms_ready():
            return
        if not force and self._last_arms == (sword_pose, shield_pose):
            return
        self._last_arms = (sword_pose, shield_pose)
        self.impact_det.notify_arm_command(time.monotonic())
        if SWORD_HAND.get(self.robot_id, "right") == "left":
            left_t = LEFT_SWORD_POSES[sword_pose]
            right_t = RIGHT_SHIELD_POSES[shield_pose]
        else:
            right_t = RIGHT_ARM_POSES[sword_pose]
            left_t = LEFT_ARM_POSES[shield_pose]
            if shield_pose != "REST":
                roll_off = LEFT_SHIELD_ROLL_OFFSET.get(self.robot_id, 0.0)
                if roll_off != 0.0:
                    left_t = (*left_t[:5], left_t[5] + roll_off)
        r_start = self._arm_start_snapshot(RIGHT_ARM_JOINTS)
        l_start = self._arm_start_snapshot(LEFT_ARM_JOINTS)
        self.right_arm.send_goal_async(_arm_goal(RIGHT_ARM_JOINTS, right_t, duration_s, start_positions=r_start))
        self.left_arm.send_goal_async(_arm_goal(LEFT_ARM_JOINTS, left_t, duration_s, start_positions=l_start))
        self.arm_commands += 1

    def _local_disable_now(self):
        """并发下发零速与 arbiter/bridge 双重禁用（非阻塞，< 15 ms 生效）。"""
        self.smoothed_vel = STOP
        self._send_vel(STOP)
        req = SetBool.Request(data=False)
        futs = []
        if self.arbiter_cli.service_is_ready():
            futs.append(self.arbiter_cli.call_async(req))
        if self.actuator_cli.service_is_ready():
            futs.append(self.actuator_cli.call_async(req))
        self._stop_futs = futs

    def _local_enable_now(self):
        req = SetBool.Request(data=True)
        futs = []
        if self.actuator_cli.service_is_ready():
            futs.append(self.actuator_cli.call_async(req))
        if self.arbiter_cli.service_is_ready():
            futs.append(self.arbiter_cli.call_async(req))
        self._arm_futs = futs
        self._arm_req_sent_at = time.monotonic()

    def _publish_initial_pose(self, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(pose[0])
        msg.pose.pose.position.y = float(pose[1])
        msg.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        msg.pose.covariance[0] = 0.04
        msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = 0.02
        self.initpose_pub.publish(msg)
        if self.amcl_update_cli.service_is_ready():
            for _ in range(6):
                self.amcl_update_cli.call_async(Empty.Request())

    # ---------------- UDP 通信 ----------------
    def _new_ev_id(self) -> int:
        return int(time.time() * 1000) * 10 + (1 if self.robot_id == A else 2)

    def _udp_send(self, payload: dict, *, broadcast: bool = False):
        if self.sock is None:
            return
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        sent: set[str] = set()
        if self.peer_ip:
            sent.add(self.peer_ip)
            try:
                self.sock.sendto(raw, (self.peer_ip, self.udp_port))
            except OSError:
                pass
        if broadcast or not self.peer_ip:
            for dst in ("255.255.255.255", self._subnet_bcast):
                if dst and dst not in sent:
                    sent.add(dst)
                    try:
                        self.sock.sendto(raw, (dst, self.udp_port))
                    except OSError:
                        pass

    def _broadcast_sa_event(self, payload: dict, *, burst_s: float = 0.40, immediate: int = 5):
        """单机纯雷达模式极轻量起停同步广播（零心跳依赖，断网静默跳过）。"""
        if not self._subnet_bcast:
            self._subnet_bcast = _detect_subnet_broadcast()
        for _ in range(immediate):
            self._udp_send(payload, broadcast=True)
        now = time.monotonic()
        self._sa_tx_burst = (dict(payload), now + burst_s, now + 0.05)

    def _broadcast_sa_stop(self, kind: str, reason: str):
        pkt = {
            "t": "sa_stop",
            "rid": self.robot_id,
            "ev_id": self._new_ev_id(),
            "kind": kind,
            "reason": reason,
        }
        self._broadcast_sa_event(pkt, burst_s=0.45, immediate=6)

    def _drain_udp(self, now: float):
        if self.sock is None:
            return
        for _ in range(64):
            try:
                data, addr = self.sock.recvfrom(8192)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            rid = msg.get("rid")
            if rid != self.peer_id:
                continue
            self.peer_ip = addr[0]
            mtype = msg.get("t")
            if self.standalone:
                # 雷达自主模式：仅处理极轻量「同步起跑 / 同步停机」事件，绝不依赖心跳
                if mtype == "sa_start":
                    ev_id = int(msg.get("ev_id", 0))
                    if ev_id and ev_id != self._last_sa_start_id:
                        self._last_sa_start_id = ev_id
                        cd = float(msg.get("cd", COUNTDOWN_S))
                        self._on_peer_sa_start(cd)
                elif mtype == "sa_stop":
                    ev_id = int(msg.get("ev_id", 0))
                    if ev_id and ev_id != self._last_sa_stop_id:
                        self._last_sa_stop_id = ev_id
                        self._on_peer_sa_stop(str(msg.get("kind", "estop")), str(msg.get("reason", "对端停止")))
                elif mtype == "estop" and self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "STOWING"):
                    self._enter_estop(f"收到 {self.peer_id} 联动急停信号", broadcast_peer=False)
                continue
            self.peer_rx_at = now
            if mtype == "estop":
                self._enter_estop(f"收到 {self.peer_id} 广播急停信号", broadcast_peer=False)
            elif mtype == "reloc_data":
                self._on_peer_reloc_data(msg)
            elif mtype == "reloc_result":
                self._on_reloc_result(msg)
            elif mtype == "sync":
                self._on_peer_sync(msg, now)

    def _start_standalone_countdown(self, cd_s: float, event_msg: str) -> tuple[bool, str]:
        with self.lock:
            if self.bridge_level != 0 or self.bridge_fault:
                return False, f"桥接未就绪: {self.bridge_msg}"
            if 0.0 < self.battery_v < SA_MIN_START_VOLT:
                return False, f"电池电压过低({self.battery_v:.1f}V < {SA_MIN_START_VOLT:.1f}V)，请先充电"
            if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "STOWING"):
                return True, "已在同步博弈中"
            need_reloc = self.fit_pct < 75.0 or self.local_pose is None
        if need_reloc:
            ok, msg = self._do_standalone_reloc()
            if not ok:
                return False, msg
        now = time.monotonic()
        with self.lock:
            if self.fit_pct < 70.0 or self.local_pose is None:
                return False, f"围栏定位拟合不足({self.fit_pct:.0f}% < 70%)，请确认机器在 3×3 围栏内"
            if self._raw_intrusion_frames >= 2:
                return False, "激光检测到贴身障碍(<0.42m)，请清空车周后再开战"
            self.error_msg = ""
            self.local_ready = True
            self.match_id += 1
            self.phase = "COUNTDOWN"
            self.phase_since = now
            self.countdown_end = now + max(0.3, min(3.5, cd_s))
            self.clash_count = 0
            self._sa_attack_count = 0
            self._sa_block_count = 0
            self.scores = {A: 0, B: 0}
            self.smoothed_vel = STOP
            self.stall_det.reset()
            self.escape_until = -math.inf
            self._last_arms = (None, None)
            self._fit_low_since = -math.inf
            self._volt_low_since = -math.inf
            self._opp_lost_since = -math.inf
            self._opp_still_xy = None
            self._opp_still_since = -math.inf
            self.safety_guard = "6层硬安全护盾已激活"
            self._sa_state = "orbit"
            self._sa_state_since = now
            self._sa_rng = random.Random(hash((self.robot_id, time.time_ns())))
            # 刻意让两车初始步法/绕向不镜像（B 主动斜切压迫，A 定步/折线换位防反）
            self._sa_orbit_dir = self._sa_rng.choice([-1.0, 1.0])
            self._sa_feint_side = self._sa_rng.choice([-1.0, 1.0])
            self._sa_footwork = "flank_cut" if self.robot_id == B else "bait_pause"
            self._sa_footwork_until = now + self._sa_rng.uniform(0.9, 1.4)
            self._sa_anchor_xy = None
            self.last_event = event_msg
        return True, "已启动双车同步倒计时"

    def _on_peer_sa_start(self, cd_s: float):
        if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "STOWING"):
            return
        ok, msg = self._start_standalone_countdown(
            cd_s, f"收到 {self.peer_id} 同步开战指令：{cd_s:.1f}s 后双车同步开打！"
        )
        if not ok:
            with self.lock:
                self.error_msg = msg
                self.last_event = f"无法响应同步开战：{msg}"
            self._broadcast_sa_stop("cancel", f"{self.robot_id} {msg}")

    def _on_peer_sa_stop(self, kind: str, reason: str):
        now = time.monotonic()
        if kind == "cancel":
            with self.lock:
                if self.phase == "COUNTDOWN":
                    self.local_ready = False
                    self.phase = "IDLE"
                    self.last_event = f"双车同步中止：{reason}"
                    self.error_msg = reason
        elif kind == "finish":
            with self.lock:
                if self.phase in ("ARMING", "RAISING", "FIGHTING"):
                    self.phase = "STOWING"
                    self.phase_since = now
                    self.smoothed_vel = STOP
                    self.last_event = f"对端已完赛停机（{reason}），本机同步收臂停机"
                    need_stow = True
                else:
                    need_stow = False
            if need_stow:
                self._send_vel(STOP)
                self._set_arms("REST", "REST", 1.5, force=True)
        else:  # estop
            if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "STOWING"):
                self._enter_estop(f"联动急停({self.peer_id}): {reason}", broadcast_peer=False)

    def _on_peer_reloc_data(self, msg: dict):
        req_id = int(msg.get("req_id", 0))
        self._reloc_peer_data = (
            req_id,
            [tuple(m) for m in msg.get("modes", [])],
            (np.array(msg.get("bx", []), dtype=np.float32), np.array(msg.get("by", []), dtype=np.float32)),
        )
        if req_id > self._reloc_handled_id:
            self._compute_local_reloc_modes(req_id)
        if self.is_master:
            self._try_solve_reloc(req_id)

    def _on_reloc_result(self, msg: dict):
        req_id = int(msg.get("req_id", 0))
        if req_id <= self._reloc_done_id:
            return
        self._reloc_done_id = req_id
        my_pose = msg.get(self.robot_id)
        if my_pose:
            self._publish_initial_pose(tuple(my_pose))
            with self.lock:
                self._reloc_msg = f"重定位完成 (互见 A看B={msg.get('hab')}, B看A={msg.get('hba')})"
                self.last_event = self._reloc_msg
                if self.phase == "LOCALIZING":
                    self.phase = "READY_WAIT" if self.local_ready else "IDLE"

    def _on_peer_sync(self, msg: dict, now: float):
        with self.lock:
            self.peer_ready = bool(msg.get("ready", False))
            self.peer_armed = bool(msg.get("armed", False))
            self.peer_fit_pct = float(msg.get("fit", 0.0))
            self.peer_bridge_ok = bool(msg.get("bridge_ok", False))
            self.peer_duel_online = bool(msg.get("online", False))
            self.peer_battery_v = float(msg.get("volt", 0.0))
            self.peer_phase = str(msg.get("phase", "IDLE"))
            pp = msg.get("pose")
            self.peer_pose_udp = (float(pp[0]), float(pp[1]), float(pp[2])) if pp else None
            im_seq = int(msg.get("im_seq", 0))
            if im_seq > self.peer_impact_seq:
                self.peer_impact_seq = im_seq
                self.peer_impact_kind = str(msg.get("im_kind", ""))
                self.peer_impact_at = now

        req_id = int(msg.get("reloc_req", 0))
        if req_id > self._reloc_handled_id:
            self._compute_local_reloc_modes(req_id)

        # B 车镜像 A 车发来的博弈状态
        if not self.is_master and "match" in msg and msg["match"]:
            self._apply_master_match(msg["match"], now)

    # ---------------- 分布式重定位 ----------------
    def _compute_local_reloc_modes(self, req_id: int):
        self._reloc_handled_id = max(self._reloc_handled_id, req_id)
        self._reloc_req_id = max(self._reloc_req_id, req_id)
        with self.lock:
            scan = self.last_scan
        if scan is None:
            with self.lock:
                self.last_event = "尚未收到本机雷达数据，无法重定位"
            return
        bx, by = scan_to_base_points(scan, stride=1)
        modes = find_pose_modes(self.arena, self.map_data, bx, by, max_modes=4)
        step = max(1, len(bx) // 80)
        bx_s = [round(float(v), 3) for v in bx[::step]]
        by_s = [round(float(v), 3) for v in by[::step]]
        self._reloc_local_data = (req_id, modes, (bx, by))
        payload = {
            "t": "reloc_data",
            "rid": self.robot_id,
            "req_id": req_id,
            "modes": [[round(float(x), 4) for x in m] for m in modes],
            "bx": bx_s,
            "by": by_s,
        }
        for _ in range(3):
            self._udp_send(payload)
        if self.is_master:
            self._try_solve_reloc(req_id)

    def _try_solve_reloc(self, req_id: int):
        if not self.is_master or req_id <= self._reloc_done_id:
            return
        if self._reloc_local_data is None or self._reloc_peer_data is None:
            return
        if self._reloc_local_data[0] != req_id or self._reloc_peer_data[0] != req_id:
            return
        try:
            pa, pb, hab, hba, _, _ = select_consistent_pair(
                self.arena,
                self.map_data,
                self._reloc_local_data[1],
                self._reloc_peer_data[1],
                self._reloc_local_data[2],
                self._reloc_peer_data[2],
            )
        except Exception as exc:
            with self.lock:
                self.last_event = f"全图重定位失败: {exc}"
                if self.phase == "LOCALIZING":
                    self.phase = "IDLE"
                    self.local_ready = False
            return
        self._reloc_done_id = req_id
        self._publish_initial_pose(pa)
        res = {
            "t": "reloc_result",
            "rid": self.robot_id,
            "req_id": req_id,
            A: [round(float(v), 4) for v in pa],
            B: [round(float(v), 4) for v in pb],
            "hab": int(hab),
            "hba": int(hba),
        }
        for _ in range(5):
            self._udp_send(res)
        with self.lock:
            self._reloc_msg = f"双车全图重定位完成 (互见 A看B={hab}, B看A={hba})"
            self.last_event = self._reloc_msg
            if self.phase == "LOCALIZING":
                self.phase = "READY_WAIT" if self.local_ready else "IDLE"

    # ---------------- 外部 HTTP 控制动作 ----------------
    def _do_standalone_reloc(self) -> tuple[bool, str]:
        with self.lock:
            scan = self.last_scan
            cur = self.local_pose
        if scan is None:
            return False, "尚未收到本机激光雷达数据，无法重定位"
        bx, by = scan_to_base_points(scan, stride=1)
        modes = find_pose_modes(self.arena, self.map_data, bx, by, max_modes=4)
        if not modes:
            return False, "未匹配到有效围栏特征，请确认机器在 3×3 围栏内"
        # find_pose_modes 返回 (score, x, y, yaw)
        cand_poses = [(float(m[1]), float(m[2]), float(m[3])) for m in modes]
        if cur is not None and self.fit_pct >= 65.0:
            best = min(
                cand_poses,
                key=lambda m: math.hypot(m[0] - cur[0], m[1] - cur[1]) + 0.35 * abs(_wrap_angle(m[2] - cur[2])),
            )
        else:
            best = max(cand_poses, key=lambda m: wall_fit_ratio(self.map_data, m, bx, by))
        fit = round(wall_fit_ratio(self.map_data, best, bx, by) * 100.0, 1)
        self._publish_initial_pose(best)
        det = detect_opponent_from_scan(self.arena, best, bx, by)
        now = time.monotonic()
        with self.lock:
            self.local_pose = best
            self.fit_pct = fit
            self.duel_online = True
            self._sa_auto_reloc_done = True
            if det is not None:
                self.lidar_opp_xy = (det[0], det[1])
                self.lidar_opp_hits = det[2]
                self.lidar_opp_at = now
            self.last_event = f"无网单机雷达重定位完成（拟合 {fit:.0f}%，{'已锁定对手' if det else '待搜寻对手'}）"
        return True, self.last_event

    def trigger_reloc(self) -> dict:
        if self.phase in ("ARMING", "RAISING", "FIGHTING", "STOWING"):
            return {"ok": False, "message": "战斗进行中禁止重定位"}
        if self.standalone:
            ok, msg = self._do_standalone_reloc()
            return {"ok": ok, "message": msg}
        self._reloc_req_id = max(self._reloc_req_id, self._reloc_handled_id) + 1
        self._reloc_started_at = time.monotonic()
        with self.lock:
            self.phase = "LOCALIZING"
            self.last_event = "正在执行双车 360° 全图自动重定位..."
        self._compute_local_reloc_modes(self._reloc_req_id)
        return {"ok": True, "message": "已发起双车自动重定位"}

    def trigger_ready(self) -> dict:
        if self.standalone:
            with self.lock:
                if self.phase == "COUNTDOWN":
                    return {"ok": True, "message": "已在双车同步倒计时中"}
            ok, msg = self._start_standalone_countdown(
                COUNTDOWN_S,
                "一键双车同步开战：3 秒倒计时（已通知对端同步启动），请退至围栏外！",
            )
            if ok:
                ev_id = self._new_ev_id()
                self._last_sa_start_id = ev_id
                self._broadcast_sa_event(
                    {"t": "sa_start", "rid": self.robot_id, "ev_id": ev_id, "cd": COUNTDOWN_S},
                    burst_s=0.45,
                    immediate=6,
                )
            return {"ok": ok, "message": msg}
        with self.lock:
            if self.bridge_level != 0 or self.bridge_fault:
                return {"ok": False, "message": f"本机桥接未就绪: {self.bridge_msg}"}
            if self.phase in ("ARMING", "RAISING", "FIGHTING", "STOWING"):
                return {"ok": True, "message": "已在博弈中"}
            self.error_msg = ""
            self.local_ready = True
            need_reloc = self.fit_pct < 75.0 or self.local_pose is None
            if need_reloc:
                self.phase = "LOCALIZING"
                self.last_event = "正在自动重定位，锁定后等待对方点击开始..."
            else:
                self.phase = "READY_WAIT"
                self.last_event = "本机已就绪，等待对方屏幕点击「开始博弈」..."
        if need_reloc:
            self._reloc_req_id = max(self._reloc_req_id, self._reloc_handled_id) + 1
            self._reloc_started_at = time.monotonic()
            self._compute_local_reloc_modes(self._reloc_req_id)
        return {"ok": True, "message": "本机已就绪"}

    def trigger_cancel(self) -> dict:
        was_countdown = False
        with self.lock:
            if self.phase in ("READY_WAIT", "LOCALIZING", "COUNTDOWN", "FINISHED", "ESTOP", "ERROR"):
                was_countdown = self.phase == "COUNTDOWN"
                self.local_ready = False
                self.phase = "IDLE"
                self.last_event = "已取消准备，回到待机状态"
                if self.standalone and was_countdown:
                    pass
                else:
                    return {"ok": True, "message": "已取消"}
        if self.standalone and was_countdown:
            self._broadcast_sa_stop("cancel", f"{self.robot_id} 取消倒计时")
            return {"ok": True, "message": "已同步取消双车倒计时"}
        return self.trigger_estop("用户取消，执行安全急停")

    def trigger_estop(self, reason: str = "屏幕急停按钮触发") -> dict:
        self._enter_estop(reason, broadcast_peer=True)
        return {"ok": True, "message": "已执行双车急停"}

    def set_arms_enabled(self, enabled: bool) -> dict:
        with self.lock:
            self.arms_enabled = bool(enabled)
        return {"ok": True, "arms_enabled": self.arms_enabled}

    def _enter_estop(self, reason: str, *, broadcast_peer: bool):
        self._local_disable_now()
        with self.lock:
            self.local_ready = False
            self.phase = "ESTOP"
            self.last_event = f"【急停】{reason}"
            self.error_msg = reason
            self._last_arms = (None, None)
        if broadcast_peer:
            if self.standalone:
                self._broadcast_sa_stop("estop", reason)
            pkt = {"t": "estop", "rid": self.robot_id, "reason": reason}
            for _ in range(10):
                self._udp_send(pkt, broadcast=True)

    # ---------------- 主从同步与战斗闭环 ----------------
    def _get_poses(self):
        with self.lock:
            pa_or_self = self.local_pose
            peer_p = (
                self.peer_pose_ros
                if time.monotonic() - self.peer_pose_ros_at < 0.8
                else self.peer_pose_udp
            )
        if pa_or_self is None or peer_p is None:
            return None
        return {self.robot_id: pa_or_self, self.peer_id: peer_p}

    def _apply_master_match(self, m: dict, now: float):
        m_phase = m.get("phase", "IDLE")
        mid = int(m.get("match_id", 0))
        active_phases = ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "STOWING")
        if self.phase == "ESTOP" and mid <= self.match_id:
            return
        # 绝不用旧局非战斗态（IDLE/FINISHED/ESTOP/READY_WAIT）覆盖 B 车本机正在准备/重定位的状态
        if mid <= self.match_id and m_phase not in active_phases and self.phase not in active_phases:
            return
        if mid > self.match_id and m_phase == "COUNTDOWN":
            self.match_id = mid
            self.scores = {A: 0, B: 0}
            self.clash_count = 0
            self.smoothed_vel = STOP
            self.stall_det.reset()
            self.escape_until = -math.inf
            self._last_arms = (None, None)
            self._applied_counter_seq = 0
        if mid != self.match_id:
            return

        prev_phase = self.phase
        self.phase = m_phase
        self.countdown_end = now + float(m.get("cd", 0.0))
        self.combat_state = str(m.get("st", "circle"))
        self.attacker = str(m.get("atk", B))
        self.defender = str(m.get("dfn", A))
        self.duel_angle = float(m.get("ang", 0.0))
        self.feint_side = float(m.get("fs", 1.0))
        self.def_dodge_side = float(m.get("ds", 0.0))
        self.def_lat_filtered = float(m.get("dlf", 0.0))
        self.clash_count = int(m.get("cl", 0))
        sc = m.get("sc")
        if isinstance(sc, dict):
            self.scores = {A: int(sc.get(A, 0)), B: int(sc.get(B, 0))}
        self.bash_until = now + float(m.get("br", 0.0))
        cn = m.get("cn")
        if isinstance(cn, str) and cn in SA_COMBOS:
            self.combo_name = cn
        if "ci" in m:
            self.combo_idx = int(m.get("ci", 0))
        if "aim" in m:
            self._master_aim_ready = bool(m.get("aim", False))
        if isinstance(m.get("fa"), str):
            self.fw_modes[A] = m["fa"]
        if isinstance(m.get("fb"), str):
            self.fw_modes[B] = m["fb"]
        if "da" in m:
            self.fw_dirs[A] = float(m["da"])
        if "db" in m:
            self.fw_dirs[B] = float(m["db"])
        if isinstance(m.get("aa"), list) and len(m["aa"]) == 2:
            self.fw_anchors[A] = (float(m["aa"][0]), float(m["aa"][1]))
        elif "aa" in m and m["aa"] is None:
            self.fw_anchors[A] = None
        if isinstance(m.get("ab"), list) and len(m["ab"]) == 2:
            self.fw_anchors[B] = (float(m["ab"][0]), float(m["ab"][1]))
        elif "ab" in m and m["ab"] is None:
            self.fw_anchors[B] = None
        cp = m.get("cp")
        if isinstance(cp, str) and cp in RIGHT_ARM_POSES:
            self.counter_pose = cp
        ev = m.get("ev")
        if ev:
            self.last_event = ev

        cseq = int(m.get("cseq", 0))
        if cseq > self._applied_counter_seq:
            self._applied_counter_seq = cseq
            if self.robot_id == self.attacker:
                c_pose = self.counter_pose if self.counter_pose in RIGHT_ARM_POSES else "PIERCE_THRUST"
                sh_pose = "SHIELD_WIDE" if c_pose == "SWEEP_LEFT" else "SHIELD_BASH"
                self._set_arms(c_pose, sh_pose, 0.72, force=True)
            else:
                self._set_arms("GUARD", "BLOCK_HIGH", 0.68, force=True)

        if m_phase == "ARMING" and prev_phase != "ARMING":
            self._local_enable_now()
        elif m_phase == "RAISING" and prev_phase != "RAISING":
            self._set_arms("GUARD", "GUARD", 1.5, force=True)
        elif m_phase == "STOWING" and prev_phase != "STOWING":
            self._send_vel(STOP)
            self.smoothed_vel = STOP
            self._set_arms("REST", "REST", 1.5, force=True)
        elif m_phase in ("FINISHED", "IDLE", "ERROR") and prev_phase in (
            "ARMING", "RAISING", "FIGHTING", "STOWING"
        ):
            self._local_disable_now()
            self.local_ready = False

    def _pick_asymmetric_footwork(self, poses: dict, now: float):
        """为攻防两车分配互不镜像的独立步法（打破双车同轴镜像平移）。"""
        ux, uy = math.cos(self.duel_angle), math.sin(self.duel_angle)
        lx, ly = -uy, ux
        self.fw_modes[self.attacker] = self._rng.choice(["flank_cut", "press_stalk", "angle_shift"])
        self.fw_modes[self.defender] = self._rng.choice(["hold_bait", "angle_shift", "hold_bait", "flank_cut"])
        self.fw_dirs[self.attacker] = self._rng.choice([-1.0, 1.0])
        self.fw_dirs[self.defender] = self._rng.choice([-1.0, 1.0])
        for rid in (A, B):
            p = poses[rid]
            to_mid_x, to_mid_y = self.mid[0] - p[0], self.mid[1] - p[1]
            open_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
            if self._rng.random() < 0.30:
                open_side *= -1.0
            sign = 1.0 if rid == self.defender else -1.0
            self.fw_anchors[rid] = (
                self.mid[0] + sign * self._rng.uniform(0.45, 0.56) * ux + open_side * self._rng.uniform(0.28, 0.44) * lx,
                self.mid[1] + sign * self._rng.uniform(0.45, 0.56) * uy + open_side * self._rng.uniform(0.28, 0.44) * ly,
            )
        self.fw_until = now + self._rng.uniform(0.85, 1.35)

    def _compute_and_drive_local(self, now: float, dt: float):
        poses = self._get_poses()
        if poses is None:
            self._send_vel(STOP)
            return

        p_atk, p_def = poses[self.attacker], poses[self.defender]
        dist = math.dist(p_atk[:2], p_def[:2])
        ux, uy = math.cos(self.duel_angle), math.sin(self.duel_angle)
        lx, ly = -uy, ux
        atk_ax = (p_atk[0] - self.mid[0]) * ux + (p_atk[1] - self.mid[1]) * uy
        atk_lat = (p_atk[0] - self.mid[0]) * lx + (p_atk[1] - self.mid[1]) * ly
        def_ax = (p_def[0] - self.mid[0]) * ux + (p_def[1] - self.mid[1]) * uy

        yaw_to_peer = {
            A: math.atan2(poses[B][1] - poses[A][1], poses[B][0] - poses[A][0]),
            B: math.atan2(poses[A][1] - poses[B][1], poses[A][0] - poses[B][0]),
        }
        my_pose = poses[self.robot_id]
        peer_pose = poses[self.peer_id]
        yaw_err_deg = abs(math.degrees(_wrap_angle(yaw_to_peer[self.robot_id] - my_pose[2])))
        wall_clear = _wall_clearance(self.arena, my_pose[:2])
        st = self.combat_state
        is_atk = self.robot_id == self.attacker

        # 实时对峙点作为参考，防止两车一起偏移中心后无法近身
        cx = 0.5 * (p_atk[0] + p_def[0])
        cy = 0.5 * (p_atk[1] + p_def[1])
        # 若对峙中点贴近某面墙，柔和往场地中心回收
        anchor_x = 0.65 * self.mid[0] + 0.35 * cx
        anchor_y = 0.65 * self.mid[1] + 0.35 * cy

        raw_goal: tuple[float, float]
        if st == "approach":
            self._set_arms("GUARD", "GUARD", 0.78)
            raw_goal = (
                anchor_x + (-ENGAGE_DIST / 2.0 if is_atk else ENGAGE_DIST / 2.0) * ux,
                anchor_y + (-ENGAGE_DIST / 2.0 if is_atk else ENGAGE_DIST / 2.0) * uy,
            )
        elif st == "circle":
            if now >= self.bash_until:
                self._set_arms("HIGH_READY" if is_atk else "GUARD", "GUARD", 0.78)
            fw = self.fw_modes.get(self.robot_id, "flank_cut" if is_atk else "hold_bait")
            fdir = self.fw_dirs.get(self.robot_id, 1.0)
            if fw == "hold_bait" and dist <= 1.28:
                # 定步诱招：防守方原地稳住车身只追朝向，彻底告别双车同步镜像平移
                raw_goal = (my_pose[0], my_pose[1])
            elif fw == "angle_shift" and self.fw_anchors.get(self.robot_id) is not None:
                raw_goal = self.fw_anchors[self.robot_id]  # type: ignore[assignment]
            elif fw == "press_stalk":
                sway = 0.12 * math.sin(now * 2.5)
                d_press = 1.06 if is_atk else 1.12
                raw_goal = (
                    peer_pose[0] - d_press * math.cos(yaw_to_peer[self.robot_id]) + sway * lx,
                    peer_pose[1] - d_press * math.sin(yaw_to_peer[self.robot_id]) + sway * ly,
                )
            else:
                d_cut = 1.08 if is_atk else 1.14
                raw_goal = (
                    anchor_x + (-d_cut / 2.0 if is_atk else d_cut / 2.0) * ux + fdir * 0.32 * lx,
                    anchor_y + (-d_cut / 2.0 if is_atk else d_cut / 2.0) * uy + fdir * 0.32 * ly,
                )
        elif st == "combo":
            steps = SA_COMBOS.get(self.combo_name, SA_COMBOS["pierce_lunge"])
            step = steps[min(self.combo_idx, len(steps) - 1)]
            step_dur, sw_pose, sh_pose, combo_d, combo_lat, _, is_hit = step
            dur = max(0.60, step_dur * 0.90)
            if is_atk:
                # 出剑前必须正对对手（<=24°）且在剑距内，绝不歪着身子空挥
                if is_hit and not (getattr(self, "_master_aim_ready", True) and yaw_err_deg <= 24.0 and dist <= 1.24):
                    self._set_arms("HIGH_READY", "GUARD", 0.58)
                else:
                    self._set_arms(sw_pose, sh_pose, dur)
                target_d = combo_d
                # 打击步直对防方中轴（零大侧偏），确保软剑尖真实命中盾心！
                lat = 0.0 if is_hit else combo_lat
                raw_goal = (
                    p_def[0] - target_d * ux + lat * lx,
                    p_def[1] - target_d * uy + lat * ly,
                )
            else:
                if self.def_dodge_side != 0.0 and is_hit:
                    self._set_arms("GUARD", "BLOCK_HIGH", 0.65)
                    raw_goal = (
                        anchor_x + (RETREAT_DIST / 2.0) * ux + self.def_dodge_side * 0.34 * lx,
                        anchor_y + (RETREAT_DIST / 2.0) * uy + self.def_dodge_side * 0.34 * ly,
                    )
                else:
                    # 防方 75% 概率稳住重心正面架盾接剑，不逃跑！
                    blk = (
                        "SHIELD_WIDE"
                        if "SWEEP" in sw_pose
                        else ("BLOCK_HIGH" if "OVERHEAD" in sw_pose else ("BLOCK_RIGHT" if self.feint_side > 0 else "BLOCK_LEFT"))
                    )
                    self._set_arms("GUARD", blk, 0.62)
                    def_d = max(0.95, min(1.02, combo_d))
                    raw_goal = (
                        p_atk[0] + def_d * ux + (0.0 if is_hit else max(-0.22, min(0.22, self.def_lat_filtered))) * lx,
                        p_atk[1] + def_d * uy + (0.0 if is_hit else max(-0.22, min(0.22, self.def_lat_filtered))) * ly,
                    )
        else:  # reset（斜步拉开 + 向场地中心回正）
            if now >= self.bash_until:
                self._set_arms("HIGH_READY" if is_atk else "GUARD", "GUARD", 0.68)
            to_mid_x, to_mid_y = self.mid[0] - my_pose[0], self.mid[1] - my_pose[1]
            open_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
            ax_off = -RETREAT_DIST / 2.0 if is_atk else RETREAT_DIST / 2.0
            raw_goal = (
                anchor_x + ax_off * ux + open_side * 0.28 * lx,
                anchor_y + ax_off * uy + open_side * 0.28 * ly,
            )

        if dist < MIN_SAFE_SEP:
            shift = 0.16 * (-1.0 if is_atk else 1.0)
            raw_goal = (
                anchor_x + ((atk_ax if is_atk else def_ax) + shift) * ux,
                anchor_y + ((atk_ax if is_atk else def_ax) + shift) * uy,
            )

        # 若贴近围栏（< 0.68m），优先向场地开阔中心侧移脱墙，避免死卡墙角
        if wall_clear < 0.68 and st in ("circle", "reset"):
            to_mid_x, to_mid_y = self.mid[0] - my_pose[0], self.mid[1] - my_pose[1]
            lat_sign = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
            raw_goal = (
                0.50 * raw_goal[0] + 0.50 * (self.mid[0] + lat_sign * 0.34 * lx),
                0.50 * raw_goal[1] + 0.50 * (self.mid[1] + lat_sign * 0.34 * ly),
            )

        goal = _clamp_safe_point(self.arena, self.mid, raw_goal, self.wall_margin, max_radius=self.max_orbit_r)
        desired = _body_vel_to_goal(
            my_pose, goal, yaw_to_peer[self.robot_id], self.args.speed, self.args.yaw_speed
        )

        # 硬电子围栏保护
        if not self.arena.path_clear(my_pose[:2], my_pose[:2], self.rail_margin):
            desired = _body_vel_to_goal(
                my_pose, self.mid, yaw_to_peer[self.robot_id], min(0.18, self.args.speed * 0.8), self.args.yaw_speed
            )

        # 堵死/过近脱困
        if now < self.escape_until:
            desired = _escape_velocity(
                self.arena, my_pose, self.mid, yaw_to_peer[self.robot_id],
                self.args.speed, self.args.yaw_speed, self.escape_reason, self.wall_margin,
                peer_xy=peer_pose[:2],
            )
        else:
            cmd_spd = math.hypot(desired.x_m_s, desired.y_m_s)
            safe_spd = self.safe_speed if now - self.safe_at < 0.5 else None
            sr = self.stall_det.update(now, my_pose[:2], cmd_spd, safe_spd)
            if sr is not None:
                self.escape_until = now + ESCAPE_DURATION_S
                self.escape_reason = sr
                desired = _escape_velocity(
                    self.arena, my_pose, self.mid, yaw_to_peer[self.robot_id],
                    self.args.speed, self.args.yaw_speed, sr, self.wall_margin,
                    peer_xy=peer_pose[:2],
                )

        self.smoothed_vel = _ramp_velocity(self.smoothed_vel, desired, dt)
        self._send_vel(self.smoothed_vel)

    def _advance_master_state(self, now: float, dt: float):
        poses = self._get_poses()
        if poses is None:
            return
        p_atk, p_def = poses[self.attacker], poses[self.defender]
        dist = math.dist(p_atk[:2], p_def[:2])
        ux, uy = math.cos(self.duel_angle), math.sin(self.duel_angle)
        lx, ly = -uy, ux
        atk_lat = (p_atk[0] - self.mid[0]) * lx + (p_atk[1] - self.mid[1]) * ly
        def_lat = (p_def[0] - self.mid[0]) * lx + (p_def[1] - self.mid[1]) * ly
        yaw_atk_to_def = math.atan2(p_def[1] - p_atk[1], p_def[0] - p_atk[0])
        yaw_def_to_atk = math.atan2(p_atk[1] - p_def[1], p_atk[0] - p_def[0])
        atk_yaw_err_deg = abs(math.degrees(_wrap_angle(yaw_atk_to_def - p_atk[2])))
        def_shield_err_deg = abs(math.degrees(_wrap_angle(yaw_def_to_atk - p_def[2])))
        lat_mismatch = abs(atk_lat - def_lat)
        self.def_lat_filtered += min(1.0, dt / 0.36) * (atk_lat - self.def_lat_filtered)

        elapsed = now - self.combat_state_since
        if self.combat_state == "approach":
            if dist <= ENGAGE_DIST + 0.14 or elapsed > 4.0:
                self.duel_angle = yaw_atk_to_def
                self.combat_state = "circle"
                self.combat_state_since = now
                self._pick_asymmetric_footwork(poses, now)
                self.last_event = f"进入交锋圈，{self.attacker} 找寻破绽..."

        elif self.combat_state == "circle":
            # 靠墙时主动向开阔区转轴，否则跟踪真实两车连线方向
            wall_min = min(_wall_clearance(self.arena, p_atk[:2]), _wall_clearance(self.arena, p_def[:2]))
            turn_rate = (0.55 if wall_min < 0.72 else 0.28) * self.orbit_dir
            self.duel_angle = _wrap_angle(0.92 * self.duel_angle + 0.08 * yaw_atk_to_def + turn_rate * dt)
            if now >= self.fw_until:
                self._pick_asymmetric_footwork(poses, now)
            if elapsed >= 1.15 and dist <= 1.75:
                pool = SA_COMBO_POOL.get(self.attacker, list(SA_COMBOS.keys()))
                choices = [c for c in pool if c != self.combo_name] or pool
                self.combo_name = self._rng.choice(choices)
                self.combo_idx = 0
                self.combat_state = "combo"
                self.combat_state_since = now
                self.combo_step_since = now
                self.aim_wait_since = -math.inf
                self._master_aim_ready = False
                self.lunge_start_atk = p_atk[:2]
                self.feint_side = self._rng.choice([-1.0, 1.0])
                use_dodge = (self.clash_count % 4 == 3)
                self.def_dodge_side = -self.feint_side if use_dodge else 0.0
                first_step = SA_COMBOS[self.combo_name][0]
                self.last_event = f"{self.attacker} 发动连招：{first_step[5]}"

        elif self.combat_state == "combo":
            self.duel_angle = yaw_atk_to_def
            steps = SA_COMBOS.get(self.combo_name, SA_COMBOS["pierce_lunge"])
            step = steps[min(self.combo_idx, len(steps) - 1)]
            step_dur, _, _, _, _, label, is_hit = step
            step_elapsed = now - self.combo_step_since

            if not is_hit:
                if step_elapsed >= step_dur:
                    self.combo_idx += 1
                    self.combo_step_since = now
                    self.aim_wait_since = now
                    self._master_aim_ready = False
                    self.lunge_start_atk = p_atk[:2]
            else:
                # 打击步先锁瞄准（<=22° 且距离 <=1.24m，最多等 0.42s 转正），再正式出剑
                if not self._master_aim_ready:
                    if self.aim_wait_since < 0:
                        self.aim_wait_since = now
                    if (atk_yaw_err_deg <= 22.0 and dist <= 1.24) or (now - self.aim_wait_since >= 0.42):
                        self._master_aim_ready = True
                        self.combo_step_since = now
                        self.last_event = f"{self.attacker} {label}（{self.defender} {'侧闪' if self.def_dodge_side != 0.0 else '架盾迎击'}）"
                else:
                    # 真实舵机碰撞信号优先：如果任意一车检测到触盾/击剑载荷突变，提前真实判分
                    local_hit = (now - self.last_impact_at) < 0.35
                    peer_hit = (now - self.peer_impact_at) < 0.35
                    real_shield_hit = (
                        (self.defender == self.robot_id and local_hit and self.last_impact_kind == "shield_block")
                        or (self.defender == self.peer_id and peer_hit and self.peer_impact_kind == "shield_block")
                    )
                    real_any_hit = local_hit or peer_hit
                    lunge_travel = math.dist(self.lunge_start_atk, p_atk[:2]) if self.lunge_start_atk else 0.0
                    min_step_done = step_elapsed >= (0.58 if (real_any_hit and dist <= 1.12) else step_dur)
                    if min_step_done:
                        if self.combo_idx + 1 < len(steps) and not real_shield_hit:
                            self.combo_idx += 1
                            self.combo_step_since = now
                            self.aim_wait_since = now
                            self._master_aim_ready = True
                            nxt = steps[self.combo_idx]
                            self.last_event = f"{self.attacker} 连斩：{nxt[5]}"
                        elif now - self.last_clash_at >= CLASH_COOLDOWN_S:
                            outcome, scorer = evaluate_clash(
                                dist, max(lunge_travel, MIN_LUNGE_TRAVEL_M if real_any_hit else lunge_travel),
                                def_shield_err_deg, lat_mismatch,
                                self.def_dodge_side != 0.0, attacker=self.attacker, defender=self.defender,
                            )
                            if real_shield_hit:
                                outcome, scorer = "盾牌实感接剑！", self.defender
                            elif real_any_hit and outcome == "进攻受阻（未接敌）":
                                outcome, scorer = ("格挡成功", self.defender) if def_shield_err_deg <= 26.0 else ("真实命中！", self.attacker)
                            self.last_clash_at = now
                            if outcome != "进攻受阻（未接敌）":
                                self.clash_count += 1
                                if scorer is not None:
                                    self.scores[scorer] += 1
                            self.last_event = f"第 {self.clash_count} 拍：{outcome}（比分 A {self.scores[A]}:{self.scores[B]} B）"
                            self.streak += 1
                            if real_shield_hit or outcome in ("格挡成功", "主动闪避", "盾牌实感接剑！") or self.streak >= 2:
                                self.attacker, self.defender = self.defender, self.attacker
                                self.duel_angle = _wrap_angle(self.duel_angle + math.pi)
                                self.streak = 0
                                self.bash_until = now + 0.90
                                self.counter_pose = self._rng.choice(COUNTER_POSES)
                                self._sync_counter_seq += 1
                                if self.robot_id == self.attacker:
                                    sh = "SHIELD_WIDE" if self.counter_pose == "SWEEP_LEFT" else "SHIELD_BASH"
                                    self._set_arms(self.counter_pose, sh, 0.72, force=True)
                                else:
                                    self._set_arms("GUARD", "BLOCK_HIGH", 0.68, force=True)
                                self.last_event = f"攻防换权！{self.attacker} 顶盾反击（{self.counter_pose}）"
                            self.combat_state = "reset"
                            self.combat_state_since = now
                            self.orbit_dir *= -1.0

        else:  # reset
            if dist >= ENGAGE_DIST + 0.04 or elapsed > 0.95:
                self.combat_state = "circle"
                self.combat_state_since = now
                self._pick_asymmetric_footwork(poses, now)

        if self.clash_count >= self.target_clashes or now >= self.match_deadline:
            self.phase = "STOWING"
            self.phase_since = now
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            self._set_arms("REST", "REST", 1.5, force=True)
            self.last_event = f"比赛结束！最终比分 A {self.scores[A]} : {self.scores[B]} B，正在安全收臂..."

    def _refresh_standalone_tf_pose(self, now: float):
        """以 50 Hz 连续读取 map->base_link TF（融合 EKF+AMCL，静止和高速运动均持续新鲜）。"""
        if self.tf_buf is None:
            return
        try:
            tf = self.tf_buf.lookup_transform("map", "base_link", RosTime())
        except TransformException:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = _yaw_of(q)
        if not all(math.isfinite(v) for v in (t.x, t.y, yaw)):
            return
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
        age_s = (now_ns - stamp_ns) / 1e9
        if age_s > 1.2:
            return
        with self.lock:
            self.local_pose = (float(t.x), float(t.y), float(yaw))
            self.status_rx_at = now
            self.duel_online = True

    def _tick_standalone(self, now: float, dt: float):
        """100% 雷达自主博弈主循环（零 Wi-Fi 心跳依赖 + 一键同步起停 + 6 层硬安全护盾）。"""
        self._refresh_standalone_tf_pose(now)
        # 推进极轻量起停事件的短突发补发（0.4s @ 20Hz，防办公 Wi-Fi 单包丢包）
        if self._sa_tx_burst is not None:
            payload, until_t, next_t = self._sa_tx_burst
            if now >= until_t:
                self._sa_tx_burst = None
            elif now >= next_t:
                if payload.get("t") == "sa_start" and self.phase == "COUNTDOWN":
                    payload["cd"] = max(0.2, round(self.countdown_end - now, 2))
                self._udp_send(payload, broadcast=True)
                self._sa_tx_burst = (payload, until_t, now + 0.05)

        # 启动后首次收到雷达扫描时自动做一次单车重定位，开屏即绿
        if not self._sa_auto_reloc_done and self.last_scan is not None and self.phase == "IDLE":
            self._do_standalone_reloc()

        # ---------- Layer 3: 全程实时硬安全看门狗 ----------
        if self.phase in ("ARMING", "RAISING", "FIGHTING", "STOWING"):
            if self.bridge_fault:
                self._enter_estop(f"{self.robot_id} 桥接故障: {self.bridge_fault}", broadcast_peer=True)
                return
            if now - self.scan_rx_at > SA_SCAN_TIMEOUT_S:
                self._enter_estop(f"激光雷达数据中断(>{SA_SCAN_TIMEOUT_S:.2f}s)，安全急停", broadcast_peer=True)
                return
            if now - self.status_rx_at > SA_POSE_TIMEOUT_S:
                self._enter_estop(f"AMCL 定位超时(>{SA_POSE_TIMEOUT_S:.2f}s)，安全急停", broadcast_peer=True)
                return
            # 360° 原始激光紧急贴身入侵保护（完全不依赖 AMCL，防人手/人腿/贴死碰撞）
            if self.phase == "FIGHTING" and self._raw_intrusion_frames >= 2:
                self._enter_estop(f"激光检测到贴身障碍(<{SA_RAW_INTRUSION_M:.2f}m)，紧急停机", broadcast_peer=True)
                return
            # AMCL 围栏定位漂移保护（防止定位跑偏后把围栏墙误认对手或退撞围栏）
            if self.phase == "FIGHTING":
                if self.fit_pct < SA_MIN_FIT_PCT:
                    if self._fit_low_since < 0:
                        self._fit_low_since = now
                    elif now - self._fit_low_since >= SA_FIT_DRIFT_GRACE_S:
                        self._enter_estop(
                            f"定位漂移(拟合 {self.fit_pct:.0f}% < {SA_MIN_FIT_PCT:.0f}%)，已急停，请重新定位",
                            broadcast_peer=True,
                        )
                        return
                else:
                    self._fit_low_since = -math.inf
                # 低电压过放保护：电压持续低于 10.3V 自动安全收臂停机
                if 0.0 < self.battery_v < SA_MIN_RUN_VOLT:
                    if self._volt_low_since < 0:
                        self._volt_low_since = now
                    elif now - self._volt_low_since >= 1.5:
                        self.phase = "STOWING"
                        self.phase_since = now
                        self.smoothed_vel = STOP
                        self._send_vel(STOP)
                        self._set_arms("REST", "REST", 1.5, force=True)
                        self.last_event = f"电量过低({self.battery_v:.1f}V)，自动安全收臂停机！"
                        self._broadcast_sa_stop("finish", f"{self.robot_id} 电量过低")
                        return
                else:
                    self._volt_low_since = -math.inf

        if self.phase == "COUNTDOWN":
            if now >= self.countdown_end:
                if self.local_pose is None or self.fit_pct < 65.0:
                    self._enter_estop("开战前定位失效或拟合不足，已中止", broadcast_peer=False)
                    return
                if self._raw_intrusion_frames >= 2:
                    self._enter_estop("开战前检测到贴身障碍(<0.42m)，已中止", broadcast_peer=False)
                    return
                self.phase = "ARMING"
                self.phase_since = now
                self.last_event = "正在使能本机底盘与双臂..."
                self._local_enable_now()

        elif self.phase == "ARMING":
            self._send_vel(STOP)
            if self.actuator_enabled:
                self.phase = "RAISING"
                self.phase_since = now
                self._set_arms("GUARD", "GUARD", 1.35, force=True)
                self.last_event = "亮剑举盾起手！准备交锋"
            elif now - self.phase_since > 4.0:
                self._enter_estop("底盘/双臂使能超时", broadcast_peer=False)

        elif self.phase == "RAISING":
            self._send_vel(STOP)
            if now - self.phase_since >= 1.45:
                self.phase = "FIGHTING"
                self.phase_since = now
                self.match_deadline = now + float(self.args.duration)
                self._sa_state = "orbit"
                self._sa_state_since = now
                # 错开攻防节奏：B 车 1.0s 率先发难，A 车先定步迎击接盾反打，形成你来我往的错峰回合
                self._sa_next_attack_at = now + (1.0 if self.robot_id == B else 2.6)
                self._sa_footwork = "flank_cut" if self.robot_id == B else "bait_pause"
                self._sa_footwork_until = now + self._sa_rng.uniform(0.8, 1.3)
                self._sa_anchor_xy = None
                self.combat_state = "circle"
                self.last_event = "无网纯雷达自主交锋开始（异构步法 + 5套连招 + 6层安全盾）！"

        elif self.phase == "FIGHTING":
            if not self.actuator_enabled:
                self._send_vel(STOP)
                self.smoothed_vel = STOP
                if now - self._arm_req_sent_at > 1.5:
                    self._local_enable_now()
                return
            self._tick_standalone_combat(now, dt)

        elif self.phase == "STOWING":
            self._send_vel(STOP)
            if now - self.phase_since >= 1.65:
                self._local_disable_now()
                self.local_ready = False
                self.phase = "FINISHED"
                self.phase_since = now
                self.last_event = f"完赛！共交锋 {self.clash_count} 回合（进攻 {self._sa_attack_count} / 盾挡 {self._sa_block_count}）"

    def _tick_standalone_combat(self, now: float, dt: float):
        with self.lock:
            my_pose = self.local_pose
            opp_xy = self.lidar_opp_xy
            opp_age = now - self.lidar_opp_at
            v_close = self.lidar_opp_v_close
            raw_pts = self._raw_base_pts
            raw_min_r = self._raw_min_r

        if my_pose is None or opp_xy is None or opp_age > LIDAR_OPP_STALE_S:
            self.smoothed_vel = _ramp_velocity(self.smoothed_vel, STOP, dt)
            self._send_vel(STOP)
            self._set_arms("GUARD", "GUARD", 0.70)
            self.combat_state = "idle"
            self.safety_guard = "目标失锁·底盘已刹停"
            if self._opp_lost_since < 0:
                self._opp_lost_since = now
            elif now - self._opp_lost_since >= SA_OPP_LOST_FINISH_S:
                self.phase = "STOWING"
                self.phase_since = now
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._set_arms("REST", "REST", 1.5, force=True)
                self.last_event = "长时间未检测到对手，自动安全收臂结束"
                self._broadcast_sa_stop("finish", "对手失锁")
                return
            self.last_event = "雷达目标失锁，底盘已停稳戒备（请确保对手在 3×3 围栏内）..."
            return
        self._opp_lost_since = -math.inf

        # 纯雷达断网兜底：即使完全断网，若对手连续 4.2s 位移 < 5.5cm（说明对端已停机），本机自动安全收臂停机
        if self._opp_still_xy is None or math.dist(opp_xy, self._opp_still_xy) > SA_OPP_STILL_RADIUS_M:
            self._opp_still_xy = opp_xy
            self._opp_still_since = now
        elif now - self._opp_still_since >= SA_OPP_STILL_STOP_S and now - self.phase_since >= 4.5:
            self.phase = "STOWING"
            self.phase_since = now
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            self._set_arms("REST", "REST", 1.5, force=True)
            self.last_event = "雷达检测到对手已停止移动，本机自动安全收臂停机"
            self._broadcast_sa_stop("finish", "对手已静止")
            return

        dx = opp_xy[0] - my_pose[0]
        dy = opp_xy[1] - my_pose[1]
        dist = math.hypot(dx, dy)
        yaw_to_opp = math.atan2(dy, dx)
        yaw_err_deg = abs(math.degrees(_wrap_angle(yaw_to_opp - my_pose[2])))
        wall_clear = _wall_clearance(self.arena, my_pose[:2])
        # Layer 4: 机械臂挥剑安全联锁（仅对准对手 + 安全剑距 + 无贴身障/墙时允许出剑或顶盾）
        arm_attack_safe = (
            opp_age < 0.6
            and yaw_err_deg <= 42.0
            and SA_TOO_CLOSE_M <= dist <= 1.48
            and wall_clear >= 0.40
            and raw_min_r >= 0.44
        )

        # 对决轴：从本车指向对手
        ux, uy = (dx / max(1e-4, dist)), (dy / max(1e-4, dist))
        lx, ly = -uy, ux  # 左侧单位向量
        opp_lat_rel = (opp_xy[0] - self.mid[0]) * lx + (opp_xy[1] - self.mid[1]) * ly
        elapsed = now - self._sa_state_since
        rng = self._sa_rng

        # ---------- 异构双人格 5 套多段连招状态机 ----------
        st = self._sa_state
        combo_target_d: float | None = None
        combo_lat_off: float = 0.0

        if st == "orbit":
            self.combat_state = "circle"
            # 随机切换非镜像游走步法（打破双车镜像平移）
            if now >= self._sa_footwork_until:
                if self.robot_id == B:
                    # B 车（重剑压迫型）：斜切包抄 / 压迫紧逼 / 突然换向折切
                    self._sa_footwork = rng.choice(["flank_cut", "press_stalk", "angle_step", "flank_cut"])
                else:
                    # A 车（灵巧剑盾大师）：定步诱招 / 场中折线换位 / 弧线绕切
                    self._sa_footwork = rng.choice(["bait_pause", "angle_step", "flank_cut", "bait_pause"])
                self._sa_orbit_dir = rng.choice([-1.0, 1.0])
                self._sa_footwork_until = now + rng.uniform(0.75, 1.45)
                # 折线换位以 3×3 场地开阔区为锚点（绝不与对手镜像绑定！）
                to_mid_x = self.mid[0] - my_pose[0]
                to_mid_y = self.mid[1] - my_pose[1]
                open_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
                if rng.random() < 0.35:
                    open_side *= -1.0
                self._sa_anchor_xy = (
                    opp_xy[0] - rng.uniform(1.00, 1.18) * ux + open_side * rng.uniform(0.32, 0.50) * lx,
                    opp_xy[1] - rng.uniform(1.00, 1.18) * uy + open_side * rng.uniform(0.32, 0.50) * ly,
                )

            shield_hit_now = (now - self.last_impact_at) < 0.35 and self.last_impact_kind == "shield_block"
            incoming = shield_hit_now or (v_close > 0.10 and dist < 1.32) or (dist < 1.00 and v_close > 0.02)
            if incoming and now - self.last_clash_at > 2.2:
                self._sa_state = "block"
                self._sa_state_since = now
                self._sa_block_pose = "BLOCK_LEFT" if opp_lat_rel > 0.06 else ("BLOCK_RIGHT" if opp_lat_rel < -0.06 else "BLOCK_HIGH")
                self._set_arms("GUARD", self._sa_block_pose, 0.58, force=True)
                self.last_event = (
                    f"🛡️ 盾牌实感接剑（{dist:.2f}m）！稳住重心反压！"
                    if shield_hit_now
                    else f"侦测对手突进（{dist:.2f}m），稳住重心举盾正面硬接！"
                )
            elif now >= self._sa_next_attack_at and dist <= 1.85:
                pool = SA_COMBO_POOL.get(self.robot_id, list(SA_COMBOS.keys()))
                # 避免连续两回合用完全同一套连招
                choices = [c for c in pool if c != self._sa_combo_name] or pool
                self._sa_combo_name = rng.choice(choices)
                self._sa_combo_idx = 0
                self._sa_state = "combo"
                self._sa_state_since = now
                self._sa_combo_step_since = now
                step = SA_COMBOS[self._sa_combo_name][0]
                self._set_arms(step[1], step[2], max(0.65, step[0] * 0.92), force=True)
                self.last_event = f"发动连招：{step[5]}"

        elif st == "combo":
            steps = SA_COMBOS[self._sa_combo_name]
            step = steps[min(self._sa_combo_idx, len(steps) - 1)]
            step_dur, sw_pose, sh_pose, combo_target_d, combo_lat_off, label, is_hit = step
            self.combat_state = "lunge" if is_hit else "feint_1"
            if is_hit and not arm_attack_safe:
                self._set_arms("GUARD", "GUARD", 0.65)
            if now - self._sa_combo_step_since >= step_dur:
                self._sa_combo_idx += 1
                if self._sa_combo_idx < len(steps):
                    self._sa_combo_step_since = now
                    nxt = steps[self._sa_combo_idx]
                    n_dur, n_sw, n_sh, _, _, n_label, n_hit = nxt
                    if n_hit and not arm_attack_safe:
                        self._set_arms("GUARD", "GUARD", 0.65, force=True)
                        self.last_event = f"安全联锁抑制出剑（距 {dist:.2f}m / 偏角 {yaw_err_deg:.0f}°）"
                    else:
                        self._set_arms(n_sw, n_sh, max(0.65, n_dur * 0.92), force=True)
                        self.last_event = f"{n_label}（车距 {dist:.2f}m）"
                else:
                    self.clash_count += 1
                    self._sa_attack_count += 1
                    self.scores[self.robot_id] = self._sa_attack_count
                    self.scores[self.peer_id] = self._sa_block_count
                    self.last_clash_at = now
                    self._sa_state = "reset"
                    self._sa_state_since = now
                    self._sa_orbit_dir = rng.choice([-1.0, 1.0])
                    # 错峰节奏：B 更高频强攻，A 略缓以形成攻防轮转
                    self._sa_next_attack_at = now + (
                        rng.uniform(1.4, 2.4) if self.robot_id == B else rng.uniform(2.0, 3.2)
                    )
                    self.last_event = f"第 {self.clash_count}/{self.target_clashes} 回合连招完成，斜步脱出！"

        elif st == "block":
            self.combat_state = "clash"
            self._set_arms("GUARD", self._sa_block_pose, 0.65)
            if elapsed >= 0.72:
                self._sa_state = "counter"
                self._sa_state_since = now
                self._sa_counter_pose = rng.choice(["PIERCE_THRUST", "OVERHEAD_CLEAVE", "SWEEP_LEFT", "LOW_UPPERCUT"])
                sh = "SHIELD_WIDE" if self._sa_counter_pose == "SWEEP_LEFT" else "SHIELD_BASH"
                if arm_attack_safe:
                    self._set_arms(self._sa_counter_pose, sh, 0.72, force=True)
                    self.last_event = f"盾牌稳稳架住来剑！顶盾防反（{self._sa_counter_pose}）！"
                else:
                    self._set_arms("GUARD", "BLOCK_HIGH", 0.65, force=True)
                    self.last_event = "盾牌架住来剑（安全联锁抑制挥剑），保持举盾！"

        elif st == "counter":
            self.combat_state = "counter"
            if not arm_attack_safe:
                self._set_arms("GUARD", "BLOCK_HIGH", 0.65)
            if elapsed >= 0.78:
                self.clash_count += 1
                self._sa_block_count += 1
                self.scores[self.robot_id] = self._sa_attack_count
                self.scores[self.peer_id] = self._sa_block_count
                self.last_clash_at = now
                self._sa_state = "reset"
                self._sa_state_since = now
                self._sa_orbit_dir = rng.choice([-1.0, 1.0])
                self._sa_next_attack_at = now + (
                    rng.uniform(1.3, 2.2) if self.robot_id == B else rng.uniform(1.8, 3.0)
                )

        else:  # reset（斜向脱出，绝不直线退撞墙）
            self.combat_state = "reset"
            self._set_arms("HIGH_READY" if self.robot_id == B else "GUARD", "GUARD", 0.70)
            if dist >= 1.24 or elapsed >= 1.35:
                self._sa_state = "orbit"
                self._sa_state_since = now
                self._sa_footwork_until = now  # 立刻刷新下一轮非镜像步法

        # ---------- 非镜像目标站位计算 ----------
        st = self._sa_state
        if st == "combo" and combo_target_d is not None:
            target_d, lat_off = combo_target_d, combo_lat_off
            raw_goal = (
                opp_xy[0] - target_d * ux + lat_off * lx,
                opp_xy[1] - target_d * uy + lat_off * ly,
            )
        elif st == "block":
            # 举盾接招时稳住重心在安全剑距（0.95~1.00m），只让软剑尖轻触盾面，绝不硬臂顶撞！
            target_d = max(0.95, min(1.00, dist))
            raw_goal = (opp_xy[0] - target_d * ux, opp_xy[1] - target_d * uy)
        elif st == "counter":
            # 顶盾防反保持 0.96m 安全剑距回击！
            raw_goal = (opp_xy[0] - 0.96 * ux, opp_xy[1] - 0.96 * uy)
        elif st == "reset":
            # 斜向脱出同时主动拉回场地中心开阔区
            to_mid_x = self.mid[0] - my_pose[0]
            to_mid_y = self.mid[1] - my_pose[1]
            open_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
            raw_goal = (
                opp_xy[0] - 1.24 * ux + open_side * 0.34 * lx,
                opp_xy[1] - 1.24 * uy + open_side * 0.34 * ly,
            )
        else:  # orbit（非镜像独立步法）
            self._set_arms("HIGH_READY" if self.robot_id == B else "GUARD", "GUARD", 0.72)
            fw = self._sa_footwork
            if fw == "bait_pause":
                # 定步诱招：原地稳住车体只追踪朝向，彻底打破同步镜像平移！
                if dist > 1.30:
                    raw_goal = (opp_xy[0] - 1.14 * ux, opp_xy[1] - 1.14 * uy)
                else:
                    raw_goal = (my_pose[0], my_pose[1])
            elif fw == "angle_step" and self._sa_anchor_xy is not None:
                # 折线换位：直奔场地开阔侧锚点
                raw_goal = self._sa_anchor_xy
            elif fw == "press_stalk":
                # 压迫紧逼：稳步向 1.08m 施压，微幅左右摇摆
                sway = 0.14 * math.sin(now * 2.6)
                raw_goal = (
                    opp_xy[0] - 1.08 * ux + sway * lx,
                    opp_xy[1] - 1.08 * uy + sway * ly,
                )
            else:  # flank_cut（斜切绕侧）
                raw_goal = (
                    opp_xy[0] - 1.10 * ux + self._sa_orbit_dir * 0.40 * lx,
                    opp_xy[1] - 1.10 * uy + self._sa_orbit_dir * 0.40 * ly,
                )

        if dist < SA_HARD_SEP_M + 0.03:
            raw_goal = (
                opp_xy[0] - (SA_HARD_SEP_M + 0.12) * ux,
                opp_xy[1] - (SA_HARD_SEP_M + 0.12) * uy,
            )
        # 若本车贴近围栏（< 0.68m），优先朝场地中心侧滑绕开围栏，避免被逼死在墙角
        if wall_clear < 0.68 and st in ("orbit", "reset"):
            to_mid_x = self.mid[0] - my_pose[0]
            to_mid_y = self.mid[1] - my_pose[1]
            lat_sign = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
            raw_goal = (
                0.50 * raw_goal[0] + 0.50 * (self.mid[0] + lat_sign * 0.36 * lx),
                0.50 * raw_goal[1] + 0.50 * (self.mid[1] + lat_sign * 0.36 * ly),
            )
        goal = _clamp_safe_point(self.arena, self.mid, raw_goal, self.wall_margin, max_radius=self.max_orbit_r)
        desired = _body_vel_to_goal(my_pose, goal, yaw_to_opp, self.args.speed, self.args.yaw_speed)

        # 若过近红线（< 0.86m），强制收紧速度仅允许缓慢拉开距离或回场地中心
        if dist < SA_TOO_CLOSE_M:
            retreat_goal = _clamp_safe_point(
                self.arena, self.mid, (my_pose[0] - 0.30 * ux, my_pose[1] - 0.30 * uy), self.wall_margin
            )
            desired = _body_vel_to_goal(my_pose, retreat_goal, yaw_to_opp, min(0.14, self.args.speed), self.args.yaw_speed)

        if not self.arena.path_clear(my_pose[:2], my_pose[:2], self.rail_margin):
            desired = _body_vel_to_goal(
                my_pose, self.mid, yaw_to_opp, min(0.18, self.args.speed * 0.8), self.args.yaw_speed
            )

        if now < self.escape_until:
            desired = _escape_velocity(
                self.arena, my_pose, self.mid, yaw_to_opp,
                self.args.speed, self.args.yaw_speed, self.escape_reason, self.wall_margin,
                peer_xy=opp_xy,
            )
        else:
            cmd_spd = math.hypot(desired.x_m_s, desired.y_m_s)
            safe_spd = self.safe_speed if now - self.safe_at < 0.5 else None
            sr = self.stall_det.update(now, my_pose[:2], cmd_spd, safe_spd)
            if sr is not None:
                self.escape_until = now + ESCAPE_DURATION_S
                self.escape_reason = sr
                desired = _escape_velocity(
                    self.arena, my_pose, self.mid, yaw_to_opp,
                    self.args.speed, self.args.yaw_speed, sr, self.wall_margin,
                    peer_xy=opp_xy,
                )

        ramped = _ramp_velocity(self.smoothed_vel, desired, dt)
        # ---------- Layer 1 & 2: 不可绕过的硬速度安全闸门（电子围栏 + 最小车距 + 原始激光近障） ----------
        gated, guard_reason = apply_standalone_safety_gate(
            ramped,
            self.arena,
            my_pose,
            opp_xy,
            raw_pts,
            max_speed=self.args.speed,
            max_yaw_speed=self.args.yaw_speed,
        )
        self.safety_guard = guard_reason
        self.smoothed_vel = gated
        self._send_vel(gated)

        if self.clash_count >= self.target_clashes or now >= self.match_deadline:
            self.phase = "STOWING"
            self.phase_since = now
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            self._set_arms("REST", "REST", 1.5, force=True)
            self.last_event = f"比赛结束！共交锋 {self.clash_count} 回合，正在安全收臂..."
            self._broadcast_sa_stop("finish", f"{self.robot_id} 完赛({self.clash_count}回合)")

    # ---------------- 50 Hz 主循环 ----------------
    def _tick(self):
        now = time.monotonic()
        dt = max(0.001, min(0.2, now - self._prev_tick_at))
        self._prev_tick_at = now
        self._drain_udp(now)

        # 待机态自动清除桥接旧故障锁存（Host 恢复健康且 lift_command_ready=true 后，轻脉冲 enable->disable 仅清锁存不发任何运动指令）
        if self.phase in ("IDLE", "FINISHED", "ESTOP"):
            if self._fault_disable_at > 0.0 and now >= self._fault_disable_at:
                self._fault_disable_at = -math.inf
                if self.actuator_cli.service_is_ready():
                    self.actuator_cli.call_async(SetBool.Request(data=False))
            elif (
                self.bridge_fault
                and not self.actuator_enabled
                and not self.stop_pending
                and self.bridge_obs_age < 0.35
                and self.bridge_lift_ready
                and now - self._fault_clear_at > 3.0
                and self.actuator_cli.service_is_ready()
            ):
                self._fault_clear_at = now
                self._fault_disable_at = now + 0.12
                self.actuator_cli.call_async(SetBool.Request(data=True))

        if self.standalone:
            self._tick_standalone(now, dt)
            return

        # 检查本地硬件桥接故障（战斗中立即双向急停）
        if self.phase in ("ARMING", "RAISING", "FIGHTING", "STOWING"):
            if self.bridge_fault:
                self._enter_estop(f"{self.robot_id} 桥接故障: {self.bridge_fault}", broadcast_peer=True)
                return
            if now - self.peer_rx_at > PEER_STALE_S:
                self._enter_estop("Wi-Fi 对端心跳超时，双车自动停机", broadcast_peer=True)
                return

        # 重定位超时兜底
        if self.phase == "LOCALIZING" and now - self._reloc_started_at > 6.0:
            self.phase = "READY_WAIT" if self.local_ready else "IDLE"
            self.last_event = "重定位等待超时，请确认两车均在 3×3 场地内且 Wi-Fi 互通"

        # Master (A) 推动全局阶段跃迁
        if self.is_master:
            peer_ok = (now - self.peer_rx_at < PEER_STALE_S) and self.peer_bridge_ok
            local_ok = self.bridge_level == 0 and not self.bridge_fault
            if (
                self.phase == "READY_WAIT"
                and self.local_ready
                and self.peer_ready
                and local_ok
                and peer_ok
                and self.duel_online
                and self.peer_duel_online
                and self._get_poses() is not None
            ):
                self.match_id += 1
                self.phase = "COUNTDOWN"
                self.phase_since = now
                self.countdown_end = now + COUNTDOWN_S
                self.scores = {A: 0, B: 0}
                self.clash_count = 0
                self.attacker, self.defender = B, A
                self.streak = 0
                self.orbit_dir = 1.0
                self.feint_side = 1.0
                self.def_dodge_side = 0.0
                self.bash_until = -math.inf
                self.last_clash_at = -math.inf
                self._sync_counter_seq = 0
                self.smoothed_vel = STOP
                self.stall_det.reset()
                self.escape_until = -math.inf
                self._last_arms = (None, None)
                self.combo_name = "pierce_lunge"
                self.combo_idx = 0
                self.combo_step_since = now
                self._master_aim_ready = False
                self.impact_count = 0
                self.last_impact_at = -math.inf
                self.peer_impact_at = -math.inf
                self.last_event = "双方就绪！3 秒后同步开战，请退至围栏外！"

            elif self.phase == "COUNTDOWN":
                if not (self.local_ready and self.peer_ready):
                    self.phase = "READY_WAIT" if self.local_ready else "IDLE"
                    self.last_event = "倒计时已取消"
                elif now >= self.countdown_end:
                    poses = self._get_poses()
                    if poses is None or not self.duel_online:
                        self._enter_estop("开战前定位失效，已中止", broadcast_peer=True)
                    else:
                        p_atk, p_def = poses[self.attacker], poses[self.defender]
                        self.duel_angle = math.atan2(p_def[1] - p_atk[1], p_def[0] - p_atk[0])
                        init_dist = math.dist(p_atk[:2], p_def[:2])
                        self.combat_state = "approach" if init_dist > ENGAGE_DIST + 0.16 else "circle"
                        self.combat_state_since = now
                        self.phase = "ARMING"
                        self.phase_since = now
                        self.last_event = "正在同步使能双车底盘与双臂..."
                        self._local_enable_now()

            elif self.phase == "ARMING":
                self._send_vel(STOP)
                my_armed = self.motion_enabled and self.actuator_enabled
                if my_armed and self.peer_armed:
                    self.phase = "RAISING"
                    self.phase_since = now
                    self._set_arms("GUARD", "GUARD", 1.5, force=True)
                    self.last_event = "双车亮剑起手：抬臂进入警戒姿态！"
                elif now - self.phase_since > 4.0:
                    self._enter_estop("双车同步使能超时", broadcast_peer=True)

            elif self.phase == "RAISING":
                self._send_vel(STOP)
                if now - self.phase_since >= 1.65:
                    poses = self._get_poses()
                    self.phase = "FIGHTING"
                    self.phase_since = now
                    self.combat_state_since = now
                    self._pick_asymmetric_footwork(poses or {A: self.arena.starts[A], B: self.arena.starts[B]}, now)
                    self.match_deadline = now + float(self.args.duration)
                    self.last_event = f"开战！{self.attacker} 先攻，目标 {self.target_clashes} 回合"

            elif self.phase == "FIGHTING":
                if not (self.motion_enabled and self.actuator_enabled and self.duel_online):
                    # 瞬时掉使能时自动快速重使能（0.35s 冷却避免办公 Wi-Fi 单包抖动冻住底盘）
                    if now - self._arm_req_sent_at > 0.35 and self.duel_online:
                        self._send_vel(STOP)
                        self.smoothed_vel = STOP
                        self._local_enable_now()
                    else:
                        self._send_vel(STOP)
                else:
                    self._advance_master_state(now, dt)
                    if self.phase == "FIGHTING":
                        self._compute_and_drive_local(now, dt)

            elif self.phase == "STOWING":
                self._send_vel(STOP)
                if now - self.phase_since >= 1.75:
                    self._local_disable_now()
                    self.local_ready = False
                    self.phase = "FINISHED"
                    self.phase_since = now
                    self.last_event = f"完赛！最终比分 A {self.scores[A]} : {self.scores[B]} B（双车已停稳禁用）"

        else:
            # Follower (B) 在各战斗阶段的本机执行
            if self.phase in ("ARMING", "RAISING", "STOWING"):
                self._send_vel(STOP)
                if self.phase == "ARMING" and not (self.motion_enabled and self.actuator_enabled):
                    if now - self._arm_req_sent_at > 1.0 and self.duel_online:
                        self._local_enable_now()
            elif self.phase == "FIGHTING":
                if not (self.motion_enabled and self.actuator_enabled and self.duel_online):
                    self._send_vel(STOP)
                    self.smoothed_vel = STOP
                    if now - self._arm_req_sent_at > 0.35 and self.duel_online:
                        self._local_enable_now()
                else:
                    self._compute_and_drive_local(now, dt)

        # 25 Hz 发送 UDP 同步报文
        if now - self._last_sync_tx >= 0.04:
            self._last_sync_tx = now
            self._udp_seq += 1
            bcast = (now - self.peer_rx_at > PEER_STALE_S) and (now - self._last_bcast_at >= 1.0)
            if bcast:
                self._last_bcast_at = now
            pkt = {
                "t": "sync",
                "rid": self.robot_id,
                "seq": self._udp_seq,
                "ready": self.local_ready,
                "armed": self.motion_enabled and self.actuator_enabled,
                "fit": self.fit_pct,
                "bridge_ok": self.bridge_level == 0 and not self.bridge_fault,
                "online": self.duel_online,
                "volt": self.battery_v,
                "phase": self.phase,
                "pose": [round(v, 4) for v in self.local_pose] if self.local_pose else None,
                "reloc_req": self._reloc_req_id,
                "im_seq": self._impact_seq,
                "im_kind": self.last_impact_kind,
            }
            if self.is_master and self.match_id > 0:
                pkt["match"] = {
                    "match_id": self.match_id,
                    "phase": self.phase,
                    "cd": max(0.0, round(self.countdown_end - now, 2)),
                    "st": self.combat_state,
                    "atk": self.attacker,
                    "dfn": self.defender,
                    "ang": round(self.duel_angle, 4),
                    "fs": self.feint_side,
                    "ds": self.def_dodge_side,
                    "dlf": round(self.def_lat_filtered, 4),
                    "cl": self.clash_count,
                    "sc": self.scores,
                    "br": max(0.0, round(self.bash_until - now, 2)),
                    "cseq": self._sync_counter_seq,
                    "cn": self.combo_name,
                    "ci": self.combo_idx,
                    "aim": bool(getattr(self, "_master_aim_ready", False)),
                    "fa": self.fw_modes.get(A, "hold_bait"),
                    "fb": self.fw_modes.get(B, "flank_cut"),
                    "da": self.fw_dirs.get(A, 1.0),
                    "db": self.fw_dirs.get(B, -1.0),
                    "aa": [round(v, 3) for v in self.fw_anchors[A]] if self.fw_anchors.get(A) else None,
                    "ab": [round(v, 3) for v in self.fw_anchors[B]] if self.fw_anchors.get(B) else None,
                    "cp": self.counter_pose,
                    "ev": self.last_event,
                }
            self._udp_send(pkt, broadcast=bcast)

    def snapshot_status(self) -> dict:
        now = time.monotonic()
        if self.standalone:
            with self.lock:
                opp_ok = self.lidar_opp_xy is not None and (now - self.lidar_opp_at) < LIDAR_OPP_STALE_S
                dist = (
                    round(math.dist(self.local_pose[:2], self.lidar_opp_xy), 3)
                    if (self.local_pose is not None and opp_ok)
                    else None
                )
                return {
                    "standalone": True,
                    "robot_id": self.robot_id,
                    "peer_id": self.peer_id,
                    "peer_ip": "免联网·纯雷达",
                    "peer_connected": opp_ok,
                    "opp_detected": opp_ok,
                    "opp_hits": self.lidar_opp_hits if opp_ok else 0,
                    "opp_v_close": round(self.lidar_opp_v_close, 2) if opp_ok else 0.0,
                    "duel_base_online": self.duel_online and (now - self.scan_rx_at < SA_SCAN_TIMEOUT_S),
                    "peer_duel_online": opp_ok,
                    "safety_guard": self.safety_guard,
                    "raw_min_r": round(self._raw_min_r, 2) if math.isfinite(self._raw_min_r) else None,
                    "pose_age_s": round(now - self.status_rx_at, 2) if math.isfinite(self.status_rx_at) else None,
                    "bridge_ok": self.bridge_level == 0 and not self.bridge_fault,
                    "bridge_msg": self.bridge_msg,
                    "peer_bridge_ok": opp_ok,
                    "battery_v": self.battery_v,
                    "peer_battery_v": 0.0,
                    "fit_pct": self.fit_pct,
                    "peer_fit_pct": 0.0,
                    "pose": [round(v, 3) for v in self.local_pose] if self.local_pose else None,
                    "dist_m": dist,
                    "phase": self.phase,
                    "combat_state": self.combat_state,
                    "local_ready": self.local_ready,
                    "peer_ready": opp_ok,
                    "countdown_s": max(0.0, round(self.countdown_end - now, 1)) if self.phase == "COUNTDOWN" else 0.0,
                    "scores": dict(self.scores),
                    "sa_attack_count": self._sa_attack_count,
                    "sa_block_count": self._sa_block_count,
                    "clash_count": self.clash_count,
                    "target_clashes": self.target_clashes,
                    "combo_name": self._sa_combo_name,
                    "impact_count": self.impact_count,
                    "arms_enabled": self.arms_enabled,
                    "arms_ready": self._arms_ready(),
                    "motion_enabled": self.actuator_enabled,
                    "actuator_enabled": self.actuator_enabled,
                    "last_event": self.last_event,
                    "error_msg": self.error_msg,
                }
        poses = self._get_poses()
        dist = round(math.dist(poses[A][:2], poses[B][:2]), 3) if poses else None
        with self.lock:
            return {
                "standalone": False,
                "robot_id": self.robot_id,
                "peer_id": self.peer_id,
                "peer_ip": self.peer_ip,
                "peer_connected": (now - self.peer_rx_at) < PEER_STALE_S,
                "duel_base_online": self.duel_online,
                "peer_duel_online": self.peer_duel_online,
                "bridge_ok": self.bridge_level == 0 and not self.bridge_fault,
                "bridge_msg": self.bridge_msg,
                "peer_bridge_ok": self.peer_bridge_ok,
                "battery_v": self.battery_v,
                "peer_battery_v": self.peer_battery_v,
                "fit_pct": self.fit_pct,
                "peer_fit_pct": self.peer_fit_pct,
                "pose": [round(v, 3) for v in self.local_pose] if self.local_pose else None,
                "dist_m": dist,
                "phase": self.phase,
                "combat_state": self.combat_state,
                "local_ready": self.local_ready,
                "peer_ready": self.peer_ready,
                "countdown_s": max(0.0, round(self.countdown_end - now, 1)) if self.phase == "COUNTDOWN" else 0.0,
                "scores": dict(self.scores),
                "clash_count": self.clash_count,
                "target_clashes": self.target_clashes,
                "combo_name": self.combo_name,
                "impact_count": self.impact_count,
                "last_impact_kind": self.last_impact_kind,
                "arms_enabled": self.arms_enabled,
                "arms_ready": self._arms_ready(),
                "motion_enabled": self.motion_enabled,
                "actuator_enabled": self.actuator_enabled,
                "last_event": self.last_event,
                "error_msg": self.error_msg,
            }


def _start_http_server(engine: OnboardDuelEngine, port: int):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            pass

        def _reply(self, code: int, body: dict):
            raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/status":
                self._reply(200, engine.snapshot_status())
            else:
                self._reply(404, {"error": "not found"})

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0") or "0")
            body = {}
            if length > 0:
                try:
                    body = json.loads(self.rfile.read(length).decode("utf-8"))
                except Exception:
                    body = {}
            if self.path == "/ready":
                self._reply(200, engine.trigger_ready())
            elif self.path == "/cancel":
                self._reply(200, engine.trigger_cancel())
            elif self.path == "/estop":
                self._reply(200, engine.trigger_estop(str(body.get("reason", "屏幕急停按钮触发"))))
            elif self.path == "/reloc":
                self._reply(200, engine.trigger_reloc())
            elif self.path == "/arms":
                self._reply(200, engine.set_arms_enabled(bool(body.get("enabled", True))))
            else:
                self._reply(404, {"error": "not found"})

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", choices=ROBOT_IDS, required=True)
    parser.add_argument("--arena", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--peer-ip", default="")
    parser.add_argument("--udp-port", type=int, default=5595)
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--clashes", type=int, default=8)
    parser.add_argument("--duration", type=float, default=85.0)
    parser.add_argument("--speed", type=float, default=AGILE_SPEED)
    parser.add_argument("--yaw-speed", type=float, default=AGILE_YAW_SPEED)
    parser.add_argument("--base-radius", type=float, default=AGILE_BASE_RADIUS)
    parser.add_argument("--arms", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--standalone", action="store_true", help="100% 免联网纯激光雷达自主博弈模式")
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)

    rclpy.init()
    engine = OnboardDuelEngine(args)
    server = _start_http_server(engine, args.http_port)
    try:
        rclpy.spin(engine)
    except KeyboardInterrupt:
        pass
    finally:
        engine._enter_estop("端侧引擎退出", broadcast_peer=True)
        server.shutdown()
        engine.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
