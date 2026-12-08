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
import statistics
import threading
import time
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from alohamini.schema import BodyVelocity
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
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
    LEFT_SHIELD_PITCH_OFFSET,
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
    RIGHT_SWORD_PAN_OFFSET,
    shield_pose_targets,
    sword_pose_targets,
    SELF_HOOK_DETECT_DIST_M,
    SELF_HOOK_DETECT_DX_M,
    SELF_HOOK_PREVENT_DIST_M,
    SELF_HOOK_PREVENT_DX_M,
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
    arm_wrist_pose_fk,
    evaluate_clash,
    sword_shield_clearance_m,
)
from .status import scan_has_valid_ranges

A, B = ROBOT_IDS
PEER_STALE_S = 4.2
PEER_PAUSE_S = 1.8
PEER_ESTOP_S = 8.5
BRIDGE_FAULT_ESTOP_S = 8.5
COUNTDOWN_S = 3.0
RAISING_CEREMONY_S = 3.60
CELEBRATING_CEREMONY_S = 5.40
AUTO_LOOP_REST_S = 25.0
AUTO_LOOP_IDLE_START_S = 1.5
AUTO_LOOP_MIN_VOLT = 11.0
AUTO_LOOP_MIN_DIST_M = 0.62
AUTO_LOOP_MAX_DIST_M = 2.25
RELOC_FIT_HOLD_S = 2.5
LIDAR_OPP_STALE_S = 1.2
# 无网单机 6 层硬安全常量（均在 base_link 坐标系校验）
SA_LOOKAHEAD_S = 0.25
SA_HARD_SEP_M = 0.91
SA_TOO_CLOSE_M = 0.88
SA_RAW_SELF_R = 0.32
SA_RAW_HARD_STOP_M = 0.46
SA_RAW_SLOW_M = 0.56
SA_RAW_INTRUSION_M = 0.40
SA_SCAN_TIMEOUT_S = 0.65
SA_SCAN_ESTOP_S = 4.50
SA_POSE_TIMEOUT_S = 0.75
SA_MIN_FIT_PCT = 55.0
SA_FIT_DRIFT_GRACE_S = 1.5
SA_OPP_LOST_FINISH_S = 6.0
SA_MIN_START_VOLT = 10.2
SA_MIN_RUN_VOLT = 9.9
SA_OPP_STILL_RADIUS_M = 0.055
SA_OPP_STILL_STOP_S = 4.2

# 25 套高观赏性剑盾连招（凌厉节拍 + 0.95~0.97m 黄金打盾距 + 全部打击步 FK 实测穿透对方盾面、零横向跑偏）
SA_COMBOS: dict[str, list[tuple[float, str, str, float, float, str, bool]]] = {
    "overhead_cleave": [
        (0.42, "OVERHEAD_PREP", "GUARD", 1.02, +0.05, "高举蓄力！", False),
        (0.56, "OVERHEAD_CLEAVE", "SHIELD_COUNTER_PUSH", 0.95, 0.00, "力劈华山前劈！", True),
    ],
    "pierce_lunge": [
        (0.38, "PIERCE_PREP", "BLOCK_HIGH", 1.03, -0.05, "收肘瞄准！", False),
        (0.52, "PIERCE_THRUST", "SHIELD_BASH", 0.96, 0.00, "疾风直刺点盾！", True),
    ],
    "double_sweep": [
        (0.40, "HALO_ARC_R", "GUARD", 1.01, +0.05, "右翼展剑横拉！", False),
        (0.52, "SWEEP_LEFT", "SHIELD_FORTRESS", 0.97, 0.00, "左侧疾风横扫！", True),
        (0.54, "THRUST_RIGHT", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "跟进二连斜劈！", True),
    ],
    "bait_riposte": [
        (0.42, "HIGH_READY", "SHIELD_FORTRESS", 1.03, -0.05, "虚步诱敌深入！", False),
        (0.54, "PIERCE_THRUST", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "回马枪闪电直刺！", True),
    ],
    "low_uppercut": [
        (0.38, "FEINT_LEFT", "GUARD", 1.02, -0.05, "左晃骗盾！", False),
        (0.40, "LOW_SWEEP", "SHIELD_FORTRESS", 0.99, +0.04, "低扫下盘诱防！", False),
        (0.54, "LOW_UPPERCUT", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "低位撩剑穿盾！", True),
    ],
    "cross_x_slash": [
        (0.40, "OVERHEAD_PREP", "BLOCK_HIGH", 1.02, +0.05, "十字斩起手蓄势！", False),
        (0.54, "CROSS_SLASH_L", "SHIELD_FORTRESS", 0.97, 0.00, "斜角十字左斩！", True),
        (0.54, "CROSS_SLASH_R", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "反手交叉右劈！", True),
    ],
    "feint_blitz": [
        (0.38, "FEINT_RIGHT", "GUARD", 1.02, +0.05, "右虚晃晃开重心！", False),
        (0.52, "QUICK_JAB", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "闪电抢刺中路！", True),
        (0.54, "SWEEP_LEFT", "SHIELD_FORTRESS", 0.97, 0.00, "衔接横扫追砍！", True),
    ],
    "whirlwind_flurry": [
        (0.40, "SPIN_FLOURISH", "BLOCK_HIGH", 1.03, -0.05, "旋腕花式亮剑！", False),
        (0.52, "SWEEP_RIGHT", "SHIELD_FORTRESS", 0.97, 0.00, "旋身右弧劈！", True),
        (0.54, "PIERCE_THRUST", "SHIELD_BASH", 0.96, 0.00, "收尾疾刺点盾！", True),
    ],
    "infinity_flourish": [
        (0.38, "SKY_FLOURISH_L", "BLOCK_HIGH", 1.03, -0.05, "左翼扬剑画虹！", False),
        (0.38, "SKY_FLOURISH_R", "SHIELD_FORTRESS", 1.00, +0.05, "右翼旋腕画∞剑花！", False),
        (0.54, "PIERCE_THRUST", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "剑花敛锋闪电直刺！", True),
        (0.52, "SWEEP_LEFT", "SHIELD_FORTRESS", 0.97, 0.00, "中距横扫追斩！", True),
    ],
    "dragon_ascent": [
        (0.38, "LOW_PREP", "SHIELD_FORTRESS", 1.03, -0.05, "重盾压阵伏身蓄力！", False),
        (0.42, "DRAGON_RISE", "BLOCK_HIGH", 0.99, +0.04, "潜龙冲天高举蓄威！", False),
        (0.56, "OVERHEAD_CLEAVE", "SHIELD_COUNTER_PUSH", 0.95, 0.00, "顺势泰山压顶重劈！", True),
    ],
    "backhand_whip": [
        (0.40, "BACKHAND_COIL", "SHIELD_FORTRESS", 1.03, +0.06, "背剑藏锋重盾护前！", False),
        (0.54, "BACKHAND_SNAP", "GUARD", 0.97, 0.00, "反手翻腕鞭抽快斩！", True),
        (0.52, "CROSS_SLASH_L", "SHIELD_FORTRESS", 0.97, 0.00, "逆向十字封喉劈！", True),
    ],
    "tempest_four_hit": [
        (0.36, "FEINT_LEFT", "GUARD", 1.02, -0.05, "疾步左晃夺先手！", False),
        (0.54, "TEMPEST_HIGH", "SHIELD_FORTRESS", 0.96, 0.00, "疾风高路压顶劈！", True),
        (0.52, "TEMPEST_LOW", "SHIELD_COUNTER_PUSH", 0.97, 0.00, "急落低扫斜穿！", True),
        (0.52, "QUICK_JAB", "SHIELD_BASH", 0.96, 0.00, "四连绝杀闪电点刺！", True),
    ],
    "shield_ram_riposte": [
        (0.40, "FENCING_EN_GARDE", "SHIELD_FORTRESS", 1.02, +0.05, "重盾铁壁稳步前压！", False),
        (0.38, "HIGH_READY", "BLOCK_HIGH", 0.99, -0.04, "高举长剑蓄势待劈！", False),
        (0.56, "FINISHER_CLEAVE", "SHIELD_COUNTER_PUSH", 0.95, 0.00, "破防瞬间雷霆重劈！", True),
    ],
    "twister_waltz": [
        (0.38, "DOUBLE_SPIN_A", "BLOCK_HIGH", 1.03, +0.06, "左旋身双剑花舞！", False),
        (0.38, "DOUBLE_SPIN_B", "SHIELD_FORTRESS", 1.00, -0.06, "右跨步反手旋剑！", False),
        (0.54, "SWEEP_RIGHT", "GUARD", 0.97, 0.00, "弧线圆月斩盾！", True),
        (0.52, "LOW_UPPERCUT", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "回挑收剑点杀！", True),
    ],
    "imperial_finisher": [
        (0.42, "FINISHER_APEX", "BLOCK_HIGH", 1.03, -0.05, "剑盾齐举高空蓄威！", False),
        (0.58, "FINISHER_CLEAVE", "SHIELD_FORTRESS", 0.95, 0.00, "天穹绝杀凌空劈落！", True),
        (0.52, "THRUST_RIGHT", "SHIELD_BASH", 0.96, 0.00, "斜肩追心补刺！", True),
    ],
    "fencer_trifecta": [
        (0.36, "FENCING_EN_GARDE", "GUARD", 1.02, +0.05, "西洋剑士标准亮剑！", False),
        (0.50, "QUICK_JAB", "SHIELD_FORTRESS", 0.97, 0.00, "前点试探佯攻！", True),
        (0.52, "THRUST_LEFT", "BLOCK_HIGH", 0.97, 0.00, "左翼穿云快刺！", True),
        (0.54, "PIERCE_THRUST", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "三连刺终结一击！", True),
    ],
    "meteor_cleave_storm": [
        (0.42, "OVERHEAD_PREP", "BLOCK_HIGH", 1.03, -0.05, "高举双刃聚势！", False),
        (0.56, "OVERHEAD_CLEAVE", "SHIELD_FORTRESS", 0.95, 0.00, "流星重劈砸盾！", True),
        (0.50, "SWEEP_LEFT", "SHIELD_COUNTER_PUSH", 0.97, 0.00, "顺势反切横扫！", True),
        (0.56, "FINISHER_CLEAVE", "SHIELD_FORTRESS", 0.95, 0.00, "回腕绝杀二连重劈！", True),
    ],
    # 8 套高反差新增连招（全部实测 FK 打击步穿盾，过渡步做视觉大幅度挥展）
    "halo_diagonal_cleave": [
        (0.42, "HALO_ARC_R", "SHIELD_HIGH_CHARGE", 1.02, -0.08, "右翼展臂画半圆苍穹弧！", False),
        (0.54, "HALO_DIAGONAL_L", "SHIELD_FORTRESS", 0.97, 0.00, "苍穹大对角斜月扫盾！", True),
        (0.56, "METEOR_SLAM", "SHIELD_COUNTER_PUSH", 0.95, 0.00, "跟进沉肩流星绝杀砸！", True),
    ],
    "low_high_feint_combo": [
        (0.42, "CROUCH_COIL", "SHIELD_SLAM_LOW", 1.01, +0.04, "低位压低蓄势诱防下盘！", False),
        (0.52, "RISING_UPPERCUT", "SHIELD_HIGH_CHARGE", 0.96, 0.00, "骤然向上穿盾挑击！", True),
        (0.56, "FINISHER_CLEAVE", "SHIELD_FORTRESS", 0.95, 0.00, "凌空高落重劈收剑！", True),
    ],
    "long_lunge_meteor": [
        (0.38, "PIERCE_PREP", "SHIELD_IRON_GUARD", 1.03, -0.05, "收肘锁盾距蓄势！", False),
        (0.52, "LONG_LUNGE_THRUST", "SHIELD_COUNTER_PUSH", 0.97, 0.00, "展臂前探破空长刺穿盾！", True),
        (0.40, "SKY_APEX_TWIST", "SHIELD_HIGH_CHARGE", 1.01, +0.04, "旋腕抽剑高举蓄力！", False),
        (0.56, "METEOR_SLAM", "SHIELD_FORTRESS", 0.95, 0.00, "沉肩落剑流星轰砸！", True),
    ],
    "shield_crush_counter": [
        (0.42, "HIGH_READY", "SHIELD_HIGH_CHARGE", 1.01, +0.04, "高举重盾步步紧逼压阵！", False),
        (0.52, "QUICK_JAB", "SHIELD_SLAM_LOW", 0.96, 0.00, "沉盾猛压贴挡震盾直点！", True),
        (0.56, "METEOR_SLAM", "SHIELD_COUNTER_PUSH", 0.95, 0.00, "盾压得势顺势沉肩重斩！", True),
    ],
    "bastion_bash_barrage": [
        (0.40, "OVERHEAD_PREP", "SHIELD_IRON_GUARD", 1.02, -0.05, "铁壁立盾蓄力压进！", False),
        (0.52, "QUICK_JAB", "SHIELD_BASH", 0.96, 0.00, "重盾顶撞配闪电抢刺！", True),
        (0.52, "SWEEP_LEFT", "SHIELD_SLAM_LOW", 0.97, 0.00, "压盾横扫破防盾面！", True),
        (0.56, "FINISHER_CLEAVE", "SHIELD_HIGH_CHARGE", 0.95, 0.00, "铁壁盾卫雷霆重劈绝杀！", True),
    ],
    "side_waltz_slash": [
        (0.42, "TAUNT_FLOURISH", "BLOCK_HIGH", 1.03, +0.10, "右跨滑步炫剑挑衅！", False),
        (0.52, "SIDE_WALTZ_R", "SHIELD_FORTRESS", 0.97, 0.00, "回身右侧斜弧扫盾！", True),
        (0.52, "HALO_DIAGONAL_L", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "反切斜劈追斩中门！", True),
    ],
    "scissor_cross_execution": [
        (0.40, "HALO_ARC_R", "BLOCK_HIGH", 1.02, -0.05, "右臂展弧准备十字剪杀！", False),
        (0.52, "HALO_DIAGONAL_L", "SHIELD_FORTRESS", 0.97, 0.00, "第一剪右上左下交叉扫盾！", True),
        (0.38, "CROSS_SCISSOR_UP", "SHIELD_HIGH_CHARGE", 1.01, +0.05, "左翼反提斜剪蓄势！", False),
        (0.52, "SIDE_WALTZ_R", "SHIELD_IRON_GUARD", 0.97, 0.00, "第二剪左下右上扫破盾面！", True),
        (0.56, "FINISHER_CLEAVE", "SHIELD_COUNTER_PUSH", 0.95, 0.00, "中路合剪天穹终结劈！", True),
    ],
    "salute_honor_duel": [
        (0.42, "SALUTE_UP", "SHIELD_SALUTE", 1.03, 0.00, "举剑立盾礼敬对手！", False),
        (0.38, "CROUCH_COIL", "SHIELD_FORTRESS", 1.01, -0.04, "礼毕压低藏锋蓄力！", False),
        (0.52, "LONG_LUNGE_THRUST", "SHIELD_COUNTER_PUSH", 0.96, 0.00, "暴起长臂穿盾刺！", True),
        (0.56, "METEOR_SLAM", "SHIELD_FORTRESS", 0.95, 0.00, "衔接流星下劈！", True),
    ],
}
COMBO_ZH = {
    "overhead_cleave": "力劈华山",
    "pierce_lunge": "疾风直刺",
    "double_sweep": "双翼连扫",
    "bait_riposte": "虚步反刺",
    "low_uppercut": "低位撩挑",
    "cross_x_slash": "十字交叉斩",
    "feint_blitz": "虚晃抢刺",
    "whirlwind_flurry": "旋风连斩",
    "infinity_flourish": "剑花破空",
    "dragon_ascent": "潜龙升天",
    "backhand_whip": "反手鞭斩",
    "tempest_four_hit": "疾风四连斩",
    "shield_ram_riposte": "铁壁盾冲",
    "twister_waltz": "双旋剑舞",
    "imperial_finisher": "天穹绝杀",
    "fencer_trifecta": "西洋三连刺",
    "meteor_cleave_storm": "流星重劈风暴",
    "halo_diagonal_cleave": "苍穹斜月斩",
    "low_high_feint_combo": "虚实高低连环",
    "long_lunge_meteor": "破空长刺重砸",
    "shield_crush_counter": "重盾猛冲破防斩",
    "bastion_bash_barrage": "铁壁盾击三连压",
    "side_waltz_slash": "旋步游走侧斩",
    "scissor_cross_execution": "剪刀交叉绝杀",
    "salute_honor_duel": "礼敬突袭二连",
}
SHOWCASE_COMBOS = {
    "infinity_flourish",
    "dragon_ascent",
    "backhand_whip",
    "tempest_four_hit",
    "shield_ram_riposte",
    "twister_waltz",
    "imperial_finisher",
    "fencer_trifecta",
    "meteor_cleave_storm",
    "halo_diagonal_cleave",
    "low_high_feint_combo",
    "long_lunge_meteor",
    "shield_crush_counter",
    "bastion_bash_barrage",
    "side_waltz_slash",
    "scissor_cross_execution",
    "salute_honor_duel",
}
# A、B 两车共用 25 套连招并严格区分「灵动花剑游走交叉流 (A)」与「重盾推撞沉压重劈流 (B)」
SA_COMBO_POOL = {
    B: [
        "shield_crush_counter", "bastion_bash_barrage", "shield_ram_riposte", "meteor_cleave_storm",
        "low_high_feint_combo", "halo_diagonal_cleave", "dragon_ascent", "imperial_finisher",
        "overhead_cleave", "tempest_four_hit", "long_lunge_meteor", "scissor_cross_execution",
        "salute_honor_duel", "side_waltz_slash", "backhand_whip", "cross_x_slash",
        "double_sweep", "whirlwind_flurry", "twister_waltz", "infinity_flourish",
        "fencer_trifecta", "pierce_lunge", "feint_blitz", "low_uppercut", "bait_riposte",
    ],
    A: [
        "halo_diagonal_cleave", "scissor_cross_execution", "long_lunge_meteor", "side_waltz_slash",
        "salute_honor_duel", "low_high_feint_combo", "infinity_flourish", "fencer_trifecta",
        "twister_waltz", "meteor_cleave_storm", "imperial_finisher", "backhand_whip",
        "dragon_ascent", "tempest_four_hit", "overhead_cleave", "cross_x_slash",
        "feint_blitz", "bait_riposte", "whirlwind_flurry", "double_sweep",
        "pierce_lunge", "low_uppercut", "shield_ram_riposte", "shield_crush_counter", "bastion_bash_barrage",
    ],
}
# 开局/中盘/终局与比分节奏分池，增加整场比赛的层次递进感
SA_OPENING_COMBOS = (
    "salute_honor_duel", "side_waltz_slash", "low_high_feint_combo", "fencer_trifecta",
    "halo_diagonal_cleave", "shield_crush_counter", "double_sweep", "bait_riposte",
    "feint_blitz", "infinity_flourish",
)
SA_FINISHER_COMBOS = (
    "scissor_cross_execution", "meteor_cleave_storm", "bastion_bash_barrage", "long_lunge_meteor",
    "imperial_finisher", "halo_diagonal_cleave", "shield_crush_counter", "tempest_four_hit",
    "dragon_ascent", "twister_waltz",
)
COUNTER_POSES = (
    "OVERHEAD_CLEAVE", "FINISHER_CLEAVE", "METEOR_SLAM", "HALO_DIAGONAL_L",
    "LONG_LUNGE_THRUST", "PIERCE_THRUST", "RISING_UPPERCUT", "SIDE_WALTZ_R",
    "TEMPEST_HIGH", "CROSS_SLASH_L", "CROSS_SLASH_R", "SWEEP_LEFT", "BACKHAND_SNAP",
)


class ArmImpactDetector:
    """基于双臂舵机负载/电流高通突变的物理触盾/击剑碰撞检测器与防堵转过流瞬弹回保护（零额外传感器）。"""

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
    _WRIST_OVERCURRENT_JOINTS = ("arm_right_wrist_flex", "arm_left_wrist_flex")
    _OTHER_ARM_OVERCURRENT_JOINTS = (
        "arm_right_shoulder_pan",
        "arm_right_shoulder_lift",
        "arm_right_elbow_flex",
        "arm_right_wrist_yaw",
        "arm_right_wrist_roll",
        "arm_left_shoulder_pan",
        "arm_left_shoulder_lift",
        "arm_left_elbow_flex",
        "arm_left_wrist_yaw",
        "arm_left_wrist_roll",
    )

    def __init__(
        self,
        *,
        spike_thresh: float = 165.0,
        cur_thresh: float = 45.0,
        cooldown_s: float = 0.65,
        wrist_cur_a: float = 1.15,
        arm_cur_a: float = 1.55,
        recoil_cooldown_s: float = 0.15,
    ):
        self.spike_thresh = float(spike_thresh)
        self.cur_thresh = float(cur_thresh)
        self.cooldown_s = float(cooldown_s)
        self.wrist_cur_a = float(wrist_cur_a)
        self.arm_cur_a = float(arm_cur_a)
        self.recoil_cooldown_s = float(recoil_cooldown_s)
        self.ema: dict[str, float] = {}
        self.cur_ema: dict[str, float] = {}
        self.last_cmd_at: float = -math.inf
        self.last_hit_at: dict[str, float] = {"shield": -math.inf, "sword": -math.inf}
        self.last_recoil_at: float = -math.inf

    def notify_arm_command(self, now: float) -> None:
        self.last_cmd_at = now

    def check_overcurrent(self, motors: dict, now: float) -> tuple[str, float] | None:
        """零盲区防堵转过流监测：在腕部达到 Host 3.36A 硬件停机前瞬时触发弹回保护。"""
        if now - self.last_recoil_at < self.recoil_cooldown_s:
            return None
        worst_joint = ""
        worst_cur_a = 0.0
        worst_excess = 0.0
        for limit, joints in (
            (self.wrist_cur_a, self._WRIST_OVERCURRENT_JOINTS),
            (self.arm_cur_a, self._OTHER_ARM_OVERCURRENT_JOINTS),
        ):
            for k in joints:
                m = motors.get(k)
                if not isinstance(m, dict):
                    continue
                cur_ma = m.get("current_ma")
                if cur_ma is not None:
                    cur_a = abs(float(cur_ma)) / 1000.0
                else:
                    cur_a = abs(float(m.get("current_raw", 0) or 0)) * 0.0065
                excess = cur_a - limit
                if excess >= 0.0 and excess >= worst_excess:
                    worst_excess = excess
                    worst_joint = k
                    worst_cur_a = cur_a
        if worst_joint:
            self.last_recoil_at = now
            return worst_joint, worst_cur_a
        return None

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


class AdaptivePolicy:
    """轻量在线自适应博弈策略（指数衰减 UCB1 连招权重 + 对手高频来剑方向记忆）。"""

    _THREAT_TO_BLOCK = {
        "HIGH": "BLOCK_HIGH",
        "LEFT": "BLOCK_LEFT",
        "RIGHT": "BLOCK_RIGHT",
        "LOW": "SHIELD_COUNTER_PUSH",
        "CENTER": "SHIELD_FORTRESS",
    }
    _OPEN_BONUS_COMBOS = {
        "HIGH": (
            "overhead_cleave", "halo_diagonal_cleave", "imperial_finisher", "dragon_ascent",
            "tempest_four_hit", "scissor_cross_execution", "long_lunge_meteor",
        ),
        "LEFT": (
            "double_sweep", "side_waltz_slash", "cross_x_slash", "scissor_cross_execution",
            "backhand_whip", "infinity_flourish", "fencer_trifecta",
        ),
        "RIGHT": (
            "side_waltz_slash", "halo_diagonal_cleave", "twister_waltz", "shield_crush_counter",
            "bastion_bash_barrage", "shield_ram_riposte", "whirlwind_flurry",
        ),
        "CENTER": (
            "long_lunge_meteor", "low_high_feint_combo", "salute_honor_duel", "pierce_lunge",
            "bastion_bash_barrage", "shield_crush_counter", "meteor_cleave_storm",
        ),
    }

    def __init__(self, *, decay: float = 0.88, explore_c: float = 0.78):
        self.decay = float(decay)
        self.explore_c = float(explore_c)
        self.tries: dict[str, float] = {}
        self.rewards: dict[str, float] = {}
        self.recent_combos: list[str] = []
        self.opp_threats: dict[str, float] = {k: 0.0 for k in self._THREAT_TO_BLOCK}

    def note_chosen(self, combo_name: str) -> None:
        if not combo_name:
            return
        self.recent_combos.append(combo_name)
        if len(self.recent_combos) > 5:
            self.recent_combos = self.recent_combos[-5:]

    def choose_combo(self, pool: list[str], prev_combo: str, open_side: str, rng) -> str:
        if not pool:
            return "pierce_lunge"
        total = sum(self.tries.get(c, 0.0) for c in pool)
        bonus_set = self._OPEN_BONUS_COMBOS.get(open_side, ())
        best_combo = pool[0]
        best_score = -1e9
        for c in pool:
            t = self.tries.get(c, 0.0)
            r = self.rewards.get(c, 0.0)
            mean = (r / t) if t > 1e-6 else 0.55
            ucb = mean + self.explore_c * math.sqrt(math.log(total + 2.0) / (t + 0.4))
            if c in bonus_set:
                ucb += 0.18
            # 强力近期防重复窗：近 5 招内不再反复打同 1~2 套连招
            if c == prev_combo or (self.recent_combos and c == self.recent_combos[-1]):
                ucb -= 1.35
            elif len(self.recent_combos) >= 2 and c in self.recent_combos[-2:]:
                ucb -= 0.75
            elif c in self.recent_combos:
                ucb -= 0.40
            ucb += rng.uniform(0.0, 0.30)
            if ucb > best_score:
                best_score = ucb
                best_combo = c
        self.note_chosen(best_combo)
        return best_combo

    def record_outcome(self, combo_name: str, reward: float) -> None:
        if not combo_name:
            return
        for k in list(self.tries.keys()):
            self.tries[k] *= self.decay
            self.rewards[k] *= self.decay
        self.tries[combo_name] = self.tries.get(combo_name, 0.0) + 1.0
        self.rewards[combo_name] = self.rewards.get(combo_name, 0.0) + max(0.0, min(1.0, float(reward)))

    def record_opp_threat(self, threat: str) -> None:
        if threat not in self.opp_threats:
            return
        for k in self.opp_threats:
            self.opp_threats[k] *= 0.95
        self.opp_threats[threat] += 1.0

    def preferred_guard_pose(self) -> str:
        best_k, best_v = max(self.opp_threats.items(), key=lambda kv: kv[1])
        if best_v >= 2.0:
            return self._THREAT_TO_BLOCK.get(best_k, "GUARD")
        return "GUARD"

    def top_combo(self, pool: list[str]) -> str:
        if not pool:
            return "pierce_lunge"
        return max(
            pool,
            key=lambda c: (self.rewards.get(c, 0.0) / self.tries[c]) if self.tries.get(c, 0.0) > 1e-6 else 0.50,
        )

    def summary(self, pool: list[str], top_n: int = 4) -> list[dict]:
        """返回 Bandit 选招统计（按平滑胜率降序，供实时战报展示）。"""
        rows = []
        for c in pool:
            t = self.tries.get(c, 0.0)
            r = self.rewards.get(c, 0.0)
            mean = (r / t) if t > 1e-6 else 0.50
            rows.append({
                "name": c,
                "zh": COMBO_ZH.get(c, c),
                "score_pct": round(100.0 * mean, 1),
                "tries": round(t, 1),
            })
        rows.sort(key=lambda x: (-x["score_pct"], -x["tries"], x["name"]))
        return rows[:max(1, int(top_n))]

    def threat_summary(self) -> dict[str, int]:
        """返回对手来剑方位分布百分比。"""
        tot = sum(self.opp_threats.values())
        if tot <= 1e-6:
            return {k: 0 for k in self._THREAT_TO_BLOCK}
        return {k: int(round(100.0 * v / tot)) for k, v in self.opp_threats.items()}


def _peer_estop_text(peer_id: str, msg: dict, kind: str) -> str:
    """对端 UDP 急停文案：附带对端上报的真实原因，避免一律显示「广播急停」而无法溯源。"""
    peer_reason = str(msg.get("reason", "") or "").strip()[:120]
    return f"收到 {peer_id} {kind}：{peer_reason}" if peer_reason else f"收到 {peer_id} {kind}"


def _http_client_tag(client_ip: str, user_agent: str) -> str:
    """HTTP 控制请求来源标签：IP + 简化 UA（区分手机网页 / Mac 浏览器 / curl / 面板脚本）。"""
    ua = str(user_agent or "")
    low = ua.lower()
    if not ua:
        kind = "无UA"
    elif low.startswith("curl"):
        kind = "curl"
    elif low.startswith("python-urllib") or low.startswith("python-requests"):
        kind = "python脚本/面板"
    elif "iphone" in low or "android" in low or "mobile" in low:
        kind = "手机浏览器"
    elif "macintosh" in low or "windows" in low or "x11" in low:
        kind = "电脑浏览器"
    else:
        kind = ua[:32]
    return f"HTTP {client_ip} {kind}"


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


def _make_virtual_arena(center_xy: tuple[float, float], axis_yaw: float, size_m: float = 2.8) -> Arena:
    """在任意空旷平地上以双车中点与连线方向生成隐形安全边界舞台（无需先验地图与 3×3 围栏）。"""
    half = max(1.6, float(size_m)) / 2.0
    c, s = math.cos(axis_yaw), math.sin(axis_yaw)
    origin = (center_xy[0] - half * c + half * s, center_xy[1] - half * s - half * c, axis_yaw)
    starts = {
        A: (center_xy[0] - 0.55 * c, center_xy[1] - 0.55 * s, axis_yaw),
        B: (center_xy[0] + 0.55 * c, center_xy[1] + 0.55 * s, _wrap_angle(axis_yaw + math.pi)),
    }
    return Arena(origin=origin, size=(2.0 * half, 2.0 * half), obstacles=(), starts=starts, fingerprint="open_space")


def detect_opponent_open_space(
    my_pose: tuple[float, float, float],
    bx: np.ndarray,
    by: np.ndarray,
    *,
    prev_opp_xy: tuple[float, float] | None = None,
    min_r: float = 0.36,
    max_r: float = 2.60,
    acq_max_r: float = 2.25,
    acq_half_fov_deg: float = 65.0,
    track_gate_m: float = 0.65,
    cluster_gap: float = 0.22,
    min_hits: int = 5,
    min_span: float = 0.12,
    max_span: float = 0.88,
    chassis_offset: float = 0.22,
) -> tuple[float, float, int, float, float] | None:
    """免建图开放场地纯激光雷达对手识别与连续锁敌（抗展馆围观路人与背景墙干扰）。"""
    if len(bx) == 0:
        return None
    mx, my, myaw = my_pose
    c, s = math.cos(myaw), math.sin(myaw)
    r2 = bx * bx + by * by
    mask = (r2 >= min_r * min_r) & (r2 <= max_r * max_r)
    if not np.any(mask):
        return None
    pts = list(zip(bx[mask].tolist(), by[mask].tolist()))
    n = len(pts)
    if n < 4:
        return None

    gap2 = cluster_gap * cluster_gap
    visited = [False] * n
    cands: list[tuple[float, float, int, float, float, float]] = []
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
        if len(comp) < 4:
            continue
        xs = [p[0] for p in comp]
        ys = [p[1] for p in comp]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if not (0.08 <= span <= max_span):
            continue
        cx_b = sum(xs) / len(comp)
        cy_b = sum(ys) / len(comp)
        ray_d = math.hypot(cx_b, cy_b)
        if ray_d < 1e-4:
            continue
        ox_b = cx_b + chassis_offset * (cx_b / ray_d)
        oy_b = cy_b + chassis_offset * (cy_b / ray_d)
        ox = mx + c * ox_b - s * oy_b
        oy = my + s * ox_b + c * oy_b
        dist = math.hypot(ox_b, oy_b)
        bearing = math.atan2(oy_b, ox_b)
        cands.append((ox, oy, len(comp), dist, bearing, span))

    if not cands:
        return None

    if prev_opp_xy is not None:
        gated = [
            item for item in cands
            if math.hypot(item[0] - prev_opp_xy[0], item[1] - prev_opp_xy[1]) <= track_gate_m
        ]
        if gated:
            best = min(gated, key=lambda item: math.hypot(item[0] - prev_opp_xy[0], item[1] - prev_opp_xy[1]))
            return (best[0], best[1], best[2], best[3], best[4])

    acq = [
        item for item in cands
        if item[2] >= min_hits
        and item[5] >= min_span
        and item[3] <= acq_max_r
        and abs(item[4]) <= math.radians(acq_half_fov_deg)
    ]
    if not acq:
        return None
    best = min(acq, key=lambda item: item[3] + 0.35 * abs(item[4]))
    return (best[0], best[1], best[2], best[3], best[4])


def estimate_lidar_peer_pose(
    my_pose: tuple[float, float, float],
    amcl_peer_xy: tuple[float, float],
    bx: np.ndarray,
    by: np.ndarray,
    *,
    front_radius: float = 0.03,
    bearing_gate_deg: float = 38.0,
    range_pad_m: float = 0.35,
    max_dist_delta_m: float = 0.35,
    max_bearing_delta_deg: float = 32.0,
    min_hits: int = 5,
) -> tuple[float, float, int] | None:
    """结合 AMCL 粗方向框选激光雷达对手前沿点簇，返回 (lidar_dist, bearing_rad, hits) 以抵消 AMCL 漂移。"""
    if len(bx) < min_hits:
        return None
    mx, my, myaw = my_pose
    ax, ay = amcl_peer_xy
    c, s = math.cos(myaw), math.sin(myaw)
    rel_x = c * (ax - mx) + s * (ay - my)
    rel_y = -s * (ax - mx) + c * (ay - my)
    amcl_dist = math.hypot(rel_x, rel_y)
    if not (0.50 <= amcl_dist <= 2.30):
        return None
    amcl_bearing = math.atan2(rel_y, rel_x)

    r = np.hypot(bx, by)
    ang = np.arctan2(by, bx)
    ang_diff = np.abs((ang - amcl_bearing + math.pi) % (2.0 * math.pi) - math.pi)
    mask = (ang_diff <= math.radians(bearing_gate_deg)) & (r >= 0.42) & (r <= min(amcl_dist + range_pad_m, 2.35))
    if int(np.sum(mask)) < min_hits:
        return None

    bx_s, by_s, r_s = bx[mask], by[mask], r[mask]
    order = np.argsort(r_s)
    r0 = float(r_s[order[min(2, len(order) - 1)]])
    band = r_s <= r0 + 0.24
    if int(np.sum(band)) < min_hits:
        return None

    cbx, cby, cr = bx_s[band], by_s[band], r_s[band]
    mean_bx = float(np.mean(cbx))
    mean_by = float(np.mean(cby))
    ray_len = math.hypot(mean_bx, mean_by)
    if ray_len < 1e-4:
        return None
    ux_r, uy_r = mean_bx / ray_len, mean_by / ray_len
    perp = -uy_r * cbx + ux_r * cby
    transverse_span = float(np.max(perp) - np.min(perp))
    if transverse_span > 0.72:
        return None

    front_r = float(np.percentile(cr, 15))
    lidar_dist = front_r + front_radius
    bearing_c = math.atan2(mean_by, mean_bx)
    if (
        abs(lidar_dist - amcl_dist) > max_dist_delta_m
        or abs(_wrap_angle(bearing_c - amcl_bearing)) > math.radians(max_bearing_delta_deg)
    ):
        return None
    return (lidar_dist, bearing_c, int(len(cr)))


class OnboardDuelEngine(Node):
    def __init__(self, args):
        super().__init__(f"duel_onboard_{args.robot_id}")
        self.args = args
        self.robot_id = args.robot_id
        self.peer_id = B if self.robot_id == A else A
        self.standalone = bool(getattr(args, "standalone", False))
        self.map_free = bool(getattr(args, "no_map", False))
        self.virtual_size = float(getattr(args, "virtual_size", 2.8) or 2.8)
        self.is_master = self.robot_id == A

        if self.map_free:
            self.arena = _make_virtual_arena((0.0, 0.0), 0.0, self.virtual_size)
            self.map_data = None
            self.mid = (0.0, 0.0)
        else:
            self.arena = Arena.load(args.arena, args.map)
            self.map_data = _load_map_grid(args.map)
            sa, sb = self.arena.starts[A], self.arena.starts[B]
            self.mid = ((sa[0] + sb[0]) / 2.0, (sa[1] + sb[1]) / 2.0)
        self.wall_margin = max(args.base_radius, 0.48) + 0.08
        self.rail_margin = max(args.base_radius, 0.48) + 0.03
        self.max_orbit_r = min(
            ORBIT_RADIUS_MAX, max(0.45, _wall_clearance(self.arena, self.mid) - self.wall_margin)
        )
        self._map_preview_walls: list[list[float]] = self._build_map_preview_walls()

        # 本机传感器/诊断状态
        self.http_port = int(getattr(args, "http_port", 8765))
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
        self.max_temp_c = 0.0
        self.peer_max_temp_c = 0.0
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

        # ROS 发布/订阅/服务（无网/免建图模式直发 /cmd_vel 过 collision_monitor 硬防撞，不依赖 duel_base 跨网心跳）
        cmd_topic = "/cmd_vel" if (self.standalone or self.map_free) else "/cmd_vel_duel"
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 1)
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.arbiter_cli = self.create_client(SetBool, "/alohamini_duel_base/command_enable")
        self.actuator_cli = self.create_client(SetBool, "/alohamini_lerobot_bridge/command_enable")
        self.amcl_update_cli = self.create_client(Empty, "/request_nomotion_update")

        self.tf_buf: Buffer | None = None
        self.tf_listener: TransformListener | None = None
        if self.standalone and not self.map_free:
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, 10)
        elif self.map_free:
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)
            self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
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

        # 前置单目轻量化视觉（127.0.0.1:vision_port UDP 接收，超时自动降级纯雷达/状态机）
        self.vision_port = int(getattr(args, "vision_port", 5596) or 0)
        self.vision_sock = None
        if self.vision_port > 0:
            try:
                vsock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                vsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                vsock.bind(("127.0.0.1", self.vision_port))
                vsock.setblocking(False)
                self.vision_sock = vsock
            except OSError:
                self.vision_sock = None
        self.vision_rx_at = -math.inf
        self.vision_fps = 0.0
        self.vision_threat = "NONE"
        self.vision_threat_active = False
        self.vision_open_side = "NONE"
        self.vision_contact = False
        self.vision_shield_cx = 0.0
        self.vision_opp_sword_ok = False
        self.vision_opp_shield_ok = False
        self.vision_backend = "color"
        self.peer_vision_contact = False
        self._match_attacks = 0
        self._match_hits = 0
        self._match_blocks = 0

        # 无网/免建图纯激光雷达对手追踪、6 层硬安全护盾与独立反应式 AI 状态
        self.lidar_opp_xy: tuple[float, float] | None = None
        self.lidar_opp_hits = 0
        self.lidar_opp_at = -math.inf
        self.lidar_opp_v_close = 0.0
        self.lidar_opp_dist = 0.0
        self.lidar_opp_err_deg = 180.0
        self._lidar_peer_dist: float = 0.0
        self._lidar_peer_bearing: float = 0.0
        self._lidar_peer_at: float = -math.inf
        self._lidar_peer_hits: int = 0
        self._prev_opp_dist: float | None = None
        self._prev_opp_at = -math.inf
        self._opp_still_xy: tuple[float, float] | None = None
        self._opp_still_since: float = -math.inf
        self._raw_base_pts: tuple[np.ndarray, np.ndarray] | None = None
        self._raw_min_r: float = math.inf
        self._raw_intrusion_frames: int = 0
        self._fit_low_since: float = -math.inf
        self._volt_low_since: float = -math.inf
        self._al_volt_low_since: float = -math.inf
        self._bridge_fault_since: float = -math.inf
        self._volt_hist: deque[float] = deque(maxlen=5)
        self._temp_hist: deque[float] = deque(maxlen=5)
        self._estop_log: deque[dict] = deque(maxlen=12)
        self._opp_lost_since: float = -math.inf
        self.safety_guard: str = "6层硬安全护盾就绪"
        self.peer_opp_ok = False
        self.peer_opp_dist = 0.0
        self.peer_opp_err_deg = 180.0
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
        self._reloc_is_silent = False
        self._finished_reloc_done = False
        self._show_panel_seq = 0
        self._show_panel_req_id = 0
        self._last_peer_show_panel_id = 0

        # 高层博弈流程状态
        self.phase = "IDLE"  # IDLE | LOCALIZING | READY_WAIT | COUNTDOWN | ARMING | RAISING | FIGHTING | CELEBRATING | STOWING | FINISHED | ESTOP | ERROR
        self.local_ready = False
        self.last_event = (
            "免建图开放场地模式就绪：将两车面对面摆放后点击「开始博弈」"
            if self.map_free
            else "已就绪，点击「开始博弈」准备开战"
        )
        self.error_msg = ""
        self.match_id = 0
        self.peer_match_id = 0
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
        self.dynamic_strike_pose: str = ""
        self._in_pursuit: bool = False
        self._reset_target_s: float = 0.95
        self._sa_dynamic_strike: str = ""

        # 去中心化双独立智能体策略状态（A/B 各自独立思考，A 在联机时额外兼任纯裁判）
        self.bandit = AdaptivePolicy()
        self._agent_state: str = "orbit"
        self._agent_state_since: float = time.monotonic()
        self._agent_rng = random.Random(hash((self.robot_id, time.time_ns())))
        self._agent_combo_name: str = "pierce_lunge"
        self._agent_combo_idx: int = 0
        self._agent_combo_step_since: float = time.monotonic()
        self._agent_dynamic_strike: str = ""
        self._agent_in_pursuit: bool = False
        self._agent_pursuit_count: int = 0
        self._raising_at: float = -math.inf
        self._celebrating_at: float = -math.inf
        self._agent_next_attack_at: float = time.monotonic() + self._agent_rng.uniform(0.40, 0.70)
        self._block_cooldown_until: float = 0.0
        self._block_hold_s: float = 0.34
        self._cur_sword_pose: str = "GUARD"
        self._cur_shield_pose: str = "GUARD"
        self._agent_footwork: str = "flank_cut" if self.robot_id == B else "press_stalk"
        self._agent_footwork_until: float = time.monotonic() + 1.1
        self._agent_orbit_dir: float = 1.0 if self.robot_id == B else -1.0
        self._agent_anchor_xy: tuple[float, float] | None = None
        self._agent_block_pose: str = "BLOCK_HIGH"
        self._agent_counter_pose: str = "PIERCE_THRUST"
        self._agent_escape_side: float = 1.0
        self._agent_reset_dur: float = 0.90
        self._agent_aim_start: float = -math.inf
        self._agent_lunge_start: tuple[float, float] | None = None
        self._agent_striking: bool = False
        self._agent_strike_since: float = math.inf
        self._last_taunt_at: float = -math.inf
        self._taunt_until: float = -math.inf
        self.peer_combat_state: str = "orbit"
        self.peer_striking: bool = False
        self._peer_strike_since: float = math.inf
        self.peer_combo_name: str = "pierce_lunge"
        self.peer_sword_pose: str = "GUARD"
        self.peer_shield_pose: str = "GUARD"
        self.peer_vision_open_side: str = "NONE"
        self.peer_vision_shield_ok: bool = False
        self._ref_clash_seq: int = 0
        self._applied_ref_clash_seq: int = 0
        self._ref_last_winner: str = ""
        self._ref_last_was_block: bool = False
        self._ref_last_event: str = ""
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
        self._recoil_until: float = 0.0
        self._recoil_mode: str = ""
        self._react_until: float = 0.0
        self._react_mode: str = ""
        self.auto_loop_enabled: bool = False
        self._auto_loop_next_at: float = 0.0
        self._auto_loop_launch: bool = False
        self._auto_loop_wait_reason: str = ""
        self._peer_auto_loop_rem_s: float = 0.0
        self._arm_target_r: tuple[float, ...] | None = None
        self._arm_target_l: tuple[float, ...] | None = None
        self._arm_target_due_at: float = 0.0
        self._stall_since: float | None = None
        self._last_stall_recoil_at: float = -math.inf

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

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = _yaw_of(q)
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            return
        now = time.monotonic()
        with self.lock:
            self.local_pose = (float(p.x), float(p.y), yaw)
            self.status_rx_at = now

    def _recenter_virtual_arena(self, my_pose: tuple[float, float, float], opp_xy: tuple[float, float]):
        """按当前双车位置动态重置开放场地虚拟安全舞台（无先验地图防跑飞边界）。"""
        mid = ((my_pose[0] + opp_xy[0]) / 2.0, (my_pose[1] + opp_xy[1]) / 2.0)
        axis_yaw = math.atan2(opp_xy[1] - my_pose[1], opp_xy[0] - my_pose[0])
        arena = _make_virtual_arena(mid, axis_yaw, self.virtual_size)
        self.arena = arena
        self.mid = mid
        self.max_orbit_r = min(
            ORBIT_RADIUS_MAX, max(0.45, _wall_clearance(self.arena, self.mid) - self.wall_margin)
        )

    def _build_map_preview_walls(self) -> list[list[float]]:
        if self.map_free or self.map_data is None:
            return []
        ys, xs = np.nonzero(self.map_data["occ"])
        if len(xs) == 0:
            return []
        res = float(self.map_data["res"])
        ox = float(self.map_data["ox"])
        oy = float(self.map_data["oy"])
        h = int(self.map_data["h"])
        step = max(1, len(xs) // 450)
        walls: list[list[float]] = []
        for gx, gy in zip(xs[::step][:450], ys[::step][:450]):
            wx = ox + (float(gx) + 0.5) * res
            wy = oy + (float(h - 1 - int(gy)) + 0.5) * res
            lx, ly = self.arena.local((wx, wy))
            walls.append([round(float(lx), 3), round(float(ly), 3)])
        return walls

    def get_map_preview(self) -> dict:
        with self.lock:
            arena = self.arena
            walls = self._map_preview_walls
        return {
            "map_free": self.map_free,
            "size": [round(float(arena.size[0]), 3), round(float(arena.size[1]), 3)],
            "origin": [round(float(v), 4) for v in arena.origin],
            "obstacles": [list(b) for b in arena.obstacles],
            "walls": walls,
        }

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
                opp_pose_fit = self.peer_pose_ros or self.peer_pose_udp or self.lidar_opp_xy
            if self.map_free:
                bx, by = scan_to_base_points(msg, stride=2)
                r_all = np.hypot(bx, by)
                ext = r_all >= SA_RAW_SELF_R
                bx_e, by_e, r_e = bx[ext], by[ext], r_all[ext]
                intrusion_hits = int(np.sum(r_e < SA_RAW_INTRUSION_M))
                raw_min = float(np.min(r_e)) if len(r_e) >= 3 else math.inf
                with self.lock:
                    prev_xy = (
                        self.lidar_opp_xy
                        if (
                            self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING")
                            and self.lidar_opp_xy is not None
                            and now - self.lidar_opp_at < 1.8
                        )
                        else None
                    )
                det = detect_opponent_open_space(pose, bx, by, prev_opp_xy=prev_xy) if pose is not None else None
                with self.lock:
                    self._raw_base_pts = (bx_e, by_e)
                    self._raw_min_r = raw_min
                    if intrusion_hits >= 5:
                        self._raw_intrusion_frames += 1
                    else:
                        self._raw_intrusion_frames = 0
                    if det is not None:
                        ox, oy, hits, _dist_det, bearing = det
                        if (
                            self.lidar_opp_xy is not None
                            and now - self.lidar_opp_at < 0.8
                            and math.hypot(ox - self.lidar_opp_xy[0], oy - self.lidar_opp_xy[1]) < 0.55
                        ):
                            sx = 0.55 * self.lidar_opp_xy[0] + 0.45 * ox
                            sy = 0.55 * self.lidar_opp_xy[1] + 0.45 * oy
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
                        self.lidar_opp_dist = dist_now
                        self.lidar_opp_err_deg = abs(math.degrees(bearing))
                        self.fit_pct = 100.0
                    elif now - self.lidar_opp_at >= LIDAR_OPP_STALE_S:
                        self.fit_pct = 0.0
                return
            need_fit = pose is not None and (now - self._last_fit_at >= 0.45)
            bx, by = scan_to_base_points(msg, stride=2)
            r_all = np.hypot(bx, by)
            ext = r_all >= SA_RAW_SELF_R
            bx_e, by_e, r_e = bx[ext], by[ext], r_all[ext]
            intrusion_hits = int(np.sum(r_e < SA_RAW_INTRUSION_M))
            raw_min = float(np.min(r_e)) if len(r_e) >= 3 else math.inf
            if need_fit and pose is not None and self.map_data is not None:
                self._last_fit_at = now
                ex_xy = opp_pose_fit[:2] if opp_pose_fit is not None else None
                fit = round(wall_fit_ratio(self.map_data, pose, bx, by, exclude_xy=ex_xy) * 100.0, 1)
            else:
                fit = None
            with self.lock:
                self._raw_base_pts = (bx_e, by_e)
                self._raw_min_r = raw_min
                if intrusion_hits >= 5:
                    self._raw_intrusion_frames += 1
                else:
                    self._raw_intrusion_frames = 0
                if fit is not None:
                    self.fit_pct = fit
            if not self.standalone and pose is not None and opp_pose_fit is not None:
                est = estimate_lidar_peer_pose(pose, opp_pose_fit[:2], bx_e, by_e)
                if est is not None:
                    ld, lb, lhits = est
                    with self.lock:
                        if (now - self._lidar_peer_at) < 0.8 and abs(ld - self._lidar_peer_dist) < 0.30:
                            self._lidar_peer_dist = 0.55 * self._lidar_peer_dist + 0.45 * ld
                            self._lidar_peer_bearing = _wrap_angle(
                                self._lidar_peer_bearing + 0.45 * _wrap_angle(lb - self._lidar_peer_bearing)
                            )
                        else:
                            self._lidar_peer_dist = ld
                            self._lidar_peer_bearing = lb
                        self._lidar_peer_at = now
                        self._lidar_peer_hits = lhits
            if self.standalone:
                det = detect_opponent_from_scan(self.arena, pose, bx, by) if pose is not None else None
                with self.lock:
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
                    cmd_en = vals.get("command_enabled") == "true"
                    self.actuator_enabled = cmd_en
                    if not cmd_en:
                        self._last_arms = (None, None)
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
                    (
                        self.lidar_opp_xy
                        if (self.lidar_opp_xy is not None and (now - self.lidar_opp_at) < LIDAR_OPP_STALE_S)
                        else None
                    )
                    if (self.standalone or self.map_free)
                    else (
                        self.peer_pose_ros[:2]
                        if (self.peer_pose_ros is not None and now - self.peer_pose_ros_at < 0.8)
                        else (self.peer_pose_udp[:2] if self.peer_pose_udp is not None else None)
                    )
                )
                in_active_arms = self.phase in ("RAISING", "FIGHTING", "CELEBRATING")
                in_stowing = self.phase == "STOWING"
                in_fight = self.phase == "FIGHTING"
                in_combo = self.standalone or self.combat_state in ("combo", "counter")
            if in_stowing:
                oc = self.impact_det.check_overcurrent(motors, now)
                if oc is not None:
                    self._local_disable_now()
                    with self.lock:
                        self.last_event = f"🛡️ {self.robot_id} 收臂轻触保护（{oc[0]} {oc[1]:.2f}A），已安全停臂"
            elif in_active_arms:
                oc = self.impact_det.check_overcurrent(motors, now)
                if oc is not None:
                    jname, cur_a = oc
                    self._classify_and_unhook(now, jname=jname, reason=f"{jname} {cur_a:.2f}A")
                else:
                    stall = self._check_arm_stall(motors, now)
                    if stall is not None:
                        jname, err_rad, cur_a = stall
                        self._classify_and_unhook(
                            now,
                            jname=jname,
                            reason=f"{jname} 滞后{err_rad:.2f}rad/{cur_a:.2f}A",
                        )
            in_range = (
                in_fight
                and in_combo
                and my_p is not None
                and opp_xy is not None
                and math.dist(my_p[:2], opp_xy) <= 1.18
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
                    if isinstance(m, dict) and 80 <= m.get("voltage_raw", 0) <= 140
                ]
                temps = [
                    float(m.get("temperature_raw", 0) or 0)
                    for m in motors.values()
                    if isinstance(m, dict) and 10 <= float(m.get("temperature_raw", 0) or 0) <= 95
                ]
                if volts or temps:
                    with self.lock:
                        if volts:
                            self._volt_hist.append(min(volts))
                            self.battery_v = round(float(statistics.median(self._volt_hist)), 1)
                        if temps:
                            self._temp_hist.append(max(temps))
                            self.max_temp_c = round(float(statistics.median(self._temp_hist)), 1)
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

    def _check_arm_stall(self, motors: dict, now: float) -> tuple[str, float, float] | None:
        """基于关节跟踪滞后与电流突升，识别未达硬件过流阈值的机械卡滞/互勾。"""
        with self.lock:
            t_r = self._arm_target_r
            t_l = self._arm_target_l
            due_at = self._arm_target_due_at
            recoil_until = self._recoil_until
            last_stall_at = self._last_stall_recoil_at
            if t_r is None or t_l is None:
                return None
            if (
                now < due_at + 0.15
                or now < recoil_until
                or (now - last_stall_at) < 1.1
                or not all(j in self.joint_positions for j in RIGHT_ARM_JOINTS[:5])
                or not all(j in self.joint_positions for j in LEFT_ARM_JOINTS[:5])
            ):
                self._stall_since = None
                return None
            pos_snap = {j: self.joint_positions[j] for j in RIGHT_ARM_JOINTS[:5] + LEFT_ARM_JOINTS[:5]}

        worst_joint = ""
        max_err = 0.0
        for idx in range(5):
            jr = RIGHT_ARM_JOINTS[idx]
            er = abs(pos_snap[jr] - t_r[idx])
            if er > max_err:
                max_err = er
                worst_joint = jr
            jl = LEFT_ARM_JOINTS[idx]
            el = abs(pos_snap[jl] - t_l[idx])
            if el > max_err:
                max_err = el
                worst_joint = jl

        max_cur_a = 0.0
        for k in self.impact_det._WRIST_OVERCURRENT_JOINTS + self.impact_det._OTHER_ARM_OVERCURRENT_JOINTS:
            m = motors.get(k)
            if not isinstance(m, dict):
                continue
            cur_ma = m.get("current_ma")
            if cur_ma is not None:
                cur_a = abs(float(cur_ma)) / 1000.0
            else:
                cur_a = abs(float(m.get("current_raw", 0) or 0)) * 0.0065
            if cur_a > max_cur_a:
                max_cur_a = cur_a

        stalled = (max_err >= 0.24 and max_cur_a >= 0.65) or (max_err >= 0.40)
        with self.lock:
            if not stalled:
                self._stall_since = None
                return None
            if self._stall_since is None:
                self._stall_since = now
                return None
            if now - self._stall_since < 0.10:
                return None
            self._stall_since = None
            self._last_stall_recoil_at = now
        return worst_joint, max_err, max_cur_a

    def _classify_and_unhook(self, now: float, *, jname: str, reason: str) -> None:
        """实时 3D URDF FK 分辨同机剑盾互卡 vs 对车互勾，执行定向外展脱钩。"""
        with self.lock:
            if (
                all(j in self.joint_positions for j in RIGHT_ARM_JOINTS)
                and all(j in self.joint_positions for j in LEFT_ARM_JOINTS)
            ):
                actual_r = tuple(self.joint_positions[j] for j in RIGHT_ARM_JOINTS)
                actual_l = tuple(self.joint_positions[j] for j in LEFT_ARM_JOINTS)
            else:
                actual_r = None
                actual_l = None

        if actual_r is not None and actual_l is not None:
            blade_d, wrist_dx = sword_shield_clearance_m(actual_r, actual_l)
        else:
            blade_d, wrist_dx = math.inf, math.inf

        is_self_hook = (SWORD_HAND.get(self.robot_id, "right") != "left") and (
            blade_d < SELF_HOOK_DETECT_DIST_M or wrist_dx < SELF_HOOK_DETECT_DX_M
        )
        if is_self_hook:
            self._set_arms("UNHOOK_SWORD", "UNHOOK_SHIELD", 0.36, force=True)
            with self.lock:
                self._recoil_until = now + 0.72
                self._recoil_mode = "self_hook"
                self._last_stall_recoil_at = now
                self._stall_since = None
                self.last_impact_at = now
                self.last_impact_kind = "self_unhook"
                self.impact_count += 1
                self._impact_seq += 1
                self.last_event = f"🔓 {self.robot_id} 检测到剑盾卡滞({reason}, d={blade_d:.2f}m)，双臂外展自动脱钩！"
        else:
            self._set_arms("HIGH_READY" if "right" in jname else "GUARD", "SHIELD_WIDE", 0.30, force=True)
            with self.lock:
                self._recoil_until = now + 0.60
                self._recoil_mode = "peer_hook"
                self._last_stall_recoil_at = now
                self._stall_since = None
                self.last_impact_at = now
                self.last_impact_kind = "sword_recoil" if "right" in jname else "shield_recoil"
                self.impact_count += 1
                self._impact_seq += 1
                self.last_event = f"🛡️ {self.robot_id} 防堵转瞬弹回({reason})，直退脱钩！"

    def _strike_wf_reached(self, pose_name: str, tol: float = 0.18) -> bool:
        target = RIGHT_ARM_POSES.get(pose_name)
        if target is None:
            return True
        with self.lock:
            actual = self.joint_positions.get(RIGHT_ARM_JOINTS[3])
        if actual is None:
            return True
        target_wf = float(target[3])
        if target_wf >= 0.45:
            return actual >= target_wf - tol
        return abs(actual - target_wf) <= tol

    def _set_arms(self, sword_pose: str, shield_pose: str, duration_s: float = 0.65, *, force: bool = False):
        if not self._arms_ready():
            return
        if SWORD_HAND.get(self.robot_id, "right") == "left":
            left_t = LEFT_SWORD_POSES[sword_pose]
            right_t = RIGHT_SHIELD_POSES[shield_pose]
        else:
            right_t = sword_pose_targets(self.robot_id, sword_pose)
            left_t = shield_pose_targets(self.robot_id, shield_pose)
            if shield_pose not in (
                "REST",
                "SHIELD_WIDE",
                "UNHOOK_SHIELD",
                "SHIELD_FLINCH",
                "SHIELD_SALUTE",
                "SHIELD_TAUNT",
                "SHIELD_VICTORY",
                "SHIELD_VICTORY_R",
                "SHIELD_BOW",
            ):
                blade_d, wrist_dx = sword_shield_clearance_m(right_t, left_t)
                if blade_d < SELF_HOOK_PREVENT_DIST_M or wrist_dx < SELF_HOOK_PREVENT_DX_M:
                    shield_pose = "BLOCK_LEFT"
                    left_t = shield_pose_targets(self.robot_id, shield_pose)
        if not force and self._last_arms == (sword_pose, shield_pose):
            return
        now = time.monotonic()
        if not force and now < self._arm_target_due_at - 0.08:
            return
        self._last_arms = (sword_pose, shield_pose)
        self._cur_sword_pose = sword_pose
        self._cur_shield_pose = shield_pose
        dur = max(0.18, float(duration_s))
        r_start = self._arm_start_snapshot(RIGHT_ARM_JOINTS)
        l_start = self._arm_start_snapshot(LEFT_ARM_JOINTS)
        r_dur = dur
        phys_due_s = dur
        if SWORD_HAND.get(self.robot_id, "right") != "left" and r_start is not None and len(r_start) >= 5:
            wf_delta = abs(float(right_t[3]) - float(r_start[3]))
            max_delta = max(abs(float(right_t[idx]) - float(r_start[idx])) for idx in range(5))
            r_dur = max(dur, 0.20 + 0.22 * wf_delta, 0.20 + 0.20 * max_delta)
            phys_due_s = max(r_dur, dur, 0.20 + 0.36 * wf_delta, 0.20 + 0.32 * max_delta)
        self.impact_det.notify_arm_command(now)
        with self.lock:
            self._arm_target_r = tuple(float(v) for v in right_t)
            self._arm_target_l = tuple(float(v) for v in left_t)
            self._arm_target_due_at = now + phys_due_s
        r_steps = 5 if sword_pose in ("REST", "BOW_DEFEAT") else 1
        l_steps = 5 if shield_pose in ("REST", "SHIELD_BOW") else 1
        r_fut = self.right_arm.send_goal_async(
            _arm_goal(RIGHT_ARM_JOINTS, right_t, r_dur, start_positions=r_start, curve_steps=r_steps)
        )
        l_fut = self.left_arm.send_goal_async(
            _arm_goal(LEFT_ARM_JOINTS, left_t, dur, start_positions=l_start, curve_steps=l_steps)
        )
        r_fut.add_done_callback(lambda f, pose=sword_pose: self._log_arm_goal_ack("right", pose, f))
        l_fut.add_done_callback(lambda f, pose=shield_pose: self._log_arm_goal_ack("left", pose, f))
        self.arm_commands += 1

    def _log_arm_goal_ack(self, side: str, pose: str, fut) -> None:
        try:
            handle = fut.result()
            if not handle.accepted:
                self.get_logger().warning(f"{side}_arm goal REJECTED for pose={pose}")
                return
            res_fut = handle.get_result_async()
            res_fut.add_done_callback(lambda rf, s=side, p=pose: self._log_arm_goal_res(s, p, rf))
        except Exception as exc:
            self.get_logger().warning(f"{side}_arm goal ack error ({pose}): {exc}")

    def _log_arm_goal_res(self, side: str, pose: str, fut) -> None:
        try:
            res = fut.result().result
            if res.error_code not in (0, -1):
                self.get_logger().warning(
                    f"{side}_arm goal aborted ({pose}): code={res.error_code} msg={res.error_string}"
                )
        except Exception:
            pass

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
        # 零时间戳令 AMCL 取最新 TF，避免因时间微超前触发 Failed to transform initial pose in time
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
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
            if addr[0] != self.peer_ip:
                old_ip = self.peer_ip
                self.peer_ip = addr[0]
                if self.phase == "IDLE" and (not old_ip or old_ip != self.peer_ip):
                    self.last_event = f"📡 已自动发现并锁连对端 {self.peer_id} ({self.peer_ip})"
            mtype = msg.get("t")
            if mtype == "show_panel":
                ev_id = int(msg.get("ev_id", 0))
                if ev_id and ev_id != self._last_peer_show_panel_id:
                    self._last_peer_show_panel_id = ev_id
                    self.trigger_show_panel(broadcast_peer=False)
                if self.standalone:
                    continue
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
                elif mtype == "estop" and self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
                    self._enter_estop(
                        _peer_estop_text(self.peer_id, msg, "联动急停信号"),
                        broadcast_peer=False,
                        keep_auto_loop=bool(msg.get("keep_al", False)),
                        source=f"UDP {addr[0]}",
                    )
                continue
            self.peer_rx_at = now
            if mtype == "estop":
                self._enter_estop(
                    _peer_estop_text(self.peer_id, msg, "广播急停信号"),
                    broadcast_peer=False,
                    keep_auto_loop=bool(msg.get("keep_al", False)),
                    source=f"UDP {addr[0]}",
                )
            elif mtype == "auto_loop":
                self._apply_auto_loop_flag(bool(msg.get("enabled", False)), now)
            elif mtype == "remote_start":
                if self.is_master:
                    self.trigger_start_both()
            elif mtype == "reloc_data":
                self._on_peer_reloc_data(msg)
            elif mtype == "reloc_result":
                self._on_reloc_result(msg)
            elif mtype == "sync":
                self._on_peer_sync(msg, now)

    def _drain_vision(self, now: float):
        if self.vision_sock is None:
            return
        latest = None
        for _ in range(32):
            try:
                data, _ = self.vision_sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
                if msg.get("t") == "vis":
                    latest = msg
            except Exception:
                continue
        if latest is None:
            return
        opp_sw = latest.get("opp_sw") or {}
        sh = latest.get("shield") or {}
        with self.lock:
            self.vision_rx_at = now
            self.vision_fps = float(latest.get("fps", 0.0) or 0.0)
            self.vision_threat = str(latest.get("threat", "NONE") or "NONE")
            self.vision_threat_active = bool(latest.get("threat_active", False))
            self.vision_open_side = str(latest.get("open_side", "NONE") or "NONE")
            self.vision_contact = bool(latest.get("contact", False))
            self.vision_opp_sword_ok = bool(opp_sw.get("ok", False))
            self.vision_opp_shield_ok = bool(sh.get("ok", False))
            self.vision_shield_cx = float(sh.get("cx", 0.0) or 0.0) if self.vision_opp_shield_ok else 0.0
            self.vision_backend = str(latest.get("backend", "color") or "color")

    def _vision_fresh(self, now: float) -> bool:
        return (now - self.vision_rx_at) < 0.50

    def _vision_block_pose(self, now: float, fallback: str) -> str:
        if not (self._vision_fresh(now) and self.vision_opp_sword_ok):
            return fallback
        mapping = {
            "HIGH": "BLOCK_HIGH",
            "LEFT": "BLOCK_LEFT",
            "RIGHT": "BLOCK_RIGHT",
            "LOW": "SHIELD_COUNTER_PUSH",
            "CENTER": "SHIELD_FORTRESS",
        }
        return mapping.get(self.vision_threat, fallback)

    def _vision_choose_combo(self, now: float, pool: list[str], prev_combo: str, rng) -> str:
        if self._vision_fresh(now) and self.vision_opp_shield_ok:
            open_side = self.vision_open_side
            if open_side == "HIGH":
                pref = ["overhead_cleave", "pierce_lunge"]
            elif open_side in ("LEFT", "RIGHT"):
                pref = ["double_sweep", "bait_riposte"]
            elif open_side == "CENTER":
                pref = ["pierce_lunge", "low_uppercut"]
            else:
                pref = []
            avail = [c for c in pref if c in pool and c != prev_combo] or [c for c in pref if c in pool]
            if avail:
                return rng.choice(avail)
        choices = [c for c in pool if c != prev_combo] or pool
        return rng.choice(choices)

    def _vision_aim_yaw(self, now: float, base_yaw: float, dist: float) -> float:
        if self._vision_fresh(now) and self.vision_opp_shield_ok and dist <= 1.30:
            # 画面 +cx 在右侧对应顺时针微转（负偏航角），上限 ±0.10 rad (约 ±5.7°)
            nudge = max(-0.10, min(0.10, -0.18 * self.vision_shield_cx))
            return _wrap_angle(base_yaw + nudge)
        return base_yaw

    def _score_tempo(self, rid: str) -> tuple[float, str]:
        other = B if rid == A else A
        diff = int(self.scores.get(rid, 0)) - int(self.scores.get(other, 0))
        if diff < 0:
            return (0.78, "压迫追分")
        if diff > 0:
            return (1.32, "稳守反击")
        return (1.08, "均势博弈")

    def _vision_adapt_strike(self, now: float) -> tuple[str, str]:
        if self._agent_combo_name in SHOWCASE_COMBOS or self._agent_combo_name in (
            "overhead_cleave",
            "cross_x_slash",
            "low_uppercut",
            "double_sweep",
            "whirlwind_flurry",
        ):
            return ("", "")
        if self._vision_fresh(now) and self.vision_opp_shield_ok:
            if self.vision_open_side == "HIGH":
                return ("OVERHEAD_CLEAVE", "高位空档")
            if self.vision_open_side == "LEFT":
                return ("CROSS_SLASH_L", "左空档")
            if self.vision_open_side == "RIGHT":
                return ("CROSS_SLASH_R", "右空档")
        return ("", "")

    def _start_standalone_countdown(self, cd_s: float, event_msg: str) -> tuple[bool, str]:
        with self.lock:
            if self.bridge_level != 0 or self.bridge_fault:
                return False, f"桥接未就绪: {self.bridge_msg}"
            if 0.0 < self.battery_v < SA_MIN_START_VOLT:
                return False, f"电池电压过低({self.battery_v:.1f}V < {SA_MIN_START_VOLT:.1f}V)，请先充电"
            if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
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
            self.match_id = max(self.match_id + 1, int(time.time() * 1000))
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
        if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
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
                if self.phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING"):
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
            if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
                self._enter_estop(f"联动急停({self.peer_id}): {reason}", broadcast_peer=False)

    def _on_peer_reloc_data(self, msg: dict):
        if self.map_free or self.map_data is None:
            return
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
        peer_pose_msg = msg.get(self.peer_id)
        if my_pose:
            pose_t = (float(my_pose[0]), float(my_pose[1]), float(my_pose[2]))
            self._publish_initial_pose(pose_t)
            reloc_fit = None
            with self.lock:
                sc = self.last_scan
                md = self.map_data
            if sc is not None and md is not None:
                bx, by = scan_to_base_points(sc, stride=2)
                ex_xy = tuple(peer_pose_msg[:2]) if peer_pose_msg else None
                reloc_fit = round(wall_fit_ratio(md, pose_t, bx, by, exclude_xy=ex_xy) * 100.0, 1)
            now = time.monotonic()
            with self.lock:
                self.local_pose = pose_t
                if reloc_fit is not None:
                    self.fit_pct = reloc_fit
                # 下发新位姿后保留冷却窗口，避免 _on_scan 在 AMCL 收敛前用旧位姿覆写 fit_pct
                self._last_fit_at = now + RELOC_FIT_HOLD_S
                self._reloc_msg = f"重定位完成 (互见 A看B={msg.get('hab')}, B看A={msg.get('hba')})"
                self.last_event = self._reloc_msg
                if self.phase == "LOCALIZING":
                    self.phase = "READY_WAIT" if self.local_ready else "IDLE"

    def _on_peer_sync(self, msg: dict, now: float):
        with self.lock:
            self.peer_match_id = max(self.peer_match_id, int(msg.get("mid", 0) or 0))
            self.peer_ready = bool(msg.get("ready", False))
            self.peer_armed = bool(msg.get("armed", False))
            self.peer_fit_pct = float(msg.get("fit", 0.0))
            self.peer_bridge_ok = bool(msg.get("bridge_ok", False))
            self.peer_duel_online = bool(msg.get("online", False))
            self.peer_battery_v = float(msg.get("volt", 0.0))
            if "temp" in msg:
                self.peer_max_temp_c = float(msg.get("temp", 0.0) or 0.0)
            self.peer_phase = str(msg.get("phase", "IDLE"))
            pp = msg.get("pose")
            self.peer_pose_udp = (float(pp[0]), float(pp[1]), float(pp[2])) if pp else None
            self.peer_vision_contact = bool(msg.get("v_hit", False))
            self.peer_combat_state = str(msg.get("cst", self.peer_combat_state))
            new_stk = bool(msg.get("stk", False))
            if new_stk and not self.peer_striking:
                self._peer_strike_since = now
            elif not new_stk:
                self._peer_strike_since = math.inf
            self.peer_striking = new_stk
            pcn = msg.get("cn")
            if isinstance(pcn, str) and pcn in SA_COMBOS:
                self.peer_combo_name = pcn
            pswp = msg.get("swp")
            if isinstance(pswp, str) and pswp in RIGHT_ARM_POSES:
                self.peer_sword_pose = pswp
            pshp = msg.get("shp")
            if isinstance(pshp, str) and pshp in LEFT_ARM_POSES:
                self.peer_shield_pose = pshp
            self.peer_vision_open_side = str(msg.get("v_open", "NONE"))
            self.peer_vision_shield_ok = bool(msg.get("v_sh", False))
            im_seq = int(msg.get("im_seq", 0))
            if im_seq > self.peer_impact_seq:
                self.peer_impact_seq = im_seq
                self.peer_impact_kind = str(msg.get("im_kind", ""))
                self.peer_impact_at = now
            self.peer_opp_ok = bool(msg.get("opp_ok", False))
            self.peer_opp_dist = float(msg.get("opp_d", 0.0))
            self.peer_opp_err_deg = float(msg.get("opp_err", 180.0))

        req_id = int(msg.get("reloc_req", 0))
        if not self.map_free and req_id > self._reloc_handled_id:
            self._compute_local_reloc_modes(req_id)

        # B 车镜像 A 车发来的博弈状态
        if not self.is_master and "match" in msg and msg["match"]:
            self._apply_master_match(msg["match"], now)

    # ---------------- 分布式重定位 ----------------
    def _compute_local_reloc_modes(self, req_id: int):
        if self.map_free or self.map_data is None:
            return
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
        if self.map_free or self.map_data is None:
            return
        if not self.is_master or req_id <= self._reloc_done_id:
            return
        if self._reloc_local_data is None or self._reloc_peer_data is None:
            return
        if self._reloc_local_data[0] != req_id or self._reloc_peer_data[0] != req_id:
            return
        now_solve = time.monotonic()
        poses_cur = self._get_poses() if hasattr(self, "_get_poses") else None
        with self.lock:
            is_silent = bool(getattr(self, "_reloc_is_silent", False))
            cur_fit_a = float(getattr(self, "fit_pct", 0.0))
            cur_fit_b = float(getattr(self, "peer_fit_pct", 0.0))
            bearing_bad = False
            if (
                poses_cur is not None
                and (now_solve - float(getattr(self, "_lidar_peer_at", -math.inf))) < 1.5
                and float(getattr(self, "_lidar_peer_dist", 0.0)) > 0.0
            ):
                pa_c, pb_c = poses_cur[A], poses_cur[B]
                amcl_b = _wrap_angle(math.atan2(pb_c[1] - pa_c[1], pb_c[0] - pa_c[0]) - pa_c[2])
                bearing_bad = abs(math.degrees(_wrap_angle(amcl_b - self._lidar_peer_bearing))) > 25.0
        cur_pa = poses_cur.get(A) if poses_cur else None
        cur_pb = poses_cur.get(B) if poses_cur else None
        prev_poses = None
        if is_silent and not bearing_bad:
            cand_prev = {}
            if cur_pa is not None and cur_fit_a >= 55.0:
                cand_prev[A] = cur_pa
            if cur_pb is not None and cur_fit_b >= 55.0:
                cand_prev[B] = cur_pb
            if cand_prev:
                prev_poses = cand_prev
        try:
            pa, pb, hab, hba, _, _ = select_consistent_pair(
                self.arena,
                self.map_data,
                self._reloc_local_data[1],
                self._reloc_peer_data[1],
                self._reloc_local_data[2],
                self._reloc_peer_data[2],
                prev_poses=prev_poses,
            )
        except Exception as exc:
            with self.lock:
                self.last_event = f"全图重定位失败: {exc}"
                if self.phase == "LOCALIZING":
                    self.phase = "IDLE"
                    self.local_ready = False
            return
        if is_silent:
            if int(hab) < 2 or int(hba) < 2:
                self._reloc_done_id = req_id
                with self.lock:
                    self.last_event = f"静默重定位互见不足(A看B={hab}, B看A={hba})，已保留原位姿"
                return
            if not bearing_bad:
                jump_a = (
                    abs(_wrap_angle(float(pa[2]) - float(cur_pa[2])))
                    if (cur_pa is not None and cur_fit_a >= 55.0)
                    else 0.0
                )
                jump_b = (
                    abs(_wrap_angle(float(pb[2]) - float(cur_pb[2])))
                    if (cur_pb is not None and cur_fit_b >= 55.0)
                    else 0.0
                )
                max_jump = max(jump_a, jump_b)
                if max_jump > math.radians(55.0):
                    self._reloc_done_id = req_id
                    with self.lock:
                        self.last_event = f"静默重定位检测到异常朝向跳变({math.degrees(max_jump):.0f}°)，已保留原位姿"
                    return
        self._reloc_done_id = req_id
        self._publish_initial_pose(pa)
        reloc_fit = None
        if self._reloc_local_data is not None and self.map_data is not None:
            bx_l, by_l = self._reloc_local_data[2]
            reloc_fit = round(wall_fit_ratio(self.map_data, pa, bx_l, by_l, exclude_xy=pb[:2]) * 100.0, 1)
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
        now = time.monotonic()
        with self.lock:
            self.local_pose = (float(pa[0]), float(pa[1]), float(pa[2]))
            if reloc_fit is not None:
                self.fit_pct = reloc_fit
            # 下发新位姿后保留冷却窗口，避免 _on_scan 在 AMCL 收敛前用旧位姿覆写 fit_pct
            self._last_fit_at = now + RELOC_FIT_HOLD_S
            self._reloc_msg = f"双车全图重定位完成 (互见 A看B={hab}, B看A={hba})"
            self.last_event = self._reloc_msg
            if self.phase == "LOCALIZING":
                self.phase = "READY_WAIT" if self.local_ready else "IDLE"

    # ---------------- 外部 HTTP 控制动作 ----------------
    def _do_map_free_lock(self) -> tuple[bool, str]:
        with self.lock:
            scan = self.last_scan
            pose = self.local_pose
        if scan is None:
            return False, "尚未收到本机激光雷达数据，无法锁定对手"
        if pose is None:
            return False, "本机里程计尚未就绪，请稍候 1 秒重试"
        bx, by = scan_to_base_points(scan, stride=1)
        det = detect_opponent_open_space(pose, bx, by, prev_opp_xy=None)
        if det is None:
            return False, "未在前方(0.55~2.25m)发现对手，请将两车面对面摆放后重试"
        ox, oy, hits, dist_det, bearing = det
        now = time.monotonic()
        with self.lock:
            self.lidar_opp_xy = (ox, oy)
            self.lidar_opp_hits = hits
            self.lidar_opp_at = now
            self.lidar_opp_dist = dist_det
            self.lidar_opp_err_deg = abs(math.degrees(bearing))
            self.fit_pct = 100.0
            self.duel_online = True
            self._sa_auto_reloc_done = True
            self._recenter_virtual_arena(pose, (ox, oy))
            self.last_event = f"已锁定前方对手 ({dist_det:.2f}m, {hits}点)，免建图虚拟舞台({self.virtual_size:.1f}m)就绪！"
        return True, self.last_event

    def _do_standalone_reloc(self) -> tuple[bool, str]:
        if self.map_free:
            return self._do_map_free_lock()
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
        if self.phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
            return {"ok": False, "message": "战斗进行中禁止重定位"}
        if self.standalone or self.map_free:
            ok, msg = self._do_map_free_lock() if self.map_free else self._do_standalone_reloc()
            return {"ok": ok, "message": msg}
        self._reloc_is_silent = False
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
                "一键双车同步开战：3 秒倒计时（已通知对端同步启动），请保持周边空旷！"
                if self.map_free
                else "一键双车同步开战：3 秒倒计时（已通知对端同步启动），请退至围栏外！",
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
        if self.map_free:
            with self.lock:
                if self.bridge_level != 0 or self.bridge_fault:
                    return {"ok": False, "message": f"本机桥接未就绪: {self.bridge_msg}"}
                if 0.0 < self.battery_v < SA_MIN_START_VOLT:
                    return {"ok": False, "message": f"电池电压过低({self.battery_v:.1f}V < {SA_MIN_START_VOLT:.1f}V)，请先充电"}
                if self.phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
                    return {"ok": True, "message": "已在博弈中"}
                if self._raw_intrusion_frames >= 2:
                    return {"ok": False, "message": "激光检测到贴身障碍(<0.40m)，请清空车周后再开战"}
            ok, msg = self._do_map_free_lock()
            if not ok:
                return {"ok": False, "message": msg}
            with self.lock:
                self.error_msg = ""
                self.local_ready = True
                self.phase = "READY_WAIT"
                self.last_event = "已锁定对手并就绪，等待对方点击「开始博弈」..."
            return {"ok": True, "message": "本机已锁定对手并就绪"}
        with self.lock:
            if self.bridge_level > 1 or self.bridge_fault:
                return {"ok": False, "message": f"本机桥接未就绪: {self.bridge_msg}"}
            if self.phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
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
            self._reloc_is_silent = False
            self._reloc_req_id = max(self._reloc_req_id, self._reloc_handled_id) + 1
            self._reloc_started_at = time.monotonic()
            self._compute_local_reloc_modes(self._reloc_req_id)
        return {"ok": True, "message": "本机已就绪"}

    def trigger_cancel(self, source: str = "") -> dict:
        was_countdown = False
        disable_al = False
        with self.lock:
            if self.phase in ("READY_WAIT", "LOCALIZING", "COUNTDOWN", "FINISHED", "ESTOP", "ERROR"):
                was_countdown = self.phase == "COUNTDOWN"
                disable_al = was_countdown and self.auto_loop_enabled
                self.local_ready = False
                self.phase = "IDLE"
                self.error_msg = ""
                self.last_event = "已取消准备，回到待机状态"
                if self.standalone and was_countdown:
                    pass
                elif not disable_al:
                    return {"ok": True, "message": "已取消"}
        if disable_al:
            self._apply_auto_loop_flag(False, time.monotonic())
            for _ in range(3):
                self._udp_send({"t": "auto_loop", "rid": self.robot_id, "enabled": False})
            if not (self.standalone and was_countdown):
                return {"ok": True, "message": "已取消倒计时并关闭自动循环"}
        if self.standalone and was_countdown:
            self._broadcast_sa_stop("cancel", f"{self.robot_id} 取消倒计时")
            return {"ok": True, "message": "已同步取消双车倒计时"}
        return self.trigger_estop("战斗中收到 /cancel，执行安全急停", source=source)

    def _apply_auto_loop_flag(self, enabled: bool, now: float) -> None:
        with self.lock:
            self.auto_loop_enabled = bool(enabled)
            if self.auto_loop_enabled:
                if self.is_master and self._auto_loop_next_at <= 0.0:
                    if self.phase == "FINISHED":
                        self._auto_loop_next_at = now + AUTO_LOOP_REST_S
                    elif self.phase == "IDLE":
                        self._auto_loop_next_at = now + AUTO_LOOP_IDLE_START_S
                self._auto_loop_wait_reason = ""
            else:
                self._auto_loop_next_at = 0.0
                self._auto_loop_launch = False
                self._auto_loop_wait_reason = ""
                self._peer_auto_loop_rem_s = 0.0

    def set_auto_loop(self, enabled: bool) -> dict:
        now = time.monotonic()
        flag = bool(enabled)
        self._apply_auto_loop_flag(flag, now)
        for _ in range(3):
            self._udp_send({"t": "auto_loop", "rid": self.robot_id, "enabled": flag})
        msg = "已开启展厅自动循环，条件就绪后将自动开战/续局" if self.auto_loop_enabled else "已关闭展厅自动循环"
        return {"ok": True, "auto_loop_enabled": self.auto_loop_enabled, "message": msg}

    def trigger_show_panel(self, *, broadcast_peer: bool = True) -> dict:
        """通过手机/Web 一键唤醒并置顶本机与对端物理触屏控制面板。"""
        with self.lock:
            self._show_panel_seq += 1
            seq = self._show_panel_seq
            req_id = 0
            if broadcast_peer:
                self._show_panel_req_id += 1
                req_id = self._show_panel_req_id
            peer_ip = self.peer_ip
        if broadcast_peer:
            for _ in range(3):
                self._udp_send({"t": "show_panel", "rid": self.robot_id, "ev_id": req_id})
            if peer_ip:
                def _notify_peer_http(ip: str, port: int):
                    try:
                        req = urllib.request.Request(
                            f"http://{ip}:{port}/show_panel?from_peer=1",
                            data=b"{}",
                            headers={"Content-Type": "application/json"},
                            method="POST",
                        )
                        urllib.request.urlopen(req, timeout=0.8).read()
                    except Exception:
                        pass

                threading.Thread(target=_notify_peer_http, args=(peer_ip, self.http_port), daemon=True).start()
        return {"ok": True, "show_panel_seq": seq, "message": "已下发双车屏幕界面唤醒指令"}

    def trigger_start_both(self) -> dict:
        """手机/Web 遥控一键双车同步开战（Master 直接开局，Follower 通知 Master 开局）。"""
        if self.standalone:
            return self.trigger_ready()
        now = time.monotonic()
        with self.lock:
            if self.phase in ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
                return {"ok": True, "message": "双车已在博弈流程中"}
            if self.bridge_level > 1 or self.bridge_fault:
                return {"ok": False, "message": f"本机桥接未就绪: {self.bridge_msg}"}
            if not self.duel_online:
                return {"ok": False, "message": "本机底盘里程计/定位未在线"}
            if not self.is_master:
                if self.phase == "LOCALIZING":
                    return {"ok": False, "message": "双车正在 360° 自动重定位中，请稍候 2 秒后再点开战"}
                self.local_ready = True
                self.phase = "READY_WAIT"
                self.last_event = "📱 遥控发起双车开战，已通知 A 车同步启动..."
        if not self.is_master:
            for _ in range(3):
                self._udp_send({"t": "remote_start", "rid": self.robot_id})
            return {"ok": True, "message": "已通知 A 车同步发起双车开战"}

        with self.lock:
            peer_ok = (now - self.peer_rx_at < PEER_STALE_S) and self.peer_bridge_ok
            peer_online = self.peer_duel_online
            localizing = self.phase == "LOCALIZING" or self.peer_phase == "LOCALIZING"
            my_fit, peer_fit = float(self.fit_pct), float(self.peer_fit_pct)
            fit_low = (not self.map_free) and (my_fit < 68.0 or peer_fit < 68.0)
            if localizing:
                self.last_event = "双车正在 360° 自动重定位中，请稍候 2 秒后再点开战"
        if localizing:
            return {"ok": False, "message": "双车正在 360° 自动重定位中，请稍候 2 秒后再点开战"}
        if not peer_ok:
            return {"ok": False, "message": "对端车辆离线或桥接未就绪"}
        if not peer_online:
            return {"ok": False, "message": "对端车辆底盘未在线"}
        if fit_low:
            msg = f"定位拟合度不足(A {my_fit:.0f}% / B {peer_fit:.0f}% < 68%)，请先点击定位"
            with self.lock:
                self.last_event = msg
            return {"ok": False, "message": msg}
        poses = self._get_poses()
        if poses is None:
            return {"ok": False, "message": "未锁定对手位姿，请先确认双车面对面或点击锁定对手"}
        with self.lock:
            self.error_msg = ""
            self.peer_ready = True
            self._begin_master_countdown(
                now,
                auto_loop=True,
                event_text="📱 遥控一键开战！3 秒后双车同步开打！",
            )
        return {"ok": True, "message": "已发起双车 3 秒同步开战"}

    def trigger_estop(self, reason: str = "", source: str = "") -> dict:
        # 未注明原因的调用（如 curl -X POST /estop）不得再冒充「屏幕急停按钮」
        self._enter_estop(str(reason or "").strip() or "HTTP /estop 未注明原因", broadcast_peer=True, source=source)
        return {"ok": True, "message": "已执行双车急停"}

    def _record_estop(self, reason: str) -> None:
        """急停取证：每次进入 ESTOP 都打印到容器日志并保留最近 12 条（/status.estop_log）。"""
        try:
            entry = {
                "t": time.strftime("%Y-%m-%d %H:%M:%S%z"),
                "phase": str(self.phase),
                "reason": str(reason)[:200],
            }
            if not hasattr(self, "_estop_log"):
                self._estop_log = deque(maxlen=12)
            self._estop_log.append(entry)
            print(f"[ESTOP] {entry['t']} phase={entry['phase']} reason={entry['reason']}", flush=True)
        except Exception:
            pass

    def set_arms_enabled(self, enabled: bool) -> dict:
        with self.lock:
            self.arms_enabled = bool(enabled)
        return {"ok": True, "arms_enabled": self.arms_enabled}

    def _enter_estop(self, reason: str, *, broadcast_peer: bool, keep_auto_loop: bool = False, source: str = ""):
        if source:
            reason = f"{reason}（来源 {source}）"
        self._record_estop(reason)
        self._local_disable_now()
        with self.lock:
            self.local_ready = False
            if keep_auto_loop and self.auto_loop_enabled:
                self._auto_loop_next_at = 0.0
                self._auto_loop_launch = False
                self._auto_loop_wait_reason = f"故障恢复等待: {reason}"
                self._peer_auto_loop_rem_s = 0.0
            else:
                self.auto_loop_enabled = False
                self._auto_loop_next_at = 0.0
                self._auto_loop_launch = False
                self._auto_loop_wait_reason = ""
                self._peer_auto_loop_rem_s = 0.0
            self.phase = "ESTOP"
            self.phase_since = time.monotonic()
            self.last_event = f"【急停】{reason}"
            self.error_msg = reason
            self._last_arms = (None, None)
        if broadcast_peer:
            if self.standalone:
                self._broadcast_sa_stop("estop", reason)
            pkt = {"t": "estop", "rid": self.robot_id, "reason": reason, "keep_al": bool(keep_auto_loop)}
            for _ in range(10):
                self._udp_send(pkt, broadcast=True)

    # ---------------- 主从同步与战斗闭环 ----------------
    def _get_poses(self):
        now = time.monotonic()
        with self.lock:
            if self.map_free:
                my_p = self.local_pose
                opp_xy = self.lidar_opp_xy
                opp_fresh = opp_xy is not None and (now - self.lidar_opp_at) < LIDAR_OPP_STALE_S
                if my_p is None or not opp_fresh:
                    return None
                yaw_to_opp = math.atan2(opp_xy[1] - my_p[1], opp_xy[0] - my_p[0])
                return {
                    self.robot_id: my_p,
                    self.peer_id: (opp_xy[0], opp_xy[1], _wrap_angle(yaw_to_opp + math.pi)),
                }
            pa_or_self = self.local_pose
            peer_p = (
                self.peer_pose_ros
                if now - self.peer_pose_ros_at < 0.8
                else self.peer_pose_udp
            )
        if pa_or_self is None or peer_p is None:
            return None
        return {self.robot_id: pa_or_self, self.peer_id: peer_p}

    def _reset_agent_combat(self, now: float, dist: float):
        self._agent_state = "approach" if dist > ENGAGE_DIST + 0.22 else "orbit"
        self._agent_state_since = now
        self._agent_in_pursuit = False
        self._agent_pursuit_count = 0
        self._agent_striking = False
        self._agent_strike_since = math.inf
        self._peer_strike_since = math.inf
        self._agent_dynamic_strike = ""
        self._agent_combo_idx = 0
        self._agent_next_attack_at = now + self._agent_rng.uniform(0.38, 0.70)
        self._block_cooldown_until = 0.0
        self._block_hold_s = self._agent_rng.uniform(0.28, 0.40)
        self._agent_footwork = "flank_cut" if self.robot_id == B else "press_stalk"
        self._agent_footwork_until = now + self._agent_rng.uniform(0.55, 0.95)
        self._agent_anchor_xy = None
        self._recoil_until = 0.0
        self._recoil_mode = ""
        self._react_until = 0.0
        self._react_mode = ""
        self._match_attacks = 0
        self._match_hits = 0
        self._match_blocks = 0
        self._stall_since = None
        self.combat_state = self._agent_state
        self.dynamic_strike_pose = ""

    def _trigger_combat_reaction(self, now: float, *, winner: str, was_block: bool) -> None:
        """命中/格挡瞬间触发 0.22~0.38s 情绪微动作反馈（不打断胜方自己的完整下劈动作）。"""
        if now < self._recoil_until or self.phase != "FIGHTING":
            return
        if was_block and (winner == self.robot_id or winner == ""):
            self._react_mode = "jar"
            self._react_until = now + (0.22 if winner == "" else 0.28)
            self._set_arms("GUARD", "SHIELD_JAR", 0.24, force=True)
        elif winner and winner != self.robot_id and not was_block:
            self._react_mode = "flinch"
            self._react_until = now + 0.26
            self._set_arms("HIT_FLINCH", "SHIELD_FORTRESS", 0.26, force=True)

    def _tick_master_auto_loop(self, now: float, local_ok: bool, peer_ok: bool) -> None:
        if self._auto_loop_next_at <= 0.0:
            delay_s = AUTO_LOOP_IDLE_START_S if self.phase == "IDLE" else AUTO_LOOP_REST_S
            self._auto_loop_next_at = now + delay_s
        my_v, peer_v = float(self.battery_v), float(self.peer_battery_v)
        low_v = (1.0 < my_v < AUTO_LOOP_MIN_VOLT) or (1.0 < peer_v < AUTO_LOOP_MIN_VOLT)
        if low_v:
            if self._al_volt_low_since < 0:
                self._al_volt_low_since = now
        else:
            self._al_volt_low_since = -math.inf
        if low_v and (now - self._al_volt_low_since >= 3.0):
            self._al_volt_low_since = -math.inf
            self.set_auto_loop(False)
            self._ref_last_event = (
                f"🔋 电量偏低（A {my_v:.1f}V / B {peer_v:.1f}V < {AUTO_LOOP_MIN_VOLT:.1f}V），自动循环已停止休眠，请换电！"
            )
            self.last_event = self._ref_last_event
            return
        if (
            not self.map_free
            and not self.standalone
            and min(float(self.fit_pct), float(self.peer_fit_pct)) < 68.0
        ):
            if (now - self._reloc_started_at >= 12.0) and local_ok and peer_ok:
                self._reloc_is_silent = True
                self._reloc_req_id = max(self._reloc_req_id, self._reloc_handled_id) + 1
                self._reloc_started_at = now
                self._compute_local_reloc_modes(self._reloc_req_id)
            self._auto_loop_wait_reason = (
                f"定位拟合不足(A {float(self.fit_pct):.0f}%/B {float(self.peer_fit_pct):.0f}%)，正在自动重定位..."
            )
            self._ref_last_event = f"🔁 {self._auto_loop_wait_reason}"
            self.last_event = self._ref_last_event
            return
        if now < self._auto_loop_next_at:
            return
        poses = self._get_poses()
        amcl_dist = math.dist(poses[A][:2], poses[B][:2]) if poses else math.inf
        with self.lock:
            bystander = (self._raw_min_r < 0.55) or (self._raw_intrusion_frames > 0)
            lidar_fresh = (now - self._lidar_peer_at) < 1.2 and self._lidar_peer_dist > 0.0
            lidar_d = self._lidar_peer_dist
        eff_dist = lidar_d if lidar_fresh else amcl_dist
        wait_reason = ""
        if bystander:
            wait_reason = "前方有观众靠近，等待清空后自动开局..."
        elif not (local_ok and peer_ok):
            wait_reason = "等待双车桥接在线后自动开局..."
        elif not (self.duel_online and self.peer_duel_online):
            wait_reason = "等待双车底盘定位在线后自动开局..."
        elif not self._arms_ready():
            wait_reason = "等待机械臂就绪后自动开局..."
        elif poses is None:
            wait_reason = "等待锁定对手位姿后自动开局..."
        elif not (AUTO_LOOP_MIN_DIST_M <= eff_dist <= AUTO_LOOP_MAX_DIST_M):
            wait_reason = (
                f"当前车距 {eff_dist:.2f}m 超出开局范围({AUTO_LOOP_MIN_DIST_M:.2f}~{AUTO_LOOP_MAX_DIST_M:.2f}m)，请微调站位..."
            )
        if wait_reason:
            self._auto_loop_wait_reason = wait_reason
            self._ref_last_event = f"🔁 {wait_reason}"
            self.last_event = self._ref_last_event
            return
        event_text = (
            "🔁 自动循环：条件就绪，3 秒后同步开始第一局！"
            if self.phase == "IDLE"
            else "🔁 自动循环：散热完成，3 秒后同步开始下一局！"
        )
        self._auto_loop_next_at = 0.0
        self._auto_loop_wait_reason = ""
        self._begin_master_countdown(now, auto_loop=True, event_text=event_text)

    def _begin_master_countdown(self, now: float, *, auto_loop: bool, event_text: str) -> None:
        self.match_id = max(self.match_id + 1, self.peer_match_id + 1, int(time.time() * 1000))
        self.local_ready = True
        self._auto_loop_launch = bool(auto_loop)
        self.phase = "COUNTDOWN"
        self.error_msg = ""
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
        self.dynamic_strike_pose = ""
        self._in_pursuit = False
        self._reset_target_s = 0.95
        self._ref_clash_seq = 0
        self._applied_ref_clash_seq = 0
        self._ref_last_winner = ""
        self._ref_last_was_block = False
        self._ref_last_event = event_text if auto_loop else ""
        self.impact_count = 0
        self.last_impact_at = -math.inf
        self.peer_impact_at = -math.inf
        self.last_event = event_text

    def _face_peer_yaw_vel(self, now: float, *, standalone: bool) -> BodyVelocity:
        """仪式期间原地转向面向对手（纯旋转零平移，不侵入安全间距）。"""
        if standalone:
            with self.lock:
                my_pose = self.local_pose
                opp_xy = self.lidar_opp_xy
                opp_age = now - self.lidar_opp_at
            if my_pose is None or opp_xy is None or opp_age > LIDAR_OPP_STALE_S:
                return STOP
        else:
            poses = self._get_poses()
            if poses is None:
                return STOP
            my_pose = poses[self.robot_id]
            opp_xy = poses[self.peer_id][:2]
        yaw_to_opp = math.atan2(opp_xy[1] - my_pose[1], opp_xy[0] - my_pose[0])
        yaw_err = _wrap_angle(yaw_to_opp - my_pose[2])
        wz = max(-0.85, min(0.85, 1.8 * yaw_err)) if abs(yaw_err) > 0.06 else 0.0
        return BodyVelocity(0.0, 0.0, wz)

    def _ceremony_outcome(self, *, standalone: bool) -> str:
        """判定赛末仪式角色：win（高举挥剑庆祝）/ lose（收剑鞠躬致意）/ draw（互礼）。"""
        if standalone:
            return "win" if self._sa_attack_count > self._sa_block_count else "draw"
        my_s = int(self.scores.get(self.robot_id, 0))
        opp_s = int(self.scores.get(self.peer_id, 0))
        if my_s > opp_s:
            return "win"
        if my_s < opp_s:
            return "lose"
        return "draw"

    def _tick_ceremony_raising(self, now: float, dt: float, started_at: float, *, standalone: bool):
        """开赛 3 拍击剑敬礼：转向对视 -> 高举指天亮剑 -> 大幅垂剑挥礼 -> 沉肘入架。"""
        if now < self._recoil_until:
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            return
        elapsed = max(0.0, now - started_at)
        if elapsed < 1.35:
            vel = _ramp_velocity(self.smoothed_vel, self._face_peer_yaw_vel(now, standalone=standalone), dt)
            self.smoothed_vel = vel
            self._send_vel(vel)
            self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.85)
        elif elapsed < 2.50:
            vel = _ramp_velocity(self.smoothed_vel, self._face_peer_yaw_vel(now, standalone=standalone), dt)
            self.smoothed_vel = vel
            self._send_vel(vel)
            self._set_arms("SALUTE_DROP", "SHIELD_TAUNT", 0.78)
        else:
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            self._set_arms("GUARD", "GUARD", 0.65)

    def _tick_ceremony_celebrating(self, now: float, dt: float, started_at: float, *, standalone: bool):
        """赛末仪式编排：胜者双臂高举长剑左右欢呼 4 拍，败者面向胜者深鞠躬致意，平局举剑互礼。"""
        self._agent_striking = False
        if now < self._recoil_until:
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            return
        elapsed = max(0.0, now - started_at)
        outcome = self._ceremony_outcome(standalone=standalone)
        if outcome == "win":
            if elapsed < 0.95:
                self._set_arms("VICTORY_HIGH_L", "SHIELD_VICTORY", 0.68)
                target_vel = BodyVelocity(0.0, 0.0, +0.65)
            elif elapsed < 1.90:
                self._set_arms("VICTORY_HIGH_R", "SHIELD_VICTORY_R", 0.68)
                target_vel = BodyVelocity(0.0, 0.0, -0.65)
            elif elapsed < 2.85:
                self._set_arms("VICTORY_HIGH_L", "SHIELD_VICTORY", 0.68)
                target_vel = BodyVelocity(0.0, 0.0, +0.65)
            elif elapsed < 3.80:
                self._set_arms("VICTORY_HIGH_R", "SHIELD_VICTORY_R", 0.68)
                target_vel = BodyVelocity(0.0, 0.0, -0.65)
            else:
                self._set_arms("SALUTE_UP", "SHIELD_VICTORY", 0.70)
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                return
            vel = _ramp_velocity(self.smoothed_vel, target_vel, dt)
            self.smoothed_vel = vel
            self._send_vel(vel)
        elif outcome == "lose":
            if elapsed < 1.25:
                vel = _ramp_velocity(self.smoothed_vel, self._face_peer_yaw_vel(now, standalone=standalone), dt)
                self.smoothed_vel = vel
                self._send_vel(vel)
                self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.78)
            else:
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._set_arms("BOW_DEFEAT", "SHIELD_BOW", 1.15)
        else:
            if elapsed < 1.60:
                vel = _ramp_velocity(self.smoothed_vel, self._face_peer_yaw_vel(now, standalone=standalone), dt)
                self.smoothed_vel = vel
                self._send_vel(vel)
                self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.85)
            elif elapsed < 3.30:
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._set_arms("SALUTE_DROP", "SHIELD_TAUNT", 0.82)
            else:
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.75)

    def _apply_master_match(self, m: dict, now: float):
        m_phase = m.get("phase", "IDLE")
        mid = int(m.get("match_id", 0))
        active_phases = ("COUNTDOWN", "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING")
        if self.phase == "ESTOP" and mid <= self.match_id:
            if m_phase == "FINISHED" and bool(m.get("al", False)) and not self.bridge_fault and self.duel_online:
                self.phase = "FINISHED"
                self.phase_since = now
                self.error_msg = ""
            else:
                return
        # 绝不用旧局非战斗态（IDLE/FINISHED/ESTOP/READY_WAIT）覆盖 B 车本机正在准备/重定位的状态，但需同步自动循环状态
        if mid <= self.match_id and m_phase not in active_phases and self.phase not in active_phases:
            if "al" in m:
                self.auto_loop_enabled = bool(m.get("al", False))
                self._peer_auto_loop_rem_s = float(m.get("al_rem", 0.0) or 0.0)
                self._auto_loop_wait_reason = str(m.get("al_w", "") or "")
            return
        if mid > self.match_id and m_phase == "COUNTDOWN":
            self.match_id = mid
            self.local_ready = True
            self.error_msg = ""
            self.scores = {A: 0, B: 0}
            self.clash_count = 0
            self.last_clash_at = -math.inf
            self.smoothed_vel = STOP
            self.stall_det.reset()
            self.escape_until = -math.inf
            self._last_arms = (None, None)
            self._applied_counter_seq = 0
            self._applied_ref_clash_seq = 0
            self._ref_last_winner = ""
            self._ref_last_was_block = False
            self.impact_count = 0
            self.last_impact_at = -math.inf
            self.peer_impact_at = -math.inf
        if mid != self.match_id:
            return

        prev_phase = self.phase
        self.phase = m_phase
        if prev_phase == "ESTOP" and m_phase != "ESTOP":
            self.error_msg = ""
        self.countdown_end = now + float(m.get("cd", 0.0))
        self.clash_count = int(m.get("cl", 0))
        sc = m.get("sc")
        if isinstance(sc, dict):
            self.scores = {A: int(sc.get(A, 0)), B: int(sc.get(B, 0))}

        # 接收 A 车纯裁判记分广播，并据此更新 B 车自己的 UCB1 自适应权重（B 的所有招式与格挡全由本机自主决策）
        rseq = int(m.get("rseq", 0))
        if rseq > self._applied_ref_clash_seq:
            self._applied_ref_clash_seq = rseq
            rwin = str(m.get("rwin", ""))
            rblk = bool(m.get("rblk", False))
            self._ref_last_winner = rwin
            self._ref_last_was_block = rblk
            self.last_clash_at = now
            if not rblk and rwin == self.robot_id:
                self._match_hits += 1
            elif rblk and (rwin == self.robot_id or rwin == ""):
                self._match_blocks += 1
            if self._agent_state in ("aim_lock", "combo", "counter"):
                rew = 1.0 if rwin == self.robot_id else (0.20 if rblk else 0.30)
                self.bandit.record_outcome(self._agent_combo_name, rew)
            self._trigger_combat_reaction(now, winner=rwin, was_block=rblk)
        if "al" in m:
            self.auto_loop_enabled = bool(m.get("al", False))
            self._peer_auto_loop_rem_s = float(m.get("al_rem", 0.0) or 0.0)
            self._auto_loop_wait_reason = str(m.get("al_w", "") or "")
        ev = m.get("ev")
        if ev:
            self.last_event = ev

        if m_phase == "ARMING" and prev_phase != "ARMING":
            self._local_enable_now()
        elif m_phase == "RAISING" and prev_phase != "RAISING":
            self._raising_at = now
            if self.map_free:
                with self.lock:
                    p_snap, opp_snap = self.local_pose, self.lidar_opp_xy
                if p_snap is not None and opp_snap is not None:
                    self._recenter_virtual_arena(p_snap, opp_snap)
            self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.72, force=True)
        elif m_phase == "FIGHTING" and prev_phase != "FIGHTING":
            poses = self._get_poses()
            init_d = math.dist(poses[A][:2], poses[B][:2]) if poses else 1.25
            self._reset_agent_combat(now, init_d)
            self.match_deadline = now + float(self.args.duration)
        elif m_phase == "CELEBRATING" and prev_phase != "CELEBRATING":
            self._agent_striking = False
            self._celebrating_at = now
            self.smoothed_vel = STOP
            self._send_vel(STOP)
        elif m_phase == "STOWING" and prev_phase != "STOWING":
            self._agent_striking = False
            self._send_vel(STOP)
            self.smoothed_vel = STOP
            self._set_arms("REST", "REST", 1.5, force=True)
        elif m_phase in ("FINISHED", "IDLE", "ERROR") and prev_phase in (
            "ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"
        ):
            self._agent_striking = False
            self._local_disable_now()
            self.local_ready = False

    def _select_stage_tempo_pool(self, base_pool: list[str], tempo: str) -> list[str]:
        """按开局/中盘/终局与当前比分节奏组合差异化招式池，保持整场丰富变化。"""
        base_set = set(base_pool)
        if self.clash_count < 10:
            sub = [c for c in SA_OPENING_COMBOS if c in base_set]
            return (sub + base_pool[:6]) if sub else base_pool
        if self.clash_count >= 28 or tempo == "压迫追分":
            sub = [c for c in SA_FINISHER_COMBOS if c in base_set]
            return (sub + base_pool[:8]) if sub else base_pool
        if tempo == "稳守反击":
            guard_fav = (
                "shield_crush_counter", "shield_ram_riposte", "bastion_bash_barrage",
                "bait_riposte", "low_high_feint_combo", "side_waltz_slash",
                "halo_diagonal_cleave", "backhand_whip", "dragon_ascent",
            )
            sub = [c for c in guard_fav if c in base_set]
            return (sub + base_pool[:10]) if sub else base_pool
        # 中盘均势全套路花式流转
        return base_pool

    def _pick_agent_footwork(self, my_pose, opp_xy, ux: float, uy: float, lx: float, ly: float, now: float):
        """按角色性格与实时比分态势选择互不镜像的游走步法。"""
        rng = self._agent_rng
        _, tempo = self._score_tempo(self.robot_id)
        if tempo == "压迫追分":
            self._agent_footwork = rng.choice(["press_stalk", "flank_cut", "press_stalk", "angle_step"])
        elif tempo == "稳守反击":
            self._agent_footwork = rng.choice(["press_stalk", "angle_step", "flank_cut", "angle_step"])
        elif self.robot_id == B:
            self._agent_footwork = rng.choice(["flank_cut", "press_stalk", "press_stalk", "angle_step"])
        else:
            self._agent_footwork = rng.choice(["press_stalk", "angle_step", "flank_cut", "press_stalk"])
        self._agent_orbit_dir = rng.choice([-1.0, 1.0])
        self._agent_footwork_until = now + rng.uniform(0.30, 0.52)
        to_mid_x = self.mid[0] - my_pose[0]
        to_mid_y = self.mid[1] - my_pose[1]
        open_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
        if rng.random() < 0.30:
            open_side *= -1.0
        self._agent_anchor_xy = (
            opp_xy[0] - rng.uniform(0.96, 1.06) * ux + open_side * rng.uniform(0.20, 0.34) * lx,
            opp_xy[1] - rng.uniform(0.96, 1.06) * uy + open_side * rng.uniform(0.20, 0.34) * ly,
        )

    def _tick_autonomous_combat(self, now: float, dt: float, *, standalone: bool):
        """统一去中心化双独立智能体决策（联机/断网共用同一套大脑：仅读本机相机与传感器）。"""
        if standalone:
            with self.lock:
                my_pose = self.local_pose
                opp_xy = self.lidar_opp_xy
                opp_age = now - self.lidar_opp_at
                v_close = self.lidar_opp_v_close
                raw_pts = self._raw_base_pts
                raw_min_r = self._raw_min_r
            if my_pose is None or opp_xy is None or opp_age > LIDAR_OPP_STALE_S:
                self._agent_striking = False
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
            if self._opp_still_xy is None or math.dist(opp_xy, self._opp_still_xy) > SA_OPP_STILL_RADIUS_M:
                self._opp_still_xy = opp_xy
                self._opp_still_since = now
            elif now - self._opp_still_since >= SA_OPP_STILL_STOP_S and now - self.phase_since >= 4.5:
                self._agent_striking = False
                self.phase = "STOWING"
                self.phase_since = now
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._set_arms("REST", "REST", 1.5, force=True)
                self.last_event = "雷达检测到对手已停止移动，本机自动安全收臂停机"
                self._broadcast_sa_stop("finish", "对手已静止")
                return
            peer_pose_xy = opp_xy
        else:
            poses = self._get_poses()
            if poses is None:
                self._agent_striking = False
                self.smoothed_vel = _ramp_velocity(self.smoothed_vel, STOP, dt)
                self._send_vel(STOP)
                if self.map_free:
                    self._set_arms("GUARD", "GUARD", 0.70)
                    self.combat_state = "idle"
                    self.safety_guard = "雷达短暂失锁·原地戒备"
                    self.last_event = "雷达短暂失锁，原地戒备搜寻对手..."
                return
            my_pose = poses[self.robot_id]
            peer_pose_xy = poses[self.peer_id][:2]
            opp_age = (now - self.lidar_opp_at) if self.map_free else 0.0
            v_close = self.lidar_opp_v_close if self.map_free else 0.0
            with self.lock:
                raw_pts = self._raw_base_pts
                raw_min_r = self._raw_min_r
                lp_dist = self._lidar_peer_dist
                lp_brg = self._lidar_peer_bearing
                lp_at = self._lidar_peer_at
            if not self.map_free and (now - lp_at) < 0.65 and lp_dist >= 0.60:
                peer_pose_xy = (
                    my_pose[0] + lp_dist * math.cos(my_pose[2] + lp_brg),
                    my_pose[1] + lp_dist * math.sin(my_pose[2] + lp_brg),
                )

        dx = peer_pose_xy[0] - my_pose[0]
        dy = peer_pose_xy[1] - my_pose[1]
        dist = math.hypot(dx, dy)
        yaw_to_opp = math.atan2(dy, dx)
        yaw_err_deg = abs(math.degrees(_wrap_angle(yaw_to_opp - my_pose[2])))
        wall_clear = _wall_clearance(self.arena, my_pose[:2])
        ux, uy = dx / max(1e-4, dist), dy / max(1e-4, dist)
        lx, ly = -uy, ux
        opp_lat_rel = (peer_pose_xy[0] - self.mid[0]) * lx + (peer_pose_xy[1] - self.mid[1]) * ly

        min_arm_atk = max(SA_TOO_CLOSE_M, 0.88) if standalone else 0.74
        min_arm_cmt = max(SA_TOO_CLOSE_M, 0.84) if standalone else 0.70
        arm_attack_safe = (
            opp_age < 0.6
            and yaw_err_deg <= 32.0
            and min_arm_atk <= dist <= 1.40
            and wall_clear >= 0.38
            and (not math.isfinite(raw_min_r) or raw_min_r >= 0.44)
        )
        arm_commit_safe = (
            opp_age < 0.6
            and yaw_err_deg <= 42.0
            and min_arm_cmt <= dist <= 1.45
            and wall_clear >= 0.34
            and (not math.isfinite(raw_min_r) or raw_min_r >= 0.40)
        )

        # 记忆对手高频来剑方位（仅统计正在挥动中的真实威胁，防静物背景污染防守偏好）
        if self._vision_fresh(now) and self.vision_threat_active and self.vision_threat != "NONE":
            self.bandit.record_opp_threat(self.vision_threat)

        rng = self._agent_rng
        elapsed = now - self._agent_state_since
        st = self._agent_state
        combo_target_d: float | None = None
        combo_lat_off: float = 0.0
        _, tempo = self._score_tempo(self.robot_id)
        pool = SA_COMBO_POOL.get(self.robot_id, list(SA_COMBOS.keys()))
        pref_guard = self.bandit.preferred_guard_pose()
        was_striking = self._agent_striking
        self._agent_striking = False

        # 来袭感知：真实连招突击来袭时正面举盾格挡，但避免双方卡入"挡-反-挡"死循环
        shield_hit_now = (now - self.last_impact_at) < 0.35 and self.last_impact_kind == "shield_block"
        vis_incoming = standalone and self._vision_fresh(now) and self.vision_threat_active and dist <= 1.22
        peer_rushing = (not standalone) and (self.peer_combat_state == "combo") and self.peer_striking and dist <= 1.22
        lidar_rushing = standalone and ((v_close > 0.14 and dist < 1.22) or (dist < 0.98 and v_close > 0.05))
        incoming_attack = shield_hit_now or vis_incoming or peer_rushing or lidar_rushing

        if now < self._recoil_until:
            if st != "reset":
                self._agent_state = "reset"
                self._agent_state_since = now
                self._agent_striking = False
                self._agent_in_pursuit = False
                self._agent_pursuit_count = 0
                self._agent_dynamic_strike = ""
                self._agent_reset_dur = max(0.50, (self._recoil_until - now) + 0.12)
        elif now < self._taunt_until:
            self._agent_striking = False
            self._set_arms(
                "TAUNT_FLOURISH" if self.robot_id == A else "SALUTE_UP",
                "SHIELD_HIGH_CHARGE" if self.robot_id == B else "SHIELD_SALUTE",
                0.38,
            )
        elif now < self._react_until:
            self._agent_striking = False
        elif st == "approach":
            self._set_arms("HIGH_READY", pref_guard, 0.55)
            if dist <= ENGAGE_DIST + 0.08 or elapsed >= 2.6:
                self._agent_state = "orbit"
                self._agent_state_since = now
                self._pick_agent_footwork(my_pose, peer_pose_xy, ux, uy, lx, ly, now)

        elif st == "orbit":
            if now >= self._agent_footwork_until:
                self._pick_agent_footwork(my_pose, peer_pose_xy, ux, uy, lx, ly, now)

            if wall_clear < 0.62 and dist < 1.22:
                to_mid_x, to_mid_y = self.mid[0] - my_pose[0], self.mid[1] - my_pose[1]
                self._agent_escape_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
                self._agent_state = "sidestep_escape"
                self._agent_state_since = now
                self._set_arms("HIGH_READY", "SHIELD_FORTRESS", 0.45, force=True)
                self.last_event = f"🔄 {self.robot_id} 贴墙侧闪绕出墙角，抢占场中！"
            elif (
                shield_hit_now
                or (incoming_attack and now >= self._block_cooldown_until)
            ) and (now - self.last_clash_at > 0.90):
                self._agent_state = "block"
                self._agent_state_since = now
                self._block_hold_s = rng.uniform(0.38, 0.48)
                fb_blk = "BLOCK_HIGH" if opp_lat_rel > 0.06 else ("SHIELD_FORTRESS" if abs(opp_lat_rel) <= 0.06 else "BLOCK_RIGHT")
                self._agent_block_pose = self._vision_block_pose(now, fb_blk)
                self._set_arms("HIGH_READY", self._agent_block_pose, 0.30, force=True)
                self.last_event = (
                    f"🛡️ {self.robot_id} 盾牌实感接剑！"
                    if shield_hit_now
                    else (
                        f"👁️ {self.robot_id} 迎剑架盾硬接（{self.vision_threat}）！"
                        if vis_incoming
                        else f"🛡️ {self.robot_id} 正面举盾硬接来劈！"
                    )
                )
            elif now >= self._agent_next_attack_at and dist <= 1.65:
                # 非攻击炫技挑衅仅在远距（>=1.16m，不挤占实打交锋）偶发点缀
                if dist >= 1.16 and (now - self._last_taunt_at >= 12.0) and not incoming_attack and rng.random() < 0.08:
                    self._last_taunt_at = now
                    self._taunt_until = now + 0.42
                    t_sw = rng.choice(("TAUNT_FLOURISH", "SALUTE_UP", "HALO_ARC_R")) if self.robot_id == A else rng.choice(("SALUTE_UP", "TAUNT_FLOURISH"))
                    t_sh = "SHIELD_HIGH_CHARGE" if self.robot_id == B else "SHIELD_SALUTE"
                    self._set_arms(t_sw, t_sh, 0.36, force=True)
                    self.last_event = (
                        f"✨ {self.robot_id} 振盾扬威炫示霸气！"
                        if self.robot_id == B
                        else f"✨ {self.robot_id} 横剑画弧炫技挑衅！"
                    )
                else:
                    vis_open = self.vision_open_side if (self._vision_fresh(now) and self.vision_opp_shield_ok) else "NONE"
                    stage_pool = self._select_stage_tempo_pool(pool, tempo)
                    self._agent_combo_name = self.bandit.choose_combo(stage_pool, self._agent_combo_name, vis_open, rng)
                    self._agent_combo_idx = 0
                    self._agent_dynamic_strike = ""
                    self._agent_in_pursuit = False
                    self._agent_pursuit_count = 0
                    self._agent_state = "aim_lock"
                    self._agent_state_since = now
                    self._agent_aim_start = now
                    step0 = SA_COMBOS[self._agent_combo_name][0]
                    self._set_arms(step0[1], step0[2], max(0.34, step0[0] * 0.80), force=True)
                    zh = COMBO_ZH.get(self._agent_combo_name, self._agent_combo_name)
                    if self._agent_combo_name in SHOWCASE_COMBOS:
                        self.last_event = f"🔥 {self.robot_id} 绝学【{zh}】：{step0[5]}"
                    else:
                        self.last_event = f"🎯 {self.robot_id} 锁瞄【{zh}】：{step0[5]}"

        elif st == "aim_lock":
            steps = SA_COMBOS.get(self._agent_combo_name, SA_COMBOS["pierce_lunge"])
            step0 = steps[0]
            self._set_arms(step0[1], step0[2], 0.40)
            prep_min_s = (
                max(0.36, (self._arm_target_due_at - self._agent_aim_start) * 0.88)
                if not self._agent_in_pursuit
                else max(0.26, (self._arm_target_due_at - self._agent_aim_start) * 0.78)
            )
            aim_ok = (
                (yaw_err_deg <= 22.0 and dist <= 1.08 and elapsed >= prep_min_s)
                or (yaw_err_deg <= 28.0 and dist <= 1.12 and elapsed >= 0.65)
                or (dist <= 1.16 and elapsed >= 1.05)
            )
            if aim_ok:
                self._agent_state = "combo"
                self._agent_state_since = now
                self._agent_combo_idx = 1 if len(steps) > 1 else 0
                self._agent_combo_step_since = now
                self._agent_lunge_start = my_pose[:2]
                nxt = steps[self._agent_combo_idx]
                sw = nxt[1]
                dsp, gap_lbl = self._vision_adapt_strike(now)
                if dsp:
                    sw = dsp
                    self._agent_dynamic_strike = dsp
                    self.last_event = f"👁️ {self.robot_id} 假动作诱盾→变招直攻{gap_lbl}（{sw}）"
                else:
                    self._agent_dynamic_strike = ""
                    self.last_event = f"⚔️ {self.robot_id} 锁准突刺：{nxt[5]}"
                if nxt[6] and not arm_attack_safe:
                    self._set_arms("HIGH_READY", "GUARD", 0.42, force=True)
                else:
                    self._set_arms(sw, nxt[2], max(0.36, nxt[0] * 0.90), force=True)
            elif elapsed >= 2.2 and dist > 1.22:
                self._agent_state = "approach"
                self._agent_state_since = now

        elif st == "combo":
            steps = SA_COMBOS.get(self._agent_combo_name, SA_COMBOS["pierce_lunge"])
            step = steps[min(self._agent_combo_idx, len(steps) - 1)]
            step_dur, sw_pose, sh_pose, combo_target_d, combo_lat_off, label, is_hit = step
            self._agent_striking = bool(is_hit and arm_commit_safe)
            eff_sw = (
                self._agent_dynamic_strike
                if (is_hit and self._agent_dynamic_strike in RIGHT_ARM_POSES)
                else sw_pose
            )
            if is_hit and not arm_commit_safe:
                self._set_arms("HIGH_READY", "GUARD", 0.42)
            else:
                self._set_arms(eff_sw, sh_pose, max(0.36, step_dur * 0.90))

            shield_hit_now = (now - self.last_impact_at) < 0.35 and self.last_impact_kind == "shield_block"
            sword_hit_now = (now - self.last_impact_at) < 0.35 and self.last_impact_kind in ("sword_hit", "sword_recoil")
            vis_hit = self._vision_fresh(now) and self.vision_contact
            step_elapsed = now - self._agent_combo_step_since
            min_wait_s = max(step_dur, (self._arm_target_due_at - self._agent_combo_step_since) + 0.04)
            strike_done = (not is_hit) or self._strike_wf_reached(eff_sw) or (step_elapsed >= min_wait_s + 0.18)
            early_done = (
                sword_hit_now
                and step_elapsed >= 0.54
                and (not is_hit or self._strike_wf_reached(eff_sw, tol=0.25) or step_elapsed >= 0.64)
            ) or (shield_hit_now and step_elapsed >= 0.42)
            if early_done or (step_elapsed >= min_wait_s and strike_done):
                if (self._agent_combo_idx + 1 < len(steps)) and not shield_hit_now:
                    self._agent_combo_idx += 1
                    self._agent_combo_step_since = now
                    nxt = steps[self._agent_combo_idx]
                    n_sw = nxt[1]
                    if nxt[6]:
                        dsp, _ = self._vision_adapt_strike(now)
                        if dsp:
                            n_sw = dsp
                            self._agent_dynamic_strike = dsp
                    if nxt[6] and not arm_commit_safe:
                        self._set_arms("HIGH_READY", "GUARD", 0.42, force=True)
                    else:
                        self._set_arms(n_sw, nxt[2], max(0.36, nxt[0] * 0.90), force=True)
                else:
                    self._match_attacks += 1
                    if standalone:
                        self.clash_count += 1
                        self._sa_attack_count += 1
                        self.scores[self.robot_id] = self._sa_attack_count
                        self.scores[self.peer_id] = self._sa_block_count
                        self.last_clash_at = now
                        sa_hit = (dist <= 1.09 and yaw_err_deg <= 24.0) or vis_hit or ((now - self.last_impact_at) < 0.45)
                        self.bandit.record_outcome(self._agent_combo_name, 0.90 if sa_hit else 0.25)
                        won_clash = sa_hit
                        if sa_hit:
                            self._match_hits += 1
                    else:
                        won_clash = (self._ref_last_winner == self.robot_id) and not self._ref_last_was_block
                        self.bandit.record_outcome(self._agent_combo_name, 0.90 if won_clash else 0.35)

                    if (
                        won_clash
                        and self._agent_pursuit_count < 3
                        and dist <= 1.22
                        and self.clash_count < self.target_clashes
                        and ((tempo == "压迫追分" and rng.random() < 0.80) or rng.random() < 0.58)
                    ):
                        self._agent_in_pursuit = True
                        self._agent_pursuit_count += 1
                        pursuit_pool = [c for c in self._select_stage_tempo_pool(pool, tempo) if c not in self.bandit.recent_combos[-2:]] or pool
                        self._agent_combo_name = rng.choice(pursuit_pool)
                        self.bandit.note_chosen(self._agent_combo_name)
                        self._agent_combo_idx = 0
                        self._agent_dynamic_strike = ""
                        self._agent_state = "aim_lock"
                        self._agent_state_since = now
                        step0_p = SA_COMBOS[self._agent_combo_name][0]
                        self._set_arms(step0_p[1], step0_p[2], max(0.32, step0_p[0] * 0.78), force=True)
                        self.last_event = f"⚡ {self.robot_id} 乘胜追击第{self._agent_pursuit_count}拍连斩！"
                    else:
                        self._agent_in_pursuit = False
                        self._agent_pursuit_count = 0
                        self._agent_dynamic_strike = ""
                        self._agent_reset_dur = 0.28
                        self._agent_state = "reset"
                        self._agent_state_since = now

        elif st == "block":
            blk_pose = self._vision_block_pose(now, self._agent_block_pose)
            self._agent_block_pose = blk_pose
            self._set_arms("HIGH_READY", blk_pose, 0.30)
            shield_impact_recent = (now - self.last_impact_at) < 0.25 and self.last_impact_kind == "shield_block"
            still_under_attack = peer_rushing or vis_incoming
            if (elapsed >= self._block_hold_s and not still_under_attack) or (elapsed >= 0.58) or (shield_impact_recent and elapsed >= 0.26):
                if rng.random() < 0.42:
                    self._agent_state = "counter"
                    self._agent_state_since = now
                    self._agent_counter_pose = rng.choice(COUNTER_POSES)
                    if self.robot_id == B:
                        sh = rng.choice(("SHIELD_SLAM_LOW", "SHIELD_BASH", "SHIELD_HIGH_CHARGE", "SHIELD_COUNTER_PUSH"))
                    else:
                        sh = (
                            "SHIELD_FORTRESS"
                            if self._agent_counter_pose in ("FINISHER_CLEAVE", "TEMPEST_HIGH", "SWEEP_LEFT", "CROSS_SLASH_L", "BACKHAND_SNAP", "HALO_DIAGONAL_L", "METEOR_SLAM")
                            else "SHIELD_COUNTER_PUSH"
                        )
                    if arm_attack_safe:
                        self._match_attacks += 1
                        self._set_arms(self._agent_counter_pose, sh, 0.52, force=True)
                        self.last_event = f"🛡️ {self.robot_id} 架盾稳接→迅猛回劈（{self._agent_counter_pose}）！"
                    else:
                        self._set_arms("HIGH_READY", "BLOCK_HIGH", 0.42, force=True)
                else:
                    self._block_cooldown_until = now + rng.uniform(1.15, 1.75)
                    self._agent_state = "orbit"
                    self._agent_state_since = now
                    self._agent_footwork_until = now
                    self._agent_next_attack_at = now + rng.uniform(0.06, 0.16)
                    self._pick_agent_footwork(my_pose, peer_pose_xy, ux, uy, lx, ly, now)

        elif st == "counter":
            self._agent_striking = arm_commit_safe
            if not arm_commit_safe:
                self._set_arms("HIGH_READY", "BLOCK_HIGH", 0.42)
            counter_done_s = max(0.74, (self._arm_target_due_at - self._agent_state_since) + 0.05)
            counter_done = (elapsed >= counter_done_s) and (
                self._strike_wf_reached(self._agent_counter_pose) or elapsed >= counter_done_s + 0.16
            )
            if counter_done:
                if standalone:
                    self._match_blocks += 1
                    self.clash_count += 1
                    self._sa_block_count += 1
                    self.scores[self.robot_id] = self._sa_attack_count
                    self.scores[self.peer_id] = self._sa_block_count
                    self.last_clash_at = now
                self._block_cooldown_until = now + rng.uniform(1.15, 1.75)
                self._agent_in_pursuit = False
                self._agent_pursuit_count = 0
                self._agent_dynamic_strike = ""
                self._agent_reset_dur = 0.24
                self._agent_state = "reset"
                self._agent_state_since = now

        elif st == "sidestep_escape":
            self._set_arms("HIGH_READY", "SHIELD_FORTRESS", 0.44)
            if wall_clear >= 0.78 or elapsed >= 0.75:
                self._agent_state = "orbit"
                self._agent_state_since = now
                self._agent_footwork_until = now

        else:  # reset
            if now >= self._recoil_until and now >= self._arm_target_due_at - 0.02 and (dist >= 1.12 or elapsed >= self._agent_reset_dur):
                self._agent_state = "orbit"
                self._agent_state_since = now
                self._agent_footwork_until = now
                if tempo == "压迫追分":
                    lo, hi = (0.08, 0.20)
                elif tempo == "稳守反击":
                    lo, hi = (0.14, 0.30)
                else:
                    lo, hi = (0.10, 0.24)
                self._agent_next_attack_at = now + rng.uniform(lo, hi)
            elif now >= self._recoil_until and now >= self._arm_target_due_at - 0.02:
                self._set_arms("HIGH_READY", pref_guard, 0.38)

        if self._agent_striking and not was_striking:
            self._agent_strike_since = now
        elif not self._agent_striking:
            self._agent_strike_since = math.inf

        # ---------- 站位与速度闭环计算 ----------
        st = self._agent_state
        self.combat_state = st
        self.combo_name = self._agent_combo_name
        self.dynamic_strike_pose = self._agent_dynamic_strike
        self._sa_combo_name = self._agent_combo_name
        self._sa_dynamic_strike = self._agent_dynamic_strike

        if st == "approach":
            raw_goal = (peer_pose_xy[0] - ENGAGE_DIST * ux, peer_pose_xy[1] - ENGAGE_DIST * uy)
        elif st == "aim_lock":
            raw_goal = (peer_pose_xy[0] - 0.86 * ux, peer_pose_xy[1] - 0.86 * uy)
        elif st == "combo" and combo_target_d is not None:
            eff_combo_d = max(0.81, combo_target_d - 0.13)
            lat = 0.0 if self._agent_striking else combo_lat_off
            raw_goal = (
                peer_pose_xy[0] - eff_combo_d * ux + lat * lx,
                peer_pose_xy[1] - eff_combo_d * uy + lat * ly,
            )
        elif st == "block":
            # 迎剑接招：绝不后撤、绝不侧躲，稳在实触拦截距正面架盾接剑
            td = max(0.82, min(0.86, dist))
            raw_goal = (peer_pose_xy[0] - td * ux, peer_pose_xy[1] - td * uy)
        elif st == "counter":
            raw_goal = (peer_pose_xy[0] - 0.83 * ux, peer_pose_xy[1] - 0.83 * uy)
        elif st == "sidestep_escape":
            raw_goal = (
                0.55 * self.mid[0] + 0.45 * (peer_pose_xy[0] - 1.04 * ux) + self._agent_escape_side * 0.35 * lx,
                0.55 * self.mid[1] + 0.45 * (peer_pose_xy[1] - 1.04 * uy) + self._agent_escape_side * 0.35 * ly,
            )
        elif st == "reset":
            if now < self._recoil_until:
                if self._recoil_mode == "self_hook":
                    raw_goal = (my_pose[0], my_pose[1])
                else:
                    back_d = max(dist + 0.08, 1.06)
                    raw_goal = (peer_pose_xy[0] - back_d * ux, peer_pose_xy[1] - back_d * uy)
            else:
                to_mid_x, to_mid_y = self.mid[0] - my_pose[0], self.mid[1] - my_pose[1]
                open_side = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
                raw_goal = (
                    peer_pose_xy[0] - 0.90 * ux + open_side * 0.14 * lx,
                    peer_pose_xy[1] - 0.90 * uy + open_side * 0.14 * ly,
                )
        else:  # orbit
            fw = self._agent_footwork
            if now >= self._react_until:
                if fw == "bait_pause":
                    self._set_arms("FENCING_EN_GARDE", "BLOCK_HIGH", 0.46)
                elif fw == "press_stalk":
                    self._set_arms("HIGH_READY", "SHIELD_FORTRESS", 0.46)
                elif fw == "angle_step":
                    self._set_arms("HIGH_READY", "SHIELD_FORTRESS", 0.46)
                else:
                    self._set_arms("HIGH_READY", pref_guard, 0.46)
            if fw == "bait_pause":
                if dist > 0.94:
                    raw_goal = (peer_pose_xy[0] - 0.86 * ux, peer_pose_xy[1] - 0.86 * uy)
                else:
                    raw_goal = (my_pose[0], my_pose[1])
            elif fw == "angle_step" and self._agent_anchor_xy is not None:
                raw_goal = self._agent_anchor_xy
            elif fw == "press_stalk":
                sway = 0.12 * math.sin(now * 2.4)
                raw_goal = (peer_pose_xy[0] - 0.84 * ux + sway * lx, peer_pose_xy[1] - 0.84 * uy + sway * ly)
            else:
                raw_goal = (
                    peer_pose_xy[0] - 0.87 * ux + self._agent_orbit_dir * 0.24 * lx,
                    peer_pose_xy[1] - 0.87 * uy + self._agent_orbit_dir * 0.24 * ly,
                )

        if now >= self._recoil_until and now < self._react_until:
            if self._react_mode in ("flinch", "jar"):
                raw_goal = (my_pose[0], my_pose[1])

        min_sep = SA_HARD_SEP_M + 0.03 if standalone else 0.78
        if dist < min_sep:
            raw_goal = (
                peer_pose_xy[0] - (min_sep + 0.06) * ux,
                peer_pose_xy[1] - (min_sep + 0.06) * uy,
            )
        if wall_clear < 0.68 and st in ("orbit", "reset"):
            to_mid_x, to_mid_y = self.mid[0] - my_pose[0], self.mid[1] - my_pose[1]
            lat_sign = 1.0 if (to_mid_x * lx + to_mid_y * ly) >= 0.0 else -1.0
            raw_goal = (
                0.50 * raw_goal[0] + 0.50 * (self.mid[0] + lat_sign * 0.35 * lx),
                0.50 * raw_goal[1] + 0.50 * (self.mid[1] + lat_sign * 0.35 * ly),
            )

        goal = _clamp_safe_point(self.arena, self.mid, raw_goal, self.wall_margin, max_radius=self.max_orbit_r)
        aim_yaw = (
            self._vision_aim_yaw(now, yaw_to_opp, dist)
            if st in ("aim_lock", "combo")
            else yaw_to_opp
        )
        desired = _body_vel_to_goal(my_pose, goal, aim_yaw, self.args.speed, self.args.yaw_speed)

        too_close_m = SA_TOO_CLOSE_M if standalone else 0.74
        if dist < too_close_m:
            retreat_goal = _clamp_safe_point(
                self.arena, self.mid, (my_pose[0] - 0.30 * ux, my_pose[1] - 0.30 * uy), self.wall_margin
            )
            desired = _body_vel_to_goal(my_pose, retreat_goal, yaw_to_opp, min(0.16, self.args.speed), self.args.yaw_speed)

        if not self.arena.path_clear(my_pose[:2], my_pose[:2], self.rail_margin):
            desired = _body_vel_to_goal(
                my_pose, self.mid, yaw_to_opp, min(0.18, self.args.speed * 0.8), self.args.yaw_speed
            )

        if now < self.escape_until:
            desired = _escape_velocity(
                self.arena, my_pose, self.mid, yaw_to_opp,
                self.args.speed, self.args.yaw_speed, self.escape_reason, self.wall_margin,
                peer_xy=peer_pose_xy,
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
                    peer_xy=peer_pose_xy,
                )

        ramped = _ramp_velocity(self.smoothed_vel, desired, dt)
        if standalone or self.map_free:
            gated, guard_reason = apply_standalone_safety_gate(
                ramped, self.arena, my_pose, peer_pose_xy, raw_pts,
                max_speed=self.args.speed, max_yaw_speed=self.args.yaw_speed,
            )
            self.safety_guard = guard_reason
            self.smoothed_vel = gated
            self._send_vel(gated)
            if standalone and (self.clash_count >= self.target_clashes or now >= self.match_deadline):
                self._agent_striking = False
                self.phase = "CELEBRATING"
                self.phase_since = now
                self._celebrating_at = now
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                outcome = self._ceremony_outcome(standalone=True)
                if outcome == "win":
                    self.last_event = f"🏆 完赛！共交锋 {self.clash_count} 回合（主动破防 {self._sa_attack_count} 次），高举长剑庆祝！"
                else:
                    self.last_event = f"🤝 完赛！共交锋 {self.clash_count} 回合，收剑互礼致意！"
        else:
            if not self.map_free:
                with self.lock:
                    lp_active = (now - self._lidar_peer_at) < 0.65
                if wall_clear < 0.60:
                    self.safety_guard = "贴墙警戒·电子围栏护航"
                elif lp_active:
                    self.safety_guard = "3×3围栏AMCL+雷达近距闭环"
                else:
                    self.safety_guard = "3×3围栏AMCL+硬防撞护盾"
            self.smoothed_vel = ramped
            self._send_vel(ramped)

    def _sword_target_metrics(
        self,
        atk_pose: tuple[float, float, float],
        atk_sw_name: str,
        dfn_pose: tuple[float, float, float],
        dfn_sh_name: str,
        *,
        blade_len_m: float = 0.52,
    ) -> tuple[float, float]:
        """用 3D URDF FK 计算攻击方剑身线段到防守方胸腹中心及盾面中心的水平最短距 (m)。"""
        rq = RIGHT_ARM_POSES.get(atk_sw_name, RIGHT_ARM_POSES["PIERCE_THRUST"])
        lq = LEFT_ARM_POSES.get(dfn_sh_name, LEFT_ARM_POSES["GUARD"])
        rw_u, rd_u = arm_wrist_pose_fk("right", rq)
        lw_u, _ = arm_wrist_pose_fk("left", lq)

        # URDF (xu, yu, zu) -> 车体 base_link (fwd=-yu, left=+xu)
        ca, sa = math.cos(atk_pose[2]), math.sin(atk_pose[2])
        p0_fwd, p0_left = -rw_u[1], rw_u[0]
        p1_fwd, p1_left = -(rw_u[1] + blade_len_m * rd_u[1]), rw_u[0] + blade_len_m * rd_u[0]
        p0 = (atk_pose[0] + ca * p0_fwd - sa * p0_left, atk_pose[1] + sa * p0_fwd + ca * p0_left)
        p1 = (atk_pose[0] + ca * p1_fwd - sa * p1_left, atk_pose[1] + sa * p1_fwd + ca * p1_left)

        cd, sd = math.cos(dfn_pose[2]), math.sin(dfn_pose[2])
        s_fwd, s_left = -lw_u[1], lw_u[0]
        sh_xy = (dfn_pose[0] + cd * s_fwd - sd * s_left, dfn_pose[1] + sd * s_fwd + cd * s_left)

        d_torso = segment_distance(p0, p1, (dfn_pose[0], dfn_pose[1]))
        d_shield = segment_distance(p0, p1, sh_xy)
        return d_torso, d_shield

    def _advance_referee(self, now: float, dt: float):
        """A 车在联机模式下的纯裁判节点：基于 3D FK 剑刃落点与舵机实感做客观计分，绝不偏袒任一侧或白送被动盾分。"""
        poses = self._get_poses()
        if poses is not None:
            pa, pb = poses[A], poses[B]
            if not self.map_free:
                with self.lock:
                    lp_d, lp_b, lp_at = self._lidar_peer_dist, self._lidar_peer_bearing, self._lidar_peer_at
                if (now - lp_at) < 0.65 and lp_d >= 0.60:
                    pb = (
                        pa[0] + lp_d * math.cos(pa[2] + lp_b),
                        pa[1] + lp_d * math.sin(pa[2] + lp_b),
                        pb[2],
                    )
            dist = math.dist(pa[:2], pb[:2])
            yaw_ab = math.atan2(pb[1] - pa[1], pb[0] - pa[0])
            yaw_ba = _wrap_angle(yaw_ab + math.pi)
            err_a = abs(math.degrees(_wrap_angle(yaw_ab - pa[2])))
            err_b = (
                self.peer_opp_err_deg
                if (self.map_free and self.peer_opp_ok)
                else abs(math.degrees(_wrap_angle(yaw_ba - pb[2])))
            )

            a_stk = self._agent_striking
            b_stk = self.peer_striking
            a_imp = (now - self.last_impact_at) < 0.40
            b_imp = (now - self.peer_impact_at) < 0.40
            a_blk = a_imp and self.last_impact_kind == "shield_block"
            b_blk = b_imp and self.peer_impact_kind == "shield_block"
            a_sw_imp = a_imp and self.last_impact_kind in ("sword_hit", "sword_recoil")
            b_sw_imp = b_imp and self.peer_impact_kind in ("sword_hit", "sword_recoil")
            vis_hit = (self._vision_fresh(now) and self.vision_contact) or self.peer_vision_contact

            a_sw_pose = self._cur_sword_pose
            b_sw_pose = self.peer_sword_pose
            a_sh_pose = self._cur_shield_pose
            b_sh_pose = self.peer_shield_pose
            d_ab_torso, d_ab_shield = self._sword_target_metrics(pa, a_sw_pose, pb, b_sh_pose)
            d_ba_torso, d_ba_shield = self._sword_target_metrics(pb, b_sw_pose, pa, a_sh_pose)
            a_reach = a_stk and err_a <= 24.0 and (
                d_ab_torso <= 0.44
                or d_ab_shield <= 0.22
                or (a_sw_pose in ("SWEEP_RIGHT", "CROSS_SLASH_R") and dist <= 1.08)
            )
            b_reach = b_stk and err_b <= 24.0 and (
                d_ba_torso <= 0.44
                or d_ba_shield <= 0.22
                or (b_sw_pose in ("SWEEP_RIGHT", "CROSS_SLASH_R") and dist <= 1.08)
            )

            a_swing_done = a_stk and (
                now >= self._arm_target_due_at - 0.02 and (now - self._agent_strike_since) >= 0.48
            )
            b_swing_done = b_stk and (now - self._peer_strike_since >= 0.50)
            if (a_stk or b_stk) and dist <= 1.15 and (now - self.last_clash_at >= 0.78):
                if a_imp or b_imp or (dist <= 1.08 and ((a_reach and a_swing_done) or (b_reach and b_swing_done))):
                    was_block = False
                    winner = ""
                    if a_stk and b_stk:
                        if (a_sw_imp or a_blk) and not (b_sw_imp or b_blk):
                            winner, was_block, desc = A, False, "⚔️ 双剑对拼 A 抢先命中 +1"
                        elif (b_sw_imp or b_blk) and not (a_sw_imp or a_blk):
                            winner, was_block, desc = B, False, "⚔️ 双剑对拼 B 抢先命中 +1"
                        else:
                            adv_a = (0.48 - d_ab_torso) - 0.007 * err_a
                            adv_b = (0.48 - d_ba_torso) - 0.007 * err_b
                            if abs(adv_a - adv_b) <= 0.025:
                                winner, was_block, desc = "", True, "⚡ 双剑交击火星四溅（平手格开）"
                            else:
                                winner = A if adv_a > adv_b else B
                                desc = f"⚔️ 双剑对拼 {winner} 抢先刺中 +1"
                    else:
                        atk = A if a_stk else B
                        dfn = B if atk == A else A
                        atk_in_cnt = (self._agent_state == "counter") if atk == A else (self.peer_combat_state == "counter")
                        dfn_in_blk = (self._agent_state == "block") if dfn == A else (self.peer_combat_state == "block")
                        dfn_sh_pose = a_sh_pose if dfn == A else b_sh_pose
                        dfn_shield_imp = a_blk if dfn == A else b_blk
                        atk_sw_imp = a_sw_imp if atk == A else b_sw_imp
                        dfn_err = err_a if dfn == A else err_b
                        d_atk_shield = d_ab_shield if atk == A else d_ba_shield

                        geom_blocked = (
                            dfn_in_blk
                            and dfn_err <= 20.0
                            and d_atk_shield <= 0.16
                            and not (atk_sw_imp and not dfn_shield_imp and d_atk_shield > 0.13)
                        )
                        if dfn_shield_imp or geom_blocked:
                            winner, was_block, desc = dfn, True, f"🛡️ {dfn} 精准架盾格挡化解"
                        else:
                            winner, was_block = atk, False
                            desc = f"⚡ {atk} 防反回刺命中 +1" if atk_in_cnt else f"⚔️ {atk} 破防命中 +1"

                    if vis_hit and "视觉确认" not in desc:
                        desc = f"{desc}(视觉确认)"
                    self.last_clash_at = now
                    self.clash_count += 1
                    if winner in self.scores and not was_block:
                        self.scores[winner] += 1
                    if not was_block and winner == A:
                        self._match_hits += 1
                    elif was_block and (winner == A or winner == ""):
                        self._match_blocks += 1
                    self._ref_clash_seq += 1
                    self._ref_last_winner = winner
                    self._ref_last_was_block = was_block
                    self._ref_last_event = f"第 {self.clash_count} 拍：{desc}（比分 A {self.scores[A]}:{self.scores[B]} B）"
                    self.last_event = self._ref_last_event
                    if self._agent_state in ("aim_lock", "combo", "counter"):
                        rew = 1.0 if winner == A else (0.20 if was_block else 0.30)
                        self.bandit.record_outcome(self._agent_combo_name, rew)
                    self._trigger_combat_reaction(now, winner=winner, was_block=was_block)

        if self.clash_count >= self.target_clashes or now >= self.match_deadline:
            self._agent_striking = False
            self.phase = "CELEBRATING"
            self.phase_since = now
            self._celebrating_at = now
            self.smoothed_vel = STOP
            self._send_vel(STOP)
            sa, sb = self.scores[A], self.scores[B]
            if sa > sb:
                winner_str = "A 车·剑客获胜！胜者高举挥剑庆祝，B 车收剑致意"
            elif sb > sa:
                winner_str = "B 车·盾卫获胜！胜者高举挥剑庆祝，A 车收剑致意"
            else:
                winner_str = "双方战平！面对面举剑互礼致意"
            self._ref_last_event = f"🏆 比赛结束！最终比分 A {sa} : {sb} B（{winner_str}）"
            self.last_event = self._ref_last_event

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
        if self.map_free:
            with self.lock:
                self.duel_online = (
                    self.local_pose is not None
                    and (now - self.status_rx_at) < SA_POSE_TIMEOUT_S
                    and (now - self.scan_rx_at) < SA_SCAN_TIMEOUT_S
                )
        else:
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

        # 启动后首次收到雷达扫描时自动做一次单车重定位/对手锁定，开屏即绿
        if (
            not self._sa_auto_reloc_done
            and self.last_scan is not None
            and (not self.map_free or self.local_pose is not None)
            and self.phase == "IDLE"
        ):
            self._do_standalone_reloc()

        # ---------- Layer 3: 全程实时硬安全看门狗 ----------
        if self.phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
            if self.bridge_fault:
                if self._bridge_fault_since < 0:
                    self._bridge_fault_since = now
                if now - self._bridge_fault_since > BRIDGE_FAULT_ESTOP_S:
                    self._bridge_fault_since = -math.inf
                    self._enter_estop(
                        f"{self.robot_id} 桥接故障: {self.bridge_fault}",
                        broadcast_peer=True,
                        keep_auto_loop=True,
                    )
                    return
                self._agent_striking = False
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._last_arms = (None, None)
                self.safety_guard = "硬件桥接瞬断自愈中·底盘刹停"
                return
            self._bridge_fault_since = -math.inf
            if now - self.scan_rx_at > SA_SCAN_ESTOP_S:
                self._enter_estop(f"激光雷达数据中断(>{SA_SCAN_ESTOP_S:.1f}s)，安全急停", broadcast_peer=True, keep_auto_loop=True)
                return
            if now - self.scan_rx_at > SA_SCAN_TIMEOUT_S:
                self._agent_striking = False
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self.safety_guard = "雷达闪断重连中·底盘刹停保护"
                return
            if now - self.status_rx_at > SA_POSE_TIMEOUT_S:
                self._enter_estop(f"定位/里程计超时(>{SA_POSE_TIMEOUT_S:.2f}s)，安全急停", broadcast_peer=True, keep_auto_loop=True)
                return
            # 360° 原始激光紧急贴身入侵保护（防人手/人腿/贴死碰撞）
            if self.phase == "FIGHTING" and self._raw_intrusion_frames >= 2:
                self._enter_estop(f"激光检测到贴身障碍(<{SA_RAW_INTRUSION_M:.2f}m)，紧急停机", broadcast_peer=True, keep_auto_loop=True)
                return
            # AMCL 围栏定位漂移保护（仅在有先验地图围栏模式下启用）
            if self.phase == "FIGHTING":
                if (not self.map_free) and self.fit_pct < SA_MIN_FIT_PCT:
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
                self._raising_at = now
                self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.72, force=True)
                self.last_event = "🤺 亮剑敬礼！即将入架交锋"
            elif now - self.phase_since > 4.0:
                self._enter_estop("底盘/双臂使能超时", broadcast_peer=False)

        elif self.phase == "RAISING":
            self._tick_ceremony_raising(now, dt, self.phase_since, standalone=True)
            if now - self.phase_since >= RAISING_CEREMONY_S:
                self.phase = "FIGHTING"
                self.phase_since = now
                self.match_deadline = now + float(self.args.duration)
                self._reset_agent_combat(now, 1.25)
                self.last_event = "无网自主博弈开始（双独立状态机 + UCB自适应 + 视觉看剑）！"

        elif self.phase == "FIGHTING":
            if not self.actuator_enabled:
                self._agent_striking = False
                self._send_vel(STOP)
                self.smoothed_vel = STOP
                if now - self._arm_req_sent_at > 1.5:
                    self._local_enable_now()
                return
            self._tick_autonomous_combat(now, dt, standalone=True)

        elif self.phase == "CELEBRATING":
            self._tick_ceremony_celebrating(now, dt, self.phase_since, standalone=True)
            if now - self.phase_since >= CELEBRATING_CEREMONY_S:
                self.phase = "STOWING"
                self.phase_since = now
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._set_arms("REST", "REST", 1.5, force=True)
                self.last_event = f"致意礼成！共交锋 {self.clash_count} 回合，正在安全收臂..."
                self._broadcast_sa_stop("finish", f"{self.robot_id} 完赛({self.clash_count}回合)")

        elif self.phase == "STOWING":
            self._agent_striking = False
            self._send_vel(STOP)
            if now - self.phase_since >= 1.65:
                self._local_disable_now()
                self.local_ready = False
                self.phase = "FINISHED"
                self.phase_since = now
                self.last_event = f"完赛！共交锋 {self.clash_count} 回合（进攻 {self._sa_attack_count} / 盾挡 {self._sa_block_count}）"

    # ---------------- 50 Hz 主循环 ----------------
    def _tick(self):
        now = time.monotonic()
        dt = max(0.001, min(0.2, now - self._prev_tick_at))
        self._prev_tick_at = now
        self._drain_udp(now)
        self._drain_vision(now)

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

        if self.map_free:
            with self.lock:
                self.duel_online = (
                    self.local_pose is not None
                    and (now - self.status_rx_at) < SA_POSE_TIMEOUT_S
                    and (now - self.scan_rx_at) < SA_SCAN_TIMEOUT_S
                )
                self.motion_enabled = self.actuator_enabled

        # 检查本地硬件桥接故障（短时串口/Host 重启自愈缓冲 + Wi-Fi 抖动缓冲，超时才触发保留自动循环的急停）
        if self.phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
            if self.bridge_fault:
                if self._bridge_fault_since < 0:
                    self._bridge_fault_since = now
                if now - self._bridge_fault_since > BRIDGE_FAULT_ESTOP_S:
                    self._bridge_fault_since = -math.inf
                    self._enter_estop(
                        f"{self.robot_id} 桥接故障: {self.bridge_fault}",
                        broadcast_peer=True,
                        keep_auto_loop=True,
                    )
                    return
                self._agent_striking = False
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self._last_arms = (None, None)
                self.safety_guard = "硬件桥接瞬断自愈中·底盘刹停"
                return
            self._bridge_fault_since = -math.inf
            peer_age = now - self.peer_rx_at
            if peer_age > PEER_ESTOP_S:
                self._enter_estop("Wi-Fi 对端心跳超时，双车自动停机", broadcast_peer=True, keep_auto_loop=True)
                return
            if peer_age > PEER_PAUSE_S:
                self._agent_striking = False
                self.smoothed_vel = STOP
                self._send_vel(STOP)
                self.safety_guard = "Wi-Fi抖动缓冲·原地刹停等待"
                return
            if self.map_free:
                if now - self.scan_rx_at > SA_SCAN_ESTOP_S:
                    self._enter_estop(f"激光雷达数据中断(>{SA_SCAN_ESTOP_S:.1f}s)，安全急停", broadcast_peer=True, keep_auto_loop=True)
                    return
                if now - self.scan_rx_at > SA_SCAN_TIMEOUT_S:
                    self._agent_striking = False
                    self.smoothed_vel = STOP
                    self._send_vel(STOP)
                    self.safety_guard = "雷达闪断重连中·底盘刹停保护"
                    return
                if now - self.status_rx_at > SA_POSE_TIMEOUT_S:
                    self._enter_estop(f"里程计超时(>{SA_POSE_TIMEOUT_S:.2f}s)，安全急停", broadcast_peer=True, keep_auto_loop=True)
                    return
                if self.phase == "FIGHTING" and self._raw_intrusion_frames >= 2:
                    self._enter_estop(f"激光检测到贴身障碍(<{SA_RAW_INTRUSION_M:.2f}m)，紧急停机", broadcast_peer=True, keep_auto_loop=True)
                    return
                if self.phase == "FIGHTING":
                    if 0.0 < self.battery_v < SA_MIN_RUN_VOLT:
                        if self._volt_low_since < 0:
                            self._volt_low_since = now
                        elif now - self._volt_low_since >= 1.5:
                            self._enter_estop(f"电量过低({self.battery_v:.1f}V)，安全停机", broadcast_peer=True)
                            return
                    else:
                        self._volt_low_since = -math.inf

        # 重定位超时兜底
        if self.phase == "LOCALIZING" and now - self._reloc_started_at > 6.0:
            self.phase = "READY_WAIT" if self.local_ready else "IDLE"
            self.last_event = "重定位等待超时，请确认两车均在 3×3 场地内且 Wi-Fi 互通"

        # Master (A) 推动全局阶段跃迁
        if self.is_master:
            peer_ok = (now - self.peer_rx_at < PEER_STALE_S) and self.peer_bridge_ok
            local_ok = self.bridge_level <= 1 and not self.bridge_fault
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
                self._begin_master_countdown(
                    now,
                    auto_loop=False,
                    event_text=(
                        "双方锁定完成！3 秒后同步开战，请保持安全距离！"
                        if self.map_free
                        else "双方就绪！3 秒后同步开战，请退至围栏外！"
                    ),
                )

            elif self.phase == "COUNTDOWN":
                if not (self.local_ready and (self.peer_ready or self._auto_loop_launch)):
                    self.phase = "READY_WAIT" if self.local_ready else "IDLE"
                    self._auto_loop_launch = False
                    self.last_event = "倒计时已取消"
                elif now >= self.countdown_end:
                    poses = self._get_poses()
                    if poses is None or not self.duel_online:
                        self._auto_loop_launch = False
                        self._enter_estop("开战前定位失效，已中止", broadcast_peer=True)
                    else:
                        self._auto_loop_launch = False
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
                    self._raising_at = now
                    if self.map_free:
                        with self.lock:
                            p_snap, opp_snap = self.local_pose, self.lidar_opp_xy
                        if p_snap is not None and opp_snap is not None:
                            self._recenter_virtual_arena(p_snap, opp_snap)
                    self._set_arms("SALUTE_UP", "SHIELD_SALUTE", 0.72, force=True)
                    self.last_event = "🤺 双车面对面亮剑敬礼！准备入架！"
                elif now - self.phase_since > 4.0:
                    self._enter_estop("双车同步使能超时", broadcast_peer=True)
                elif not my_armed and (now - self._arm_req_sent_at) > 0.5 and self.duel_online:
                    self._local_enable_now()

            elif self.phase == "RAISING":
                self._tick_ceremony_raising(now, dt, self.phase_since, standalone=False)
                if now - self.phase_since >= RAISING_CEREMONY_S:
                    poses = self._get_poses()
                    init_d = math.dist(poses[A][:2], poses[B][:2]) if poses else 1.25
                    self.phase = "FIGHTING"
                    self.phase_since = now
                    self._reset_agent_combat(now, init_d)
                    self.match_deadline = now + float(self.args.duration)
                    self._ref_last_event = f"开战！双独立智能体同步自主博弈，目标 {self.target_clashes} 回合"
                    self.last_event = self._ref_last_event

            elif self.phase == "FIGHTING":
                if not (self.motion_enabled and self.actuator_enabled and self.duel_online):
                    self._agent_striking = False
                    # 瞬时掉使能时自动快速重使能（0.35s 冷却避免办公 Wi-Fi 单包抖动冻住底盘）
                    if now - self._arm_req_sent_at > 0.35 and self.duel_online:
                        self._send_vel(STOP)
                        self.smoothed_vel = STOP
                        self._local_enable_now()
                    else:
                        self._send_vel(STOP)
                elif not self.peer_bridge_ok:
                    self._agent_striking = False
                    self.smoothed_vel = STOP
                    self._send_vel(STOP)
                    self._set_arms("GUARD", "GUARD", 0.50)
                    self.safety_guard = "对端桥接自愈中·原地戒备"
                else:
                    self._advance_referee(now, dt)
                    if self.phase == "FIGHTING":
                        self._tick_autonomous_combat(now, dt, standalone=False)

            elif self.phase == "CELEBRATING":
                self._tick_ceremony_celebrating(now, dt, self.phase_since, standalone=False)
                if now - self.phase_since >= CELEBRATING_CEREMONY_S:
                    self.phase = "STOWING"
                    self.phase_since = now
                    self.smoothed_vel = STOP
                    self._send_vel(STOP)
                    self._set_arms("REST", "REST", 1.5, force=True)
                    self._ref_last_event = f"致意礼成！最终比分 A {self.scores[A]} : {self.scores[B]} B，正在安全收臂..."
                    self.last_event = self._ref_last_event

            elif self.phase == "STOWING":
                self._agent_striking = False
                self._send_vel(STOP)
                if now - self.phase_since >= 1.75:
                    self._local_disable_now()
                    self.local_ready = False
                    self.phase = "FINISHED"
                    self.phase_since = now
                    self._finished_reloc_done = False
                    if self.auto_loop_enabled:
                        self._auto_loop_next_at = now + AUTO_LOOP_REST_S
                        self._auto_loop_wait_reason = ""
                    self._ref_last_event = f"完赛！最终比分 A {self.scores[A]} : {self.scores[B]} B（双车已停稳禁用）"
                    self.last_event = self._ref_last_event

            elif self.phase == "IDLE":
                if self.auto_loop_enabled:
                    self._tick_master_auto_loop(now, local_ok, peer_ok)

            elif self.phase == "FINISHED":
                poses_fin = self._get_poses()
                bearing_bad = False
                with self.lock:
                    if poses_fin is not None and (now - self._lidar_peer_at) < 1.5 and self._lidar_peer_dist > 0.0:
                        pa_f, pb_f = poses_fin[self.robot_id], poses_fin[self.peer_id]
                        amcl_b = _wrap_angle(math.atan2(pb_f[1] - pa_f[1], pb_f[0] - pa_f[0]) - pa_f[2])
                        bearing_bad = abs(math.degrees(_wrap_angle(amcl_b - self._lidar_peer_bearing))) > 25.0
                need_fin_reloc = (min(float(self.fit_pct), float(self.peer_fit_pct)) < 62.0) or bearing_bad
                if (
                    self.is_master
                    and not self.map_free
                    and not self.standalone
                    and not self._finished_reloc_done
                    and (now - self.phase_since >= 1.5)
                    and need_fin_reloc
                    and (now - self._reloc_started_at >= 12.0)
                    and local_ok
                    and peer_ok
                ):
                    self._finished_reloc_done = True
                    self._reloc_is_silent = True
                    self._reloc_req_id = max(self._reloc_req_id, self._reloc_handled_id) + 1
                    self._reloc_started_at = now
                    self._compute_local_reloc_modes(self._reloc_req_id)
                if self.auto_loop_enabled:
                    self._tick_master_auto_loop(now, local_ok, peer_ok)

            elif self.phase == "ESTOP" and self.auto_loop_enabled:
                if (now - self.phase_since >= 4.0) and local_ok and peer_ok and self.duel_online and self.peer_duel_online:
                    self.phase = "FINISHED"
                    self.phase_since = now
                    self._finished_reloc_done = False
                    self.error_msg = ""
                    self._auto_loop_next_at = now + 8.0
                    self._auto_loop_wait_reason = ""
                    self._ref_last_event = "🔁 瞬时故障已自愈，8 秒后自动恢复循环对局！"
                    self.last_event = self._ref_last_event

        else:
            # Follower (B) 在各战斗阶段的完全独立本机执行
            if self.phase == "RAISING":
                self._agent_striking = False
                self._tick_ceremony_raising(now, dt, self._raising_at, standalone=False)
            elif self.phase == "CELEBRATING":
                self._agent_striking = False
                self._tick_ceremony_celebrating(now, dt, self._celebrating_at, standalone=False)
            elif self.phase in ("ARMING", "STOWING"):
                self._agent_striking = False
                self._send_vel(STOP)
                if self.phase == "ARMING" and not (self.motion_enabled and self.actuator_enabled):
                    if now - self._arm_req_sent_at > 0.5 and self.duel_online:
                        self._local_enable_now()
            elif self.phase == "FIGHTING":
                if not (self.motion_enabled and self.actuator_enabled and self.duel_online):
                    self._agent_striking = False
                    self._send_vel(STOP)
                    self.smoothed_vel = STOP
                    if now - self._arm_req_sent_at > 0.35 and self.duel_online:
                        self._local_enable_now()
                elif not self.peer_bridge_ok:
                    self._agent_striking = False
                    self.smoothed_vel = STOP
                    self._send_vel(STOP)
                    self._set_arms("GUARD", "GUARD", 0.50)
                    self.safety_guard = "对端桥接自愈中·原地戒备"
                else:
                    self._tick_autonomous_combat(now, dt, standalone=False)

        # 25 Hz 发送 UDP 同步报文；未连线时每 0.6s 刷新子网广播自动发现对端
        if now - self._last_sync_tx >= 0.04:
            self._last_sync_tx = now
            self._udp_seq += 1
            bcast = (now - self.peer_rx_at > PEER_STALE_S) and (now - self._last_bcast_at >= 0.6)
            if bcast:
                self._last_bcast_at = now
                self._subnet_bcast = _detect_subnet_broadcast() or self._subnet_bcast
            pkt = {
                "t": "sync",
                "rid": self.robot_id,
                "seq": self._udp_seq,
                "mid": self.match_id,
                "ready": self.local_ready,
                "armed": self.motion_enabled and self.actuator_enabled,
                "fit": self.fit_pct,
                "bridge_ok": self.bridge_level <= 1 and not self.bridge_fault,
                "online": self.duel_online,
                "volt": self.battery_v,
                "temp": self.max_temp_c,
                "phase": self.phase,
                "pose": [round(v, 4) for v in self.local_pose] if self.local_pose else None,
                "reloc_req": self._reloc_req_id,
                "im_seq": self._impact_seq,
                "im_kind": self.last_impact_kind,
                "cst": self._agent_state,
                "stk": self._agent_striking,
                "cn": self._agent_combo_name,
                "swp": self._cur_sword_pose,
                "shp": self._cur_shield_pose,
                "v_hit": self.vision_contact and self._vision_fresh(now),
                "v_open": self.vision_open_side,
                "v_sh": self.vision_opp_shield_ok,
                "opp_ok": self.lidar_opp_xy is not None and (now - self.lidar_opp_at) < LIDAR_OPP_STALE_S,
                "opp_d": round(self.lidar_opp_dist, 3),
                "opp_err": round(self.lidar_opp_err_deg, 1),
            }
            if self.is_master and (self.match_id > 0 or self.auto_loop_enabled):
                al_rem = (
                    max(0.0, round(self._auto_loop_next_at - now, 1))
                    if (self.auto_loop_enabled and self.phase in ("IDLE", "FINISHED") and self._auto_loop_next_at > now)
                    else 0.0
                )
                pkt["match"] = {
                    "match_id": self.match_id,
                    "phase": self.phase,
                    "cd": max(0.0, round(self.countdown_end - now, 2)),
                    "cl": self.clash_count,
                    "sc": self.scores,
                    "rseq": self._ref_clash_seq,
                    "rwin": self._ref_last_winner,
                    "rblk": self._ref_last_was_block,
                    "ev": self._ref_last_event or self.last_event,
                    "al": self.auto_loop_enabled,
                    "al_rem": al_rem,
                    "al_w": self._auto_loop_wait_reason,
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
                    "map_free": self.map_free,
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
                    "bridge_ok": self.bridge_level <= 1 and not self.bridge_fault,
                    "bridge_msg": self.bridge_msg,
                    "peer_bridge_ok": opp_ok,
                    "battery_v": self.battery_v,
                    "peer_battery_v": 0.0,
                    "max_temp_c": self.max_temp_c,
                    "peer_max_temp_c": 0.0,
                    "fit_pct": self.fit_pct,
                    "peer_fit_pct": 0.0,
                    "pose": [round(v, 3) for v in self.local_pose] if self.local_pose else None,
                    "peer_pose": (
                        [round(float(self.lidar_opp_xy[0]), 3), round(float(self.lidar_opp_xy[1]), 3), 0.0]
                        if opp_ok and self.lidar_opp_xy is not None
                        else None
                    ),
                    "wall_clear_m": round(_wall_clearance(self.arena, self.local_pose[:2]), 2) if self.local_pose else None,
                    "arena": {
                        "origin": [round(float(v), 4) for v in self.arena.origin],
                        "size": [round(float(v), 3) for v in self.arena.size],
                        "obstacles": [list(b) for b in self.arena.obstacles],
                    },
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
                    "adaptive_top_combo": self.bandit.top_combo(
                        SA_COMBO_POOL.get(self.robot_id, list(SA_COMBOS.keys()))
                    ),
                    "peer_combat_state": self.peer_combat_state,
                    "tempo_mode": self._score_tempo(self.robot_id)[1],
                    "dynamic_strike": self._sa_dynamic_strike,
                    "impact_count": self.impact_count,
                    "vision_online": self._vision_fresh(now),
                    "vision_fps": round(self.vision_fps, 1),
                    "vision_threat": self.vision_threat,
                    "vision_open_side": self.vision_open_side,
                    "vision_contact": self.vision_contact,
                    "vision_opp_sword": self.vision_opp_sword_ok,
                    "vision_opp_shield": self.vision_opp_shield_ok,
                    "vision_backend": self.vision_backend,
                    "ai_report": {
                        "attacks": self._match_attacks,
                        "hits": self._match_hits,
                        "blocks": self._match_blocks,
                        "hit_rate_pct": round(100.0 * self._match_hits / self._match_attacks, 1) if self._match_attacks > 0 else 0.0,
                        "top_combos": self.bandit.summary(SA_COMBO_POOL.get(self.robot_id, list(SA_COMBOS.keys())), top_n=4),
                        "opp_threats": self.bandit.threat_summary(),
                        "vision_backend": self.vision_backend,
                    },
                    "arms_enabled": self.arms_enabled,
                    "arms_ready": self._arms_ready(),
                    "motion_enabled": self.actuator_enabled,
                    "actuator_enabled": self.actuator_enabled,
                    "show_panel_seq": self._show_panel_seq,
                    "estop_log": list(getattr(self, "_estop_log", ()))[-8:],
                    "last_event": self.last_event,
                    "error_msg": self.error_msg,
                }
        poses = self._get_poses()
        dist = round(math.dist(poses[A][:2], poses[B][:2]), 3) if poses else None
        with self.lock:
            opp_ok = (
                self.lidar_opp_xy is not None and (now - self.lidar_opp_at) < LIDAR_OPP_STALE_S
                if self.map_free
                else (poses is not None)
            )
            peer_p = (
                poses[self.peer_id]
                if poses is not None
                else (
                    self.peer_pose_ros
                    if (self.peer_pose_ros is not None and now - self.peer_pose_ros_at < 0.8)
                    else self.peer_pose_udp
                )
            )
            return {
                "standalone": False,
                "map_free": self.map_free,
                "robot_id": self.robot_id,
                "peer_id": self.peer_id,
                "peer_ip": self.peer_ip,
                "peer_connected": (now - self.peer_rx_at) < PEER_STALE_S,
                "opp_detected": opp_ok,
                "opp_hits": self.lidar_opp_hits if (self.map_free and opp_ok) else 0,
                "safety_guard": self.safety_guard,
                "duel_base_online": self.duel_online,
                "peer_duel_online": self.peer_duel_online,
                "bridge_ok": self.bridge_level <= 1 and not self.bridge_fault,
                "bridge_msg": self.bridge_msg,
                "peer_bridge_ok": self.peer_bridge_ok,
                "battery_v": self.battery_v,
                "peer_battery_v": self.peer_battery_v,
                "max_temp_c": self.max_temp_c,
                "peer_max_temp_c": self.peer_max_temp_c,
                "fit_pct": self.fit_pct,
                "peer_fit_pct": self.peer_fit_pct,
                "pose": [round(v, 3) for v in self.local_pose] if self.local_pose else None,
                "peer_pose": [round(float(v), 3) for v in peer_p] if peer_p else None,
                "wall_clear_m": round(_wall_clearance(self.arena, self.local_pose[:2]), 2) if self.local_pose else None,
                "arena": {
                    "origin": [round(float(v), 4) for v in self.arena.origin],
                    "size": [round(float(v), 3) for v in self.arena.size],
                    "obstacles": [list(b) for b in self.arena.obstacles],
                },
                "dist_m": dist,
                "lidar_peer_dist": round(self._lidar_peer_dist, 3) if (now - self._lidar_peer_at) < 1.0 else None,
                "lidar_peer_err_deg": round(abs(math.degrees(self._lidar_peer_bearing)), 1) if (now - self._lidar_peer_at) < 1.0 else None,
                "phase": self.phase,
                "combat_state": self.combat_state,
                "local_ready": self.local_ready,
                "peer_ready": self.peer_ready,
                "countdown_s": max(0.0, round(self.countdown_end - now, 1)) if self.phase == "COUNTDOWN" else 0.0,
                "scores": dict(self.scores),
                "clash_count": self.clash_count,
                "target_clashes": self.target_clashes,
                "combo_name": self.combo_name,
                "adaptive_top_combo": self.bandit.top_combo(
                    SA_COMBO_POOL.get(self.robot_id, list(SA_COMBOS.keys()))
                ),
                "peer_combat_state": self.peer_combat_state,
                "tempo_mode": self._score_tempo(self.robot_id)[1],
                "dynamic_strike": self.dynamic_strike_pose,
                "impact_count": self.impact_count,
                "last_impact_kind": self.last_impact_kind,
                "vision_online": self._vision_fresh(now),
                "vision_fps": round(self.vision_fps, 1),
                "vision_threat": self.vision_threat,
                "vision_open_side": self.vision_open_side,
                "vision_contact": self.vision_contact,
                "vision_opp_sword": self.vision_opp_sword_ok,
                "vision_opp_shield": self.vision_opp_shield_ok,
                "vision_backend": self.vision_backend,
                "ai_report": {
                    "attacks": self._match_attacks,
                    "hits": self._match_hits,
                    "blocks": self._match_blocks,
                    "hit_rate_pct": round(100.0 * self._match_hits / self._match_attacks, 1) if self._match_attacks > 0 else 0.0,
                    "top_combos": self.bandit.summary(SA_COMBO_POOL.get(self.robot_id, list(SA_COMBOS.keys())), top_n=4),
                    "opp_threats": self.bandit.threat_summary(),
                    "vision_backend": self.vision_backend,
                },
                "arms_enabled": self.arms_enabled,
                "arms_ready": self._arms_ready(),
                "motion_enabled": self.motion_enabled,
                "actuator_enabled": self.actuator_enabled,
                "auto_loop_enabled": self.auto_loop_enabled,
                "auto_loop_rem_s": (
                    max(0.0, round(self._auto_loop_next_at - now, 1))
                    if (self.is_master and self.auto_loop_enabled and self.phase in ("IDLE", "FINISHED") and self._auto_loop_next_at > now)
                    else (self._peer_auto_loop_rem_s if (not self.is_master and self.auto_loop_enabled and self.phase in ("IDLE", "FINISHED")) else 0.0)
                ),
                "auto_loop_wait_reason": self._auto_loop_wait_reason if (self.auto_loop_enabled and self.phase in ("IDLE", "FINISHED")) else "",
                "show_panel_seq": self._show_panel_seq,
                "estop_log": list(getattr(self, "_estop_log", ()))[-8:],
                "last_event": self.last_event,
                "error_msg": self.error_msg,
            }


REMOTE_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>AlohaMini 击剑总控台</title>
<style>
:root{--bg:#060a13;--card:#0e172a;--bd:#1e293b;--txt:#f8fafc;--sub:#94a3b8;--green:#10b981;--red:#ef4444;--amber:#f59e0b;--cyan:#38bdf8;--violet:#a855f7}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;padding:12px;background:var(--bg);color:var(--txt);font-family:-apple-system,BlinkMacSystemFont,"PingFang SC","Helvetica Neue",sans-serif;max-width:520px;margin-inline:auto}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.title{font-size:18px;font-weight:800;letter-spacing:.3px}
.pill{padding:4px 10px;border-radius:999px;font-size:12px;font-weight:700;background:#132038;border:1px solid #334155}
.card{background:var(--card);border:1px solid var(--bd);border-radius:16px;padding:12px;margin-bottom:10px}
.score-row{display:flex;justify-content:space-between;align-items:center;text-align:center}
.score-num{font-size:38px;font-weight:900;font-variant-numeric:tabular-nums}
.a{color:var(--cyan)} .b{color:var(--violet)}
.mid{font-size:13px;color:var(--sub)}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}
.kv{font-size:12px;color:var(--sub);display:flex;justify-content:space-between;margin-top:4px}
.kv b{color:var(--txt);font-size:13px}
.btn{width:100%;border:0;border-radius:16px;font-weight:800;color:#fff;cursor:pointer;padding:16px 12px;font-size:18px;margin-bottom:10px;display:block}
.btn:active{transform:scale(.98);opacity:.9}
.btn-estop{background:linear-gradient(180deg,#dc2626,#991b1b);font-size:21px;padding:20px 12px;border:2px solid #fca5a5}
.btn-start{background:linear-gradient(180deg,#059669,#065f46);border:1.5px solid #6ee7b7}
.btn-warn{background:linear-gradient(180deg,#d97706,#92400e);border:1.5px solid #fde68a}
.btn-loop{background:#132038;border:1.5px solid #334155;font-size:15px;padding:13px}
.btn-loop.on{background:#064e3b;border-color:#6ee7b7}
.row2{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:10px}
.btn-sm{border:1px solid #334155;background:#132038;color:var(--txt);border-radius:12px;padding:12px 8px;font-size:14px;font-weight:700;cursor:pointer}
.ev{font-size:13px;color:#cbd5e1;line-height:1.45;min-height:36px}
.ai-sum{cursor:pointer;font-size:13px;font-weight:800;color:var(--cyan);list-style:none;display:flex;justify-content:space-between;align-items:center}
.ai-sum::-webkit-details-marker{display:none}
.ai-kpis{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin:8px 0}
.ai-k{background:#09101f;border:1px solid #1e293b;border-radius:10px;padding:6px 4px;text-align:center}
.ai-k b{display:block;font-size:15px;color:#f8fafc}
.ai-k span{font-size:10px;color:#94a3b8}
.bar-row{display:flex;align-items:center;gap:6px;margin:5px 0;font-size:12px}
.bar-lbl{width:82px;color:#cbd5e1;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.bar-bg{flex:1;height:8px;background:#09101f;border-radius:999px;overflow:hidden;border:1px solid #1e293b}
.bar-fg{height:100%;background:linear-gradient(90deg,#0284c7,#38bdf8)}
.bar-val{width:44px;text-align:right;color:#94a3b8;font-variant-numeric:tabular-nums}
.th-row{display:flex;flex-wrap:wrap;gap:6px;margin-top:8px}
.th-pill{padding:3px 8px;border-radius:999px;font-size:11px;background:#132038;border:1px solid #334155;color:#cbd5e1}
.map-wrap{display:flex;flex-direction:column;align-items:center}
.map-head{width:100%;display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;font-size:12px}
.map-cv{width:100%;max-width:320px;aspect-ratio:1/1;background:#060b16;border-radius:12px;border:1px solid #1e293b;display:block}
.toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#0f172a;border:1px solid var(--cyan);color:#e2e8f0;padding:8px 16px;border-radius:999px;font-size:13px;font-weight:700;display:none;z-index:9}
.ok{color:#34d399} .bad{color:#f87171} .warn{color:#fbbf24}
</style>
</head>
<body>
<div class="top">
  <div>
    <div class="title">⚔ AlohaMini 击剑总控台</div>
    <div id="sub" style="font-size:12px;color:#94a3b8">连接检查中...</div>
  </div>
  <div id="phase_pill" class="pill">--</div>
</div>

<div class="card">
  <div class="score-row">
    <div style="width:28%"><div style="font-size:12px;color:#94a3b8">A 车剑客</div><div id="sa" class="score-num a">0</div></div>
    <div style="width:44%">
      <div id="clash_txt" style="font-size:15px;font-weight:800">0 / 40 回合</div>
      <div id="dist_txt" class="mid">车距 -- m</div>
      <div id="loop_txt" class="mid" style="color:#6ee7b7;margin-top:2px"></div>
    </div>
    <div style="width:28%"><div style="font-size:12px;color:#94a3b8">B 车盾卫</div><div id="sb" class="score-num b">0</div></div>
  </div>
</div>

<div class="grid">
  <div class="card" style="margin:0">
    <div style="font-weight:800;font-size:14px" class="a" id="a_title">本机</div>
    <div class="kv"><span>电压</span><b id="a_v">--</b></div>
    <div class="kv"><span>最高温</span><b id="a_t">--</b></div>
    <div class="kv"><span>桥接/ARM</span><b id="a_ok">--</b></div>
    <div class="kv" id="a_fit_row"><span>定位拟合</span><b id="a_fit">--</b></div>
  </div>
  <div class="card" style="margin:0">
    <div style="font-weight:800;font-size:14px" class="b" id="b_title">对手</div>
    <div class="kv"><span>电压</span><b id="b_v">--</b></div>
    <div class="kv"><span>最高温</span><b id="b_t">--</b></div>
    <div class="kv"><span>直连/桥接</span><b id="b_ok">--</b></div>
    <div class="kv" id="b_fit_row"><span>定位拟合</span><b id="b_fit">--</b></div>
  </div>
</div>

<div class="card map-wrap">
  <div class="map-head">
    <span style="font-weight:800;color:var(--cyan)">🗺 实时场地战术地图</span>
    <span id="map_badge" class="pill" style="font-size:11px;padding:2px 8px">加载中...</span>
  </div>
  <canvas id="arena_cv" class="map-cv" width="320" height="320"></canvas>
</div>

<button id="btn_estop" class="btn btn-estop" onclick="post('/estop',{reason:'网页 E-STOP 按钮'})">■ 紧急停止 (E-STOP)</button>
<button id="btn_start" class="btn btn-start" onclick="onStart()">▶ 一键双车同步开战</button>
<button id="btn_loop" class="btn btn-loop" onclick="toggleLoop()">🔁 展厅自动循环：关闭</button>
<button id="btn_show_panel" class="btn btn-loop" style="border-color:#38bdf8;color:#e0f2fe" onclick="post('/show_panel',{})">🖥 一键唤醒 AB 屏幕界面</button>

<div class="row2">
  <button id="btn_reloc" class="btn-sm" onclick="post('/reloc',{})">◎ 锁定对手</button>
  <button id="btn_arms" class="btn-sm" onclick="toggleArms()">⚔ 双臂挥剑：开</button>
</div>

<div class="card">
  <div style="font-size:11px;color:#64748b;margin-bottom:4px">实时战况 / 提示</div>
  <div id="ev" class="ev">等待数据...</div>
</div>

<details id="ai_box" class="card">
  <summary class="ai-sum"><span>🤖 AI 实时战报 · Bandit 选招与攻防统计</span><span id="vis_bdg" class="pill" style="font-size:10px;padding:2px 8px">COLOR</span></summary>
  <div class="ai-kpis">
    <div class="ai-k"><b id="ai_atk">0</b><span>出招数</span></div>
    <div class="ai-k"><b id="ai_hit">0</b><span>有效命中</span></div>
    <div class="ai-k"><b id="ai_rate">0%</b><span>命中率</span></div>
    <div class="ai-k"><b id="ai_blk">0</b><span>防反次数</span></div>
  </div>
  <div style="font-size:11px;color:#64748b;margin-top:6px">UCB1 自适应招式胜率偏好 Top 4</div>
  <div id="ai_combos"></div>
  <div style="font-size:11px;color:#64748b;margin-top:8px">对手高频来剑方位记忆</div>
  <div id="ai_threats" class="th-row"></div>
</details>
<div id="toast" class="toast"></div>

<script>
let st = null;
let mapPrev = null;
const PHASE_ZH = {IDLE:'待机就绪',READY_WAIT:'等待同步',LOCALIZING:'锁定中',COUNTDOWN:'开战倒计时',ARMING:'使能中',RAISING:'亮剑敬礼',FIGHTING:'激战中',CELEBRATING:'赛末致意',STOWING:'安全收臂',FINISHED:'本局完赛',ESTOP:'已急停',ERROR:'异常'};
function toArena(wx, wy, orig){
  const ox=orig[0]||0, oy=orig[1]||0, oa=orig[2]||0, dx=wx-ox, dy=wy-oy, c=Math.cos(oa), s=Math.sin(oa);
  return [dx*c+dy*s, -dx*s+dy*c];
}
function drawArena(){
  const cv=document.getElementById('arena_cv');
  if(!cv)return;
  const ctx=cv.getContext('2d'), W=cv.width, H=cv.height, pad=20;
  ctx.clearRect(0,0,W,H);
  const ar=(st&&st.arena)||mapPrev||{origin:[0,0,0],size:[3,3],obstacles:[]};
  const sx=Number((ar.size&&ar.size[0])||3.0), sy=Number((ar.size&&ar.size[1])||3.0);
  const orig=ar.origin||[0,0,0];
  const sc=Math.min((W-2*pad)/Math.max(0.5,sx),(H-2*pad)/Math.max(0.5,sy));
  const x0=(W-sx*sc)/2, y0=(H+sy*sc)/2;
  const px=lx=>x0+lx*sc, py=ly=>y0-ly*sc;

  ctx.strokeStyle='#17253d'; ctx.lineWidth=1;
  for(let gx=0;gx<=sx+1e-4;gx+=0.5){ctx.beginPath();ctx.moveTo(px(gx),py(0));ctx.lineTo(px(gx),py(sy));ctx.stroke();}
  for(let gy=0;gy<=sy+1e-4;gy+=0.5){ctx.beginPath();ctx.moveTo(px(0),py(gy));ctx.lineTo(px(sx),py(gy));ctx.stroke();}

  const mrg=0.48;
  if(sx>2*mrg && sy>2*mrg){
    ctx.save(); ctx.setLineDash([4,4]); ctx.strokeStyle='rgba(245,158,11,0.38)'; ctx.lineWidth=1.2;
    ctx.strokeRect(px(mrg),py(sy-mrg),(sx-2*mrg)*sc,(sy-2*mrg)*sc);
    ctx.restore();
  }

  ctx.strokeStyle='#38bdf8'; ctx.lineWidth=2.5;
  ctx.strokeRect(px(0),py(sy),sx*sc,sy*sc);

  const obs=ar.obstacles||[];
  ctx.fillStyle='rgba(239,68,68,0.35)'; ctx.strokeStyle='#ef4444'; ctx.lineWidth=1.5;
  for(const b of obs){
    if(b.length===4){ctx.fillRect(px(b[0]),py(b[3]),(b[2]-b[0])*sc,(b[3]-b[1])*sc);ctx.strokeRect(px(b[0]),py(b[3]),(b[2]-b[0])*sc,(b[3]-b[1])*sc);}
  }

  const walls=(mapPrev&&Array.isArray(mapPrev.walls))?mapPrev.walls:[];
  if(walls.length>0){
    ctx.fillStyle='#94a3b8';
    for(const pt of walls){ctx.fillRect(px(pt[0])-1,py(pt[1])-1,2.2,2.2);}
  }

  const isA=st?(st.robot_id==='sword_a'):true;
  const poseSelf=st&&st.pose?st.pose:null;
  const posePeer=st&&st.peer_pose?st.peer_pose:null;
  const poseA=isA?poseSelf:posePeer, poseB=isA?posePeer:poseSelf;
  let locA=null, locB=null;
  if(poseA){const xy=toArena(poseA[0],poseA[1],orig); locA=[xy[0],xy[1],poseA[2]-(orig[2]||0)];}
  if(poseB){const xy=toArena(poseB[0],poseB[1],orig); locB=[xy[0],xy[1],poseB[2]-(orig[2]||0)];}

  if(locA&&locB){
    ctx.save(); ctx.setLineDash([3,3]); ctx.strokeStyle='rgba(226,232,240,0.45)'; ctx.lineWidth=1.2;
    ctx.beginPath(); ctx.moveTo(px(locA[0]),py(locA[1])); ctx.lineTo(px(locB[0]),py(locB[1])); ctx.stroke();
    ctx.restore();
    const d=Math.hypot(locA[0]-locB[0],locA[1]-locB[1]);
    ctx.fillStyle='#cbd5e1'; ctx.font='11px sans-serif'; ctx.textAlign='center';
    ctx.fillText(d.toFixed(2)+'m',(px(locA[0])+px(locB[0]))/2,(py(locA[1])+py(locB[1]))/2-6);
  }

  function drawBot(loc, col, lbl, isSelf){
    if(!loc)return;
    const cx=px(loc[0]), cy=py(loc[1]), r=Math.max(10,0.37*sc), yaw=loc[2];
    ctx.beginPath(); ctx.arc(cx,cy,r,0,Math.PI*2);
    ctx.fillStyle=col+'33'; ctx.fill();
    ctx.lineWidth=isSelf?2.4:1.6; ctx.strokeStyle=col; ctx.stroke();
    const ax=cx+Math.cos(yaw)*(r+7), ay=cy-Math.sin(yaw)*(r+7);
    ctx.beginPath(); ctx.moveTo(cx,cy); ctx.lineTo(ax,ay); ctx.strokeStyle='#f8fafc'; ctx.lineWidth=2.2; ctx.stroke();
    ctx.fillStyle='#f8fafc'; ctx.font='bold 12px sans-serif'; ctx.textAlign='center'; ctx.textBaseline='middle';
    ctx.fillText(lbl,cx,cy);
  }
  drawBot(locA,'#38bdf8','A',isA);
  drawBot(locB,'#a855f7','B',!isA);

  const badge=document.getElementById('map_badge');
  if(badge&&st){
    if(st.map_free){badge.textContent='免建图 '+sx.toFixed(1)+'×'+sy.toFixed(1)+'m';}
    else{
      const fa=isA?st.fit_pct:st.peer_fit_pct, fb=isA?st.peer_fit_pct:st.fit_pct;
      badge.textContent=sx.toFixed(1)+'×'+sy.toFixed(1)+'m · 拟合 A:'+Number(fa||0).toFixed(0)+'% B:'+Number(fb||0).toFixed(0)+'%';
    }
  }
}
async function loadMap(){
  try{
    const r=await fetch('/map_preview',{cache:'no-store'});
    if(r.ok){mapPrev=await r.json();drawArena();}
  }catch(e){}
}
function vCls(v){return v<=1?'':(v<10.8?'bad':(v<11.2?'warn':'ok'));}
function tCls(t){return t<=1?'':(t>=65?'bad':(t>=55?'warn':'ok'));}
function showToast(m){const e=document.getElementById('toast');e.textContent=m;e.style.display='block';clearTimeout(window._tt);window._tt=setTimeout(()=>e.style.display='none',2200);}
async function post(p,b){
  try{
    const r=await fetch(p,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})});
    const d=await r.json();
    showToast(d.message||(d.ok?'指令已下发':'操作失败'));
    poll();
  }catch(e){showToast('通信失败: '+e);}
}
function onStart(){
  const ph=st?st.phase:'IDLE';
  if(ph==='COUNTDOWN'||ph==='READY_WAIT'||ph==='LOCALIZING'){post('/cancel',{});}
  else if(ph==='ARMING'||ph==='RAISING'||ph==='FIGHTING'||ph==='CELEBRATING'||ph==='STOWING'){post('/estop',{reason:'网页主按钮(博弈进行中)急停'});}
  else{post('/start_both',{});}
}
function toggleLoop(){post('/auto_loop',{enabled:!(st&&st.auto_loop_enabled)});}
function toggleArms(){post('/arms',{enabled:!(st&&st.arms_enabled)});}
async function poll(){
  try{
    const r=await fetch('/status',{cache:'no-store'});
    st=await r.json();
    const isA=st.robot_id==='sword_a';
    document.getElementById('a_title').textContent=isA?'A 车 (本机)':'B 车 (本机)';
    document.getElementById('b_title').textContent=isA?'B 车 (对端)':'A 车 (对端)';
    document.getElementById('sub').textContent=(st.map_free?'免建图开放场地':'围栏模式')+' · '+(st.peer_connected?('对端 '+st.peer_ip+' 在线'):'对端离线');
    document.getElementById('phase_pill').textContent=PHASE_ZH[st.phase]||st.phase;
    document.getElementById('sa').textContent=st.scores?(st.scores.sword_a||0):0;
    document.getElementById('sb').textContent=st.scores?(st.scores.shield_b||0):0;
    document.getElementById('clash_txt').textContent=(st.clash_count||0)+' / '+(st.target_clashes||40)+' 回合';
    document.getElementById('dist_txt').textContent='车距 '+(typeof st.dist_m==='number'?st.dist_m.toFixed(2):'--')+' m';
    const rem=Number(st.auto_loop_rem_s||0);
    document.getElementById('loop_txt').textContent=st.auto_loop_enabled?(rem>0?('散热 '+Math.ceil(rem)+'s 后续局'):(st.auto_loop_wait_reason||'自动循环就绪')):'';
    const av=Number(st.battery_v||0), bv=Number(st.peer_battery_v||0);
    const at=Number(st.max_temp_c||0), bt=Number(st.peer_max_temp_c||0);
    const ave=document.getElementById('a_v');ave.textContent=av>0?av.toFixed(1)+'V':'--';ave.className=vCls(av);
    const bve=document.getElementById('b_v');bve.textContent=bv>0?bv.toFixed(1)+'V':'--';bve.className=vCls(bv);
    const ate=document.getElementById('a_t');ate.textContent=at>0?at.toFixed(0)+'°C':'--';ate.className=tCls(at);
    const bte=document.getElementById('b_t');bte.textContent=bt>0?bt.toFixed(0)+'°C':'--';bte.className=tCls(bt);
    const aok=st.bridge_ok&&st.arms_ready, bok=st.peer_connected&&st.peer_bridge_ok;
    const aoe=document.getElementById('a_ok');aoe.textContent=aok?'正常':'异常';aoe.className=aok?'ok':'bad';
    const boe=document.getElementById('b_ok');boe.textContent=bok?'正常':(st.peer_connected?'桥接离线':'离线');boe.className=bok?'ok':'bad';
    document.getElementById('a_fit_row').style.display=st.map_free?'none':'flex';
    document.getElementById('b_fit_row').style.display=st.map_free?'none':'flex';
    document.getElementById('a_fit').textContent=Number(st.fit_pct||0).toFixed(0)+'%';
    document.getElementById('b_fit').textContent=Number(st.peer_fit_pct||0).toFixed(0)+'%';
    document.getElementById('btn_reloc').textContent=st.map_free?'◎ 锁定对手':'◎ 360° 自动重定位';
    drawArena();
    const bs=document.getElementById('btn_start');
    if(st.phase==='COUNTDOWN'){bs.textContent='⏱ 倒计时 '+(Number(st.countdown_s||0).toFixed(1))+'s（点击取消）';bs.className='btn btn-warn';}
    else if(st.phase==='READY_WAIT'||st.phase==='LOCALIZING'){bs.textContent='⏳ 等待同步中（点击取消）';bs.className='btn btn-warn';}
    else if(['ARMING','RAISING','FIGHTING','CELEBRATING','STOWING'].includes(st.phase)){bs.textContent='⚔ 博弈进行中（点击急停）';bs.className='btn btn-warn';}
    else{bs.textContent='▶ 一键双车同步开战';bs.className='btn btn-start';}
    const bl=document.getElementById('btn_loop');
    bl.textContent=st.auto_loop_enabled?'🔁 展厅自动循环：开启':'🔁 展厅自动循环：关闭';
    bl.className='btn btn-loop'+(st.auto_loop_enabled?' on':'');
    document.getElementById('btn_arms').textContent=st.arms_enabled?'⚔ 双臂挥剑：开':'🛞 仅底盘：开';
    document.getElementById('ev').textContent=st.last_event||'--';
    const rep=st.ai_report||{};
    document.getElementById('vis_bdg').textContent=String(rep.vision_backend||st.vision_backend||'color').toUpperCase();
    document.getElementById('ai_atk').textContent=rep.attacks||0;
    document.getElementById('ai_hit').textContent=rep.hits||0;
    document.getElementById('ai_rate').textContent=(Number(rep.hit_rate_pct||0).toFixed(0))+'%';
    document.getElementById('ai_blk').textContent=rep.blocks||0;
    const cs=Array.isArray(rep.top_combos)?rep.top_combos:[];
    document.getElementById('ai_combos').innerHTML=cs.map(c=>'<div class="bar-row"><div class="bar-lbl">'+(c.zh||c.name)+'</div><div class="bar-bg"><div class="bar-fg" style="width:'+Math.min(100,Math.max(4,Number(c.score_pct||0)))+'%"></div></div><div class="bar-val">'+Number(c.score_pct||0).toFixed(0)+'%</div></div>').join('');
    const th=rep.opp_threats||{};const thN={HIGH:'高位',LEFT:'左侧',RIGHT:'右侧',LOW:'低位',CENTER:'中路'};
    document.getElementById('ai_threats').innerHTML=Object.keys(thN).map(k=>'<span class="th-pill">'+thN[k]+' '+(th[k]||0)+'%</span>').join('');
  }catch(e){document.getElementById('sub').textContent='HTTP 未连接: '+e;}
}
loadMap();poll();setInterval(poll,500);
</script>
</body>
</html>
"""


def _start_http_server(engine: OnboardDuelEngine, port: int):
    class FastThreadingHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True
        request_queue_size = 64

    class Handler(BaseHTTPRequestHandler):
        timeout = 4.0

        def log_message(self, format, *args):  # noqa: A002
            pass

        def handle(self):
            try:
                super().handle()
            except (ConnectionError, TimeoutError, OSError):
                pass

        def _client_tag(self) -> str:
            try:
                return _http_client_tag(self.client_address[0], self.headers.get("User-Agent", ""))
            except Exception:
                return "HTTP 未知来源"

        def _reply(self, code: int, body: dict):
            raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Connection", "close")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _reply_html(self, html: str):
            raw = html.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Connection", "close")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_HEAD(self):
            path = self.path.split("?", 1)[0]
            self.send_response(200 if path in ("/", "/remote", "/status", "/map_preview") else 404)
            self.send_header("Content-Type", "application/json; charset=utf-8" if path in ("/status", "/map_preview") else "text/html; charset=utf-8")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Connection", "close")
            self.end_headers()

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, HEAD, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Connection", "close")
            self.end_headers()

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/remote"):
                self._reply_html(REMOTE_HTML)
            elif path == "/status":
                self._reply(200, engine.snapshot_status())
            elif path == "/map_preview":
                self._reply(200, engine.get_map_preview())
            elif path == "/favicon.ico":
                self.send_response(204)
                self.send_header("Connection", "close")
                self.end_headers()
            else:
                self._reply(404, {"error": "not found"})

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            length = int(self.headers.get("Content-Length", "0") or "0")
            body = {}
            if length > 0:
                try:
                    body = json.loads(self.rfile.read(length).decode("utf-8"))
                except Exception:
                    body = {}
            if path == "/ready":
                self._reply(200, engine.trigger_ready())
            elif path == "/start_both":
                self._reply(200, engine.trigger_start_both())
            elif path == "/cancel":
                self._reply(200, engine.trigger_cancel(source=self._client_tag()))
            elif path == "/estop":
                self._reply(200, engine.trigger_estop(str(body.get("reason", "") or ""), source=self._client_tag()))
            elif path == "/reloc":
                self._reply(200, engine.trigger_reloc())
            elif path == "/arms":
                self._reply(200, engine.set_arms_enabled(bool(body.get("enabled", True))))
            elif path == "/auto_loop":
                self._reply(200, engine.set_auto_loop(bool(body.get("enabled", False))))
            elif path == "/show_panel":
                from_peer = "from_peer=1" in self.path
                self._reply(200, engine.trigger_show_panel(broadcast_peer=not from_peer))
            else:
                self._reply(404, {"error": "not found"})

    server = FastThreadingHTTPServer(("0.0.0.0", port), Handler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", choices=ROBOT_IDS, required=True)
    parser.add_argument("--arena", type=Path, default=None)
    parser.add_argument("--map", type=Path, default=None)
    parser.add_argument("--no-map", action="store_true", help="免建图开放场地模式（不需要 3x3 围栏与先验地图）")
    parser.add_argument("--virtual-size", type=float, default=2.8, help="免建图虚拟安全舞台边长(m)")
    parser.add_argument("--peer-ip", default="")
    parser.add_argument("--udp-port", type=int, default=5595)
    parser.add_argument("--vision-port", type=int, default=5596)
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--clashes", type=int, default=8)
    parser.add_argument("--duration", type=float, default=85.0)
    parser.add_argument("--speed", type=float, default=AGILE_SPEED)
    parser.add_argument("--yaw-speed", type=float, default=AGILE_YAW_SPEED)
    parser.add_argument("--base-radius", type=float, default=AGILE_BASE_RADIUS)
    parser.add_argument("--arms", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--standalone", action="store_true", help="100% 免联网纯激光雷达自主博弈模式")
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)
    if not args.no_map and (args.arena is None or args.map is None):
        parser.error("有图模式必须提供 --arena 和 --map（或传入 --no-map 启用免建图模式）")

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
        if engine.vision_sock is not None:
            try:
                engine.vision_sock.close()
            except OSError:
                pass
        engine.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
