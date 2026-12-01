"""A、B 双真机实时闭环中央击剑博弈引擎 v2：
3×3 围栏严格内缩保护、无物理碰撞剑距、动态绕圈抢位、双变向虚晃假动作、
实时格挡/斜向侧闪、攻防角色互换（防反夺权）、堵死脱困与真实几何判分。
"""

import argparse
import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

from alohamini.schema import BodyVelocity
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

from .arena import ROBOT_IDS, Arena
from .cmd_vel_arbiter import STOP
from .dual_hardware import DualCarCheck
from .preflight import VehicleCheck
from .ros_domains import attach_domain, watch_shutdown
from .status import scan_has_valid_ranges, wheel_is_stationary

A, B = ROBOT_IDS
AGILE_SPEED = 0.20
AGILE_YAW_SPEED = 0.82
# 车体前沿距中心 0.36m；0.37m 仲裁半径配合 lookahead=0.20s 让仲裁硬底线落在 ~0.87m，
# 既确保温和剑盾交锋顺畅不被仲裁刹停，又保留 >=15cm 物理底盘安全净空
AGILE_BASE_RADIUS = 0.37
WALL_SAFE_RADIUS = 0.48
MIN_SAFE_SEP = 1.05
LUNGE_DIST = 1.12
CLASH_DIST = 1.18
ENGAGE_DIST = 1.24
RETREAT_DIST = 1.34
ORBIT_RADIUS_MAX = 1.15
FEINT_1_SPAN = 0.30
FEINT_2_SPAN = 0.36
BLOCK_ANGLE_DEG = 20.0
BLOCK_LATERAL_M = 0.22
MIN_LUNGE_TRAVEL_M = 0.05
CLASH_COOLDOWN_S = 2.2
STALL_WINDOW_S = 1.2
STALL_MIN_MOVE_M = 0.015
MONITOR_BLOCK_WINDOW_S = 0.75
ESCAPE_DURATION_S = 1.25
LIVE_STATUS_TIMEOUT = 0.50
LIVE_WHEEL_TIMEOUT = 0.55
LIVE_SCAN_TIMEOUT = 0.55

RIGHT_ARM_JOINTS = (
    "right_shoulder_pan",
    "right_shoulder_lift",
    "right_elbow_flex",
    "right_wrist_flex",
    "right_wrist_yaw_joint",
    "right_wrist_roll",
)
LEFT_ARM_JOINTS = tuple(name.replace("right_", "left_", 1) for name in RIGHT_ARM_JOINTS)

# 全部关键帧均已通过 alohamini2 3D URDF 正运动学校验：
# 1) 持剑右臂：wrist_roll 严格锁死为 0.00（防垂直装夹剑柄旋转别住机身立柱），shoulder_lift <= -1.04 始终前伸远离立柱；
#    攻击招式 wrist_flex 控制在 +1.06~+1.20，避免剑盾硬顶时腕部俯仰过伸触发 3.36 A 堵转保护。
# 2) 持盾左臂：收回护胸（硬腕前伸 0.35~0.38 m，双车硬间隙 >= 26 cm），wrist_yaw=+0.35~+0.55 让盾面正对对手。
RIGHT_ARM_POSES = {
    "REST":             (+0.18, -0.25, +0.35, +1.25,  0.00,  0.00),
    # 中立与入架：自然垂肘前探，剑尖水平微扬 (+5°~+8°) 正指对手前胸/圆盾
    "GUARD":            (+0.12, -1.06, +1.46, +0.30,  0.00,  0.00),
    "FENCING_EN_GARDE": (+0.08, -1.08, +1.46, +0.24, -0.04,  0.00),
    "HIGH_READY":       (+0.08, -1.12, +1.42, -0.14,  0.00,  0.00),
    "UNHOOK_SWORD":     (+0.42, -1.08, +1.40, +0.30, +0.18,  0.00),
    "HIT_FLINCH":       (+0.24, -1.04, +1.48, +0.16, +0.10,  0.00),
    # 仪式动作（仅开赛/完赛仪式使用，战斗中绝不调用）
    "SALUTE":           (+0.10, -1.16, +1.38, -0.48, +0.06,  0.00),
    "SALUTE_UP":        (+0.10, -1.12, +1.42, -0.48,  0.00,  0.00),
    "SALUTE_DROP":      (+0.36, -1.12, +1.40, +0.72, +0.14,  0.00),
    "VICTORY_HIGH_L":   (+0.06, -1.12, +1.42, -0.48, -0.14,  0.00),
    "VICTORY_HIGH_R":   (+0.36, -1.12, +1.42, -0.48, +0.16,  0.00),
    "BOW_DEFEAT":       (+0.10, -0.38, +0.48, +1.35, +0.08,  0.00),
    # 招式1：真实水平击剑突刺（收肘蓄力 -> 前臂水平直伸刺向胸盾，绝不低头砸地板）
    "PIERCE_PREP":      (+0.12, -0.98, +1.54, +0.24,  0.00,  0.00),
    "PIERCE_THRUST":    (+0.06, -1.30, +1.46, +0.52,  0.00,  0.00),
    "QUICK_JAB":        (+0.06, -1.28, +1.46, +0.48,  0.00,  0.00),
    "THRUST_LEFT":      (-0.02, -1.28, +1.48, +0.54, -0.15,  0.00),
    "THRUST_RIGHT":     (+0.20, -1.28, +1.48, +0.54, +0.12,  0.00),
    # 招式2：力劈华山（正前方 +28° 干净举剑 -> 平顺前劈至胸靶位 -22°）
    "OVERHEAD_PREP":    (+0.08, -1.14, +1.40, -0.22,  0.00,  0.00),
    "OVERHEAD_CLEAVE":  (+0.06, -1.28, +1.50, +0.62,  0.00,  0.00),
    "FINISHER_APEX":    (+0.08, -1.14, +1.40, -0.24,  0.00,  0.00),
    "FINISHER_CLEAVE":  (+0.06, -1.30, +1.50, +0.64,  0.00,  0.00),
    # 招式3：胸盾高度水平横斩与斜劈（严禁大角度外撇扭臂）
    "FEINT_LEFT":       (+0.02, -1.10, +1.46, +0.34, -0.15,  0.00),
    "FEINT_RIGHT":      (+0.24, -1.10, +1.46, +0.34, +0.14,  0.00),
    "SWEEP_LEFT":       (-0.02, -1.24, +1.48, +0.56, -0.18,  0.00),
    "SWEEP_RIGHT":      (+0.26, -1.22, +1.46, +0.56, +0.14,  0.00),
    "CROSS_SLASH_L":    (-0.02, -1.26, +1.48, +0.60, -0.18,  0.00),
    "CROSS_SLASH_R":    (+0.26, -1.24, +1.48, +0.60, +0.14,  0.00),
    # 招式4：中低位挑刺与连击衔接（全部保持端正前指击剑线）
    "LOW_PREP":         (+0.14, -1.14, +1.48, +0.64, +0.08,  0.00),
    "LOW_UPPERCUT":     (+0.04, -1.28, +1.48, +0.38, -0.10,  0.00),
    "LOW_SWEEP":        (-0.02, -1.20, +1.48, +0.62, -0.16,  0.00),
    "SPIN_FLOURISH":    (+0.20, -1.10, +1.44, +0.20, +0.10,  0.00),
    "SKY_FLOURISH_L":   (+0.04, -1.12, +1.44, -0.10, -0.10,  0.00),
    "SKY_FLOURISH_R":   (+0.20, -1.12, +1.44, -0.10, +0.12,  0.00),
    "BACKHAND_COIL":    (+0.24, -1.08, +1.48, +0.26, +0.12,  0.00),
    "BACKHAND_SNAP":    (-0.02, -1.26, +1.48, +0.58, -0.18,  0.00),
    "DRAGON_RISE":      (+0.06, -1.26, +1.46, +0.32, -0.06,  0.00),
    "TEMPEST_HIGH":     (+0.16, -1.26, +1.48, +0.58, +0.10,  0.00),
    "TEMPEST_LOW":      (+0.00, -1.22, +1.48, +0.60, -0.16,  0.00),
    "DOUBLE_SPIN_A":    (+0.22, -1.10, +1.46, +0.22, +0.12,  0.00),
    "DOUBLE_SPIN_B":    (+0.04, -1.10, +1.46, +0.22, -0.12,  0.00),
}
LEFT_ARM_POSES = {
    "REST":                (-0.18, -0.25, +0.35, +1.25,  0.00, +1.45),
    # 全部战斗盾姿严格保持盾面竖直护胸、正对前方对手（normal_fwd >= 0.89，严禁翻向天花板或侧撇到耳后）
    "GUARD":               (-0.26, -1.04, +1.44, +0.16, +0.52, +1.45),
    "SHIELD_TAUNT":        (-0.32, -1.06, +1.44, +0.14, +0.46, +1.45),
    "SHIELD_SALUTE":       (-0.42, -1.04, +1.46, -0.06, +0.34, +1.45),
    "SHIELD_VICTORY":      (-0.42, -1.04, +1.48, -0.18, +0.30, +1.45),
    "SHIELD_VICTORY_R":    (-0.48, -1.04, +1.48, -0.18, +0.24, +1.45),
    "SHIELD_BOW":          (-0.10, -0.35, +0.45, +1.20, +0.15, +1.45),
    "SHIELD_COUNTER_PUSH": (-0.22, -1.22, +1.54, +0.12, +0.55, +1.45),
    "BLOCK_LEFT":          (-0.38, -1.10, +1.48, +0.15, +0.40, +1.45),
    "BLOCK_RIGHT":         (-0.18, -1.12, +1.50, +0.15, +0.60, +1.45),
    "BLOCK_HIGH":          (-0.24, -1.14, +1.48, +0.04, +0.52, +1.45),
    "SHIELD_BASH":         (-0.22, -1.20, +1.52, +0.14, +0.55, +1.45),
    "SHIELD_WIDE":         (-0.42, -1.06, +1.46, +0.15, +0.38, +1.45),
    "UNHOOK_SHIELD":       (-0.56, -1.10, +1.48, +0.14, +0.28, +1.45),
    "SHIELD_FLINCH":       (-0.38, -1.06, +1.48, +0.08, +0.38, +1.45),
    "SHIELD_JAR":          (-0.26, -1.24, +1.54, +0.08, +0.52, +1.45),
    "SHIELD_FORTRESS":     (-0.25, -1.16, +1.50, +0.10, +0.52, +1.45),
    "SHIELD_PARRY_SWEEP":  (-0.36, -1.12, +1.48, +0.12, +0.42, +1.45),
    "SHIELD_SKY_RAISE":    (-0.26, -1.16, +1.48, +0.02, +0.50, +1.45),
    "SHIELD_OPEN_BAIT":    (-0.36, -1.06, +1.44, +0.15, +0.42, +1.45),
}
# 实测 A 车 arm_left_wrist_roll 标定零点与 B 车相差 1036 ticks (~91°)，加 -1.50 rad 偏置使两车举盾均竖直正对对手
LEFT_SHIELD_ROLL_OFFSET = {A: -1.50, B: 0.0}

# B 车（shield_b）：左臂直装剑持剑进攻（4号舵机 left_wrist_flex 主导 -1.10→+1.25 约135°大下劈）+ 右臂格挡防反（双腕 wrist_roll=0.0）
LEFT_SWORD_POSES = {
    "REST":         (-0.08, -0.25, +0.35, +1.25,  0.00,  0.00),
    "GUARD":        (-0.20, -1.20, +1.55, -0.65,  0.00,  0.00),
    "HIGH_READY":   (-0.15, -1.15, +1.55, -1.10,  0.00,  0.00),
    "FEINT_LEFT":   (-0.55, -1.20, +1.55, -0.85, -0.30,  0.00),
    "FEINT_RIGHT":  (+0.18, -1.20, +1.55, -0.85, +0.30,  0.00),
    "THRUST_LEFT":  (-0.38, -1.25, +1.55, +1.25, -0.20,  0.00),
    "THRUST_RIGHT": (+0.15, -1.25, +1.55, +1.25, +0.20,  0.00),
}
RIGHT_SHIELD_POSES = {
    "REST":         (+0.08, -0.25, +0.35, +1.25,  0.00,  0.00),
    "GUARD":        (+0.20, -1.25, +1.85, +0.25,  0.00,  0.00),
    "BLOCK_LEFT":   (-0.12, -1.55, +1.95, +0.30, -0.35,  0.00),
    "BLOCK_RIGHT":  (+0.60, -1.55, +1.95, +0.30, +0.30,  0.00),
    "BLOCK_HIGH":   (+0.20, -1.15, +2.15, +0.15,  0.00,  0.00),
    "SHIELD_BASH":  (+0.15, -1.75, +1.75, +0.15,  0.00,  0.00),
}

# 各车持剑手配置：A、B 两车均右臂持剑（4号舵机大下劈）、左臂持盾
SWORD_HAND = {A: "right", B: "right"}

SELF_HOOK_PREVENT_DIST_M = 0.34
SELF_HOOK_PREVENT_DX_M = 0.30
SELF_HOOK_DETECT_DIST_M = 0.36
SELF_HOOK_DETECT_DX_M = 0.30


def _tf4(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> list[list[float]]:
    rx, ry, rz = rpy
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx, xyz[0]],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx, xyz[1]],
        [-sy, cy * sx, cy * cx, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mat4_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def arm_wrist_pose_fk(side: str, q) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """根据 alohamini2 URDF 链计算腕部原点坐标与 Fixed_Jaw +Z 剑身朝向单位向量。"""
    pan, lift, elbow, wflex, wyaw, wroll = (float(v) for v in q[:6])
    bx = 0.18726 if side == "left" else -0.18726
    t = _tf4((bx, -0.0599, 0.096196 + 0.4775), (0.0, 0.0, 0.0))
    t = _mat4_mul(t, _tf4((0.0, 0.0, 0.039671), (0.0, 0.0, -pan)))
    t = _mat4_mul(t, _tf4((0.0, -0.057994, 0.10856), (0.0, 1.5708, 0.0)))
    t = _mat4_mul(t, _tf4((0.0, 0.0, 0.0), (0.0, 0.0, -lift)))
    t = _mat4_mul(t, _tf4((-0.041124, 0.12849, 0.0), (0.0, 0.0, -elbow)))
    t = _mat4_mul(t, _tf4((0.0031575, -0.19841, 0.0), (0.0, 0.0, wflex)))
    t = _mat4_mul(t, _tf4((0.0012953, -0.02813, -0.0038124), (3.1416, 1.5708, 0.0)))
    t = _mat4_mul(t, _tf4((0.0, 0.0, 0.0), (0.0, 0.0, -wyaw)))
    t = _mat4_mul(t, _tf4((0.0, 0.060993, -0.022027), (-1.5708, 0.0, 0.0)))
    t = _mat4_mul(t, _tf4((0.0, 0.0, 0.0), (0.0, 0.0, wroll)))
    wrist = (t[0][3], t[1][3], t[2][3])
    blade_dir = (t[0][2], t[1][2], t[2][2])
    return wrist, blade_dir


def sword_shield_clearance_m(right_q, left_q, *, blade_len_m: float = 0.48) -> tuple[float, float]:
    """返回本机右剑身线段到左盾心的 3D 最小距离 (m) 与左右腕 X 向水平间隙 (m)。"""
    pr, dr = arm_wrist_pose_fk("right", right_q)
    pl, _ = arm_wrist_pose_fk("left", left_q)
    abx, aby, abz = blade_len_m * dr[0], blade_len_m * dr[1], blade_len_m * dr[2]
    ab2 = abx * abx + aby * aby + abz * abz
    if ab2 <= 1e-12:
        t = 0.0
    else:
        dot = (pl[0] - pr[0]) * abx + (pl[1] - pr[1]) * aby + (pl[2] - pr[2]) * abz
        t = max(0.0, min(1.0, dot / ab2))
    cx = pr[0] + t * abx
    cy = pr[1] + t * aby
    cz = pr[2] + t * abz
    blade_d = math.sqrt((pl[0] - cx) ** 2 + (pl[1] - cy) ** 2 + (pl[2] - cz) ** 2)
    wrist_dx = pl[0] - pr[0]
    return blade_d, wrist_dx


def _urdf_to_world_pt(pose: tuple[float, float, float], urdf_pt: tuple[float, float, float]) -> tuple[float, float, float]:
    bx, by, bz = -urdf_pt[1], urdf_pt[0], urdf_pt[2]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * bx - s * by, pose[1] + s * bx + c * by, bz)


def _urdf_to_world_vec(pose: tuple[float, float, float], urdf_vec: tuple[float, float, float]) -> tuple[float, float, float]:
    bx, by, bz = -urdf_vec[1], urdf_vec[0], urdf_vec[2]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (c * bx - s * by, s * bx + c * by, bz)


def evaluate_3d_clash_geometry(
    atk_pose: tuple[float, float, float],
    atk_qr_prev,
    atk_qr_now,
    dfn_pose: tuple[float, float, float],
    dfn_ql_now,
    dfn_qr_now,
    *,
    blade_len_m: float = 0.48,
    shield_r_m: float = 0.165,
    shield_half_thick_m: float = 0.060,
    blade_clash_r_m: float = 0.080,
) -> tuple[str, float, float]:
    """基于双车实测位姿与 12 轴实测关节角的真 3D 空间扫掠碰撞裁判：
    返回 (verdict, min_shield_dist_m, min_target_margin_m)
    verdict ∈ {"shield_parry", "blade_clash", "clean_hit", "miss"}
    """
    wl_u, dl_u = arm_wrist_pose_fk("left", dfn_ql_now)
    wl = _urdf_to_world_pt(dfn_pose, wl_u)
    dl = _urdf_to_world_vec(dfn_pose, dl_u)
    dn_norm = max(1e-6, math.sqrt(dl[0] ** 2 + dl[1] ** 2 + dl[2] ** 2))
    disk_n = (dl[0] / dn_norm, dl[1] / dn_norm, dl[2] / dn_norm)
    disk_c = (wl[0] + 0.03 * disk_n[0], wl[1] + 0.03 * disk_n[1], wl[2] - 0.02)

    wd_u, dd_u = arm_wrist_pose_fk("right", dfn_qr_now)
    sd0 = _urdf_to_world_pt(dfn_pose, wd_u)
    dd = _urdf_to_world_vec(dfn_pose, dd_u)
    sd1 = (sd0[0] + blade_len_m * dd[0], sd0[1] + blade_len_m * dd[1], sd0[2] + blade_len_m * dd[2])

    dc, ds = math.cos(dfn_pose[2]), math.sin(dfn_pose[2])
    dlx, dly = -ds, dc
    chest_xy = (dfn_pose[0] + 0.22 * dc, dfn_pose[1] + 0.22 * ds)
    r_shoulder_xy = (dfn_pose[0] + 0.24 * dc - 0.16 * dlx, dfn_pose[1] + 0.24 * ds - 0.16 * dly)

    q0 = atk_qr_prev if (atk_qr_prev is not None and len(atk_qr_prev) >= 6) else atk_qr_now
    parried = False
    blade_clash = False
    hit_target = False
    min_sh_d = 99.0
    min_tgt_margin = 99.0

    for k in range(5):
        a = k / 4.0
        q = tuple((1.0 - a) * float(s) + a * float(e) for s, e in zip(q0[:6], atk_qr_now[:6]))
        wa_u, da_u = arm_wrist_pose_fk("right", q)
        sa0 = _urdf_to_world_pt(atk_pose, wa_u)
        da = _urdf_to_world_vec(atk_pose, da_u)
        sa1 = (sa0[0] + blade_len_m * da[0], sa0[1] + blade_len_m * da[1], sa0[2] + blade_len_m * da[2])

        for j in range(9):
            u = 0.20 + 0.80 * (j / 8.0)
            bx = sa0[0] + u * (sa1[0] - sa0[0])
            by = sa0[1] + u * (sa1[1] - sa0[1])
            bz = sa0[2] + u * (sa1[2] - sa0[2])

            px, py, pz = bx - disk_c[0], by - disk_c[1], bz - disk_c[2]
            dn = px * disk_n[0] + py * disk_n[1] + pz * disk_n[2]
            tx, ty, tz = px - dn * disk_n[0], py - dn * disk_n[1], pz - dn * disk_n[2]
            rp = math.sqrt(tx * tx + ty * ty + tz * tz)
            min_sh_d = min(min_sh_d, math.hypot(rp, dn))
            if abs(dn) <= shield_half_thick_m and rp <= shield_r_m:
                parried = True

            for v in (0.25, 0.50, 0.75, 1.0):
                dbx = sd0[0] + v * (sd1[0] - sd0[0])
                dby = sd0[1] + v * (sd1[1] - sd0[1])
                dbz = sd0[2] + v * (sd1[2] - sd0[2])
                if math.sqrt((bx - dbx) ** 2 + (by - dby) ** 2 + (bz - dbz) ** 2) <= blade_clash_r_m:
                    blade_clash = True

            if u >= 0.45 and (0.38 <= bz <= 1.12):
                d_ch = math.hypot(bx - chest_xy[0], by - chest_xy[1]) - 0.265
                d_rs = math.hypot(bx - r_shoulder_xy[0], by - r_shoulder_xy[1]) - 0.205
                margin = min(d_ch, d_rs)
                min_tgt_margin = min(min_tgt_margin, margin)
                if margin <= 0.0:
                    hit_target = True

    if parried:
        return "shield_parry", min_sh_d, min_tgt_margin
    if blade_clash and not hit_target:
        return "blade_clash", min_sh_d, min_tgt_margin
    if hit_target:
        return "clean_hit", min_sh_d, min_tgt_margin
    if blade_clash:
        return "blade_clash", min_sh_d, min_tgt_margin
    return "miss", min_sh_d, min_tgt_margin


def _arm_goal(joint_names, positions, duration_s, *, start_positions=None, curve_steps: int = 5):
    """构造平滑余弦 S 曲线多路点机械臂轨迹，降低启停电流尖峰同时提升中段挥剑爆发力。"""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(joint_names)
    dur = max(0.18, float(duration_s))
    targets = [float(v) for v in positions]

    if start_positions is not None and len(start_positions) == len(targets) and curve_steps >= 2:
        starts = [float(v) for v in start_positions]
        pts = []
        for idx in range(1, curve_steps + 1):
            u = idx / float(curve_steps)
            # 余弦 S 曲线：零加加速度起动与软着陆着靶，中段速度为均值的 1.57 倍
            blend = 0.5 * (1.0 - math.cos(math.pi * u))
            t_s = dur * u
            sec = int(t_s)
            nsec = int(round((t_s - sec) * 1e9))
            if nsec >= 1_000_000_000:
                sec += 1
                nsec -= 1_000_000_000
            pts.append(
                JointTrajectoryPoint(
                    positions=[s + blend * (e - s) for s, e in zip(starts, targets)],
                    time_from_start=Duration(sec=sec, nanosec=nsec),
                )
            )
        goal.trajectory.points = pts
    else:
        sec = int(dur)
        nsec = int(round((dur - sec) * 1e9))
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=targets,
                time_from_start=Duration(sec=sec, nanosec=nsec),
            )
        ]
    goal.path_tolerance = [JointTolerance(name=jn, position=2.25) for jn in joint_names]
    goal.goal_tolerance = [JointTolerance(name=jn, position=0.42) for jn in joint_names]
    goal.goal_time_tolerance = Duration(sec=1, nanosec=500_000_000)
    return goal


def _wrap_angle(rad):
    return math.atan2(math.sin(rad), math.cos(rad))


def _yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wall_clearance(arena: Arena, point_xy):
    lx, ly = arena.local(point_xy)
    return min(lx, arena.size[0] - lx, ly, arena.size[1] - ly)


def _body_vel_to_goal(pose, goal_xy, target_yaw, max_speed, max_yaw):
    dx, dy = goal_xy[0] - pose[0], goal_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    yaw_err = _wrap_angle(target_yaw - pose[2])
    vx = vy = 0.0
    if dist > 0.02:
        speed = min(max_speed, max(0.06, 1.65 * dist))
        scale = speed / dist
        c, s = math.cos(pose[2]), math.sin(pose[2])
        vx = (c * dx + s * dy) * scale
        vy = (-s * dx + c * dy) * scale
    wz = 0.0
    if abs(yaw_err) > 0.025:
        wz = max(-max_yaw, min(max_yaw, 2.65 * yaw_err))
    return BodyVelocity(vx, vy, wz)


def _ramp_velocity(
    prev: BodyVelocity, target: BodyVelocity, dt: float,
    *, max_accel: float = 0.85, max_yaw_accel: float = 4.20,
) -> BodyVelocity:
    """平滑限制底盘线/角加速度，消除急换向瞬时反向电流尖峰（不影响急停直通零速）。"""
    dvx = target.x_m_s - prev.x_m_s
    dvy = target.y_m_s - prev.y_m_s
    dv = math.hypot(dvx, dvy)
    max_dv = max_accel * dt
    if dv > max_dv and dv > 1e-9:
        s = max_dv / dv
        vx = prev.x_m_s + dvx * s
        vy = prev.y_m_s + dvy * s
    else:
        vx, vy = target.x_m_s, target.y_m_s
    dw = target.yaw_rad_s - prev.yaw_rad_s
    max_dw = max_yaw_accel * dt
    if abs(dw) > max_dw:
        wz = prev.yaw_rad_s + math.copysign(max_dw, dw)
    else:
        wz = target.yaw_rad_s
    return BodyVelocity(vx, vy, wz)


def _escape_velocity(
    arena, pose, center_xy, yaw_to_peer, speed, yaw_speed, reason, wall_margin, *, peer_xy=None
):
    """按受阻原因选择脱困方向：两车过近时优先远离对手，碰撞监测截断时侧移/后撤，墙边停滞时回中心。"""
    if peer_xy is not None:
        dist_peer = math.dist(pose[:2], peer_xy)
        if dist_peer < MIN_SAFE_SEP and dist_peer > 1e-4:
            away_ux = (pose[0] - peer_xy[0]) / dist_peer
            away_uy = (pose[1] - peer_xy[1]) / dist_peer
            away_pt = (pose[0] + 0.30 * away_ux, pose[1] + 0.30 * away_uy)
            if arena.contains(away_pt):
                return _body_vel_to_goal(pose, away_pt, yaw_to_peer, min(0.16, speed * 0.72), yaw_speed)
    if reason == "collision_monitor_stop":
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = center_xy[0] - pose[0], center_xy[1] - pose[1]
        center_lat = -s * dx + c * dy
        vy = math.copysign(min(0.12, speed * 0.55), center_lat) if abs(center_lat) > 0.05 else 0.0
        back_pt = (pose[0] - 0.16 * c, pose[1] - 0.16 * s)
        vx = -min(0.14, speed * 0.65) if arena.path_clear(pose[:2], back_pt, wall_margin) else 0.0
        if vx != 0.0 or vy != 0.0:
            return BodyVelocity(vx, vy, 0.0)
    return _body_vel_to_goal(pose, center_xy, yaw_to_peer, min(0.16, speed * 0.72), yaw_speed)


def evaluate_clash(
    dist, lunge_travel, shield_err_deg, lat_mismatch, dodging, *, attacker=A, defender=B
):
    """基于真实几何位移与防守朝向判分，严禁在进攻方未实际接敌时假判分。"""
    if dist <= CLASH_DIST and lunge_travel >= MIN_LUNGE_TRAVEL_M:
        if shield_err_deg <= BLOCK_ANGLE_DEG and lat_mismatch <= BLOCK_LATERAL_M:
            return "格挡成功", defender
        return "侧翼命中", attacker
    if dodging and dist > CLASH_DIST and lunge_travel >= MIN_LUNGE_TRAVEL_M:
        return "主动闪避", None
    return "进攻受阻（未接敌）", None


class StallDetector:
    """监测碰撞监测截断（front/side stop）或指令下发后车体停滞。"""

    def __init__(
        self, *, stall_window=STALL_WINDOW_S, min_move=STALL_MIN_MOVE_M, block_window=MONITOR_BLOCK_WINDOW_S
    ):
        self.stall_window = stall_window
        self.min_move = min_move
        self.block_window = block_window
        self.reset()

    def reset(self):
        self._anchor_pose = None
        self._anchor_at = None
        self._block_since = None

    def update(self, now, pose_xy, cmd_speed, safe_speed):
        if cmd_speed < 0.05:
            self.reset()
            return None
        if safe_speed is not None and safe_speed < 0.005:
            if self._block_since is None:
                self._block_since = now
            elif now - self._block_since >= self.block_window:
                self.reset()
                return "collision_monitor_stop"
        else:
            self._block_since = None

        if self._anchor_pose is None:
            self._anchor_pose = pose_xy
            self._anchor_at = now
            return None
        if math.dist(self._anchor_pose, pose_xy) >= self.min_move:
            self._anchor_pose = pose_xy
            self._anchor_at = now
            return None
        if now - self._anchor_at >= self.stall_window:
            self.reset()
            return "motion_stalled"
        return None


class LiveDuelCar(DualCarCheck):
    def __init__(self, context, arena, robot_id, map_file, simulation):
        super().__init__(context, arena, robot_id, map_file, simulation)
        self.odom_pose = None
        self.odom_at = -math.inf
        self.wheel_rx_at = -math.inf
        self.scan_rx_at = -math.inf
        self.bridge_fault = ""
        self.safe_speed = None
        self.safe_at = -math.inf
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.right_arm = None
        self.left_arm = None
        self._last_arms = (None, None)
        self.arm_commands = 0
        if not simulation:
            self.right_arm = ActionClient(
                self, FollowJointTrajectory, "/right_arm_controller/follow_joint_trajectory"
            )
            self.left_arm = ActionClient(
                self, FollowJointTrajectory, "/left_arm_controller/follow_joint_trajectory"
            )

    def arms_ready(self):
        return (
            self.right_arm is not None
            and self.left_arm is not None
            and self.right_arm.server_is_ready()
            and self.left_arm.server_is_ready()
        )

    def set_arms(self, sword_pose, shield_pose, duration_s=0.65, *, force=False):
        if not self.arms_ready():
            return
        if not force and self._last_arms == (sword_pose, shield_pose):
            return
        self._last_arms = (sword_pose, shield_pose)
        if SWORD_HAND.get(self.robot_id, "right") == "left":
            left_targets = LEFT_SWORD_POSES[sword_pose]
            right_targets = RIGHT_SHIELD_POSES[shield_pose]
        else:
            right_targets = RIGHT_ARM_POSES[sword_pose]
            left_targets = LEFT_ARM_POSES[shield_pose]
        self.right_arm.send_goal_async(_arm_goal(RIGHT_ARM_JOINTS, right_targets, duration_s))
        self.left_arm.send_goal_async(_arm_goal(LEFT_ARM_JOINTS, left_targets, duration_s))
        self.arm_commands += 1

    def reset_arm_cache(self):
        self._last_arms = (None, None)

    def on_diagnostics(self, message):
        super().on_diagnostics(message)
        for item in message.status:
            if item.name == "AlohaMini Host state bridge":
                values = {entry.key: entry.value for entry in item.values}
                lvl = int(item.level[0]) if isinstance(item.level, bytes) else int(item.level)
                fault = values.get("command_fault", "")
                self.bridge_fault = fault or (item.message if lvl >= 2 else "")

    def on_wheel(self, message):
        VehicleCheck.on_wheel(self, message)
        now = time.monotonic()
        self.wheel_rx_at = now
        stamp = self.get_clock().now().nanoseconds
        self.observation.observe_wheel(stamp, wheel_is_stationary(message.twist.twist), now)

    def on_scan(self, message):
        super().on_scan(message)
        if scan_has_valid_ranges(message):
            self.scan_rx_at = time.monotonic()

    def on_odom(self, message):
        pos = message.pose.pose.position
        self.odom_pose = (pos.x, pos.y, _yaw_of(message.pose.pose.orientation))
        self.odom_at = time.monotonic()

    def on_safe_velocity(self, message):
        super().on_safe_velocity(message)
        self.safe_speed = math.hypot(message.linear.x, message.linear.y)
        self.safe_at = time.monotonic()

    def send_velocity(self, vel: BodyVelocity):
        if self.command is None:
            return
        msg = Twist()
        msg.linear.x = float(vel.x_m_s)
        msg.linear.y = float(vel.y_m_s)
        msg.angular.z = float(vel.yaw_rad_s)
        self.command.publish(msg)


def _clamp_safe_point(arena, origin_xy, target_xy, margin, max_radius=ORBIT_RADIUS_MAX):
    """将目标点严格限制在场地中心安全竞技圈与围栏净空内。"""
    dx, dy = target_xy[0] - origin_xy[0], target_xy[1] - origin_xy[1]
    r = math.hypot(dx, dy)
    if r > max_radius and r > 1e-6:
        scale = max_radius / r
        target_xy = (origin_xy[0] + dx * scale, origin_xy[1] + dy * scale)
    if arena.path_clear(target_xy, target_xy, margin):
        return target_xy
    for frac in (0.85, 0.7, 0.55, 0.4, 0.25, 0.1):
        cand = (
            origin_xy[0] + frac * (target_xy[0] - origin_xy[0]),
            origin_xy[1] + frac * (target_xy[1] - origin_xy[1]),
        )
        if arena.path_clear(cand, cand, margin):
            return cand
    return origin_xy


def run(args, report):
    arena = Arena.load(args.arena, args.map)
    sa, sb = arena.starts[A], arena.starts[B]
    mid = ((sa[0] + sb[0]) / 2.0, (sa[1] + sb[1]) / 2.0)
    wall_margin = max(args.base_radius, WALL_SAFE_RADIUS) + 0.08
    rail_margin = max(args.base_radius, WALL_SAFE_RADIUS) + 0.03
    max_orbit_r = min(ORBIT_RADIUS_MAX, max(0.45, _wall_clearance(arena, mid) - wall_margin))

    report["场地指纹"] = arena.fingerprint
    report["交锋中心"] = [round(mid[0], 3), round(mid[1], 3)]
    report["安全围栏边距_m"] = round(wall_margin, 3)
    domains = {A: args.domains[0], B: args.domains[1]}
    scores = {A: 0, B: 0}

    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        nodes, executors = {}, {}
        for rid in ROBOT_IDS:
            node, executor = attach_domain(
                resources,
                domains[rid],
                lambda ctx, r=rid: LiveDuelCar(ctx, arena, r, args.map, args.simulation),
            )
            nodes[rid] = node
            executors[rid] = executor

        def spin():
            for _ in range(8):
                for executor in executors.values():
                    executor.spin_once(timeout_sec=0)
            time.sleep(0.008)

        def wait(condition, timeout, message, action=None, *, stopping=False):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if requested() and not stopping:
                    raise RuntimeError("双机博弈已中止")
                spin()
                if condition():
                    return
                if action is not None:
                    action()
            raise RuntimeError(message)

        def call(client, request, *, stopping=False):
            wait(client.service_is_ready, 5.0, "未发现博弈所需服务", stopping=stopping)
            future = client.call_async(request)
            wait(future.done, 5.0, "博弈服务响应超时", stopping=stopping)
            return future.result()

        def switch(client, enabled):
            reply = call(client, SetBool.Request(data=enabled), stopping=not enabled)
            if not reply.success:
                raise RuntimeError(reply.message)

        def announce(phase, **fields):
            event = {"时刻_s": round(time.monotonic() - match_start, 2), "阶段": phase, **fields}
            report["阶段记录"].append(event)
            payload = String(data=json.dumps(event, ensure_ascii=False))
            for node in nodes.values():
                node.events.publish(payload)
            print(json.dumps(event, ensure_ascii=False), flush=True)

        match_start = time.monotonic()
        wait(
            lambda: all(
                node.status is not None and node.status.online and node.status.pose is not None
                and node.status.motion_enabled is False and node.odom_pose is not None
                and all(c.service_is_ready() for c in node.lifecycle_clients.values())
                and (args.simulation or node.bridge_params.service_is_ready())
                for node in nodes.values()
            ),
            40.0, "双车未能完成联机就绪",
        )
        until = time.monotonic() + 1.5
        wait(lambda: time.monotonic() >= until, 3.0, "初始采样超时")

        for rid in ROBOT_IDS:
            if any(nodes[rid].get_publishers_info_by_topic(topic) for topic in ("/cmd_vel_duel", "/cmd_vel_nav_out")):
                raise RuntimeError(f"{rid} 已有其他运动指令源")

        sessions = {rid: nodes[rid].status.session_id for rid in ROBOT_IDS}
        init_pa, init_pb = nodes[A].status.pose, nodes[B].status.pose
        init_dist = math.dist(init_pa[:2], init_pb[:2])
        report["初始中心距_m"] = round(init_dist, 4)
        report["最小中心距_m"] = round(init_dist, 4)
        min_wall = {A: _wall_clearance(arena, init_pa[:2]), B: _wall_clearance(arena, init_pb[:2])}

        for rid in ROBOT_IDS:
            nodes[rid].command = nodes[rid].create_publisher(Twist, "/cmd_vel_duel", 1)

        def stop_all():
            for node in nodes.values():
                node.send_velocity(STOP)
            spin()
            pending = [
                (rid, label, client)
                for rid in ROBOT_IDS
                for label, client in (("arbiter", nodes[rid].arbiter), ("actuator", nodes[rid].actuator))
            ]
            futures = {}
            errors = []
            req = SetBool.Request(data=False)
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                for node in nodes.values():
                    node.send_velocity(STOP)
                for key in list(pending):
                    rid, label, client = key
                    if client.service_is_ready():
                        futures[(rid, label)] = client.call_async(req)
                        pending.remove(key)
                spin()
                if not pending and all(f.done() for f in futures.values()):
                    break
            for rid, label, _ in pending:
                errors.append(f"{rid}.{label}: 服务未就绪")
            for (rid, label), future in futures.items():
                if not future.done():
                    errors.append(f"{rid}.{label}: 禁用响应超时")
                    continue
                try:
                    reply = future.result()
                    if not reply.success:
                        errors.append(f"{rid}.{label}: {reply.message}")
                except Exception as exc:  # noqa: BLE001
                    errors.append(f"{rid}.{label}: {exc}")
            after = time.monotonic()
            wait(
                lambda: all(
                    node.status is not None and node.status.motion_enabled is False
                    and node.stopped_since(after) is not None
                    and (args.simulation or node.actuator_enabled is False)
                    for node in nodes.values()
                ),
                3.0, "未收到双车停稳和禁用反馈", stopping=True,
            )
            if errors:
                raise RuntimeError("停机禁用异常: " + "; ".join(errors))

        def arm_both():
            last_error = None
            for attempt in range(3):
                try:
                    wait(
                        lambda: all(
                            node.status is not None and node.status.online and node.status.pose is not None
                            and time.monotonic() - node.scan_rx_at < LIVE_SCAN_TIMEOUT
                            for node in nodes.values()
                        ),
                        14.0, "等待双车在线恢复超时",
                    )
                    if not args.simulation:
                        after = time.monotonic()
                        wait(
                            lambda: all(node.host_idle_at >= after for node in nodes.values()),
                            5.0, "未确认双车 Host 已释放控制权",
                        )
                    for rid in ROBOT_IDS:
                        switch(nodes[rid].actuator, True)
                        switch(nodes[rid].arbiter, True)
                    wait(
                        lambda: all(
                            node.status is not None and node.status.motion_enabled is True
                            and (args.simulation or node.actuator_enabled is True)
                            for node in nodes.values()
                        ),
                        2.5, "未收到双车使能反馈",
                    )
                    return
                except RuntimeError as exc:
                    last_error = exc
                    if attempt == 2 or requested():
                        raise
                    stop_all()
            if last_error is not None:
                raise last_error

        def health_ok():
            now = time.monotonic()
            for rid in ROBOT_IDS:
                node = nodes[rid]
                if not args.simulation and node.bridge_fault:
                    raise RuntimeError(f"{rid} 硬件桥接故障，立即双车停机: {node.bridge_fault}")
                st = node.status
                reasons = []
                if st is None:
                    reasons.append("status=None")
                else:
                    if st.session_id != sessions[rid]:
                        reasons.append("session_changed")
                    if not st.online:
                        reasons.append("online=False")
                    if st.pose is None:
                        reasons.append("pose=None")
                    if st.motion_enabled is not True:
                        reasons.append(f"motion_enabled={st.motion_enabled}")
                sa = now - node.observation.status_at
                wa = now - node.wheel_rx_at
                if sa >= LIVE_STATUS_TIMEOUT:
                    reasons.append(f"status_age={sa:.3f}s")
                if wa >= LIVE_WHEEL_TIMEOUT:
                    reasons.append(f"wheel_age={wa:.3f}s")
                sca = now - node.scan_rx_at
                if sca >= LIVE_SCAN_TIMEOUT:
                    reasons.append(f"scan_age={sca:.3f}s")
                if reasons:
                    return False, f"{rid} 保护触发({', '.join(reasons)})"
            return True, ""

        arms_active = False
        try:
            wait(
                lambda: all(node.command.get_subscription_count() == 1 for node in nodes.values()),
                5.0, "未发现唯一底盘仲裁订阅",
            )
            if not args.simulation and args.arms:
                # 给 ActionClient 一点时间发现已上线的双臂控制器
                arm_wait = time.monotonic() + 2.0
                while time.monotonic() < arm_wait and not all(n.arms_ready() for n in nodes.values()):
                    spin()
            arms_active = (not args.simulation) and args.arms and all(n.arms_ready() for n in nodes.values())
            report["机械臂联动"] = arms_active
            match_start = time.monotonic()
            announce(
                "开战：中央安全竞技圈击剑博弈",
                机械臂联动=arms_active,
                对峙中心距_m=ENGAGE_DIST, 突刺中心距_m=LUNGE_DIST,
                速度_m_s=args.speed, 转向_rad_s=args.yaw_speed, 围栏净空_m=round(wall_margin, 2),
            )
            arm_both()

            def pose_arms(rid, r_pose, l_pose, dur=0.65, *, force=False):
                if arms_active:
                    nodes[rid].set_arms(r_pose, l_pose, dur, force=force)

            if arms_active:
                announce("双车亮剑起手：抬臂进入剑盾警戒姿态")
                for rid in ROBOT_IDS:
                    pose_arms(rid, "GUARD", "GUARD", 1.6, force=True)
                raise_until = time.monotonic() + 1.65
                while time.monotonic() < raise_until:
                    if requested():
                        raise RuntimeError("双机博弈已中止")
                    nodes[A].send_velocity(STOP)
                    nodes[B].send_velocity(STOP)
                    spin()

            # 动态攻防角色与动态绕圈方位角（始终从进攻方指向防守方，由 B 车先攻抢先手）
            attacker, defender = B, A
            streak = 0
            init_poses = {A: init_pa, B: init_pb}
            duel_angle = math.atan2(
                init_poses[defender][1] - init_poses[attacker][1],
                init_poses[defender][0] - init_poses[attacker][0],
            )
            orbit_dir = 1.0  # +1 逆时针绕圈, -1 顺时针绕圈
            feint_side = 1.0
            def_dodge_side = 0.0
            def_lat_filtered = 0.0
            lunge_start_atk = None
            last_clash_at = -math.inf
            clash_count = 0
            pauses = 0
            state = "approach" if init_dist > ENGAGE_DIST + 0.16 else "circle"
            state_since = time.monotonic()
            bash_until = -math.inf
            last_pose = {A: init_pa, B: init_pb}
            smoothed_vel = {A: STOP, B: STOP}
            total_travel = {A: 0.0, B: 0.0}
            stalls = {A: StallDetector(), B: StallDetector()}
            escape_until = {A: -math.inf, B: -math.inf}
            escape_reason = {A: "", B: ""}
            prev_tick_at = time.monotonic()
            deadline = match_start + args.duration

            while time.monotonic() < deadline and clash_count < args.clashes:
                if requested():
                    raise RuntimeError("双机博弈已中止")
                ok, reason = health_ok()
                if not ok:
                    pauses += 1
                    stop_all()
                    smoothed_vel = {A: STOP, B: STOP}
                    for det in stalls.values():
                        det.reset()
                    for node in nodes.values():
                        node.reset_arm_cache()
                    if pauses > 6:
                        raise RuntimeError(f"瞬时保护恢复次数过多: {reason}")
                    announce("瞬时保护暂停并恢复", 原因=reason)
                    arm_both()
                    state_since = time.monotonic()
                    prev_tick_at = state_since
                    continue

                now = time.monotonic()
                dt = max(0.001, min(0.2, now - prev_tick_at))
                prev_tick_at = now
                poses = {A: nodes[A].status.pose, B: nodes[B].status.pose}
                for rid, cur in poses.items():
                    step = math.dist(last_pose[rid][:2], cur[:2])
                    if step < 0.25:
                        total_travel[rid] += step
                    last_pose[rid] = cur
                    wc = _wall_clearance(arena, cur[:2])
                    if wc < min_wall[rid]:
                        min_wall[rid] = wc

                p_atk, p_def = poses[attacker], poses[defender]
                dist = math.dist(p_atk[:2], p_def[:2])
                if dist < report["最小中心距_m"]:
                    report["最小中心距_m"] = round(dist, 4)

                # 动态对峙坐标系：ux/uy 沿进攻方 -> 防守方，lx/ly 为进攻方左侧
                ux, uy = math.cos(duel_angle), math.sin(duel_angle)
                lx, ly = -uy, ux

                atk_ax = (p_atk[0] - mid[0]) * ux + (p_atk[1] - mid[1]) * uy
                atk_lat = (p_atk[0] - mid[0]) * lx + (p_atk[1] - mid[1]) * ly
                def_ax = (p_def[0] - mid[0]) * ux + (p_def[1] - mid[1]) * uy
                def_lat = (p_def[0] - mid[0]) * lx + (p_def[1] - mid[1]) * ly

                yaw_to_peer = {
                    A: math.atan2(poses[B][1] - poses[A][1], poses[B][0] - poses[A][0]),
                    B: math.atan2(poses[A][1] - poses[B][1], poses[A][0] - poses[B][0]),
                }
                def_shield_err_deg = abs(math.degrees(_wrap_angle(yaw_to_peer[defender] - p_def[2])))
                lat_mismatch = abs(atk_lat - def_lat)

                # 防守方带真实反应时间常数 tau=0.42s 追踪进攻方横向步法
                def_lat_filtered += min(1.0, dt / 0.42) * (atk_lat - def_lat_filtered)

                elapsed = now - state_since
                if state == "approach":
                    pose_arms(attacker, "GUARD", "GUARD", 0.80)
                    pose_arms(defender, "GUARD", "GUARD", 0.80)
                    atk_target_ax = -ENGAGE_DIST / 2.0
                    atk_target_lat = 0.0
                    def_target_ax = ENGAGE_DIST / 2.0
                    def_target_lat = 0.0
                    if dist <= ENGAGE_DIST + 0.12 or elapsed > 5.0:
                        duel_angle = math.atan2(p_def[1] - p_atk[1], p_def[0] - p_atk[0])
                        state = "circle"
                        state_since = now
                        announce("进入中央竞技圈，开始绕圈试探", 进攻方=attacker, 当前中心距_m=round(dist, 3))

                elif state == "circle":
                    # 双方围绕场地中心同步绕圈抢位，始终锁头对峙；进攻方高举剑臂蓄势，防守方架盾警戒
                    if now >= bash_until:
                        pose_arms(attacker, "HIGH_READY", "GUARD", 0.95)
                        pose_arms(defender, "GUARD", "GUARD", 0.95)
                    duel_angle = _wrap_angle(duel_angle + orbit_dir * 0.32 * dt)
                    ux, uy = math.cos(duel_angle), math.sin(duel_angle)
                    lx, ly = -uy, ux
                    atk_target_ax = -ENGAGE_DIST / 2.0
                    atk_target_lat = orbit_dir * 0.14
                    def_target_ax = ENGAGE_DIST / 2.0
                    def_target_lat = -orbit_dir * 0.14
                    if elapsed >= 1.3:
                        state = "feint_1"
                        state_since = now
                        def_lat_filtered = def_lat
                        announce(
                            "发起双变向虚晃试探",
                            进攻方=attacker,
                            起手方向="左侧" if feint_side > 0 else "右侧",
                            中心距_m=round(dist, 3),
                        )

                elif state == "feint_1":
                    # 第一拍：进攻方快速向 feint_side 虚晃横移 + 摆剑，防守方切盾跟防
                    pose_arms(
                        attacker,
                        "FEINT_LEFT" if feint_side > 0 else "FEINT_RIGHT",
                        "GUARD",
                        0.75,
                    )
                    pose_arms(
                        defender,
                        "GUARD",
                        "BLOCK_RIGHT" if feint_side > 0 else "BLOCK_LEFT",
                        0.80,
                    )
                    atk_target_ax = -ENGAGE_DIST / 2.0 + 0.03
                    atk_target_lat = feint_side * FEINT_1_SPAN
                    def_target_ax = ENGAGE_DIST / 2.0
                    def_target_lat = max(-FEINT_1_SPAN, min(FEINT_1_SPAN, def_lat_filtered))
                    if elapsed >= 0.85 or abs(atk_lat - atk_target_lat) < 0.09:
                        state = "feint_2"
                        state_since = now

                elif state == "feint_2":
                    # 第二拍：进攻方反切高举蓄力准备下劈，防守方紧急换向切盾补位
                    cut_side = -feint_side
                    pose_arms(
                        attacker,
                        "HIGH_READY",
                        "GUARD",
                        0.65,
                    )
                    pose_arms(
                        defender,
                        "GUARD",
                        "BLOCK_RIGHT" if cut_side > 0 else "BLOCK_LEFT",
                        0.75,
                    )
                    atk_target_ax = -ENGAGE_DIST / 2.0 + 0.05
                    atk_target_lat = cut_side * FEINT_2_SPAN
                    def_target_ax = ENGAGE_DIST / 2.0
                    def_target_lat = max(-FEINT_2_SPAN, min(FEINT_2_SPAN, def_lat_filtered))
                    if (elapsed >= 0.60 and lat_mismatch >= 0.15) or elapsed >= 1.10:
                        state = "lunge"
                        state_since = now
                        lunge_start_atk = p_atk[:2]
                        feint_side = cut_side
                        # 每次第 3 拍或严重失位时选择斜向后撤侧闪，否则正面迎击格挡
                        use_dodge = (clash_count % 3 == 2) or (lat_mismatch > 0.30 and clash_count % 2 == 1)
                        def_dodge_side = -feint_side if use_dodge else 0.0
                        announce(
                            "突刺交锋",
                            进攻方=attacker,
                            进攻路线="左侧切入" if feint_side > 0 else "右侧切入",
                            防守方=defender,
                            防守策略="斜向后撤侧闪" if use_dodge else "正面迎击格挡",
                            中心距_m=round(dist, 3),
                        )

                elif state == "lunge":
                    # 进攻方持剑手由 4 号舵机主导快速大幅度下劈（0.55s 转 120° 兼顾低峰值电流），防守方盾手切盾格挡或高举侧闪
                    pose_arms(
                        attacker,
                        "THRUST_LEFT" if feint_side > 0 else "THRUST_RIGHT",
                        "GUARD",
                        0.55,
                    )
                    if def_dodge_side != 0.0:
                        pose_arms(defender, "GUARD", "BLOCK_HIGH", 0.70)
                    else:
                        pose_arms(
                            defender,
                            "GUARD",
                            "BLOCK_RIGHT" if feint_side > 0 else "BLOCK_LEFT",
                            0.65,
                        )
                    atk_target_ax = -LUNGE_DIST / 2.0
                    atk_target_lat = feint_side * (FEINT_2_SPAN * 0.85)
                    if def_dodge_side != 0.0:
                        def_target_ax = RETREAT_DIST / 2.0
                        def_target_lat = def_dodge_side * 0.36
                    else:
                        def_target_ax = LUNGE_DIST / 2.0 + 0.03
                        def_target_lat = max(-FEINT_2_SPAN, min(FEINT_2_SPAN, atk_lat))

                    lunge_travel = math.dist(lunge_start_atk, p_atk[:2]) if lunge_start_atk else 0.0
                    lunge_ready = (dist <= CLASH_DIST and lunge_travel >= MIN_LUNGE_TRAVEL_M) or elapsed > 2.4
                    # 至少保留 0.85s 让 0.55s 的下劈动作完整落地并定格 0.30s 再判分换权
                    if elapsed >= 0.85 and now - last_clash_at >= CLASH_COOLDOWN_S and lunge_ready:
                        outcome, scorer = evaluate_clash(
                            dist,
                            lunge_travel,
                            def_shield_err_deg,
                            lat_mismatch,
                            def_dodge_side != 0.0,
                            attacker=attacker,
                            defender=defender,
                        )
                        last_clash_at = now
                        if outcome != "进攻受阻（未接敌）":
                            clash_count += 1
                            if scorer is not None:
                                scores[scorer] += 1
                        clash_rec = {
                            "交锋": clash_count if outcome != "进攻受阻（未接敌）" else None,
                            "进攻方": attacker,
                            "防守方": defender,
                            "结果": outcome,
                            "中心距_m": round(dist, 3),
                            "突刺位移_m": round(lunge_travel, 3),
                            "防守偏角_deg": round(def_shield_err_deg, 1),
                            "横向错位_m": round(lat_mismatch, 3),
                            "比分": dict(scores),
                        }
                        report["交锋记录"].append(clash_rec)
                        announce("交锋判定", **clash_rec)

                        # 防守方格挡/侧闪成功或进攻方连攻 2 拍后，切换攻防主动权，并立刻打出一记顶盾反击下劈！
                        streak += 1
                        if outcome in ("格挡成功", "主动闪避") or streak >= 2:
                            attacker, defender = defender, attacker
                            duel_angle = _wrap_angle(duel_angle + math.pi)
                            streak = 0
                            bash_until = now + 0.90
                            pose_arms(
                                attacker,
                                "THRUST_RIGHT" if feint_side > 0 else "THRUST_LEFT",
                                "SHIELD_BASH",
                                0.55,
                                force=True,
                            )
                            pose_arms(defender, "GUARD", "BLOCK_HIGH", 0.75, force=True)
                            announce("攻防换权：顶盾反击下劈夺得主动", 新进攻方=attacker, 新防守方=defender)

                        state = "reset"
                        state_since = now
                        orbit_dir *= -1.0

                else:  # reset：干净脱离拉开重整，准备下一拍绕圈
                    if now >= bash_until:
                        pose_arms(attacker, "HIGH_READY", "GUARD", 0.65)
                        pose_arms(defender, "GUARD", "GUARD", 0.65)
                    atk_target_ax = -RETREAT_DIST / 2.0
                    atk_target_lat = -feint_side * 0.14
                    def_target_ax = RETREAT_DIST / 2.0
                    def_target_lat = feint_side * 0.14
                    if dist >= ENGAGE_DIST + 0.06 or elapsed > 1.05:
                        state = "circle"
                        state_since = now

                # 软防撞垫层：绝不让两车物理对撞
                if dist < MIN_SAFE_SEP:
                    atk_target_ax = min(atk_target_ax, atk_ax - 0.16)
                    def_target_ax = max(def_target_ax, def_ax + 0.16)

                raw_goals = {
                    attacker: (
                        mid[0] + atk_target_ax * ux + atk_target_lat * lx,
                        mid[1] + atk_target_ax * uy + atk_target_lat * ly,
                    ),
                    defender: (
                        mid[0] + def_target_ax * ux + def_target_lat * lx,
                        mid[1] + def_target_ax * uy + def_target_lat * ly,
                    ),
                }
                goals = {
                    rid: _clamp_safe_point(arena, mid, pt, wall_margin, max_radius=max_orbit_r)
                    for rid, pt in raw_goals.items()
                }

                desired = {
                    rid: _body_vel_to_goal(
                        poses[rid], goals[rid], yaw_to_peer[rid], args.speed, args.yaw_speed
                    )
                    for rid in ROBOT_IDS
                }

                # 硬围栏电子护栏：任何时刻只要距围栏 < rail_margin (0.51m)，强制向场地中心回收
                for rid in ROBOT_IDS:
                    if not arena.path_clear(poses[rid][:2], poses[rid][:2], rail_margin):
                        desired[rid] = _body_vel_to_goal(
                            poses[rid], mid, yaw_to_peer[rid], min(0.18, args.speed * 0.8), args.yaw_speed
                        )

                # 堵死/碰撞监测截断自动脱困
                for rid in ROBOT_IDS:
                    node = nodes[rid]
                    peer_id = B if rid == A else A
                    if now < escape_until[rid]:
                        desired[rid] = _escape_velocity(
                            arena, poses[rid], mid, yaw_to_peer[rid],
                            args.speed, args.yaw_speed, escape_reason[rid], wall_margin,
                            peer_xy=poses[peer_id][:2],
                        )
                        continue
                    cmd_spd = math.hypot(desired[rid].x_m_s, desired[rid].y_m_s)
                    safe_spd = node.safe_speed if now - node.safe_at < 0.5 else None
                    stall_reason = stalls[rid].update(now, poses[rid][:2], cmd_spd, safe_spd)
                    if stall_reason is not None:
                        escape_until[rid] = now + ESCAPE_DURATION_S
                        escape_reason[rid] = stall_reason
                        desired[rid] = _escape_velocity(
                            arena, poses[rid], mid, yaw_to_peer[rid],
                            args.speed, args.yaw_speed, stall_reason, wall_margin,
                            peer_xy=poses[peer_id][:2],
                        )
                        esc = {"车辆": rid, "原因": stall_reason, "状态": state, "中心距_m": round(dist, 3)}
                        report["脱困记录"].append(esc)
                        announce("脱困触发", **esc)

                for rid in ROBOT_IDS:
                    smoothed_vel[rid] = _ramp_velocity(smoothed_vel[rid], desired[rid], dt)
                    nodes[rid].send_velocity(smoothed_vel[rid])
                spin()

            report["累计行程_m"] = {k: round(v, 3) for k, v in total_travel.items()}
            report["最小墙距_m"] = {k: round(v, 3) for k, v in min_wall.items()}
            report["机械臂招式次数"] = {k: nodes[k].arm_commands for k in ROBOT_IDS}
            report["最终比分"] = dict(scores)
            report["总交锋数"] = clash_count
            report["瞬时保护恢复次数"] = pauses
            announce(
                "比赛结束",
                最终比分=dict(scores),
                总交锋数=clash_count,
                累计行程_m=report["累计行程_m"],
                最小墙距_m=report["最小墙距_m"],
                机械臂招式次数=report["机械臂招式次数"],
            )
            if arms_active and not any(n.bridge_fault for n in nodes.values()):
                announce("赛后安全收臂：平滑回位至收拢态")
                for rid in ROBOT_IDS:
                    nodes[rid].send_velocity(STOP)
                    nodes[rid].set_arms("REST", "REST", 1.6, force=True)
                stow_until = time.monotonic() + 1.75
                while time.monotonic() < stow_until and not requested():
                    nodes[A].send_velocity(STOP)
                    nodes[B].send_velocity(STOP)
                    spin()
        finally:
            stop_all()
            report["双车停稳并禁用"] = True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulation", action="store_true")
    mode.add_argument("--hardware", action="store_true")
    parser.add_argument("--arena", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--domains", nargs=2, type=int, required=True)
    parser.add_argument("--clashes", type=int, default=6, help="目标有效交锋回合数")
    parser.add_argument("--duration", type=float, default=80.0, help="最长持续秒数")
    parser.add_argument("--speed", type=float, default=AGILE_SPEED, help="最大平移速度 (m/s)")
    parser.add_argument("--yaw-speed", type=float, default=AGILE_YAW_SPEED, help="最大转向角速度 (rad/s)")
    parser.add_argument("--base-radius", type=float, default=AGILE_BASE_RADIUS, help="场内安全边距半径 (m)")
    parser.add_argument("--arms", action=argparse.BooleanOptionalAction, default=True, help="启用双臂剑盾招式联动")
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)
    if len(set(args.domains)) != 2 or not all(0 <= d <= 101 for d in args.domains):
        parser.error("需指定两个不同的有效 ROS 域 (0~101)")
    report = {
        "通过": False,
        "模式": "双车隔离仿真中央击剑博弈" if args.simulation else "A、B 双真机实时闭环中央击剑博弈",
        "速度_m_s": args.speed,
        "转向_rad_s": args.yaw_speed,
        "目标交锋数": args.clashes,
        "ROS域": {A: args.domains[0], B: args.domains[1]},
        "阶段记录": [],
        "交锋记录": [],
        "脱困记录": [],
    }
    with args.report.open("x", encoding="utf-8") as output:
        try:
            run(args, report)
            report["通过"] = True
        except (RuntimeError, ValueError, OSError) as error:
            report["失败原因"] = str(error)
            print(str(error), flush=True)
            return 1
        finally:
            json.dump(report, output, ensure_ascii=False, indent=2)
            output.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
