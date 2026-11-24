"""A、B 双真机实时闭环中央博弈引擎：中央近身对峙、实时锁敌、真攻防绕侧/卡位/突刺/闪避、堵死脱困与真实几何判分。"""

import argparse
import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

from alohamini.schema import BodyVelocity
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .arena import ROBOT_IDS, Arena
from .cmd_vel_arbiter import STOP
from .dual_hardware import DualCarCheck
from .peer_sync import LINK_STOP_TIMEOUT
from .ros_domains import attach_domain, watch_shutdown
from .status import SCAN_TIMEOUT
from .stop_watch import WHEEL_TIMEOUT

A, B = ROBOT_IDS
AGILE_SPEED = 0.24
AGILE_YAW_SPEED = 0.90
AGILE_BASE_RADIUS = 0.38
MIN_SAFE_SEP = 0.96
LUNGE_DIST = 1.02
CLASH_DIST = 1.16
ENGAGE_DIST = 1.24
RETREAT_DIST = 1.42
LATERAL_SPAN = 0.44
BLOCK_ANGLE_DEG = 18.0
BLOCK_LATERAL_M = 0.19
MIN_LUNGE_TRAVEL_M = 0.05
CLASH_COOLDOWN_S = 3.0
STALL_WINDOW_S = 1.1
STALL_MIN_MOVE_M = 0.015
MONITOR_BLOCK_WINDOW_S = 0.75
ESCAPE_DURATION_S = 1.35


def _wrap_angle(rad):
    return math.atan2(math.sin(rad), math.cos(rad))


def _yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _body_vel_to_goal(pose, goal_xy, target_yaw, max_speed, max_yaw):
    dx, dy = goal_xy[0] - pose[0], goal_xy[1] - pose[1]
    dist = math.hypot(dx, dy)
    yaw_err = _wrap_angle(target_yaw - pose[2])
    vx = vy = 0.0
    if dist > 0.02:
        speed = min(max_speed, max(0.04, 1.35 * dist))
        scale = speed / dist
        c, s = math.cos(pose[2]), math.sin(pose[2])
        vx = (c * dx + s * dy) * scale
        vy = (-s * dx + c * dy) * scale
    wz = 0.0
    if abs(yaw_err) > 0.03:
        wz = max(-max_yaw, min(max_yaw, 1.8 * yaw_err))
    return BodyVelocity(vx, vy, wz)


def _escape_velocity(arena, pose, center_xy, yaw_to_peer, speed, yaw_speed, reason, wall_margin):
    """按受阻原因选择脱困方向：碰撞监测截断时优先后撤+向中心侧移，墙边停滞时直奔场地中心。"""
    if reason == "collision_monitor_stop":
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = center_xy[0] - pose[0], center_xy[1] - pose[1]
        center_lat = -s * dx + c * dy
        vy = math.copysign(min(0.12, speed * 0.55), center_lat) if abs(center_lat) > 0.05 else 0.0
        back_pt = (pose[0] - 0.16 * c, pose[1] - 0.16 * s)
        vx = -min(0.14, speed * 0.65) if arena.path_clear(pose[:2], back_pt, wall_margin) else 0.0
        if vx != 0.0 or vy != 0.0:
            return BodyVelocity(vx, vy, 0.0)
    return _body_vel_to_goal(pose, center_xy, yaw_to_peer, min(0.16, speed * 0.7), yaw_speed)


def evaluate_clash(dist, a_lunge_travel, b_shield_err_deg, lat_mismatch, b_dodging):
    """基于真实几何位移与盾牌朝向判分，严禁在进攻方未实际接敌时假判分。"""
    if dist <= CLASH_DIST and a_lunge_travel >= MIN_LUNGE_TRAVEL_M:
        if b_shield_err_deg <= BLOCK_ANGLE_DEG and lat_mismatch <= BLOCK_LATERAL_M:
            return "格挡成功", B
        return "侧翼命中", A
    if b_dodging and dist > CLASH_DIST and a_lunge_travel >= MIN_LUNGE_TRAVEL_M:
        return "主动闪避", None
    return "进攻受阻（未接敌）", None


class StallDetector:
    """监测碰撞监测截断（front_stop）或指令下发后车体停滞。"""

    def __init__(self, *, stall_window=STALL_WINDOW_S, min_move=STALL_MIN_MOVE_M, block_window=MONITOR_BLOCK_WINDOW_S):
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
        self.safe_speed = None
        self.safe_at = -math.inf
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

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


def _clamp_safe_point(arena, origin_xy, target_xy, margin):
    """若目标点逼近场地墙边，沿连线收缩到安全净空内。"""
    if arena.path_clear(target_xy, target_xy, margin):
        return target_xy
    for frac in (0.8, 0.6, 0.4, 0.2):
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
    axis_dx, axis_dy = sb[0] - sa[0], sb[1] - sa[1]
    axis_len = math.hypot(axis_dx, axis_dy)
    ux, uy = axis_dx / axis_len, axis_dy / axis_len  # A -> B 轴向单位向量
    lx, ly = -uy, ux  # A 视角左侧单位向量
    wall_margin = args.base_radius + 0.04

    report["场地指纹"] = arena.fingerprint
    report["交锋中心"] = [round(mid[0], 3), round(mid[1], 3)]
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
        init_dist = math.dist(nodes[A].status.pose[:2], nodes[B].status.pose[:2])
        report["初始中心距_m"] = round(init_dist, 4)
        report["最小中心距_m"] = round(init_dist, 4)

        for rid in ROBOT_IDS:
            nodes[rid].command = nodes[rid].create_publisher(Twist, "/cmd_vel_duel", 1)

        def stop_all():
            for node in nodes.values():
                node.send_velocity(STOP)
            errors = []
            for rid in ROBOT_IDS:
                for client in (nodes[rid].arbiter, nodes[rid].actuator):
                    try:
                        switch(client, False)
                    except Exception as exc:  # noqa: BLE001
                        errors.append(f"{rid}: {exc}")
            after = time.monotonic()
            wait(
                lambda: all(
                    node.status is not None and node.status.motion_enabled is False
                    and node.stopped_since(after) is not None
                    and (args.simulation or node.actuator_enabled is False)
                    for node in nodes.values()
                ),
                4.0, "未收到双车停稳和禁用反馈", stopping=True,
            )
            if errors:
                raise RuntimeError("停机禁用异常: " + "; ".join(errors))

        def arm_both():
            wait(
                lambda: all(
                    node.status is not None and node.status.online and node.status.pose is not None
                    and node.recent("新鲜雷达", max_age=SCAN_TIMEOUT)
                    for node in nodes.values()
                ),
                6.0, "等待双车在线恢复超时",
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
                3.0, "未收到双车使能反馈",
            )

        def health_ok():
            now = time.monotonic()
            for rid in ROBOT_IDS:
                node = nodes[rid]
                st = node.status
                if (
                    st is None or st.session_id != sessions[rid] or not st.online
                    or st.pose is None or st.motion_enabled is not True
                    or now - node.observation.status_at >= LINK_STOP_TIMEOUT
                    or now - node.observation.wheel_at >= WHEEL_TIMEOUT
                    or not node.recent("新鲜雷达", max_age=SCAN_TIMEOUT)
                ):
                    return False, f"{rid} 保护触发"
            return True, ""

        try:
            wait(
                lambda: all(node.command.get_subscription_count() == 1 for node in nodes.values()),
                5.0, "未发现唯一底盘仲裁订阅",
            )
            match_start = time.monotonic()
            announce(
                "开战：中央近身接敌",
                目标中心距_m=ENGAGE_DIST, 速度_m_s=args.speed, 转向_rad_s=args.yaw_speed,
            )
            arm_both()

            state = "approach"  # approach -> feint -> lunge -> reset
            state_since = time.monotonic()
            feint_side = 1.0  # +1 left, -1 right
            b_dodge_side = 0.0
            b_lat_filtered = 0.0
            lunge_start_a = None
            last_clash_at = -math.inf
            clash_count = 0
            pauses = 0
            last_pose = {A: nodes[A].status.pose, B: nodes[B].status.pose}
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
                    for det in stalls.values():
                        det.reset()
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
                pa = nodes[A].status.pose
                pb = nodes[B].status.pose
                for rid, cur in ((A, pa), (B, pb)):
                    step = math.dist(last_pose[rid][:2], cur[:2])
                    if step < 0.25:
                        total_travel[rid] += step
                    last_pose[rid] = cur

                dist = math.dist(pa[:2], pb[:2])
                if dist < report["最小中心距_m"]:
                    report["最小中心距_m"] = round(dist, 4)

                a_ax = (pa[0] - mid[0]) * ux + (pa[1] - mid[1]) * uy
                a_lat = (pa[0] - mid[0]) * lx + (pa[1] - mid[1]) * ly
                b_ax = (pb[0] - mid[0]) * ux + (pb[1] - mid[1]) * uy
                b_lat = (pb[0] - mid[0]) * lx + (pb[1] - mid[1]) * ly

                yaw_a_to_b = math.atan2(pb[1] - pa[1], pb[0] - pa[0])
                yaw_b_to_a = math.atan2(pa[1] - pb[1], pa[0] - pb[0])
                b_shield_err_deg = abs(math.degrees(_wrap_angle(yaw_b_to_a - pb[2])))
                lat_mismatch = abs(a_lat - b_lat)

                # B's defender tracking of A's live lateral motion (dt-invariant ~0.45s reaction tau)
                b_lat_filtered += min(1.0, dt / 0.45) * (a_lat - b_lat_filtered)

                elapsed = now - state_since
                if state == "approach":
                    a_target_ax = -ENGAGE_DIST / 2.0
                    a_target_lat = 0.0
                    b_target_ax = ENGAGE_DIST / 2.0
                    b_target_lat = 0.0
                    if dist <= ENGAGE_DIST + 0.08 or elapsed > 6.5:
                        state = "feint"
                        state_since = now
                        announce("进入中央近身对峙，开始绕侧博弈", 当前中心距_m=round(dist, 3))
                elif state == "feint":
                    a_target_ax = -ENGAGE_DIST / 2.0 + 0.02
                    a_target_lat = feint_side * LATERAL_SPAN
                    b_target_ax = ENGAGE_DIST / 2.0
                    b_target_lat = max(-LATERAL_SPAN, min(LATERAL_SPAN, b_lat_filtered))
                    if (abs(a_lat - a_target_lat) < 0.11 and lat_mismatch > 0.13) or elapsed > 2.8:
                        state = "lunge"
                        state_since = now
                        lunge_start_a = pa[:2]
                        b_dodge_side = -feint_side if (clash_count % 3 == 2) else 0.0
                        side_name = "左侧" if feint_side > 0 else "右侧"
                        b_mode = "后撤侧闪" if b_dodge_side != 0.0 else "正面迎击格挡"
                        announce("A车发起突刺", 进攻方向=side_name, B车应对=b_mode, 中心距_m=round(dist, 3))
                elif state == "lunge":
                    a_target_ax = -LUNGE_DIST / 2.0
                    a_target_lat = feint_side * (LATERAL_SPAN * 0.85)
                    if b_dodge_side != 0.0:
                        b_target_ax = RETREAT_DIST / 2.0
                        b_target_lat = b_dodge_side * (LATERAL_SPAN * 0.75)
                    else:
                        b_target_ax = LUNGE_DIST / 2.0 + 0.02
                        b_target_lat = max(-LATERAL_SPAN, min(LATERAL_SPAN, a_lat))

                    a_lunge_travel = math.dist(lunge_start_a, pa[:2]) if lunge_start_a else 0.0
                    lunge_ready = (dist <= CLASH_DIST and a_lunge_travel >= MIN_LUNGE_TRAVEL_M) or elapsed > 2.8
                    if elapsed >= 0.45 and now - last_clash_at >= CLASH_COOLDOWN_S and lunge_ready:
                        outcome, scorer = evaluate_clash(
                            dist, a_lunge_travel, b_shield_err_deg, lat_mismatch, b_dodge_side != 0.0
                        )
                        last_clash_at = now
                        if outcome != "进攻受阻（未接敌）":
                            clash_count += 1
                            if scorer is not None:
                                scores[scorer] += 1
                        clash_rec = {
                            "交锋": clash_count if outcome != "进攻受阻（未接敌）" else None,
                            "结果": outcome,
                            "中心距_m": round(dist, 3),
                            "A突刺位移_m": round(a_lunge_travel, 3),
                            "B盾牌偏角_deg": round(b_shield_err_deg, 1),
                            "横向错位_m": round(lat_mismatch, 3),
                            "比分": dict(scores),
                        }
                        report["交锋记录"].append(clash_rec)
                        announce("交锋判定", **clash_rec)
                        state = "reset"
                        state_since = now
                        feint_side *= -1.0
                else:  # reset / separate briefly before next exchange
                    a_target_ax = -RETREAT_DIST / 2.0
                    a_target_lat = feint_side * 0.14
                    b_target_ax = RETREAT_DIST / 2.0
                    b_target_lat = b_lat * 0.45
                    if dist >= ENGAGE_DIST + 0.04 or elapsed > 2.2:
                        state = "feint"
                        state_since = now

                if dist < MIN_SAFE_SEP:
                    a_target_ax = min(a_target_ax, a_ax - 0.14)
                    b_target_ax = max(b_target_ax, b_ax + 0.14)

                goal_a = _clamp_safe_point(
                    arena, mid,
                    (mid[0] + a_target_ax * ux + a_target_lat * lx, mid[1] + a_target_ax * uy + a_target_lat * ly),
                    wall_margin,
                )
                goal_b = _clamp_safe_point(
                    arena, mid,
                    (mid[0] + b_target_ax * ux + b_target_lat * lx, mid[1] + b_target_ax * uy + b_target_lat * ly),
                    wall_margin,
                )

                desired = {
                    A: _body_vel_to_goal(pa, goal_a, yaw_a_to_b, args.speed, args.yaw_speed),
                    B: _body_vel_to_goal(pb, goal_b, yaw_b_to_a, args.speed, args.yaw_speed),
                }

                # Stall / front_stop block detection & active escape maneuver
                poses = {A: pa, B: pb}
                yaws_to_peer = {A: yaw_a_to_b, B: yaw_b_to_a}
                for rid in ROBOT_IDS:
                    if now < escape_until[rid]:
                        desired[rid] = _escape_velocity(
                            arena, poses[rid], mid, yaws_to_peer[rid],
                            args.speed, args.yaw_speed, escape_reason[rid], wall_margin,
                        )
                        continue
                    cmd_spd = math.hypot(desired[rid].x_m_s, desired[rid].y_m_s)
                    safe_spd = nodes[rid].safe_speed if (now - nodes[rid].safe_at) < 0.4 else None
                    stall_reason = stalls[rid].update(now, poses[rid][:2], cmd_spd, safe_spd)
                    if stall_reason is not None:
                        escape_until[rid] = now + ESCAPE_DURATION_S
                        escape_reason[rid] = stall_reason
                        desired[rid] = _escape_velocity(
                            arena, poses[rid], mid, yaws_to_peer[rid],
                            args.speed, args.yaw_speed, stall_reason, wall_margin,
                        )
                        esc = {"车辆": rid, "原因": stall_reason, "状态": state, "中心距_m": round(dist, 3)}
                        report["脱困记录"].append(esc)
                        announce("脱困触发", **esc)

                nodes[A].send_velocity(desired[A])
                nodes[B].send_velocity(desired[B])
                spin()

            report["累计行程_m"] = {k: round(v, 3) for k, v in total_travel.items()}
            report["最终比分"] = dict(scores)
            report["总交锋数"] = clash_count
            report["瞬时保护恢复次数"] = pauses
            announce("比赛结束", 最终比分=dict(scores), 总交锋数=clash_count, 累计行程_m=report["累计行程_m"])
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
    parser.add_argument("--clashes", type=int, default=4, help="目标有效交锋回合数")
    parser.add_argument("--duration", type=float, default=55.0, help="最长持续秒数")
    parser.add_argument("--speed", type=float, default=AGILE_SPEED, help="最大平移速度 (m/s)")
    parser.add_argument("--yaw-speed", type=float, default=AGILE_YAW_SPEED, help="最大转向角速度 (rad/s)")
    parser.add_argument("--base-radius", type=float, default=AGILE_BASE_RADIUS, help="场内安全边距半径 (m)")
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)
    if len(set(args.domains)) != 2 or not all(0 <= d <= 101 for d in args.domains):
        parser.error("需指定两个不同的有效 ROS 域 (0~101)")
    report = {
        "通过": False,
        "模式": "双车隔离仿真中央博弈" if args.simulation else "A、B 双真机实时闭环中央博弈",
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
