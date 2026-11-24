"""用机械臂收拢的 A、B 双车在正式地图上执行低速无接触多轮联调。"""

import argparse
import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .arena import BASE_RADIUS, ROBOT_IDS, Arena
from .autonomous import (
    WALK_SPEED, YIELD, attack_choice, defense_choice, virtual_prop_interaction,
)
from .fault_event import STOP_DEADLINE_S
from .peer_sync import LINK_STOP_TIMEOUT
from .preflight import VehicleCheck, load_map_metadata
from .ros_domains import attach_domain, watch_shutdown
from .status import SCAN_TIMEOUT, angle_error, fresh_stamp, wheel_is_stationary
from .stop_watch import STOPPED_SAMPLES, WHEEL_TIMEOUT, StopObservation

A, B = ROBOT_IDS
PULSE_S = 1.2
ROUTE_LIMIT_M = 0.32
CAR_RADIUS = math.hypot(0.36, 0.31)
MIN_SEPARATION_M = 2.0 * CAR_RADIUS


class DualCarCheck(VehicleCheck):
    def __init__(self, context, arena, robot_id, map_file, simulation):
        super().__init__(
            context, arena, robot_id, simulation, map_metadata=load_map_metadata(map_file),
            position_limit=0.12, heading_limit=10,
        )
        self.observation = StopObservation()
        self.safe_zero_at = -math.inf
        self.actuator_enabled = None
        self.host_idle_at = -math.inf
        self.command = None
        self.events = self.create_publisher(String, "/duel/hybrid_phase", 10)
        self.arbiter = self.create_client(SetBool, "/alohamini_duel_base/command_enable")
        actuator_node = "alohamini_nav_sim" if simulation else "alohamini_lerobot_bridge"
        self.actuator = self.create_client(SetBool, f"/{actuator_node}/command_enable")
        self.create_subscription(
            Twist, "/cmd_vel",
            lambda msg: self.observation.observe_command(msg == Twist(), time.monotonic()),
            qos_profile_sensor_data,
        )

    def on_status(self, message):
        super().on_status(message)
        if self.status is not None:
            self.observation.observe_status(self.status, time.monotonic())

    def on_wheel(self, message):
        super().on_wheel(message)
        stamp = fresh_stamp(message.header, "base_link", self.get_clock().now().nanoseconds, WHEEL_TIMEOUT)
        self.observation.observe_wheel(stamp, wheel_is_stationary(message.twist.twist), time.monotonic())

    def on_safe_velocity(self, message):
        super().on_safe_velocity(message)
        if message == Twist():
            self.safe_zero_at = time.monotonic()

    def on_diagnostics(self, message):
        super().on_diagnostics(message)
        for item in message.status:
            if item.name == "AlohaMini Host state bridge":
                values = {entry.key: entry.value for entry in item.values}
                self.actuator_enabled = {"true": True, "false": False}.get(values.get("command_enabled"))
                ready = (
                    item.level == DiagnosticStatus.OK
                    and self.actuator_enabled is False
                    and values.get("stop_pending") == "false"
                    and values.get("host_control_idle") == "true"
                )
                self.host_idle_at = time.monotonic() if ready else -math.inf

    def drive(self, speed):
        if self.command is None:
            return
        message = Twist()
        message.linear.x = speed
        self.command.publish(message)

    def stopped_since(self, since):
        rows = self.observation.wheel_history[-STOPPED_SAMPLES:]
        if (
            len(rows) == STOPPED_SAMPLES and rows[0][0] >= since
            and all(stationary for _, stationary in rows)
            and all(b[0] - a[0] <= WHEEL_TIMEOUT for a, b in zip(rows, rows[1:]))
            and time.monotonic() - rows[-1][0] <= WHEEL_TIMEOUT
        ):
            return rows[0][0]
        return None


def _forward_endpoint(pose, distance=ROUTE_LIMIT_M):
    return (pose[0] + distance * math.cos(pose[2]), pose[1] + distance * math.sin(pose[2]))


def _min_segment_separation(start_a, end_a, start_b, end_b, steps=16):
    best = math.inf
    for ia in range(steps + 1):
        ta = ia / steps
        pa = (start_a[0] + ta * (end_a[0] - start_a[0]), start_a[1] + ta * (end_a[1] - start_a[1]))
        for ib in range(steps + 1):
            tb = ib / steps
            pb = (start_b[0] + tb * (end_b[0] - start_b[0]), start_b[1] + tb * (end_b[1] - start_b[1]))
            best = min(best, math.dist(pa, pb))
    return best


def run(args, report):
    arena = Arena.load(args.arena, args.map)
    report["场地指纹"] = arena.fingerprint
    domains = {A: args.domains[0], B: args.domains[1]}
    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        nodes, executors = {}, {}
        for rid in ROBOT_IDS:
            node, executor = attach_domain(
                resources,
                domains[rid],
                lambda ctx, r=rid: DualCarCheck(ctx, arena, r, args.map, args.simulation),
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
                    raise RuntimeError("双车联调已中止")
                spin()
                if condition():
                    return
                if action is not None:
                    action()
            raise RuntimeError(message)

        def call(client, request, *, stopping=False):
            wait(client.service_is_ready, 5.0, "未发现联调所需服务", stopping=stopping)
            future = client.call_async(request)
            wait(future.done, 5.0, "联调服务响应超时", stopping=stopping)
            return future.result()

        def switch(client, enabled):
            reply = call(client, SetBool.Request(data=enabled), stopping=not enabled)
            if not reply.success:
                raise RuntimeError(reply.message)

        def announce(number, phase, **fields):
            event = {"回合": number, "阶段": phase, **fields}
            report["阶段记录"].append(event)
            payload = String(data=json.dumps(event, ensure_ascii=False))
            for node in nodes.values():
                node.events.publish(payload)
            print(json.dumps(event, ensure_ascii=False), flush=True)

        # 1. Formal static preflight for both A and B
        wait(
            lambda: all(
                node.status is not None and node.status.online and node.status.motion_enabled is False
                and all(c.service_is_ready() for c in node.lifecycle_clients.values())
                and (args.simulation or node.bridge_params.service_is_ready())
                for node in nodes.values()
            ),
            40.0, "双车未能完成静态联机",
        )
        until = time.monotonic() + 5.0
        wait(lambda: time.monotonic() >= until, 6.0, "静态采样超时")

        pending = {rid: nodes[rid].read_services() for rid in ROBOT_IDS}
        all_futures = [
            f for states, params in pending.values() for f in (*states.values(), params) if f is not None
        ]
        wait(lambda: all(f.done() for f in all_futures), 2.0, "静态预检服务超时")

        preflights = {}
        for rid in ROBOT_IDS:
            states, params = pending[rid]
            preflights[rid] = nodes[rid].results(
                {name: fut.result() if fut is not None else None for name, fut in states.items()},
                params.result() if params is not None else None,
            )
            preflights[rid]["ROS域"] = domains[rid]
        report["双车静态预检"] = preflights

        for rid in ROBOT_IDS:
            failed = [name for name, passed in preflights[rid]["检查"].items() if not passed]
            if failed:
                raise RuntimeError(f"{rid} 静态预检未通过 " + "、".join(failed))
            if any(nodes[rid].get_publishers_info_by_topic(topic) for topic in ("/cmd_vel_duel", "/cmd_vel_nav_out")):
                raise RuntimeError(f"{rid} 已有其他运动指令源")

        starts = {rid: preflights[rid]["位姿"] for rid in ROBOT_IDS}
        start_dist = math.dist(starts[A][:2], starts[B][:2])
        report["起点中心距_m"] = start_dist
        report["最小中心距_m"] = start_dist
        if start_dist < 2.0 * BASE_RADIUS:
            raise RuntimeError("双车名义起点净空不足")

        ends = {rid: _forward_endpoint(starts[rid]) for rid in ROBOT_IDS}
        route_clear = {rid: arena.path_clear(starts[rid][:2], ends[rid], CAR_RADIUS) for rid in ROBOT_IDS}
        min_route_sep = _min_segment_separation(starts[A][:2], ends[A], starts[B][:2], ends[B])
        report["双车前向路线净空"] = {**route_clear, "双车前向路线最小中心距_m": min_route_sep}
        if not all(route_clear.values()) or min_route_sep < MIN_SEPARATION_M:
            raise RuntimeError("双车起点到前向试跑路段的外廓净空或双车间距不足")

        if args.preflight_only:
            report["双车停稳并禁用"] = True
            return

        sessions = {rid: nodes[rid].status.session_id for rid in ROBOT_IDS}
        for rid in ROBOT_IDS:
            nodes[rid].command = nodes[rid].create_publisher(Twist, "/cmd_vel_duel", 1)

        def guard(active_ids):
            now = time.monotonic()
            poses = {}
            for rid in ROBOT_IDS:
                node = nodes[rid]
                status = node.status
                expected_enabled = rid in active_ids
                if (
                    status is None or status.session_id != sessions[rid] or not status.online
                    or status.motion_enabled is not expected_enabled
                    or now - node.observation.status_at >= LINK_STOP_TIMEOUT
                    or now - node.observation.wheel_at >= WHEEL_TIMEOUT
                    or not node.recent("新鲜雷达", max_age=SCAN_TIMEOUT)
                ):
                    raise RuntimeError(f"{rid} 心跳、使能或传感器反馈失效")
                pose = status.pose
                poses[rid] = pose
                if (
                    math.dist(starts[rid][:2], pose[:2]) >= ROUTE_LIMIT_M
                    or angle_error(pose[2], starts[rid][2]) > math.radians(10)
                    or not arena.path_clear(pose[:2], pose[:2], CAR_RADIUS)
                ):
                    raise RuntimeError(f"{rid} 超出前向走位范围")
            sep = math.dist(poses[A][:2], poses[B][:2])
            if sep < report["最小中心距_m"]:
                report["最小中心距_m"] = sep
            if sep < MIN_SEPARATION_M:
                raise RuntimeError(f"双车中心距过近 ({sep:.3f} m < {MIN_SEPARATION_M:.3f} m)")

        def stop_all():
            for node in nodes.values():
                node.drive(0.0)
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
                raise RuntimeError("停机禁用存在异常: " + "; ".join(errors))

        def arm(active_ids):
            if not args.simulation:
                # 确认每台待使能车辆的 Host 已释放上一轮控制权，避免回合换权看门狗竞争。
                after = time.monotonic()
                wait(
                    lambda: all(nodes[rid].host_idle_at >= after for rid in active_ids),
                    5.0, "未确认双车 Host 已释放上一轮控制权",
                )
            for rid in active_ids:
                switch(nodes[rid].actuator, True)
                switch(nodes[rid].arbiter, True)
            wait(
                lambda: all(
                    nodes[rid].status is not None and nodes[rid].status.motion_enabled is True
                    and (args.simulation or nodes[rid].actuator_enabled is True)
                    for rid in active_ids
                ),
                3.0, "未收到双车使能反馈",
            )
            guard(active_ids)

        def pulse(active_ids):
            before = time.monotonic()
            positions = {rid: nodes[rid].status.pose[:2] for rid in active_ids}
            end_at = before + PULSE_S
            while time.monotonic() < end_at:
                guard(active_ids)
                for rid in ROBOT_IDS:
                    nodes[rid].drive(WALK_SPEED if rid in active_ids else 0.0)
                spin()
            zero = time.monotonic()
            for node in nodes.values():
                node.drive(0.0)
            for rid in active_ids:
                if nodes[rid].observation.last_moving_at < before:
                    raise RuntimeError(f"{rid} 本轮没有产生可核验的运动")
            wait(
                lambda: all(
                    nodes[rid].stopped_since(zero) is not None and nodes[rid].safe_zero_at >= zero
                    for rid in active_ids
                ),
                2.0, "双车正常停车证据不完整",
                lambda: [node.drive(0.0) for node in nodes.values()],
            )
            movements = {}
            for rid in ROBOT_IDS:
                if rid not in active_ids:
                    movements[rid] = None
                    continue
                if nodes[rid].status is None or nodes[rid].status.pose is None:
                    raise RuntimeError(f"{rid} 停稳后定位缺失")
                delay = nodes[rid].stopped_since(zero) - zero
                distance = math.dist(positions[rid], nodes[rid].status.pose[:2])
                if delay > STOP_DEADLINE_S or distance <= 0.01:
                    raise RuntimeError(f"{rid} 停稳超限或实际位移不足 (delay={delay:.3f}s, dist={distance:.4f}m)")
                movements[rid] = {"零速到首帧静止_s": delay, "定位位移_m": distance}
            return movements

        history = []
        try:
            wait(
                lambda: all(node.command.get_subscription_count() == 1 for node in nodes.values()),
                5.0, "未发现唯一底盘仲裁订阅",
            )
            for count in range(1, args.rounds + 1):
                attack, defense = attack_choice(history), defense_choice(history)
                active_ids = (A,) if defense == YIELD else (A, B)
                announce(count, "走位", 运动车辆=list(active_ids))
                arm(active_ids)
                movements = pulse(active_ids)
                stop_all()
                result, contact = virtual_prop_interaction(attack, defense)
                announce(
                    count, "虚拟道具交互", 结果=result, 虚拟接触=contact,
                    选择={A: attack, B: defense}, 双车已禁用=True,
                )
                display_until = time.monotonic() + 0.50
                wait(lambda: time.monotonic() >= display_until, 2.0, "虚拟交互展示超时")
                history.append((attack, defense))
                report["完成回合"].append({"回合": count, "结果": result, "双车运动": movements})
                announce(count, "完成", 虚拟接触=False)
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
    parser.add_argument("--rounds", type=int, default=4)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--preflight-only", action="store_true", help="仅执行双车静态预检，保持底盘禁用")
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)
    if len(set(args.domains)) != 2 or not all(0 <= d <= 101 for d in args.domains):
        parser.error("需指定两个不同的有效 ROS 域 (0~101)")
    if not 1 <= args.rounds <= 4:
        parser.error("低速前向无接触联调回合数须在 1 至 4 之间")
    report = {
        "通过": False,
        "模式": "双车隔离仿真" if args.simulation else "A、B 双真机低速无接触联调",
        "速度_m_s": WALK_SPEED,
        "停车限值_s": STOP_DEADLINE_S,
        "仅静态预检": args.preflight_only,
        "ROS域": {A: args.domains[0], B: args.domains[1]},
        "阶段记录": [],
        "完成回合": [],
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
