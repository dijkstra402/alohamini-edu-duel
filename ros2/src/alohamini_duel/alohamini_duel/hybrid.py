"""用虚拟 A 与收拢机械臂的 B 进行低速无接触联调。"""

import argparse
import json
import math
import time
from contextlib import ExitStack
from ipaddress import IPv4Address
from pathlib import Path

from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .arena import ROBOT_IDS, Arena
from .autonomous import (
    WALK_SPEED, YIELD, attack_choice, defense_choice, virtual_prop_interaction, walking_positions,
)
from .fault_event import STOP_DEADLINE_S, FaultEvent
from .peer_sync import HEARTBEAT_PERIOD, LINK_STOP_TIMEOUT, MAX_PACKET_BYTES, PeerLink, open_peer_socket
from .preflight import VehicleCheck, load_map_metadata
from .ros_domains import attach_domain, watch_shutdown
from .status import SCAN_TIMEOUT, angle_error, fresh_stamp, wheel_is_stationary
from .stop_watch import STOPPED_SAMPLES, WHEEL_TIMEOUT, StopObservation, mark_report

A, B = ROBOT_IDS
PULSE_S = 1.2
ROUTE_LIMIT_M = 0.32
B_RADIUS = math.hypot(0.36, 0.31)


class HybridCheck(VehicleCheck):
    def __init__(self, context, arena, map_file, simulation):
        super().__init__(
            context, arena, B, simulation, map_metadata=load_map_metadata(map_file),
            position_limit=0.12, heading_limit=10,
        )
        self.observation = StopObservation()
        self.safe_zero_at = -math.inf
        self.actuator_enabled = None
        self.host_idle_at = -math.inf
        self.command = None
        self.events = self.create_publisher(String, "/duel/hybrid_phase", 10)
        self.endpoints = self.create_client(GetParameters, "/alohamini_duel_base/get_parameters")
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
        message = Twist()
        message.linear.x = speed
        self.command.publish(message)


def run(args, report):
    arena = Arena.load(args.arena, args.map)
    positions = walking_positions(arena)[A]
    report["场地指纹"] = arena.fingerprint
    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        node, executor = attach_domain(
            resources, args.domain, lambda ctx: HybridCheck(ctx, arena, args.map, args.simulation),
        )
        peer = PeerLink(A, arena)
        udp = None
        virtual_pose, next_heartbeat = arena.starts[A], time.monotonic()

        def spin():
            nonlocal next_heartbeat
            if udp is not None:
                for _ in range(16):
                    try:
                        packet = udp.recv(MAX_PACKET_BYTES + 1)
                    except (BlockingIOError, ConnectionRefusedError):
                        break
                    peer.accept(packet, time.monotonic())
                now = time.monotonic()
                if now >= next_heartbeat:
                    try:
                        udp.send(peer.encode(virtual_pose, 0.0, 0.0, now))
                    except ConnectionRefusedError:
                        pass
                    missed = math.floor((now - next_heartbeat) / HEARTBEAT_PERIOD)
                    next_heartbeat += (missed + 1) * HEARTBEAT_PERIOD
            for _ in range(8):
                executor.spin_once(timeout_sec=0)
            time.sleep(0.008)

        def wait(condition, timeout, message, action=None, *, stopping=False):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if requested() and not stopping:
                    raise RuntimeError("混合联调已中止")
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
            node.events.publish(String(data=json.dumps(event, ensure_ascii=False)))
            print(json.dumps(event, ensure_ascii=False), flush=True)

        keys = ["robot_id", "bind_ip", "bind_port", "peer_ip", "peer_port", "simulation_controls"]
        values = call(node.endpoints, GetParameters.Request(names=keys)).values
        topology = [values[0].string_value, values[1].string_value, values[2].integer_value,
                    values[3].string_value, values[4].integer_value, values[5].bool_value]
        loopback = str(args.loopback_ip)
        if topology != [B, loopback, args.port_b, loopback, args.port_a, args.simulation]:
            raise RuntimeError("B 车未配置独立的混合联调回环端口或模式不一致")
        udp = resources.enter_context(open_peer_socket(loopback, args.port_a, loopback, args.port_b))
        wait(
            lambda: node.status is not None and node.status.online and node.status.motion_enabled is False
            and all(c.service_is_ready() for c in node.lifecycle_clients.values())
            and (args.simulation or node.bridge_params.service_is_ready()),
            40.0, "虚拟 A 与 B 未能完成静态联机",
        )
        until = time.monotonic() + 5.0
        wait(lambda: time.monotonic() >= until, 6.0, "静态采样超时")
        states, parameters = node.read_services()
        futures = [future for future in (*states.values(), parameters) if future is not None]
        wait(lambda: all(f.done() for f in futures), 1.0, "静态预检服务超时")
        preflight = node.results(
            {name: future.result() if future is not None else None for name, future in states.items()},
            parameters.result() if parameters is not None else None,
        )
        report["B车静态预检"] = preflight
        failed = [name for name, passed in preflight["检查"].items() if not passed]
        if failed:
            raise RuntimeError("B 车静态预检未通过 " + "、".join(failed))
        if any(node.get_publishers_info_by_topic(topic) for topic in ("/cmd_vel_duel", "/cmd_vel_nav_out")):
            raise RuntimeError("B 车已有其他运动指令源")
        start = preflight["位姿"]
        end = (start[0] + ROUTE_LIMIT_M * math.cos(start[2]), start[1] + ROUTE_LIMIT_M * math.sin(start[2]))
        report["B车前向路线净空"] = arena.path_clear(start[:2], end, B_RADIUS)
        if not report["B车前向路线净空"]:
            raise RuntimeError("B 车起点到前向试跑路段的外廓净空不足")
        if args.preflight_only:
            report["B车停稳并禁用"] = True
            return
        session = node.status.session_id
        node.command = node.create_publisher(Twist, "/cmd_vel_duel", 1)

        def guard():
            status = node.status
            now = time.monotonic()
            if (
                status is None or status.session_id != session or not status.online
                or status.motion_enabled is not True or peer.online(now) is None
                or now - node.observation.status_at >= LINK_STOP_TIMEOUT
                or now - node.observation.wheel_at >= WHEEL_TIMEOUT
                or not node.recent("新鲜雷达", max_age=SCAN_TIMEOUT)
            ):
                raise RuntimeError("B 车心跳、使能或传感器反馈失效")
            pose = status.pose
            if (
                math.dist(start[:2], pose[:2]) >= ROUTE_LIMIT_M
                or angle_error(pose[2], start[2]) > math.radians(10)
                or not arena.path_clear(pose[:2], pose[:2], B_RADIUS)
            ):
                raise RuntimeError("B 车超出前向走位范围")

        def stopped_since(since):
            rows = node.observation.wheel_history[-STOPPED_SAMPLES:]
            if (
                len(rows) == STOPPED_SAMPLES and rows[0][0] >= since
                and all(stationary for _, stationary in rows)
                and all(b[0] - a[0] <= WHEEL_TIMEOUT for a, b in zip(rows, rows[1:]))
                and time.monotonic() - rows[-1][0] <= WHEEL_TIMEOUT
            ):
                return rows[0][0]
            return None

        def stop():
            node.drive(0.0)
            try:
                switch(node.arbiter, False)
            finally:
                switch(node.actuator, False)
            after = time.monotonic()
            wait(
                lambda: node.status is not None and node.status.motion_enabled is False
                and stopped_since(after) is not None and (args.simulation or node.actuator_enabled is False),
                4.0, "未收到 B 车停稳和禁用反馈", stopping=True,
            )

        def arm():
            if not args.simulation:
                # 上一轮的零速确认只代表停车，Host 看门狗仍可能随后回收控制权。
                after = time.monotonic()
                wait(lambda: node.host_idle_at >= after, 4.0, "未确认 B 车 Host 已释放上一轮控制权")
            switch(node.actuator, True)
            switch(node.arbiter, True)
            wait(
                lambda: node.status is not None and node.status.motion_enabled is True
                and (args.simulation or node.actuator_enabled is True),
                3.0, "未收到 B 车使能反馈",
            )
            guard()

        def pulse():
            before = time.monotonic()
            position = node.status.pose[:2]
            end_at = before + PULSE_S
            while time.monotonic() < end_at:
                guard()
                node.drive(WALK_SPEED)
                spin()
            zero = time.monotonic()
            node.drive(0.0)
            if node.observation.last_moving_at < before:
                raise RuntimeError("B 车本轮没有产生可核验的运动")
            wait(lambda: stopped_since(zero) is not None and node.safe_zero_at >= zero,
                 2.0, "B 车正常停车证据不完整", lambda: node.drive(0.0))
            delay = stopped_since(zero) - zero
            distance = math.dist(position, node.status.pose[:2])
            if delay > STOP_DEADLINE_S or distance <= 0.01:
                raise RuntimeError("B 车停稳超限或实际位移不足")
            return {"零速到首帧静止_s": delay, "定位位移_m": distance}

        def disconnect():
            nonlocal udp
            node.observation = StopObservation()
            arm()

            def moving():
                guard()
                return node.observation.ready(time.monotonic()) and (
                    time.monotonic() - node.observation.last_moving_at < 0.10
                )
            before = node.status.pose[:2]
            wait(moving, PULSE_S, "未观察到可用于断联验收的 B 车运动", lambda: node.drive(WALK_SPEED))
            udp.close()
            udp = None
            event = FaultEvent(time.monotonic_ns(), "关闭虚拟 A 的双向 UDP 端点")
            # 保持上游速度请求，验证零速来自底盘仲裁撤权。
            wait(lambda: node.observation.completed(time.monotonic())
                 and node.status.motion_enabled is False and node.safe_zero_at >= event.triggered_at,
                 2.0, "断联停车证据不完整", lambda: node.drive(WALK_SPEED))
            now = time.monotonic()
            obs = node.observation
            result = {
                "记录完整": obs.completed(now), "断联前观察到运动": obs.moved_before_edge,
                "双车": {B: obs.results(event.triggered_at, now)},
                "安全出口已归零": True, "仲裁已撤权": True,
                "定位位移_m": math.dist(before, node.status.pose[:2]),
            }
            report["隔离仿真断联"] = result
            if not mark_report(result, {B: obs}, event, None, now):
                raise RuntimeError(result["失败原因"])

        history = []
        try:
            wait(lambda: node.command.get_subscription_count() == 1, 5.0, "未发现唯一底盘仲裁订阅")
            for count in range(1, 5):
                attack, defense = attack_choice(history), defense_choice(history)
                virtual_pose = (*positions[attack], arena.starts[A][2])
                announce(count, "走位")
                movement = None
                if defense != YIELD:
                    arm()
                    movement = pulse()
                stop()
                result, contact = virtual_prop_interaction(attack, defense)
                announce(count, "虚拟道具交互", 结果=result, 虚拟接触=contact,
                         选择={A: attack, B: defense}, B车已禁用=True)
                display_until = time.monotonic() + .50
                wait(lambda: time.monotonic() >= display_until, 2.0, "虚拟交互展示超时")
                history.append((attack, defense))
                report["完成回合"].append({"回合": count, "结果": result, "B车运动": movement})
                virtual_pose = arena.starts[A]
                announce(count, "完成", 虚拟接触=False)
            if args.inject_disconnect:
                disconnect()
        finally:
            stop()
            report["B车停稳并禁用"] = True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulation", action="store_true")
    mode.add_argument("--hardware", action="store_true")
    parser.add_argument("--arena", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--port-a", type=int, required=True)
    parser.add_argument("--port-b", type=int, required=True)
    parser.add_argument("--loopback-ip", type=IPv4Address, default="127.0.0.1", help="两端共用的 IPv4 回环地址")
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--preflight-only", action="store_true", help="仅执行静态预检，保持底盘禁用")
    parser.add_argument("--inject-disconnect", action="store_true")
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)
    if not args.loopback_ip.is_loopback:
        parser.error("混合联调只允许使用 IPv4 回环地址")
    if args.inject_disconnect and (not args.simulation or args.preflight_only):
        parser.error("断联注入只用于运行运动回合的隔离仿真")
    if (not 0 <= args.domain <= 101 or args.port_a == args.port_b
            or not all(1024 <= p <= 65535 for p in (args.port_a, args.port_b))):
        parser.error("需指定有效 ROS 域和两个不同的本机 UDP 端口")
    report = {
        "通过": False, "模式": "隔离仿真" if args.simulation else "B 车真机配虚拟 A",
        "速度_m_s": WALK_SPEED, "停车限值_s": STOP_DEADLINE_S,
        "仅静态预检": args.preflight_only, "虚拟A回环地址": str(args.loopback_ip),
        "阶段记录": [], "完成回合": [],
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
