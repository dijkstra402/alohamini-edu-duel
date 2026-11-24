"""在共享仿真中运行连续的双车自主回合。"""

import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

from geometry_msgs.msg import Twist, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .arena import ROBOT_IDS, Arena
from .autonomous import (
    ARRIVAL_TOLERANCE,
    attack_choice,
    defense_choice,
    odometry_goal,
    virtual_prop_interaction,
    walk_towards,
    walking_positions,
)
from .cmd_vel_arbiter import STOP
from .peer_sync import LINK_STOP_TIMEOUT
from .ros_domains import attach_domain, dual_domain_parser, parse_dual_domain_args, watch_shutdown
from .sim_evidence import STOP_FRAMES, RoundTrace
from .status import MAX_POSE_AGE, VehicleStatus, wheel_is_stationary, yaw_from_quaternion

INTERACTION_DISPLAY_S = 0.5


class SimulationInterrupted(RuntimeError):
    """仿真状态失去心跳或因底盘保护暂停。"""


class SimObservation(Node):
    def __init__(self, context, name, robot, arena, trace=None):
        super().__init__(name, context=context)
        self.robot, self.arena, self.trace = robot, arena, trace
        self.status = None
        self.last_offline_seq = 0
        self.status_at = self.truth_at = self.odom_at = self.wheel_at = -math.inf
        self.position = self.odom = None
        self.truth_stamp = self.odom_stamp = self.wheel_stamp = self.stopped_count = 0
        self.create_subscription(String, "/duel/local_status", self.on_status, 1)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(TwistWithCovarianceStamped, "/wheel/twist", self.on_wheel, 1)
        if trace is not None:
            self.create_subscription(Odometry, "/simulation/ground_truth", self.on_truth, qos_profile_sensor_data)
            self.create_subscription(String, "/alohamini_nav_sim/state_json", self.on_sim_state, 1)

    def on_status(self, message):
        status = VehicleStatus.decode(message.data, self.robot, self.arena)
        if status is not None and (
            self.status is None or status.session_id != self.status.session_id
            or status.seq > self.status.seq
        ):
            self.status, self.status_at = status, time.monotonic()
            if not status.online:
                self.last_offline_seq = status.seq

    def on_truth(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if stamp <= self.truth_stamp:
            return
        position = message.pose.pose.position
        x, y, yaw = self.arena.origin
        c, s = math.cos(yaw), math.sin(yaw)
        self.truth_stamp, self.truth_at = stamp, time.monotonic()
        self.position = (x + c * position.x - s * position.y, y + s * position.x + c * position.y)
        self.trace.observe(self.robot, stamp, self.position)

    def on_wheel(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if stamp > self.wheel_stamp:
            self.wheel_stamp, self.wheel_at = stamp, time.monotonic()
            self.stopped_count = self.stopped_count + 1 if wheel_is_stationary(message.twist.twist) else 0

    def on_odom(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if stamp <= self.odom_stamp:
            return
        position = message.pose.pose.position
        self.odom_stamp, self.odom_at = stamp, time.monotonic()
        self.odom = position.x, position.y, yaw_from_quaternion(message.pose.pose.orientation)

    def on_sim_state(self, message):
        counters = json.loads(message.data).get("_simulation")
        if counters is not None:
            self.trace.observe_collisions(
                self.robot, counters["stamp_ns"], counters["geometry_collisions"],
                counters["pair_collisions"],
            )

    def ready(self, now):
        return (
            self.status is not None and self.status.online
            and now - self.status_at < LINK_STOP_TIMEOUT
            and now - self.wheel_at < MAX_POSE_AGE
            and now - self.odom_at < MAX_POSE_AGE
        )

    def anchor(self):
        """停稳时成对记录地图位姿与里程计位姿，作为本回合走位的换算基准。"""
        return self.status.pose, self.odom


class SimActuator(SimObservation):
    def __init__(self, context, name, robot, arena, trace=None):
        super().__init__(context, name, robot, arena, trace)
        self.command = self.create_publisher(Twist, "/cmd_vel_duel", 1)
        self.enable = self.create_client(SetBool, "/alohamini_duel_base/command_enable")
        self.simulator_enable = self.create_client(SetBool, "/alohamini_nav_sim/command_enable")

    def move(self, velocity=STOP):
        message = Twist()
        message.linear.x, message.linear.y = velocity.x_m_s, velocity.y_m_s
        self.command.publish(message)


class SimVehicle(SimActuator):
    def __init__(self, context, robot, arena, trace):
        super().__init__(context, f"duel_autonomous_{robot}", robot, arena, trace)
        self.phase = self.create_publisher(String, "/duel/autonomous_phase", 10)


def run_rounds(arena, domains, rounds, report):
    positions = walking_positions(arena)
    trace = RoundTrace(arena)
    history = []
    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        vehicles, executors = zip(*[
            attach_domain(
                resources, domain,
                lambda context, robot=robot: SimVehicle(context, robot, arena, trace),
            )
            for robot, domain in zip(ROBOT_IDS, domains, strict=True)
        ], strict=True)
        motion_services = tuple(
            client for vehicle in vehicles for client in (vehicle.enable, vehicle.simulator_enable)
        )

        def wait(condition, timeout, failure):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if requested() or not all(v.context.ok() for v in vehicles):
                    raise RuntimeError("自主仿真已中断")
                for executor in executors:
                    for _ in range(8):
                        executor.spin_once(timeout_sec=0.0)
                if condition():
                    return
                time.sleep(0.02)
            raise RuntimeError(failure)

        def switch(enabled):
            requests = [client.call_async(SetBool.Request(data=enabled)) for client in motion_services]
            wait(lambda: all(r.done() for r in requests), 5.0, "等待底盘使能服务超时")
            for response in requests:
                if not response.result().success:
                    return response.result().message
            return None

        def announce(number, phase, **fields):
            event = {"回合": number, "阶段": phase, **fields}
            report["阶段记录"].append(event)
            for vehicle in vehicles:
                vehicle.phase.publish(String(data=json.dumps(event, ensure_ascii=False)))
            vehicles[0].get_logger().info(json.dumps(event, ensure_ascii=False))

        def require_same_sessions():
            if tuple(v.status.session_id for v in vehicles) != sessions:
                raise RuntimeError("底盘会话已更换，结束本次仿真")

        def stopped_and_disabled():
            require_same_sessions()
            now = time.monotonic()
            return all(
                now - v.status_at < LINK_STOP_TIMEOUT and now - v.truth_at < MAX_POSE_AGE
                and v.status.motion_enabled is False and v.stopped_count >= STOP_FRAMES
                for v in vehicles
            )

        def stop_motion():
            for vehicle in vehicles:
                if vehicle.context.ok():
                    vehicle.move()
            failure = switch(False)
            if failure is not None:
                raise RuntimeError(failure)
            for vehicle in vehicles:
                vehicle.stopped_count = 0

        def interruption():
            require_same_sessions()
            now = time.monotonic()
            if any(
                not v.status.online or now - v.status_at >= LINK_STOP_TIMEOUT or v.last_offline_seq > seq
                for v, (seq, _) in zip(vehicles, enable_marks, strict=True)
            ):
                return "双向心跳确认失效"
            if any(
                v.status.protection_revocations != revocations
                for v, (_, revocations) in zip(vehicles, enable_marks, strict=True)
            ):
                return "仿真底盘保护撤权"
            return None

        def start_motion(timeout):
            nonlocal enable_marks
            requested_enable = False

            def confirm_enable():
                nonlocal requested_enable, enable_marks
                if requested_enable:
                    if interruption() is None:
                        return all(
                            v.ready(time.monotonic()) and v.status.motion_enabled is True
                            for v in vehicles
                        )
                    stop_motion()
                    requested_enable = False
                    return False
                if not stopped_and_disabled() or not all(v.ready(time.monotonic()) for v in vehicles):
                    return False
                enable_marks = tuple(
                    (v.last_offline_seq, v.status.protection_revocations) for v in vehicles
                )
                if switch(True) is None:
                    requested_enable = True
                else:
                    stop_motion()
                return False

            wait(confirm_enable, timeout, "双车未能停稳并确认重新使能")

        def require_motion_permission():
            reason = interruption()
            if reason is not None:
                raise SimulationInterrupted(reason)
            now = time.monotonic()
            if any(
                not v.ready(now) or v.status.motion_enabled is not True for v in vehicles
            ):
                raise RuntimeError("仿真反馈或运动许可失效")

        def travel(targets, anchors, *, timeout):
            for vehicle in vehicles:
                vehicle.stopped_count = 0
            goals = tuple(
                odometry_goal(*anchor, target) for anchor, target in zip(anchors, targets, strict=True)
            )

            def update():
                require_motion_permission()
                arrived = []
                for vehicle, goal in zip(vehicles, goals, strict=True):
                    velocity = walk_towards(vehicle.odom, goal)
                    vehicle.move(velocity)
                    if velocity != STOP:
                        vehicle.stopped_count = 0
                    arrived.append(velocity == STOP and vehicle.stopped_count >= STOP_FRAMES)
                return all(arrived)

            wait(update, timeout, "两车未在时限内到位并停稳")

        def display_interaction():
            until = time.monotonic() + INTERACTION_DISPLAY_S

            def stationary():
                for vehicle in vehicles:
                    vehicle.move()
                    if vehicle.status.motion_enabled is True or vehicle.stopped_count < STOP_FRAMES:
                        raise RuntimeError("虚拟道具交互期间底盘离开停稳禁用状态")
                return time.monotonic() >= until and stopped_and_disabled()

            wait(stationary, 2.0, "未在虚拟道具交互时限内确认双车静止")

        def run_phase(number, phase, timeout, step, *args):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    step(*args, timeout=deadline - time.monotonic())
                    return
                except SimulationInterrupted as error:
                    announce(number, "保护暂停", 中断阶段=phase, 原因=str(error), 虚拟接触=False)
                    stop_motion()
                    start_motion(min(5.0, deadline - time.monotonic()))
                    announce(number, "保护恢复", 中断阶段=phase, 重新使能前已停稳并禁用=True)
            raise RuntimeError(f"{phase}未能在原时限内完成")

        wait(
            lambda: all(client.service_is_ready() for client in motion_services)
            and all(v.ready(time.monotonic()) for v in vehicles)
            and len(trace.collisions) == len(vehicles) and trace.count > 0,
            40.0, "双车仿真未就绪",
        )
        sessions = tuple(v.status.session_id for v in vehicles)
        enable_marks = ()
        try:
            start_motion(5.0)
            for number in range(1, rounds + 1):
                previous = tuple(history)
                choices = attack_choice(previous), defense_choice(previous)
                before = tuple(v.position for v in vehicles)
                # 起点已停稳，此刻的地图位姿即本回合的校准起点；回合内的走位与退回都按同一基准换算。
                anchors = tuple(v.anchor() for v in vehicles)
                announce(number, "走位")
                targets = tuple(positions[v.robot][c] for v, c in zip(vehicles, choices, strict=True))
                run_phase(number, "走位", 16.0, travel, targets, anchors)
                reached = tuple(v.position for v in vehicles)
                # 按本回合基准把里程计停靠点换回地图坐标，用来区分起点校准误差与回合内里程计误差。
                believed = tuple(
                    odometry_goal(odom, pose, v.odom[:2]) for v, (pose, odom) in zip(vehicles, anchors, strict=True)
                )
                distances = [math.dist(a, b) for a, b in zip(before, reached, strict=True)]
                if min(distances) <= ARRIVAL_TOLERANCE:
                    raise RuntimeError("至少一台车没有产生有效仿真位移")
                stop_motion()
                wait(stopped_and_disabled, 5.0, "交互前未确认双车停稳并禁用")
                announce(number, "停稳公开选择", 选择=dict(zip(ROBOT_IDS, choices, strict=True)))
                result, contact = virtual_prop_interaction(*choices)
                announce(number, "虚拟道具交互", 结果=result, 虚拟接触=contact, 双车已禁用=True)
                display_interaction()
                start_motion(5.0)
                announce(number, "拉开", 虚拟接触=False)
                run_phase(
                    number, "拉开", 16.0, travel, tuple(positions[v.robot][None] for v in vehicles), anchors,
                )
                history.append(choices)
                returned = tuple(v.position for v in vehicles)
                report["完成回合"].append({
                    "回合": number,
                    "道具交互": result,
                    "位移_m": dict(zip(ROBOT_IDS, distances, strict=True)),
                    "到位与目标偏差_m": {
                        robot: math.dist(point, target)
                        for robot, point, target in zip(ROBOT_IDS, reached, targets, strict=True)
                    },
                    "退回与起点偏差_m": {
                        robot: math.dist(point, positions[robot][None])
                        for robot, point in zip(ROBOT_IDS, returned, strict=True)
                    },
                    "起点校准偏差_m": {
                        robot: math.dist(pose[:2], point)
                        for robot, (pose, _), point in zip(ROBOT_IDS, anchors, before, strict=True)
                    },
                    "里程计自认到位偏差_m": {
                        robot: math.dist(point, target)
                        for robot, point, target in zip(ROBOT_IDS, believed, targets, strict=True)
                    },
                    "里程计与真值偏差_m": {
                        robot: math.dist(point, truth)
                        for robot, point, truth in zip(ROBOT_IDS, believed, reached, strict=True)
                    },
                })
                announce(number, "完成")
        finally:
            stop_motion()
        wait(stopped_and_disabled, 5.0, "未收到两车停稳且禁用的反馈")
        report.update({
            "双车停稳并禁用": True, "配对真值帧数": trace.count,
            "最小中心距_m": trace.min_distance, "碰撞回退": trace.collisions,
        })


def main(args=None):
    parser = dual_domain_parser(__doc__, (45, 46))
    parser.add_argument("--rounds", type=int, required=True)
    parser.add_argument("--report", type=Path, required=True)
    arguments = parse_dual_domain_args(parser, args)
    if arguments.rounds < 1:
        parser.error("回合数必须为正整数")
    report = {"通过": False, "完成回合": [], "阶段记录": []}
    with arguments.report.open("x", encoding="utf-8") as destination:
        try:
            arena = Arena.load(arguments.arena, arguments.map)
            report["场地指纹"] = arena.fingerprint
            run_rounds(arena, arguments.domains, arguments.rounds, report)
            report["通过"] = True
        except (RuntimeError, ValueError) as error:
            report["失败原因"] = str(error)
            print(str(error), flush=True)
            return 1
        finally:
            json.dump(report, destination, ensure_ascii=False, indent=2, allow_nan=False)
            destination.write("\n")
    return 0
