"""双车分域仿真。B 侧协调阶段，各车独立执行本车走位。"""

import argparse
import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .arena import BASE_RADIUS, ROBOT_IDS, Arena
from .autonomous import (
    ARRIVAL_TOLERANCE, LEFT, RIGHT, YIELD, attack_choice, defense_choice,
    odometry_goal, virtual_prop_interaction, walk_towards, walking_positions,
)
from .autonomous_sim import INTERACTION_DISPLAY_S, SimActuator, SimObservation, SimulationInterrupted
from .cmd_vel_arbiter import STOP
from .peer_sync import HEARTBEAT_PERIOD, LINK_STOP_TIMEOUT
from .ros_domains import attach_domain, dual_domain_parser, parse_dual_domain_args, watch_shutdown
from .round_protocol import LEASE_NS, RoundBarrier, RoundStep, decode
from .sim_evidence import STOP_FRAMES, RoundTrace
from .status import MAX_POSE_AGE

A, B = ROBOT_IDS
ORDER = "/duel/round_order"
RECEIPT = "/duel/round_receipt"
MOTION_PHASES = ("走位", "拉开")


def stopped(node, now):
    return (
        node.status is not None and node.status.motion_enabled is False
        and now - node.status_at < LINK_STOP_TIMEOUT
        and now - node.wheel_at < MAX_POSE_AGE and node.stopped_count >= STOP_FRAMES
    )


class Player(SimActuator):
    def __init__(self, context, robot, arena, run_id):
        super().__init__(context, f"duel_player_{robot}", robot, arena)
        self.run_id = run_id
        self.targets = walking_positions(arena)[robot]
        self.choose = attack_choice if robot == A else defense_choice
        self.motion_clients = (self.enable, self.simulator_enable)
        self.step = None
        self.order_sent = 0
        self.round_number = 0
        self.finished_walk = self.revealed = self.finished_retreat = 0
        self.choice = self.anchors = self.session = None
        self.state = "执行中"
        self.requests = self.mode = self.mark = self.goal = None
        self.reason = ""
        self.history = ()
        self.feedback = self.create_publisher(String, RECEIPT, 1)
        self.create_subscription(String, ORDER, self.on_order, 1)

    def on_order(self, message):
        now_ns = time.monotonic_ns()
        envelope = decode(message.data, self.run_id, now_ns)
        if envelope is None:
            return
        step, data = envelope
        if data["sent_ns"] <= self.order_sent:
            return
        if self.step is not None:
            if step.serial < self.step.serial or (step.serial == self.step.serial and step != self.step):
                return
        if step == self.step:
            # 执行进程恢复时，新消息可能先于本地计时检查到达。
            if step.phase in MOTION_PHASES and now_ns - self.order_sent >= LEASE_NS:
                self.interrupt("回合指令已过期")
                return
            self.order_sent = data["sent_ns"]
            return
        history = ()
        if step.phase == "准备":
            history = data.get("history")
            if not isinstance(history, list) or len(history) != min(2, step.number - 1) or any(
                not isinstance(pair, list) or len(pair) != 2
                or pair[0] not in (LEFT, RIGHT) or pair[1] not in (LEFT, RIGHT, YIELD)
                for pair in history
            ):
                return
        self.step, self.order_sent, self.history = step, data["sent_ns"], history
        self.state, self.reason = "执行中", ""
        self.requests = self.mark = self.goal = None
        self.mode = "制动" if step.phase == "停车" else None

    def request(self, enabled):
        if self.requests is None and all(client.service_is_ready() for client in self.motion_clients):
            self.requests = [client.call_async(SetBool.Request(data=enabled)) for client in self.motion_clients]
            if not enabled:
                self.stopped_count = 0

    def switched(self):
        if self.requests is None or not all(future.done() for future in self.requests):
            return None
        return all(future.result().success for future in self.requests)

    def stop(self, now):
        self.move()
        self.request(False)
        if self.switched() is False:
            raise RuntimeError("本车底盘禁用服务失败")
        return self.switched() is True and stopped(self, now)

    def interrupt(self, reason):
        self.state, self.reason = "中断", reason
        if self.mode != "制动":
            self.mode, self.requests = "制动", None

    def drive_step(self, now):
        phase, number = self.step.phase, self.step.number
        if number != self.round_number or (phase == "拉开" and self.revealed != number):
            self.interrupt("本车未完成当前轮次的前置阶段")
            return
        if self.mode == "制动":
            if self.stop(now):
                self.state = "完成"
                if phase == "走位":
                    self.finished_walk = number
                if phase == "拉开":
                    self.finished_retreat = number
            return
        if self.mode is None:
            if self.ready(now) and stopped(self, now):
                target = self.targets[self.choice if phase == "走位" else None]
                self.goal = odometry_goal(*self.anchors, target)
                self.mark = self.last_offline_seq, self.status.protection_revocations
                self.mode = "使能"
            return
        if not self.ready(now) or self.last_offline_seq > self.mark[0]:
            self.interrupt("双向心跳确认失效")
            return
        if self.status.protection_revocations != self.mark[1]:
            self.interrupt("仿真底盘保护撤权")
            return
        if self.mode == "使能":
            self.request(True)
            reply = self.switched()
            if reply is False:
                self.interrupt("本车使能请求被拒绝")
            if reply is True and self.status.motion_enabled is True:
                self.mode = "运动"
            return
        if self.status.motion_enabled is not True:
            self.interrupt("本车运动权限失效")
            return
        velocity = walk_towards(self.odom, self.goal)
        self.move(velocity)
        if velocity == STOP:
            self.mode, self.requests = "制动", None

    def tick(self):
        if self.step is None:
            return
        now = time.monotonic()
        phase, number = self.step.phase, self.step.number
        if phase == "停车":
            if self.stop(now):
                self.state = "完成"
        elif self.state != "中断":
            if phase in MOTION_PHASES and time.monotonic_ns() - self.order_sent >= LEASE_NS:
                self.interrupt("回合指令已过期")
            elif self.session is not None and self.status.session_id != self.session:
                self.interrupt("本车底盘会话已更换")
            elif self.state != "完成":
                if phase == "准备":
                    if number != self.round_number + 1 or self.finished_retreat != self.round_number:
                        self.interrupt("本车轮次未按顺序推进")
                    elif self.ready(now) and stopped(self, now):
                        self.session = self.status.session_id
                        self.round_number = number
                        self.anchors, self.choice = self.anchor(), self.choose(self.history)
                        self.state = "完成"
                elif phase == "公开":
                    if number != self.round_number or self.finished_walk != number:
                        self.interrupt("本车走位未完成")
                    elif stopped(self, now) and self.ready(now):
                        self.revealed, self.state = number, "完成"
                else:
                    self.drive_step(now)
        if self.state == "中断":
            self.stop(now)
        payload = {"robot_id": self.robot, "state": self.state, "reason": self.reason}
        if phase == "公开" and self.state == "完成":
            payload["choice"] = self.choice
        self.feedback.publish(String(data=self.step.encode(self.run_id, **payload)))


class RoundChannel(SimObservation):
    def __init__(self, ctx, robot, arena, trace, run_id):
        super().__init__(ctx, f"duel_conductor_{robot}", robot, arena, trace)
        self.run_id = run_id
        self.barrier = None
        self.order = self.create_publisher(String, ORDER, 1)
        self.events = self.create_publisher(String, "/duel/autonomous_phase", 10)
        self.create_subscription(String, RECEIPT, self.on_receipt, 1)

    def on_receipt(self, message):
        if self.barrier is None:
            return
        envelope = decode(message.data, self.run_id, time.monotonic_ns())
        if envelope is not None:
            self.barrier.observe(*envelope, self.robot)


def run_conductor(arena, domains, run_id, rounds, report):
    trace = RoundTrace(arena)
    positions = walking_positions(arena)
    history = []
    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        channels, executors = zip(*[
            attach_domain(resources, domain, lambda ctx, robot=robot: RoundChannel(
                ctx, robot, arena, trace, run_id,
            ))
            for robot, domain in zip(ROBOT_IDS, domains, strict=True)
        ], strict=True)
        serial = 0
        sessions = None
        number = 0
        wall_margin = math.inf

        def announce(phase, **fields):
            event = {"回合": number, "阶段": phase, **fields}
            report["阶段记录"].append(event)
            message = String(data=json.dumps(event, ensure_ascii=False))
            for channel in channels:
                channel.events.publish(message)
            channels[1].get_logger().info(message.data)

        def wait_step(phase, timeout, *, moving=False, dwell=0.0, stopping=False):
            nonlocal serial, wall_margin
            serial += 1
            step = RoundStep(serial, number, phase)
            barrier = RoundBarrier(step)
            for channel in channels:
                channel.barrier = barrier
            started = time.monotonic()
            sent, ready_at = -math.inf, None
            while time.monotonic() - started < timeout:
                if requested() and not stopping:
                    raise RuntimeError("分布式仿真已中断")
                for executor in executors:
                    for _ in range(7):
                        executor.spin_once(timeout_sec=0.0)
                now = time.monotonic()
                ready = all(channel.ready(now) for channel in channels)
                if not stopping and sessions and tuple(c.status.session_id for c in channels) != sessions:
                    raise RuntimeError("底盘会话已更换，结束分布式仿真")
                if trace.previous is not None:
                    width, height = arena.size
                    for point in trace.previous:
                        x, y = arena.local(point)
                        wall_margin = min(wall_margin, x, y, width - x, height - y)
                now_ns = time.monotonic_ns()
                for receipt in barrier.receipts.values():
                    if receipt["state"] == "中断":
                        error = receipt.get("reason") or "单车阶段执行中断"
                        if moving:
                            raise SimulationInterrupted(error)
                        raise RuntimeError(error)
                if moving and now - started >= LINK_STOP_TIMEOUT and (
                    not ready or any(
                        robot not in barrier.receipts
                        or now_ns - barrier.receipts[robot]["sent_ns"] >= LEASE_NS
                        for robot in ROBOT_IDS
                    )
                ):
                    raise SimulationInterrupted("双向心跳或回合确认失效")
                if now - sent >= HEARTBEAT_PERIOD:
                    payload = {"history": history[-2:]} if phase == "准备" else {}
                    for channel in channels:
                        channel.order.publish(String(data=step.encode(run_id, **payload)))
                    sent = now
                completed = barrier.complete(now_ns) and all(stopped(c, now) for c in channels)
                # 确认反馈与独立观测都新鲜，展示阶段掉线时从停稳重新计时。
                if completed and (ready or stopping) and trace.count and len(trace.collisions) == 2:
                    if ready_at is None:
                        ready_at = now
                    if now - ready_at >= dwell:
                        return barrier.receipts
                else:
                    ready_at = None
                time.sleep(0.01)
            raise RuntimeError(f"两车未确认{phase}阶段完成")

        def drive_phase(phase):
            deadline = time.monotonic() + 16.0
            while time.monotonic() < deadline:
                try:
                    wait_step(phase, deadline - time.monotonic(), moving=True)
                    return
                except SimulationInterrupted as error:
                    announce("保护暂停", 中断阶段=phase, 原因=str(error), 虚拟接触=False)
                    wait_step("停车", min(5.0, deadline - time.monotonic()))
                    announce("保护恢复", 中断阶段=phase, 重新使能前已停稳并禁用=True)
            raise RuntimeError(f"{phase}未能在原时限内完成")

        try:
            wait_step("停车", 40.0)
            sessions = tuple(c.status.session_id for c in channels)
            for number in range(1, rounds + 1):
                wait_step("准备", 5.0)
                before = tuple(channel.position for channel in channels)
                anchors = tuple(channel.anchor() for channel in channels)
                announce("走位")
                drive_phase("走位")
                reached = tuple(channel.position for channel in channels)
                distances = tuple(math.dist(a, b) for a, b in zip(before, reached, strict=True))
                if min(distances) <= ARRIVAL_TOLERANCE:
                    raise RuntimeError("至少一台车没有产生有效仿真位移")
                receipts = wait_step("公开", 5.0)
                choices = tuple(receipts[robot].get("choice") for robot in ROBOT_IDS)
                if choices[0] not in (LEFT, RIGHT) or choices[1] not in (LEFT, RIGHT, YIELD):
                    raise RuntimeError("双车公开的站位选择无效")
                announce("停稳公开选择", 选择=dict(zip(ROBOT_IDS, choices, strict=True)))
                result, contact = virtual_prop_interaction(*choices)
                announce("虚拟道具交互", 结果=result, 虚拟接触=contact, 双车已禁用=True)
                wait_step("公开", 5.0, dwell=INTERACTION_DISPLAY_S)
                announce("拉开", 虚拟接触=False)
                drive_phase("拉开")
                returned = tuple(channel.position for channel in channels)
                history.append(choices)
                arrival_error = {
                    robot: math.dist(point, positions[robot][choice])
                    for robot, point, choice in zip(ROBOT_IDS, reached, choices, strict=True)
                }
                return_error = {
                    robot: math.dist(point, positions[robot][None])
                    for robot, point in zip(ROBOT_IDS, returned, strict=True)
                }
                report["完成回合"].append({
                    "回合": number, "道具交互": result,
                    "位移_m": dict(zip(ROBOT_IDS, distances, strict=True)),
                    "到位与目标偏差_m": arrival_error, "退回与起点偏差_m": return_error,
                    "起点校准偏差_m": {
                        robot: math.dist(pose[:2], point)
                        for robot, (pose, _), point in zip(ROBOT_IDS, anchors, before, strict=True)
                    },
                    "已确认本轮回位停稳": list(ROBOT_IDS),
                })
                if max(*arrival_error.values(), *return_error.values()) >= ARRIVAL_TOLERANCE:
                    raise RuntimeError("本轮真值到位或回位误差达到 3.5 厘米上限")
                announce("完成")
        except (RuntimeError, ValueError):
            try:
                wait_step("停车", 5.0, stopping=True)
            except (RuntimeError, ValueError) as error:
                report["停车确认异常"] = str(error)
            raise
        report.update({
            "双车停稳并禁用": True, "配对真值帧数": trace.count,
            "最小中心距_m": trace.min_distance, "碰撞回退": trace.collisions,
            "名义外廓最小墙边余量_m": wall_margin - BASE_RADIUS,
        })


def player_main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arena", required=True, type=Path)
    parser.add_argument("--map", required=True, type=Path)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--robot", required=True, choices=ROBOT_IDS)
    parser.add_argument("--domain", type=int, required=True, choices=range(102))
    values = parser.parse_args(remove_ros_args()[1:] if args is None else args)
    arena = Arena.load(values.arena, values.map)
    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        node, executor = attach_domain(resources, values.domain, lambda ctx: Player(
            ctx, values.robot, arena, values.run_id,
        ))
        try:
            while not requested() and node.context.ok():
                for _ in range(7):
                    executor.spin_once(timeout_sec=0.0)
                node.tick()
                time.sleep(0.01)
        finally:
            node.move()
            node.requests = None
            node.request(False)
            deadline = time.monotonic() + LINK_STOP_TIMEOUT
            while node.switched() is None and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
    return 0


def conductor_main(args=None):
    parser = dual_domain_parser(__doc__, (45, 46))
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--rounds", type=int, required=True)
    parser.add_argument("--report", type=Path, required=True)
    values = parse_dual_domain_args(parser, args)
    if values.rounds < 1:
        parser.error("回合数必须为正整数")
    report = {"通过": False, "模式": "B侧协调、分车执行仿真", "完成回合": [], "阶段记录": []}
    with values.report.open("x", encoding="utf-8") as destination:
        try:
            arena = Arena.load(values.arena, values.map)
            report["场地指纹"] = arena.fingerprint
            run_conductor(arena, values.domains, values.run_id, values.rounds, report)
            report["通过"] = True
        except (RuntimeError, ValueError) as error:
            report["失败原因"] = str(error)
            print(str(error), flush=True)
            return 1
        finally:
            json.dump(report, destination, ensure_ascii=False, indent=2, allow_nan=False)
            destination.write("\n")
    return 0
