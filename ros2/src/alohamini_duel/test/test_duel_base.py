import json
import math
import select
import socket
import time
from contextlib import ExitStack
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

import pytest
from alohamini.schema import BodyVelocity
from alohamini_duel.arena import BASE_RADIUS, ROBOT_IDS, Arena
from alohamini_duel.cmd_vel_arbiter import MAX_SPEED, STOP, VelocityArbiter
from alohamini_duel.peer_sync import PeerLink, PeerState, open_peer_socket
from alohamini_duel.route import load_route
from alohamini_duel.status import VehicleStatus

POSE_A = (1.45, 1.4, 0.0)
POSE_B = (2.4, 2.45, math.pi)


@pytest.fixture
def arena(tmp_path):
    config = Path(__file__).parents[1] / "config/arena_example.yaml"
    map_file = tmp_path / "map.yaml"
    map_file.write_text("image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n")
    (tmp_path / "map.pgm").write_bytes(b"P5\n1 1\n255\n\0")
    return Arena.load(config, map_file)


@pytest.fixture
def map_metadata(arena, tmp_path):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_duel.preflight import load_map_metadata

    return load_map_metadata(tmp_path / "map.yaml")


def exchange(a, b, now):
    sent_a = a.encode(POSE_A, 0.0, 0.0, now)
    sent_b = json.loads(b.encode(POSE_B, 0.0, 0.0, now))
    # 对端报文字段的时钟原点不同，本机只使用自己的发送与接收时间。
    sent_b["tx_mono_s"] = now + 100_000
    a.accept(json.dumps(sent_b).encode(), now)
    b.accept(sent_a, now)
    return sent_a


def test_geometry_uses_rotated_map_and_sweeps_entire_segment(arena):
    rotated = Arena((8, -4, math.pi / 2), arena.size, arena.obstacles, {}, arena.fingerprint)
    assert rotated.local((7.5, -2)) == pytest.approx((2, 0.5))
    assert rotated.contains((7.5, -2))
    assert not rotated.contains((8.1, -2))
    assert not arena.path_clear((0.65, 1.3), (0.9, 2.2), 0.05)
    assert not arena.path_clear((2.0, 2.0), (1.0, 2.0), BASE_RADIUS)
    assert arena.path_clear((1.5, 1.2), (1.5, 1.4), BASE_RADIUS)


def test_map_fingerprint_includes_grid_and_invalid_start_is_rejected(arena, tmp_path):
    src = Path(__file__).parents[1] / "config/arena_example.yaml"
    map_file = tmp_path / "map.yaml"
    (tmp_path / "map.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    assert Arena.load(src, map_file).fingerprint != arena.fingerprint
    config = tmp_path / "arena.yaml"
    config.write_text(src.read_text().replace("0.55, 0.55", "0.05, 0.05"))
    with pytest.raises(ValueError, match="底盘净空"):
        Arena.load(config, map_file)


def test_arena_load_rejects_managed_map_for_another_model(arena, tmp_path):
    config = Path(__file__).parents[1] / "config/arena_example.yaml"
    (tmp_path / "manifest.json").write_text(
        json.dumps({"status": "complete", "robot_model": "alohamini2pro"}),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="another robot model"):
        Arena.load(config, tmp_path / "map.yaml")


def test_vehicle_status_distinguishes_motion_permission_and_validates_identity(arena):
    frame = {
        "robot_id": ROBOT_IDS[0],
        "arena_id": arena.fingerprint,
        "session_id": "本车会话",
        "seq": 1,
        "online": False,
        "pose": POSE_A,
    }
    legacy = VehicleStatus.decode(json.dumps(frame), ROBOT_IDS[0], arena)
    assert legacy.motion_enabled is None and legacy.pose == POSE_A and not legacy.online
    disabled = VehicleStatus.decode(
        json.dumps(frame | {"motion_enabled": False}), ROBOT_IDS[0], arena
    )
    assert disabled.motion_enabled is False
    assert disabled.protection_revocations == 0
    revoked = VehicleStatus.decode(
        json.dumps(frame | {"protection_revocations": 1}), ROBOT_IDS[0], arena
    )
    assert revoked.protection_revocations == 1
    for invalid in (
        {"arena_id": "不同地图"},
        {"robot_id": ROBOT_IDS[1]},
        {"motion_enabled": "false"},
        {"protection_revocations": True},
        {"protection_revocations": -1},
        {"online": True, "pose": None},
    ):
        assert VehicleStatus.decode(json.dumps(frame | invalid), ROBOT_IDS[0], arena) is None


def test_preflight_start_limits_require_recent_samples_in_the_same_session(arena, map_metadata):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from rclpy.context import Context
    from std_msgs.msg import String

    from alohamini_duel.preflight import CLEARANCE_CHECK, HEADING_CHECK, POSITION_CHECK, VehicleCheck

    robot = ROBOT_IDS[0]
    arena = replace(
        arena, starts=arena.starts | {robot: (*POSE_A[:2], math.radians(179))}
    )
    frame = {
        "robot_id": robot, "arena_id": arena.fingerprint, "session_id": "会话一",
        "pose": [POSE_A[0] + 0.05, POSE_A[1], math.radians(-179)],
        "online": True, "motion_enabled": False,
    }
    with ExitStack() as resources:
        context = Context()
        context.init(args=[], domain_id=92)
        resources.callback(context.try_shutdown)
        node = VehicleCheck(
            context, arena, robot, False, map_metadata=map_metadata,
            position_limit=0.10, heading_limit=3.0,
        )
        resources.callback(node.destroy_node)
        for sequence in (1, 2, 2):
            node.on_status(String(data=json.dumps(frame | {"seq": sequence})))
        assert not node.results({}, None)["检查"][CLEARANCE_CHECK]
        node.on_status(String(data=json.dumps(frame | {"seq": 3})))
        passed = node.results({}, None)
        assert passed["检查"][POSITION_CHECK]
        assert passed["检查"][CLEARANCE_CHECK]
        assert passed["检查"][HEADING_CHECK]
        assert passed["距标定起点_m"] == pytest.approx(0.05)
        assert passed["起点朝向偏差_deg"] == pytest.approx(2.0)

        displaced = frame | {"seq": 4, "pose": [POSE_A[0] + 0.15, *frame["pose"][1:]]}
        node.on_status(String(data=json.dumps(displaced)))
        displaced_checks = node.results({}, None)["检查"]
        assert not displaced_checks[POSITION_CHECK]
        assert displaced_checks[HEADING_CHECK]

        rotated = frame | {"seq": 5, "pose": [*frame["pose"][:2], math.radians(-170)]}
        node.on_status(String(data=json.dumps(rotated)))
        assert not node.results({}, None)["检查"][HEADING_CHECK]
        for sequence in (6, 7, 8):
            node.on_status(String(data=json.dumps(frame | {"seq": sequence})))
        assert node.results({}, None)["检查"][POSITION_CHECK]
        restarted = frame | {"seq": 1, "session_id": "会话二"}
        node.on_status(String(data=json.dumps(restarted)))
        assert not node.results({}, None)["检查"][POSITION_CHECK]
        assert not node.results({}, None)["检查"][CLEARANCE_CHECK]
        wrong_map = restarted | {"seq": 2, "arena_id": "不同场地"}
        node.on_status(String(data=json.dumps(wrong_map)))
        assert not node.results({}, None)["检查"]["定位和地图一致"]
        assert node.results({}, None)["距标定起点_m"] is None


def test_preflight_requires_retained_map_geometry_and_active_localization(arena, map_metadata):
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import OccupancyGrid
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile

    from alohamini_duel.preflight import LIFECYCLE_NODES, MAP_CHECK, VehicleCheck

    with ExitStack() as resources:
        context = Context()
        context.init(args=[], domain_id=92)
        resources.callback(context.try_shutdown)
        source = Node("map_server", context=context)
        resources.callback(source.destroy_node)
        publisher = source.create_publisher(
            OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.resolution, (grid.info.width, grid.info.height), _ = map_metadata
        grid.info.origin.orientation.w = 1.0
        grid.data = [0]
        publisher.publish(grid)
        node = VehicleCheck(context, arena, ROBOT_IDS[0], False, map_metadata=map_metadata)
        resources.callback(node.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        resources.callback(executor.shutdown)
        executor.add_node(node)
        executor.add_node(source)
        active = GetState.Response(current_state=State(id=State.PRIMARY_STATE_ACTIVE))
        inactive = GetState.Response(current_state=State(id=State.PRIMARY_STATE_INACTIVE))
        states = dict.fromkeys(LIFECYCLE_NODES, active)
        assert not node.results(states, None)["检查"][MAP_CHECK]
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and not node.results(states, None)["检查"][MAP_CHECK]:
            executor.spin_once(timeout_sec=0.05)
        checks = node.results(states, None)["检查"]
        assert checks[MAP_CHECK]
        assert all(checks[label] for label in LIFECYCLE_NODES.values())
        checks = node.results({"map_server": inactive}, None)["检查"]
        assert not checks[LIFECYCLE_NODES["map_server"]]
        assert not checks[LIFECYCLE_NODES["amcl"]]

        for mismatch in (
            lambda info: setattr(info, "resolution", 0.025),
            lambda info: setattr(info, "width", 2),
            lambda info: setattr(info.origin.position, "y", 0.1),
            lambda info: setattr(info.origin.orientation, "z", 1.0),
        ):
            changed = deepcopy(grid)
            mismatch(changed.info)
            node.on_map(changed)
            assert not node.results(states, None)["检查"][MAP_CHECK]


@pytest.mark.parametrize("limits", [
    [],
    ["--start-position-tolerance-m", "0.1"],
    ["--start-heading-tolerance-deg", "5"],
])
def test_hardware_preflight_requires_both_start_limits(limits, capsys):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_duel.preflight import main

    with pytest.raises(SystemExit) as error:
        main(["--arena", "场地.yaml", "--map", "地图.yaml", *limits])
    assert error.value.code == 2
    assert "真机预检必须指定" in capsys.readouterr().err


def test_hybrid_uses_only_new_healthy_idle_host_diagnostics(arena, tmp_path):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.context import Context

    from alohamini_duel.hybrid import HybridCheck

    with ExitStack() as resources:
        context = Context()
        context.init(args=[], domain_id=92)
        resources.callback(context.try_shutdown)
        node = HybridCheck(context, arena, tmp_path / "map.yaml", False)
        resources.callback(node.destroy_node)
        status = DiagnosticStatus(name="AlohaMini Host state bridge", level=DiagnosticStatus.OK)
        fields = {"command_enabled": "false", "stop_pending": "false"}
        for changes in (
            {}, {"host_control_idle": "false"}, {"host_control_idle": "true", "stop_pending": "true"},
        ):
            fields.update(changes)
            status.values = [KeyValue(key=key, value=value) for key, value in fields.items()]
            node.on_diagnostics(DiagnosticArray(status=[status]))
            assert node.host_idle_at == -math.inf

        fields["stop_pending"] = "false"
        status.values = [KeyValue(key=key, value=value) for key, value in fields.items()]
        wait_started = time.monotonic()
        node.on_diagnostics(DiagnosticArray(status=[status]))
        assert node.host_idle_at >= wait_started
        status.level = DiagnosticStatus.ERROR
        node.on_diagnostics(DiagnosticArray(status=[status]))
        assert node.host_idle_at == -math.inf


def test_dual_hardware_uses_only_new_healthy_idle_host_diagnostics(arena, tmp_path):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.context import Context

    from alohamini_duel.dual_hardware import DualCarCheck

    with ExitStack() as resources:
        context = Context()
        context.init(args=[], domain_id=93)
        resources.callback(context.try_shutdown)
        node = DualCarCheck(context, arena, ROBOT_IDS[0], tmp_path / "map.yaml", False)
        resources.callback(node.destroy_node)
        status = DiagnosticStatus(name="AlohaMini Host state bridge", level=DiagnosticStatus.OK)
        fields = {"command_enabled": "false", "stop_pending": "false", "host_control_idle": "false"}
        status.values = [KeyValue(key=key, value=value) for key, value in fields.items()]
        node.on_diagnostics(DiagnosticArray(status=[status]))
        assert node.host_idle_at == -math.inf

        fields["host_control_idle"] = "true"
        status.values = [KeyValue(key=key, value=value) for key, value in fields.items()]
        wait_started = time.monotonic()
        node.on_diagnostics(DiagnosticArray(status=[status]))
        assert node.host_idle_at >= wait_started
        status.level = DiagnosticStatus.ERROR
        node.on_diagnostics(DiagnosticArray(status=[status]))
        assert node.host_idle_at == -math.inf


def test_preflight_rejects_legacy_bridge_and_invalid_watchdog(arena, map_metadata):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rcl_interfaces.srv import GetParameters
    from rclpy.context import Context
    from rclpy.parameter import Parameter

    from alohamini_duel.preflight import BRIDGE_TIMEOUT_CHECK, BRIDGE_TOPIC_CHECK, VehicleCheck

    with ExitStack() as resources:
        context = Context()
        context.init(args=[], domain_id=92)
        resources.callback(context.try_shutdown)
        node = VehicleCheck(context, arena, ROBOT_IDS[0], False, map_metadata=map_metadata)
        resources.callback(node.destroy_node)
        status = DiagnosticStatus(
            name="AlohaMini Host state bridge",
            level=DiagnosticStatus.OK,
            values=[
                KeyValue(key="host_robot_model", value="alohamini2edu"),
                KeyValue(key="command_enabled", value="false"),
                KeyValue(key="stop_pending", value="false"),
            ],
        )
        message = DiagnosticArray(status=[status])
        node.on_diagnostics(message)
        node.on_diagnostics(message)
        checks = node.results({}, None)["检查"]
        assert checks["真机桥接健康且未使能"]
        assert not checks[BRIDGE_TOPIC_CHECK]
        assert not checks[BRIDGE_TIMEOUT_CHECK]

        values = [
            Parameter("base_only", value=True).get_parameter_value(),
            Parameter("cmd_vel_topic", value="/cmd_vel_safe").get_parameter_value(),
        ]
        for timeout, expected in [
            (None, False), (0.15, True), (0.5, False), (0.0, False),
            (float("nan"), False), ("0.15", False),
        ]:
            response = GetParameters.Response(
                values=values + [Parameter("command_timeout_sec", value=timeout).get_parameter_value()]
            )
            assert node.results({}, response)["检查"][BRIDGE_TIMEOUT_CHECK] is expected


@pytest.mark.parametrize("resolved", ["/cmd_vel_safe", "/cmd_vel"])
def test_preflight_reads_real_bridge_parameters_and_resolved_topic(arena, map_metadata, resolved):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_bridge.bridge_node import AlohaMiniBridge
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter

    from alohamini_duel.preflight import BRIDGE_TIMEOUT_CHECK, BRIDGE_TOPIC_CHECK, VehicleCheck

    with ExitStack() as resources:
        context = Context()
        context.init(args=[], domain_id=92)
        resources.callback(context.try_shutdown)
        node = VehicleCheck(context, arena, ROBOT_IDS[0], False, map_metadata=map_metadata)
        resources.callback(node.destroy_node)
        bridge = AlohaMiniBridge(
            context=context,
            parameter_overrides=[
                Parameter("base_only", value=True),
                Parameter("expected_robot_model", value="alohamini2edu"),
                Parameter("cmd_vel_topic", value="/cmd_vel_safe"),
                Parameter("command_timeout_sec", value=0.15),
            ],
            cli_args=[] if resolved == "/cmd_vel_safe" else [
                "--ros-args", "-r", "/cmd_vel_safe:=/cmd_vel",
            ],
        )
        resources.callback(bridge.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        resources.callback(executor.shutdown)
        executor.add_node(bridge)
        executor.add_node(node)
        assert node.bridge_params.wait_for_service(timeout_sec=3)
        _, pending = node.read_services()
        executor.spin_until_future_complete(pending, timeout_sec=3)
        assert pending.done()
        assert not bridge.set_parameters([Parameter("command_timeout_sec", value=0.5)])[0].successful
        expected = resolved == "/cmd_vel_safe"
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if node.resolved_bridge_topic == resolved and (
                not expected or node.recent(BRIDGE_TOPIC_CHECK, count=2, max_age=1.5)
            ):
                break
        report = node.results({}, pending.result())
        assert report["桥接解析后速度入口"] == resolved
        assert report["检查"][BRIDGE_TOPIC_CHECK] is expected
        assert report["检查"][BRIDGE_TIMEOUT_CHECK]


def test_fixed_route_loads_map_poses_and_rejects_outside_footprints(arena, tmp_path):
    example = Path(__file__).parents[1] / "config/route_example.yaml"
    assert load_route(example, arena)[0] == pytest.approx((0.9, 0.9, math.pi / 4))
    route = tmp_path / "route.yaml"
    for invalid in ("- [0.05, 0.05, 0.0]", "- [0.75, 1.85, 0.0]", "- [1.5, 1.5, 9.0]"):
        route.write_text(invalid)
        with pytest.raises(ValueError, match="不满足场地净空或朝向范围"):
            load_route(route, arena)


def test_udp_clock_origin_order_restart_and_old_session(arena):
    a, b = (PeerLink(robot, arena) for robot in ROBOT_IDS)
    assert a.online(0) is None
    for index in range(4):
        old = exchange(a, b, index * 0.05)
    assert a.online(0.15).pose == POSE_B
    assert b.online(0.15).pose == POSE_A
    b.accept(old, 0.6)
    assert b.online(0.66) is None

    restarted = PeerLink(a.robot_id, arena)
    for index in range(3):
        exchange(restarted, b, 1.0 + index * 0.05)
    assert b.online(1.1) is None
    exchange(restarted, b, 1.15)
    assert b.online(1.15).session_id == restarted.session_id
    b.accept(old, 2.0)
    assert b.remote.session_id == restarted.session_id
    assert b.online(2.0) is None


def test_one_way_drop_stops_both_and_requires_recent_acknowledgements(arena):
    a, b = (PeerLink(robot, arena) for robot in ROBOT_IDS)
    for index in range(4):
        exchange(a, b, index * 0.05)
    for index in range(4, 16):
        now = index * 0.05
        a.encode(POSE_A, 0.0, 0.0, now)
        a.accept(b.encode(POSE_B, 0.0, 0.0, now), now)
    assert a.remote.received_at == 0.75
    assert a.online(0.75) is None
    assert b.online(0.75) is None
    for index in range(16, 19):
        exchange(a, b, index * 0.05)
    assert a.online(0.9) is None
    exchange(a, b, 0.95)
    assert a.online(0.95) is not None
    assert b.online(0.95) is not None


def test_heartbeat_confirmation_expires_from_original_send_time(arena):
    a, b = (PeerLink(robot, arena) for robot in ROBOT_IDS)
    for index in range(4):
        exchange(a, b, index * 0.05)
    assert a.online(0.249) is not None
    # 最近接收的是 0.15 秒的位姿，确认对应 0.10 秒发送的报文。
    assert a.online(0.251) is None

    b.accept(a.encode(POSE_A, 0.0, 0.0, 0.2), 0.2)
    delayed = b.encode(POSE_B, 0.0, 0.0, 0.2)
    a.accept(delayed, 0.51)
    assert a.remote.received_at == 0.51
    assert a.acked_sent_at == pytest.approx(0.1)
    assert a.online(0.51) is None


def test_receiver_ignores_bad_geometry_and_different_arena(arena):
    a, b = (PeerLink(robot, arena) for robot in ROBOT_IDS)
    valid = json.loads(a.encode(POSE_A, 0.0, 0.0, 0))
    for changes in (
        {"x": -1.0}, {"x": math.nan}, {"seq": True}, {"arena_id": "其他场地"}, {"session_id": []}
    ):
        b.accept(json.dumps(valid | changes).encode(), 0)
        assert b.remote is None
    for bad in (b"[]", b"\xff", b"{" * 1025):
        b.accept(bad, 0)
        assert b.remote is None


def test_udp_socket_receives_only_the_configured_peer(arena):
    a, b = (PeerLink(robot, arena) for robot in ROBOT_IDS)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as remote:
        remote.bind(("127.0.0.1", 0))
        remote.settimeout(1)
        with open_peer_socket("127.0.0.1", 0, *remote.getsockname()) as local:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as unrelated:
                unrelated.sendto("其他端点".encode(), local.getsockname())
            local.send(a.encode(POSE_A, 0.0, 0.0, 2.0))
            data, endpoint = remote.recvfrom(1024)
            b.accept(data, 15)
            assert b.remote.pose == POSE_A
            remote.sendto(b.encode(POSE_B, 0.0, 0.0, 16), endpoint)
            assert select.select([local], [], [], 1)[0]
            a.accept(local.recv(1024), 3)
            assert a.remote.pose == POSE_B


@pytest.fixture
def udp_duel_base(arena, tmp_path):
    rclpy = pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.signals import SignalHandlerOptions

    from alohamini_duel.base_node import DuelBase

    config = Path(__file__).parents[1] / "config/arena_example.yaml"
    with ExitStack() as resources:
        remote = resources.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        remote.bind(("127.0.0.1", 0))
        remote.settimeout(1)
        rclpy.init(
            args=[
                "--ros-args", "-p", f"arena:={config}", "-p", f"map:={tmp_path / 'map.yaml'}",
                "-p", f"robot_id:={ROBOT_IDS[0]}", "-p", "bind_ip:=127.0.0.1",
                "-p", "bind_port:=0", "-p", "peer_ip:=127.0.0.1",
                "-p", f"peer_port:={remote.getsockname()[1]}",
            ],
            domain_id=91,
            signal_handler_options=SignalHandlerOptions.NO,
        )
        resources.callback(rclpy.try_shutdown)
        base = DuelBase()
        resources.callback(base.destroy_node)
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = "map", "base_link"
        transform.transform.translation.x, transform.transform.translation.y = POSE_A[:2]
        transform.transform.rotation.w = 1.0
        odometry = Odometry()

        def refresh_pose():
            transform.header.stamp = odometry.header.stamp = base.get_clock().now().to_msg()
            base.tf.set_transform(transform, "心跳测试")
            base._odom(odometry)

        refresh_pose()
        yield base, remote, refresh_pose


@pytest.mark.parametrize("burst", [1, 32])
def test_heartbeat_tick_acknowledges_latest_packet_already_in_socket(arena, udp_duel_base, burst):
    base, remote, _ = udp_duel_base
    peer = PeerLink(ROBOT_IDS[1], arena)
    for _ in range(burst):
        remote.sendto(peer.encode(POSE_B, 0.0, 0.0, 1.0), base.udp.getsockname())
    assert select.select([base.udp], [], [], 1)[0]
    base._tick()
    heartbeat = json.loads(remote.recv(1024))
    assert heartbeat["ack_session_id"] == peer.session_id
    assert heartbeat["ack_seq"] == peer.seq


def exchange_with_base(base, remote, refresh_pose, peer):
    refresh_pose()
    remote.sendto(peer.encode(POSE_B, 0.0, 0.0, time.monotonic()), base.udp.getsockname())
    assert select.select([base.udp], [], [], 1)[0]
    base._tick()
    peer.accept(remote.recv(1024), time.monotonic())


def scan_sample(base, *, age=0.0, points=11):
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan

    message = LaserScan(range_min=0.15, range_max=8.0, ranges=[1.0] * points)
    message.header.frame_id = "laser_frame"
    message.header.stamp = Time(
        nanoseconds=base.get_clock().now().nanoseconds - round(age * 1e9)
    ).to_msg()
    return message


@pytest.mark.parametrize(("source", "lose_pose"), [("duel", False), ("nav", True)])
def test_base_revokes_motion_permission_until_explicit_reenable(
    arena, udp_duel_base, source, lose_pose,
):
    from geometry_msgs.msg import Twist
    from std_srvs.srv import SetBool

    base, remote, refresh_pose = udp_duel_base
    peer = PeerLink(ROBOT_IDS[1], arena)
    request = SetBool.Request(data=True)
    move = Twist()
    move.linear.x = 0.06

    base._scan(scan_sample(base))
    assert not base._enable(request, SetBool.Response()).success
    for _ in range(5):
        exchange_with_base(base, remote, refresh_pose, peer)
    assert base.online and base._enable(request, SetBool.Response()).success
    base._command(source, move)
    assert base.arbiter.select(POSE_A, base.link.remote, time.monotonic()) != STOP

    if lose_pose:
        base.odometry = None
    if not lose_pose:
        base.link.acked_sent_at = time.monotonic() - 0.17
    assert not base._enable(request, SetBool.Response()).success
    base._tick()
    if not lose_pose:
        peer.accept(remote.recv(1024), time.monotonic())
    assert not base.online and not base.arbiter.enabled

    for _ in range(5):
        base._command(source, move)
        exchange_with_base(base, remote, refresh_pose, peer)
        assert base.arbiter.select(POSE_A, base.link.remote, time.monotonic()) == STOP
    assert base.online and not base.arbiter.enabled
    assert base._enable(request, SetBool.Response()).success
    assert base.arbiter.select(POSE_A, base.link.remote, time.monotonic()) == STOP
    base._command(source, move)
    assert base.arbiter.select(POSE_A, base.link.remote, time.monotonic()) != STOP


@pytest.mark.parametrize(
    ("source", "fault"),
    [("duel", "停止到包"), ("nav", "旧时戳"), ("nav", "有效回波不足")],
)
def test_base_requires_fresh_scan_and_revokes_motion(arena, udp_duel_base, source, fault):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_srvs.srv import SetBool

    base, remote, refresh_pose = udp_duel_base
    peer = PeerLink(ROBOT_IDS[1], arena)
    enable = SetBool.Request(data=True)
    for _ in range(5):
        exchange_with_base(base, remote, refresh_pose, peer)
    assert base.online
    assert not base._enable(enable, SetBool.Response()).success

    for timer in base.timers:
        timer.cancel()
    with ExitStack() as resources:
        probe = rclpy.create_node("duel_scan_guard_probe", use_global_arguments=False)
        resources.callback(probe.destroy_node)
        publisher = probe.create_publisher(LaserScan, "/scan_filtered", qos_profile_sensor_data)
        outputs = []
        probe.create_subscription(Twist, "/cmd_vel", outputs.append, 1)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and (
            not publisher.get_subscription_count() or not base.velocity_pub.get_subscription_count()
        ):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert publisher.get_subscription_count() == 1
        assert base.velocity_pub.get_subscription_count() == 1

        def publish_scan(age=0.0, points=11):
            publisher.publish(scan_sample(base, age=age, points=points))
            rclpy.spin_once(base, timeout_sec=0.1)

        def check_output(speed):
            outputs.clear()
            exchange_with_base(base, remote, refresh_pose, peer)
            deadline = time.monotonic() + 0.1
            while time.monotonic() < deadline and not outputs:
                rclpy.spin_once(probe, timeout_sec=0.01)
            assert outputs and outputs[-1].linear.x == pytest.approx(speed)
            assert base.online

        publish_scan(age=0.14)
        exchange_with_base(base, remote, refresh_pose, peer)
        assert base._enable(enable, SetBool.Response()).success
        move = Twist()
        move.linear.x = 0.06
        base._command(source, move)
        check_output(0.06)

        if fault == "停止到包":
            header, _ = base.scan
            base.scan = header, time.monotonic() - 0.22
        if fault == "旧时戳":
            publish_scan(age=0.31)
        if fault == "有效回波不足":
            publish_scan(points=10)
        base._command(source, move)
        check_output(0.0)
        assert not base.arbiter.enabled
        assert not base._enable(enable, SetBool.Response()).success

        publish_scan()
        base._command(source, move)
        check_output(0.0)
        assert base._enable(enable, SetBool.Response()).success
        check_output(0.0)
        base._command(source, move)
        check_output(0.06)


def test_arbitration_priority_timeout_and_stop_recovery(arena):
    arbiter = VelocityArbiter(arena)
    peer = PeerState("会话", 1, POSE_B, 0, 0)
    nav = BodyVelocity(0.06, 0.0, 0.0)
    duel = BodyVelocity(0.0, -0.05, 0.0)
    arbiter.submit("nav", nav, 0)
    assert arbiter.select(POSE_A, peer, 0) == STOP
    arbiter.enable(True)
    arbiter.submit("nav", nav, 0)
    assert arbiter.select(POSE_A, peer, 0) == nav
    arbiter.submit("duel", duel, 0.01)
    assert arbiter.select(POSE_A, peer, 0.02) == duel
    arbiter.submit("nav", nav, 0.1)
    assert arbiter.select(POSE_A, peer, 0.17) == nav
    assert arbiter.select(POSE_A, None, 0.18) == STOP
    assert arbiter.select(POSE_A, peer, 0.19) == STOP
    arbiter.submit("duel", duel, 0.2)
    assert arbiter.select(None, peer, 0.21) == STOP
    assert arbiter.select(POSE_A, peer, 0.22) == STOP
    arbiter.submit("duel", duel, 0.24)
    assert arbiter.select(POSE_A, peer, 0.40) == STOP


def test_geometry_stops_at_wall_and_when_lateral_motion_closes_gap(arena):
    arbiter = VelocityArbiter(arena)
    arbiter.enable(True)
    arbiter.submit("duel", BodyVelocity(-0.1, 0, 0), 0)
    peer = PeerState("会话", 1, POSE_B, 0, 0)
    assert arbiter.select((0.47, 0.62, 0.0), peer, 0.0) == STOP
    arbiter.submit("duel", BodyVelocity(0.0, 0.1, 0), 0)
    close_peer = PeerState("会话", 1, (1.45, 2.36, 0), 0, 0)
    assert arbiter.select(POSE_A, close_peer, 0.0) == STOP
    # 即使过冲跌破 0.70m，显式后退脱离速度也必须放行
    very_close_peer = PeerState("会话", 1, (1.45, 2.28, 0), 0, 0)
    retreat = BodyVelocity(0.0, -0.1, 0)
    arbiter.submit("duel", retreat, 0)
    assert arbiter.select(POSE_A, very_close_peer, 0.0) == retreat
    arbiter.submit("duel", BodyVelocity(0.3, 0.3, 0), 0)
    command = arbiter.select(POSE_A, peer, 0.0)
    assert math.hypot(command.x_m_s, command.y_m_s) == pytest.approx(MAX_SPEED)


def test_geometry_budgets_tf_and_communication_age_even_for_newly_received_pose(arena):
    arbiter = VelocityArbiter(arena)
    velocity = BodyVelocity(0.0, MAX_SPEED, 0.0)
    peer = PeerState("会话", 2, (1.45, 2.42, 0.0), 1.0, 1.0)
    assert arbiter.limit(velocity, POSE_A, peer, 1.0) == velocity
    assert arbiter.limit(velocity, POSE_A, replace(peer, pose=(1.45, 2.4, 0.0)), 1.0) == STOP
    assert arbiter.limit(velocity, POSE_A, replace(peer, confirmed_send_at=0.8), 1.0) == STOP


def test_agile_arbiter_parameters_allow_higher_combat_speed_and_yaw(arena):
    arbiter = VelocityArbiter(arena, max_speed=0.24, max_yaw_speed=0.90, base_radius=0.38, lookahead=0.22)
    arbiter.enable(True)
    peer = PeerState("会话", 1, POSE_B, 0.0, 0.0)
    arbiter.submit("duel", BodyVelocity(0.30, 0.0, 1.2), 0.0)
    command = arbiter.select(POSE_A, peer, 0.0)
    assert command.x_m_s == pytest.approx(0.24)
    assert command.yaw_rad_s == pytest.approx(0.90)


def test_live_match_stall_detector_and_honest_clash_scoring():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_duel.live_match import StallDetector, evaluate_clash

    det = StallDetector(stall_window=1.0, min_move=0.02, block_window=0.5)
    assert det.update(0.0, (0.0, 0.0), 0.12, 0.0) is None
    assert det.update(0.51, (0.0, 0.0), 0.12, 0.0) == "collision_monitor_stop"
    assert det.update(1.0, (0.0, 0.0), 0.12, 0.12) is None
    assert det.update(2.1, (0.005, 0.0), 0.12, 0.12) == "motion_stalled"
    assert det.update(3.0, (0.0, 0.0), 0.12, 0.12) is None
    assert det.update(3.5, (0.05, 0.0), 0.12, 0.12) is None

    assert evaluate_clash(1.05, 0.12, 10.0, 0.08, False) == ("格挡成功", "shield_b")
    assert evaluate_clash(1.05, 0.12, 25.0, 0.22, False) == ("侧翼命中", "sword_a")
    assert evaluate_clash(1.30, 0.12, 10.0, 0.10, True) == ("主动闪避", None)
    # A 车被刹停原地未移动时严禁判分
    assert evaluate_clash(1.05, 0.00, 30.0, 0.30, False) == ("进攻受阻（未接敌）", None)
    assert evaluate_clash(1.40, 0.12, 30.0, 0.30, False) == ("进攻受阻（未接敌）", None)


def test_rhinopi_shield_pitch_offset_tilts_combat_poses_upward():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_duel.arena import ROBOT_IDS
    from alohamini_duel.live_match import LEFT_ARM_POSES, RIGHT_ARM_POSES, shield_pose_targets, sword_pose_targets

    a_id, b_id = ROBOT_IDS
    for sh_pose in ("GUARD", "SHIELD_FORTRESS", "BLOCK_LEFT", "BLOCK_HIGH", "SHIELD_COUNTER_PUSH"):
        qa = shield_pose_targets(a_id, sh_pose)
        qb = shield_pose_targets(b_id, sh_pose)
        assert qb[3] < qa[3], f"{sh_pose}: expected B wrist_flex < A for upward tilt"
        assert qb[3] >= -0.38
        assert qa[5] == pytest.approx(LEFT_ARM_POSES[sh_pose][5] - 1.50)
        assert qb[5] == pytest.approx(LEFT_ARM_POSES[sh_pose][5])
    assert shield_pose_targets(b_id, "REST") == LEFT_ARM_POSES["REST"]
    assert shield_pose_targets(b_id, "SHIELD_BOW") == LEFT_ARM_POSES["SHIELD_BOW"]

    for sw_pose in ("OVERHEAD_CLEAVE", "FINISHER_CLEAVE", "METEOR_SLAM", "QUICK_JAB", "PIERCE_THRUST", "SIDE_WALTZ_R"):
        sa = sword_pose_targets(a_id, sw_pose)
        sb = sword_pose_targets(b_id, sw_pose)
        assert sa[0] < sb[0], f"{sw_pose}: expected A shoulder_pan inward (< B)"
        assert sa[0] >= 0.0
        assert sa[5] == 0.0
    assert sword_pose_targets(a_id, "REST") == RIGHT_ARM_POSES["REST"]


def test_expanded_combos_pose_integrity_and_policy_diversity():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    import random
    from alohamini_duel.live_match import LEFT_ARM_POSES, RIGHT_ARM_POSES
    from alohamini_duel.onboard_duel import AdaptivePolicy, SA_COMBOS, SA_COMBO_POOL

    for pose_name, pose_q in RIGHT_ARM_POSES.items():
        assert -2.13 <= pose_q[0] <= 2.13, f"{pose_name}: pan {pose_q[0]} out of bounds"
        assert -3.42 <= pose_q[1] <= -0.05, f"{pose_name}: lift {pose_q[1]} out of bounds"
        assert 0.05 <= pose_q[2] <= 3.19, f"{pose_name}: elbow {pose_q[2]} out of bounds"
        assert -1.60 <= pose_q[3] <= 1.53, f"{pose_name}: wrist_flex {pose_q[3]} out of bounds"
        assert -1.38 <= pose_q[4] <= 1.38, f"{pose_name}: wrist_yaw {pose_q[4]} out of bounds"
        assert pose_q[5] == 0.0
    for cleave_name in ("OVERHEAD_CLEAVE", "FINISHER_CLEAVE", "METEOR_SLAM"):
        assert RIGHT_ARM_POSES[cleave_name][3] >= 0.96, f"{cleave_name} must cleave deeply"
    for cname, steps in SA_COMBOS.items():
        assert len(steps) >= 2
        for _, sw, sh, _, _, _, _ in steps:
            assert sw in RIGHT_ARM_POSES, f"{cname}: missing sword pose {sw}"
            assert sh in LEFT_ARM_POSES, f"{cname}: missing shield pose {sh}"
    policy = AdaptivePolicy()
    rng = random.Random(42)
    picks = []
    prev = ""
    for _ in range(20):
        c = policy.choose_combo(SA_COMBO_POOL["sword_a"], prev, "HIGH", rng)
        policy.record_outcome(c, 0.95)
        picks.append(c)
        prev = c
    assert len(set(picks)) >= 8
    assert all(picks[i] != picks[i - 1] for i in range(1, len(picks)))


def test_master_match_id_advances_past_peer_after_restart():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    import threading
    from types import SimpleNamespace
    from alohamini_duel.onboard_duel import OnboardDuelEngine

    class _DummyStall:
        def reset(self):
            pass

    a_eng = SimpleNamespace(
        lock=threading.Lock(),
        is_master=True,
        map_free=False,
        _reloc_handled_id=0,
        match_id=0,
        peer_match_id=0,
        _peer_strike_since=math.inf,
        peer_striking=False,
        peer_combat_state="circle",
        peer_combo_name="pierce_lunge",
        peer_sword_pose="GUARD",
        peer_shield_pose="GUARD",
        peer_impact_seq=0,
        peer_impact_kind="",
        peer_impact_at=-math.inf,
        stall_det=_DummyStall(),
        peer_max_temp_c=0.0,
    )
    b_eng = SimpleNamespace(
        lock=threading.Lock(),
        match_id=9_999_999_999_999,
        phase="ESTOP",
        error_msg="收到 sword_a 广播急停信号",
        local_ready=False,
        stall_det=_DummyStall(),
        scores={"sword_a": 1, "shield_b": 2},
        clash_count=5,
        last_clash_at=10.0,
        smoothed_vel=STOP,
        escape_until=0.0,
        _last_arms=("GUARD", "GUARD"),
        _applied_counter_seq=1,
        _applied_ref_clash_seq=1,
        _ref_last_winner="sword_a",
        _ref_last_was_block=False,
        impact_count=3,
        last_impact_at=10.0,
        peer_impact_at=10.0,
        countdown_end=0.0,
        attacker="shield_b",
        defender="sword_a",
        streak=0,
        last_event="",
        combo_name="pierce_lunge",
        combo_idx=0,
        combo_step_since=0.0,
        _sync_counter_seq=0,
        _ref_clash_seq=0,
        _ref_last_event="",
        phase_since=0.0,
        auto_loop_enabled=False,
        bridge_fault=False,
        duel_online=True,
    )

    # A 重启后 match_id=0，收到 B 上报的旧大 match_id（模拟时钟倒退或单边重启）
    OnboardDuelEngine._on_peer_sync(a_eng, {"mid": b_eng.match_id}, 100.0)
    assert a_eng.peer_match_id == b_eng.match_id

    OnboardDuelEngine._begin_master_countdown(a_eng, 100.0, auto_loop=True, event_text="开战")
    assert a_eng.match_id > b_eng.match_id

    OnboardDuelEngine._apply_master_match(
        b_eng,
        {"match_id": a_eng.match_id, "phase": "COUNTDOWN", "cd": 3.0, "cl": 0, "sc": {"sword_a": 0, "shield_b": 0}},
        100.1,
    )
    assert b_eng.match_id == a_eng.match_id
    assert b_eng.phase == "COUNTDOWN"
    assert b_eng.error_msg == ""


def test_lidar_peer_pose_compensates_amcl_drift_and_rejects_wall():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    import numpy as np
    from alohamini_duel.onboard_duel import estimate_lidar_peer_pose

    my_pose = (1.0, 1.5, 0.0)
    # 对手真实在前方 1.03m（front_radius=0.03 -> 前沿弧在 x≈1.00m, 横向宽度 ~0.40m）
    ys_opp = np.linspace(-0.20, 0.20, 15)
    xs_opp = 1.00 + 0.35 * (ys_opp ** 2)
    # 1) AMCL 漂近了 14cm 且带 20° 偏角，激光闭环应恢复出 ~1.03m 真实中心距与 ~0° 真实方位
    amcl_drifted = (1.0 + 0.89 * math.cos(math.radians(20.0)), 1.5 + 0.89 * math.sin(math.radians(20.0)))
    res = estimate_lidar_peer_pose(my_pose, amcl_drifted, xs_opp, ys_opp)
    assert res is not None
    ld, lb, hits = res
    assert 1.00 <= ld <= 1.06
    assert abs(math.degrees(lb)) <= 5.0
    assert hits == 15

    # 2) 连续围栏墙面（横向跨度 > 1.2m）应被拒绝返回 None
    ys_wall = np.linspace(-0.65, 0.65, 25)
    xs_wall = np.full_like(ys_wall, 0.81)
    assert estimate_lidar_peer_pose(my_pose, (1.90, 1.5), xs_wall, ys_wall) is None

    # 3) 超出 max_dist_delta_m 门控的异常障碍（AMCL 认为 1.60m，但 0.72m 有障碍）应被拒绝返回 None
    xs_obs = np.full(10, 0.50)
    ys_obs = np.linspace(-0.12, 0.12, 10)
    assert estimate_lidar_peer_pose(my_pose, (2.60, 1.5), xs_obs, ys_obs) is None


def test_reloc_zero_stamp_hold_window_and_localizing_start_guard():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    import threading
    from types import SimpleNamespace
    import alohamini_duel.onboard_duel as od
    from alohamini_duel.onboard_duel import OnboardDuelEngine, RELOC_FIT_HOLD_S

    published = []

    class _DummyClient:
        def service_is_ready(self):
            return False

    eng = SimpleNamespace(
        lock=threading.Lock(),
        robot_id="sword_a",
        peer_id="shield_b",
        is_master=True,
        standalone=False,
        map_free=False,
        phase="LOCALIZING",
        peer_phase="IDLE",
        local_ready=False,
        duel_online=True,
        peer_duel_online=True,
        bridge_level=0,
        bridge_fault="",
        peer_bridge_ok=True,
        peer_rx_at=time.monotonic(),
        fit_pct=35.0,
        peer_fit_pct=90.0,
        local_pose=(0.5, 0.5, 0.0),
        peer_pose_ros=None,
        peer_pose_ros_at=-math.inf,
        peer_pose_udp=(2.2, 1.5, math.pi),
        lidar_opp_xy=None,
        last_scan=SimpleNamespace(angle_min=0.0, angle_increment=0.1, ranges=[]),
        scan_rx_at=-math.inf,
        map_data=object(),
        arena=object(),
        _reloc_done_id=0,
        _reloc_local_data=(1, [], (None, None)),
        _reloc_peer_data=(1, [], (None, None)),
        _last_fit_at=-math.inf,
        _raw_base_pts=(None, None),
        _raw_min_r=math.inf,
        _raw_intrusion_frames=0,
        _lidar_peer_at=-math.inf,
        _lidar_peer_dist=0.0,
        last_event="",
        _reloc_msg="",
        initpose_pub=SimpleNamespace(publish=lambda m: published.append(m)),
        amcl_update_cli=_DummyClient(),
    )
    eng._publish_initial_pose = lambda p: OnboardDuelEngine._publish_initial_pose(eng, p)
    eng._udp_send = lambda payload, broadcast=False: None

    # 1) _publish_initial_pose 使用零时间戳
    OnboardDuelEngine._publish_initial_pose(eng, (1.1, 1.5, 0.0))
    assert len(published) == 1
    assert published[0].header.stamp.sec == 0
    assert published[0].header.stamp.nanosec == 0

    # 2) 重定位正在进行时，trigger_start_both 应明确提示重定位中，而非报拟合不足
    res = OnboardDuelEngine.trigger_start_both(eng)
    assert res["ok"] is False
    assert "重定位中" in res["message"]

    # 3) _try_solve_reloc 和 _on_reloc_result 应更新 local_pose 并设置保护冷却窗口，避免被 _on_scan 覆写 fit_pct
    orig_sel = od.select_consistent_pair
    orig_fit = od.wall_fit_ratio
    orig_scan = od.scan_to_base_points
    orig_valid = od.scan_has_valid_ranges
    try:
        od.select_consistent_pair = lambda *a, **kw: ((1.15, 1.5, 0.0), (2.2, 1.5, math.pi), 5, 5, 0, 0)
        od.wall_fit_ratio = lambda md, pose, bx, by, exclude_xy=None: 0.92 if abs(pose[0] - 1.15) < 0.1 else 0.40
        od.scan_to_base_points = lambda sc, stride=2: (od.np.array([1.0], dtype=od.np.float32), od.np.array([0.0], dtype=od.np.float32))
        od.scan_has_valid_ranges = lambda sc: True

        before = time.monotonic()
        OnboardDuelEngine._try_solve_reloc(eng, 1)
        assert eng.fit_pct == 92.0
        assert eng.local_pose == (1.15, 1.5, 0.0)
        assert eng._last_fit_at >= before + RELOC_FIT_HOLD_S - 0.1

        # 紧接着到达的雷达帧在冷却期内不应改写 fit_pct（即使 wall_fit_ratio 若重算会变低）
        od.wall_fit_ratio = lambda *a, **kw: 0.40
        OnboardDuelEngine._on_scan(eng, eng.last_scan)
        assert eng.fit_pct == 92.0

        # Follower 收到 _on_reloc_result 同样设置保护窗口并更新 local_pose
        eng.robot_id = "shield_b"
        eng.peer_id = "sword_a"
        eng.phase = "LOCALIZING"
        eng._reloc_done_id = 0
        od.wall_fit_ratio = lambda md, pose, bx, by, exclude_xy=None: 0.89
        before_b = time.monotonic()
        OnboardDuelEngine._on_reloc_result(
            eng, {"req_id": 2, "shield_b": [2.25, 1.48, 3.1], "sword_a": [1.15, 1.5, 0.0], "hab": 6, "hba": 6}
        )
        assert eng.fit_pct == 89.0
        assert eng.local_pose == (2.25, 1.48, 3.1)
        assert eng._last_fit_at >= before_b + RELOC_FIT_HOLD_S - 0.1
    finally:
        od.select_consistent_pair = orig_sel
        od.wall_fit_ratio = orig_fit
        od.scan_to_base_points = orig_scan
        od.scan_has_valid_ranges = orig_valid


def test_auto_loop_idle_start_cancel_and_follower_sync():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    import threading
    from types import SimpleNamespace
    from alohamini_duel.onboard_duel import OnboardDuelEngine, AUTO_LOOP_IDLE_START_S

    class _DummyStall:
        def reset(self):
            pass

    relocs = []
    sent_udp = []

    a_eng = SimpleNamespace(
        lock=threading.Lock(),
        robot_id="sword_a",
        peer_id="shield_b",
        is_master=True,
        standalone=False,
        map_free=False,
        phase="IDLE",
        phase_since=0.0,
        local_ready=False,
        auto_loop_enabled=False,
        _auto_loop_next_at=0.0,
        _auto_loop_launch=False,
        _auto_loop_wait_reason="",
        _peer_auto_loop_rem_s=0.0,
        _al_volt_low_since=-math.inf,
        battery_v=11.8,
        peer_battery_v=11.7,
        fit_pct=45.0,
        peer_fit_pct=90.0,
        duel_online=True,
        peer_duel_online=True,
        _reloc_req_id=0,
        _reloc_handled_id=0,
        _reloc_started_at=-math.inf,
        _raw_min_r=math.inf,
        _raw_intrusion_frames=0,
        _lidar_peer_at=100.0,
        _lidar_peer_dist=0.70,
        error_msg="",
        last_event="",
        _ref_last_event="",
        match_id=0,
        peer_match_id=0,
        stall_det=_DummyStall(),
        scores={"sword_a": 0, "shield_b": 0},
        clash_count=0,
        attacker="shield_b",
        defender="sword_a",
        streak=0,
        orbit_dir=1.0,
        feint_side=1.0,
        def_dodge_side=0.0,
        bash_until=-math.inf,
        last_clash_at=-math.inf,
        _sync_counter_seq=0,
        smoothed_vel=STOP,
        escape_until=-math.inf,
        _last_arms=None,
        combo_name="pierce_lunge",
        combo_idx=0,
        combo_step_since=0.0,
        _master_aim_ready=False,
        dynamic_strike_pose="",
        _in_pursuit=False,
        _reset_target_s=0.95,
        _ref_clash_seq=0,
        _applied_ref_clash_seq=0,
        _ref_last_winner="",
        _ref_last_was_block=False,
        impact_count=0,
        last_impact_at=-math.inf,
        peer_impact_at=-math.inf,
        countdown_end=0.0,
    )
    a_eng._apply_auto_loop_flag = lambda en, n: OnboardDuelEngine._apply_auto_loop_flag(a_eng, en, n)
    a_eng._udp_send = lambda pkt, broadcast=False: sent_udp.append(pkt)
    a_eng._compute_local_reloc_modes = lambda req_id: relocs.append(req_id)
    a_eng._arms_ready = lambda: True
    a_eng._get_poses = lambda: {"sword_a": (1.0, 1.5, 0.0), "shield_b": (1.5, 1.5, math.pi)}
    a_eng._begin_master_countdown = lambda now, auto_loop, event_text: OnboardDuelEngine._begin_master_countdown(
        a_eng, now, auto_loop=auto_loop, event_text=event_text
    )

    # 1) IDLE 状态下开启自动循环，应设定短启动倒计时并返回提示 message
    res = OnboardDuelEngine.set_auto_loop(a_eng, True)
    assert res["auto_loop_enabled"] is True
    assert "message" in res and "自动循环" in res["message"]
    assert a_eng._auto_loop_next_at > 0.0

    # 2) 拟合不足时自动触发重定位并给出明确等待提示，不直接卡死
    a_eng._auto_loop_next_at = 100.0
    OnboardDuelEngine._tick_master_auto_loop(a_eng, 100.5, local_ok=True, peer_ok=True)
    assert relocs == [1]
    assert "自动重定位" in a_eng._auto_loop_wait_reason

    # 3) 重定位完成后即使 AMCL 间距 0.50m、真实激光车距 0.70m（在 0.62~2.25m 内），也能自动进入 COUNTDOWN
    a_eng.fit_pct = 91.0
    OnboardDuelEngine._tick_master_auto_loop(a_eng, 101.0, local_ok=True, peer_ok=True)
    assert a_eng.phase == "COUNTDOWN"
    assert a_eng._auto_loop_launch is True

    # 4) 在 COUNTDOWN 时点击取消，应同时关闭 auto_loop_enabled，避免 1.5s 后又自动重启
    c_res = OnboardDuelEngine.trigger_cancel(a_eng)
    assert c_res["ok"] is True
    assert a_eng.phase == "IDLE"
    assert a_eng.auto_loop_enabled is False
    assert any(p.get("t") == "auto_loop" and p.get("enabled") is False for p in sent_udp)

    # 5) B 车在 FINISHED 态下（mid <= match_id）依然应同步到 A 车的 auto_loop 倒计时与等待原因
    b_eng = SimpleNamespace(
        match_id=12345,
        phase="FINISHED",
        auto_loop_enabled=False,
        _peer_auto_loop_rem_s=0.0,
        _auto_loop_wait_reason="",
        bridge_fault=False,
        duel_online=True,
    )
    OnboardDuelEngine._apply_master_match(
        b_eng,
        {"match_id": 12345, "phase": "FINISHED", "al": True, "al_rem": 18.5, "al_w": "等待清空"},
        102.0,
    )
    assert b_eng.auto_loop_enabled is True
    assert b_eng._peer_auto_loop_rem_s == 18.5
    assert b_eng._auto_loop_wait_reason == "等待清空"


def test_reloc_prevents_90deg_symmetry_flip_and_keeps_heading():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    import threading
    from types import SimpleNamespace
    import numpy as np
    import alohamini_duel.auto_localize as al
    import alohamini_duel.onboard_duel as od
    from alohamini_duel.onboard_duel import OnboardDuelEngine

    # 构造 3x3m 地图网格：内场均设为非墙区 (wall_dist_m = 1.0)
    map_data = {
        "ox": 0.0,
        "oy": 0.0,
        "res": 0.05,
        "w": 60,
        "h": 60,
        "wall_dist_m": np.full((60, 60), 1.0, dtype=np.float32),
    }
    dummy_arena = SimpleNamespace(starts={"sword_a": (1.0, 1.5, 0.0), "shield_b": (2.2, 1.5, math.pi)})
    # 两车相距 1.10m 正面对峙，机体系前方 +x=1.10m 处各有 6 个雷达点打中对方车体
    pts_a = (np.full(6, 1.10, dtype=np.float32), np.linspace(-0.08, 0.08, 6, dtype=np.float32))
    pts_b = (np.full(6, 1.10, dtype=np.float32), np.linspace(-0.08, 0.08, 6, dtype=np.float32))

    true_a = (1.10, 1.50, 0.0)
    true_b = (2.20, 1.50, math.pi)
    # 中心旋转 -90° 的对称镜像模态，且故意给镜像 A 的墙面分比真实解高 +0.03
    rot90_a = (1.50, 1.90, -math.pi / 2.0)
    rot90_b = (1.50, 0.80, math.pi / 2.0)

    # 1) 有先验位姿时：即使 -90° 镜像墙面分更高 (+0.03)，也不得跳偏 90°
    pa, pb, hab, hba, _, _ = al.select_consistent_pair(
        dummy_arena,
        map_data,
        [(0.95, *rot90_a), (0.92, *true_a)],
        [(0.95, *rot90_b), (0.92, *true_b)],
        pts_a,
        pts_b,
        prev_poses={"sword_a": (1.08, 1.51, 0.02), "shield_b": (2.18, 1.49, math.pi - 0.03)},
    )
    assert abs(pa[2] - 0.0) < 0.05
    assert abs(abs(pb[2]) - math.pi) < 0.05

    # 2) 无先验冷启动时：双向互见解 (hab>=2, hba>=2) 必须战胜单侧 0 命中的旋转镜像解
    blind_b = (2.20, 2.20, math.pi / 2.0)  # A 朝 +x 看不到在 (2.2, 2.2) 的 B
    pa2, pb2, hab2, hba2, _, _ = al.select_consistent_pair(
        dummy_arena,
        map_data,
        [(0.93, *true_a)],
        [(0.96, *blind_b), (0.91, *true_b)],
        pts_a,
        pts_b,
        prev_poses=None,
    )
    assert hab2 >= 2 and hba2 >= 2
    assert math.dist(pb2[:2], true_b[:2]) < 0.05

    # 3) _try_solve_reloc 在静默与手动模式下的防呆表现
    published = []
    sent_udp = []
    captured_prev = []

    eng = SimpleNamespace(
        lock=threading.Lock(),
        robot_id="sword_a",
        peer_id="shield_b",
        is_master=True,
        map_free=False,
        phase="FINISHED",
        local_ready=False,
        fit_pct=78.0,
        peer_fit_pct=88.0,
        local_pose=(1.10, 1.50, 0.0),
        peer_pose_ros=None,
        peer_pose_ros_at=-math.inf,
        peer_pose_udp=(2.20, 1.50, math.pi),
        _lidar_peer_at=time.monotonic(),
        _lidar_peer_dist=1.10,
        _lidar_peer_bearing=0.0,
        arena=dummy_arena,
        map_data=map_data,
        _reloc_done_id=0,
        _reloc_is_silent=True,
        _reloc_local_data=(1, [], pts_a),
        _reloc_peer_data=(1, [], pts_b),
        _last_fit_at=-math.inf,
        _reloc_msg="",
        last_event="",
    )
    eng._get_poses = lambda: OnboardDuelEngine._get_poses(eng)
    eng._publish_initial_pose = lambda p: published.append(p)
    eng._udp_send = lambda pkt, broadcast=False: sent_udp.append(pkt)

    orig_sel = od.select_consistent_pair
    orig_fit = od.wall_fit_ratio
    try:
        od.wall_fit_ratio = lambda *a, **kw: 0.90

        # 3a) 静默重定位传入 prev_poses，且当返回 90° 朝向跳变解时拦截并保留原位姿
        def _sel_jump90(*args, **kwargs):
            captured_prev.append(kwargs.get("prev_poses"))
            return ((1.50, 1.50, -math.pi / 2.0), (1.50, 0.50, math.pi / 2.0), 5, 5, 0.9, 0.9)

        od.select_consistent_pair = _sel_jump90
        OnboardDuelEngine._try_solve_reloc(eng, 1)
        assert captured_prev[-1] is not None and "sword_a" in captured_prev[-1]
        assert eng._reloc_done_id == 1
        assert published == [] and sent_udp == []
        assert eng.local_pose == (1.10, 1.50, 0.0)
        assert "朝向跳变" in eng.last_event

        # 3b) 静默重定位互见点数不足 (<2) 时同样拦截
        eng._reloc_local_data = (2, [], pts_a)
        eng._reloc_peer_data = (2, [], pts_b)
        od.select_consistent_pair = lambda *a, **kw: ((1.12, 1.50, 0.05), (2.20, 1.50, math.pi), 1, 6, 0.9, 0.9)
        OnboardDuelEngine._try_solve_reloc(eng, 2)
        assert eng._reloc_done_id == 2
        assert published == [] and sent_udp == []
        assert "互见不足" in eng.last_event

        # 3c) 手动 360° 重定位 (_reloc_is_silent=False) 应传 prev_poses=None 并允许 90° 纠偏
        eng._reloc_is_silent = False
        eng._reloc_local_data = (3, [], pts_a)
        eng._reloc_peer_data = (3, [], pts_b)
        od.select_consistent_pair = _sel_jump90
        OnboardDuelEngine._try_solve_reloc(eng, 3)
        assert captured_prev[-1] is None
        assert len(published) == 1
        assert len(sent_udp) == 5
        assert eng.local_pose == (1.50, 1.50, -math.pi / 2.0)
    finally:
        od.select_consistent_pair = orig_sel
        od.wall_fit_ratio = orig_fit

    # 4) 近距对峙真解 (sep = 0.777m < 旧阈值 0.80m) 不得被丢弃，必须击败 90° 错位解 (sep = 0.841m, hab=0)
    close_a = (1.445, 1.375, 0.13)
    close_b_true = (2.215, 1.480, -3.01)  # dist = 0.777m
    close_b_perp = (1.480, 2.215, -1.44)  # dist = 0.841m, A看B=0
    pts_ca = (np.full(6, 0.78, dtype=np.float32), np.linspace(-0.08, 0.08, 6, dtype=np.float32))
    pts_cb = (np.full(6, 0.78, dtype=np.float32), np.linspace(-0.08, 0.08, 6, dtype=np.float32))
    c_pa, c_pb, c_hab, c_hba, _, _ = al.select_consistent_pair(
        dummy_arena,
        map_data,
        [(0.64, *close_a)],
        [(0.77, *close_b_perp), (0.74, *close_b_true)],
        pts_ca,
        pts_cb,
        prev_poses=None,
    )
    assert c_hab >= 2 and c_hba >= 2
    assert math.dist(c_pb[:2], close_b_true[:2]) < 0.05


def test_arbiter_allows_close_rotation_and_lateral_footwork_while_blocking_approach(arena):
    arbiter = VelocityArbiter(arena, max_speed=0.20, max_yaw_speed=0.82, base_radius=0.37, lookahead=0.20)
    arbiter.enable(True)
    pose_a = (1.45, 1.4, 0.0)
    # d_start = 0.84m (>= 2*0.37=0.74m)，处于动态安全球之内，即使心跳确认延迟 1.2s 也不得冻住转向和侧移
    peer_close = PeerState("会话", 1, (1.45, 2.24, -math.pi / 2), 0.8, 0.8)

    rot = BodyVelocity(0.0, 0.0, 0.6)
    arbiter.submit("duel", rot, 2.0)
    assert arbiter.select(pose_a, peer_close, 2.0) == rot

    sidestep = BodyVelocity(0.15, 0.0, 0.0)
    arbiter.submit("duel", sidestep, 2.0)
    assert arbiter.select(pose_a, peer_close, 2.0) == sidestep

    approach = BodyVelocity(0.0, 0.15, 0.0)
    arbiter.submit("duel", approach, 2.0)
    assert arbiter.select(pose_a, peer_close, 2.0) == STOP

    # 真正跌破物理底线 2*base_radius (0.70 < 0.74) 时，侧移也必须被拦截，仅放行明确拉大间距的后退
    peer_too_close = PeerState("会话", 1, (1.45, 2.10, -math.pi / 2), 0.8, 0.8)
    arbiter.submit("duel", sidestep, 2.0)
    assert arbiter.select(pose_a, peer_too_close, 2.0) == STOP

    retreat = BodyVelocity(0.0, -0.12, 0.0)
    arbiter.submit("duel", retreat, 2.0)
    assert arbiter.select(pose_a, peer_too_close, 2.0) == retreat
