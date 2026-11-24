"""验证安装后的一键验收入口与落盘报告。"""

import fcntl
import json
import math
import os
import re
import shutil
import signal
import subprocess
import tempfile
import time
from contextlib import ExitStack
from functools import partial
from pathlib import Path

import pytest


@pytest.fixture
def duel_package_lookup():
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        get_package_prefix("alohamini_duel")
        get_package_prefix("rmw_cyclonedds_cpp")
    except PackageNotFoundError:
        pytest.skip("需要已构建并加载的双车仿真依赖")
    if not shutil.which("ros2"):
        pytest.skip("需要 ROS 2 命令行入口")
    return get_package_prefix


@pytest.mark.parametrize("distributed", [False, True])
def test_autonomous_rounds_without_referee(tmp_path, duel_package_lookup, distributed):
    report_path = tmp_path / "report.json"
    command = [
        "ros2", "launch", "alohamini_duel", "duel_sim.launch.py",
        "domain_a:=77", "domain_b:=78", "port_a:=5777", "port_b:=5778",
        "autonomous_rounds:=4", f"autonomous_report:={report_path}",
        f"distributed_autonomy:={str(distributed).lower()}",
        *(["lidar_from_map:=true"] if distributed else []),
    ]
    result = subprocess.run(command, text=True, capture_output=True, timeout=100)
    assert result.returncode == 0 and report_path.exists(), result.stdout + result.stderr
    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report["通过"], (report, result.stdout, result.stderr)
    assert report["双车停稳并禁用"]
    assert report["最小中心距_m"] > 0.90
    assert report["配对真值帧数"] > 50
    assert all(
        counters["墙箱回退"] == counters["双车回退"] == 0
        for counters in report["碰撞回退"].values()
    )
    assert "duel_referee" not in result.stdout + result.stderr
    rounds = report["完成回合"]
    assert [item["回合"] for item in rounds] == [1, 2, 3, 4]
    assert [item["道具交互"] for item in rounds] == ["格挡", "落空", "主动让开", "落空"]
    for item in rounds:
        assert min(item["位移_m"].values()) > 0.05
        assert max(item["到位与目标偏差_m"].values()) < 0.10
        if distributed:
            assert max(item["到位与目标偏差_m"].values()) < 0.035
            assert max(item["退回与起点偏差_m"].values()) < 0.035
            assert item["已确认本轮回位停稳"] == ["sword_a", "shield_b"]
    if distributed:
        assert report["模式"] == "B侧协调、分车执行仿真"
        players = re.findall(r"\[duel_sim_player-\d+\]: process started with pid \[(\d+)\]", result.stdout)
        assert len(set(players)) == 2
        assert report["名义外廓最小墙边余量_m"] >= 0.05
    events = report["阶段记录"]
    phases = ["走位", "停稳公开选择", "虚拟道具交互", "拉开", "完成"]
    assert [(item["回合"], item["阶段"]) for item in events if item["阶段"] in phases] == [
        (number, phase) for number in range(1, 5) for phase in phases
    ]
    assert [
        (item["结果"], item["虚拟接触"])
        for item in events if item["阶段"] == "虚拟道具交互"
    ] == [("格挡", True), ("落空", False), ("主动让开", False), ("落空", False)]
    assert all(item["双车已禁用"] is True for item in events if item["阶段"] == "虚拟道具交互")
    assert all(item["虚拟接触"] is False for item in events if item["阶段"] == "拉开")
    assert [item["选择"] for item in events if "选择" in item] == [
        {"sword_a": "左", "shield_b": "左"},
        {"sword_a": "右", "shield_b": "左"},
        {"sword_a": "右", "shield_b": "让开"},
        {"sword_a": "左", "shield_b": "右"},
    ]


def test_hybrid_preflight_only_with_alternate_loopback(tmp_path, duel_package_lookup):
    report_path = tmp_path / "report.json"
    process = subprocess.run(
        ["ros2", "launch", "alohamini_duel", "duel_sim.launch.py",
         "domain_a:=77", "domain_b:=78", "port_a:=5777", "port_b:=5778",
         f"hybrid_report:={report_path}", "hybrid_preflight_only:=true", "hybrid_loopback_ip:=127.0.0.2"],
        capture_output=True, text=True, timeout=65,
    )
    assert process.returncode == 0 and report_path.is_file(), process.stdout + process.stderr
    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report["通过"], (report, process.stdout[-6000:], process.stderr)
    assert report["仅静态预检"] and report["虚拟A回环地址"] == "127.0.0.2"
    assert report["B车静态预检"]["检查"]["双向心跳"]
    assert report["B车静态预检"]["检查"]["仲裁未使能"]
    assert report["B车前向路线净空"] and report["B车停稳并禁用"]
    assert report["阶段记录"] == report["完成回合"] == []


def test_hybrid_simulation_completes_rounds_and_stops_on_disconnect(tmp_path, duel_package_lookup):
    report_path = tmp_path / "report.json"
    process = subprocess.run(
        ["ros2", "launch", "alohamini_duel", "duel_sim.launch.py",
         "domain_a:=77", "domain_b:=78", "port_a:=5777", "port_b:=5778",
         f"hybrid_report:={report_path}", "hybrid_inject_disconnect:=true"],
        capture_output=True, text=True, timeout=85,
    )
    assert process.returncode == 0 and report_path.is_file(), process.stdout + process.stderr
    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report["通过"], (report, process.stdout[-6000:], process.stderr)
    assert "duel_sword_a" not in process.stdout
    assert "duel_referee" not in process.stdout
    assert all(report["B车静态预检"]["检查"].values())
    assert report["B车停稳并禁用"]
    rounds = report["完成回合"]
    assert [(item["回合"], item["结果"]) for item in rounds] == [
        (1, "格挡"), (2, "落空"), (3, "主动让开"), (4, "落空"),
    ]
    assert rounds[2]["B车运动"] is None
    assert all(
        0 < item["B车运动"]["零速到首帧静止_s"] <= 0.50
        for item in (rounds[0], rounds[1], rounds[3])
    )
    assert [(item["回合"], item["阶段"]) for item in report["阶段记录"]] == [
        (number, phase) for number in range(1, 5) for phase in ("走位", "虚拟道具交互", "完成")
    ]
    fault = report["隔离仿真断联"]
    assert fault["双车"]["shield_b"]["故障前轮速显示运动"]
    assert fault["记录完整"] and fault["安全出口已归零"] and fault["仲裁已撤权"]
    assert fault["可用于0.5秒验收"] and fault["0.5秒内停稳"]
    assert 0 < fault["最迟轮速停稳_s"] <= 0.50


@pytest.mark.parametrize("process_name", ["duel_sim_conductor", "duel_sim_player"])
def test_distributed_players_stop_when_round_process_stalls(
    tmp_path, duel_package_lookup, monkeypatch, process_name,
):
    from alohamini_duel.acceptance import stop_process
    from alohamini_duel.arena import ROBOT_IDS
    from alohamini_duel.fault_event import STOP_DEADLINE_S
    from alohamini_duel.peer_sync import LINK_STOP_TIMEOUT
    from alohamini_duel.ros_domains import attach_domain
    from alohamini_duel.sim_evidence import GroundStop
    from alohamini_duel.status import wheel_is_stationary
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from rclpy.node import Node

    config = Path(get_package_share_directory("alohamini_duel")) / "config/cyclonedds_sim.xml"
    monkeypatch.setenv("CYCLONEDDS_URI", config.read_text(encoding="utf-8"))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    report_path, log_path = tmp_path / "report.json", tmp_path / "duel_sim.log"
    command = [
        "ros2", "launch", "alohamini_duel", "duel_sim.launch.py",
        "domain_a:=77", "domain_b:=78", "port_a:=5777", "port_b:=5778",
        "autonomous_rounds:=1", f"autonomous_report:={report_path}",
        "distributed_autonomy:=true", "lidar_from_map:=true",
    ]
    moving = {}
    stops = {}

    def observe(robot, message):
        speed_stopped = wheel_is_stationary(message.twist.twist)
        now = time.monotonic_ns()
        moving[robot] = 0 if speed_stopped else now
        if robot in stops:
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            stops[robot].observe(stamp, now, speed_stopped)

    with log_path.open("w", encoding="utf-8") as log, ExitStack() as resources:
        launch = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        resources.callback(stop_process, launch)
        observers = [attach_domain(
            resources, domain, lambda ctx: Node("duel_test_wheel_observer", context=ctx),
        ) for domain in (77, 78)]
        for robot, (node, _) in zip(ROBOT_IDS, observers, strict=True):
            node.create_subscription(
                TwistWithCovarianceStamped, "/wheel/twist",
                partial(observe, robot), 1,
            )

        def spin():
            for _, executor in observers:
                executor.spin_once(timeout_sec=0.005)

        until = time.monotonic() + 40.0
        while launch.poll() is None and time.monotonic() < until:
            spin()
            now = time.monotonic_ns()
            if all(0 < now - moving.get(robot, 0) < 100_000_000 for robot in ROBOT_IDS):
                break
        else:
            pytest.fail(log_path.read_text(encoding="utf-8"))
        launch_log = log_path.read_text(encoding="utf-8")
        match = re.search(rf"\[{process_name}-\d+\]: process started with pid \[(\d+)\]", launch_log)
        assert match, launch_log
        process_pid = int(match[1])
        os.kill(process_pid, signal.SIGSTOP)
        try:
            injected = time.monotonic_ns()
            stops.update((robot, GroundStop(injected)) for robot in ROBOT_IDS)
            until = time.monotonic() + 1.0
            while time.monotonic() < until and not all(x.confirmed_s is not None for x in stops.values()):
                spin()
            timings = {robot: sample.stopped_s for robot, sample in stops.items()}
            (tmp_path / "回合进程停顿停车时间.json").write_text(
                json.dumps(timings, ensure_ascii=False), encoding="utf-8",
            )
            assert all(t is not None and 0 < t <= STOP_DEADLINE_S for t in timings.values()), timings
            assert time.monotonic_ns() - injected >= int(LINK_STOP_TIMEOUT * 1e9)
        finally:
            os.kill(process_pid, signal.SIGCONT)
        assert launch.wait(timeout=50) == 0

    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report["通过"] and report["双车停稳并禁用"], report
    phases = [x["阶段"] for x in report["阶段记录"]]
    assert phases.count("保护暂停") == phases.count("保护恢复") >= 1
    assert phases.count("虚拟道具交互") == phases.count("完成") == 1


@pytest.mark.parametrize(("interrupted_phase", "index", "distributed"), [
    ("走位", 1, False), ("虚拟道具交互", None, False), ("走位", 1, True),
])
def test_autonomous_round_resumes_after_heartbeat_process_pause(
    tmp_path, duel_package_lookup, interrupted_phase, index, distributed,
):
    from alohamini_duel.acceptance import stop_process
    from alohamini_duel.peer_sync import LINK_STOP_TIMEOUT

    report_path = tmp_path / "report.json"
    log_path = tmp_path / "duel_sim.log"
    command = [
        "ros2", "launch", "alohamini_duel", "duel_sim.launch.py",
        "domain_a:=77", "domain_b:=78", "port_a:=5777", "port_b:=5778",
        "autonomous_rounds:=1", f"autonomous_report:={report_path}",
        f"distributed_autonomy:={str(distributed).lower()}",
        *(["lidar_from_map:=true"] if distributed else []),
    ]
    with log_path.open("w", encoding="utf-8") as log, ExitStack() as resources:
        launch = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        resources.callback(stop_process, launch)
        deadline = time.monotonic() + 40
        while launch.poll() is None and time.monotonic() < deadline:
            output = log_path.read_text(encoding="utf-8")
            if f'"阶段": "{interrupted_phase}"' in output:
                break
            time.sleep(0.03)
        else:
            pytest.fail(log_path.read_text(encoding="utf-8"))
        pids = [
            int(pid) for pid in re.findall(r"\[duel_base-\d+\]: process started with pid \[(\d+)\]", output)
        ]
        assert len(pids) == 2
        paused = []
        try:
            for pid in pids:
                os.kill(pid, signal.SIGSTOP)
                paused.append(pid)
            time.sleep(2 * LINK_STOP_TIMEOUT)
        finally:
            for pid in paused:
                os.kill(pid, signal.SIGCONT)
        assert launch.wait(timeout=50) == 0

    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report["通过"], report
    assert report["双车停稳并禁用"]
    assert len(report["完成回合"]) == 1
    assert report["完成回合"][0]["道具交互"] == "格挡"
    assert "双向心跳失效，输出零速" in log_path.read_text(encoding="utf-8")
    expected = ["走位", "停稳公开选择", "虚拟道具交互", "拉开", "完成"]
    events = [
        event for event in report["阶段记录"]
        if event.get("中断阶段", interrupted_phase) == interrupted_phase
    ]
    phases = [event["阶段"] for event in events]
    pair_count = phases.count("保护暂停")
    if index is None:
        assert phases == expected
        assert events[2]["双车已禁用"] is True
        return
    assert pair_count >= 1
    assert phases == expected[:index] + ["保护暂停", "保护恢复"] * pair_count + expected[index:]
    assert any(
        "双向心跳" in event["原因"] for event in events if event["阶段"] == "保护暂停"
    )
    assert all(
        event["重新使能前已停稳并禁用"] is True for event in events if event["阶段"] == "保护恢复"
    )


@pytest.mark.parametrize("use_nav2", [False, True])
def test_full_simulation_fault_and_recovery(tmp_path, use_nav2, duel_package_lookup):
    if use_nav2:
        from ament_index_python.packages import PackageNotFoundError

        try:
            duel_package_lookup("nav2_bt_navigator")
        except PackageNotFoundError:
            pytest.skip("需要已加载的 Nav2 导航包")

    output = tmp_path / "report"
    command = ["ros2", "run", "alohamini_duel", "duel_accept_sim", "--output", str(output)]
    if not use_nav2:
        command.append("--no-nav2")
    process = subprocess.run(command, capture_output=True, text=True, timeout=210, check=False)
    assert (output / "report.json").is_file(), process.stdout + process.stderr
    report = json.loads((output / "report.json").read_text(encoding="utf-8"))
    assert process.returncode == 0, (report, process.stderr)
    assert report["通过"]
    assert report["启用Nav2"] == use_nav2
    assert report["ROS域"] == [73, 74]
    checks = report["检查"]
    assert checks["只读预检与速度冲突检测"]
    preflight = checks["起点预检"]
    assert preflight["通过"] and len(preflight["场地指纹"]) == 64
    assert preflight["起点偏差限值"] == {"位置_m": 0.20, "朝向_deg": 20}
    for vehicle in preflight["双车"].values():
        assert vehicle["检查"]["起点位置偏差在限值内"]
        assert vehicle["检查"]["起点朝向偏差在限值内"]
        assert vehicle["检查"]["本车名义净空"]
        assert vehicle["检查"]["实时栅格元数据与地图文件一致"]
        assert vehicle["检查"]["地图服务器处于活动状态"]
        assert vehicle["检查"]["定位节点处于活动状态"]
        assert vehicle["距标定起点_m"] <= 0.20
        assert vehicle["起点朝向偏差_deg"] <= 20
    assert checks["断联停稳"]["记录完整"]
    marked = checks["断联停稳"]
    assert marked["通过"] and marked["0.5秒内停稳"] and marked["可用于0.5秒验收"]
    assert all(car["故障前轮速显示运动"] for car in marked["双车"].values())
    speeds = checks["故障前双车纵向速度_m_s"]
    threshold = 0.025 if use_nav2 else 0.05
    assert speeds["sword_a"] > threshold
    assert (-speeds["shield_b"] if use_nav2 else speeds["shield_b"]) > threshold
    assert marked["故障标记"]["来源"] == "仿真 UDP 转发器双向断开"
    marker = json.loads((output / "stop_watch_event.json").read_text(encoding="utf-8"))
    assert marked["故障标记"]["单调时间_ns"] == marker["triggered_ns"]
    for observed in marked["双车"].values():
        assert 0 <= observed["故障到轮速停稳_s"] <= 0.5
        assert observed["故障到停稳确认_s"] >= observed["故障到轮速停稳_s"]
    timed = checks["故障注入到停稳"]
    assert set(timed["双车停稳_s"]) == {"sword_a", "shield_b"}
    assert timed["最迟停稳_s"] == max(timed["双车停稳_s"].values())
    assert timed["最迟停稳_s"] <= 0.5
    assert timed["0.5秒内停稳"]
    assert all(0 < value <= 0.5 for value in timed["双车检测断联_s"].values())
    assert checks["断联时雷达仍更新"]
    assert checks["重连"]
    assert set(checks["重连后两路输入下保持禁用和零速"]) == {"73", "74"}
    assert all(count >= 3 for count in checks["重连后两路输入下保持禁用和零速"].values())
    assert checks["有序停机"]
    assert all(
        scan["background"] > 0 and 0 < scan["对端包络命中"] <= scan["unexpected"]
        for scan in checks["雷达差分"].values()
    )
    assert checks["电子判分"]["scores"] == {"sword_a": 0, "shield_b": int(use_nav2)}
    assert ("断联取消航点" in checks) == use_nav2
    assert ("固定航点终点" in checks) == use_nav2
    if use_nav2:
        assert 0 <= checks["固定航点平面误差_m"] <= 0.15
    if not use_nav2:
        faults = checks["扩展网络故障"]
        loss = faults["每三包丢一包"]
        assert loss["丢弃"] == loss["收到"] // 3 >= 10
        assert loss["收到"] == loss["丢弃"] + loss["转发"]
        delay = faults["单向延迟"]
        assert delay["延迟_s"] == 0.75
        assert delay["延迟转发"] >= 3
        assert all(0 < value <= 0.5 for value in delay["双车停稳_s"].values())
        assert delay["0.5秒内停稳"]
        restart = faults["对端底盘进程重启"]
        assert restart["新进程"] != restart["旧进程"]
        assert restart["新会话"] != restart["旧会话"]
        assert restart["重启后运动默认禁用"]
        assert restart["最迟停稳_s"] <= 0.5
        assert restart["0.5秒内停稳"]
        assert restart["双车检测断联_s"]["shield_b"] is None
    assert (output / "stop_watch.log").is_file()


def test_both_prescribed_routes_and_same_round(tmp_path, duel_package_lookup):
    from ament_index_python.packages import PackageNotFoundError

    try:
        duel_package_lookup("nav2_bt_navigator")
    except PackageNotFoundError:
        pytest.skip("需要已加载的 Nav2 导航包")
    output = tmp_path / "report"
    command = [
        "ros2", "run", "alohamini_duel", "duel_accept_sim", "--round", "--output", str(output),
    ]
    process = subprocess.run(command, capture_output=True, text=True, timeout=180, check=False)
    assert (output / "report.json").is_file(), process.stdout + process.stderr
    report = json.loads((output / "report.json").read_text(encoding="utf-8"))
    assert process.returncode == 0, (report, process.stderr)
    assert report["通过"] and report["双车绕箱场景"]
    checks = report["检查"]
    trace = checks["双车绕箱"]
    assert trace["墙和箱体净空通过"]
    assert trace["最小中心距_m"] > 0.9
    assert 0 < trace["最大采样间隔_s"] <= 0.20
    assert set(trace["碰撞计数"]) == {"sword_a", "shield_b"}
    for count in trace["碰撞计数"].values():
        assert count["墙箱回退"] == count["双车回退"] == 0
    assert all(
        scan["background"] > 0 and 0 < scan["对端包络命中"] <= scan["unexpected"]
        for scan in checks["雷达差分"].values()
    )
    assert all(len(path) == 2 for path in trace["航点"].values())
    assert all(
        0 <= visit["平面误差_m"] <= 0.15
        for path in trace["航点"].values() for visit in path
    )
    assert checks["电子判分"]["round"] == trace["回合"] + 1
    assert checks["电子判分"]["scores"] == {"sword_a": 0, "shield_b": 0}
    assert checks["电子判分"]["result"] == "双方未进入判分条件"
    assert checks["有序停机"]


def test_dual_domain_referee_scores_and_discards_partial_choice(
    tmp_path, monkeypatch, duel_package_lookup,
):
    from alohamini_duel.acceptance import stop_process
    from alohamini_duel.arena import ROBOT_IDS, Arena
    from alohamini_duel.ros_domains import attach_domain
    from rclpy.node import Node
    from std_msgs.msg import String

    config = Path(__file__).parents[1] / "config"
    arena_path, map_path = config / "arena_example.yaml", config / "duel_arena_map.yaml"
    arena = Arena.load(arena_path, map_path)
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    monkeypatch.setenv("CYCLONEDDS_URI", (config / "cyclonedds_sim.xml").read_text())
    domains = (81, 82)
    poses = [(1.0, 1.4, 0.0), (2.0, 1.4, math.pi)]
    online = [True, True]
    boards = {}
    zero = {robot: 0 for robot in ROBOT_IDS}
    facing_score = zero | {"sword_a": 1}
    side_score = zero | {"sword_a": 3}

    with ExitStack() as resources:
        log_path = tmp_path / "referee.log"
        log = resources.enter_context(log_path.open("w", encoding="utf-8"))
        process = subprocess.Popen(
            [
                "ros2", "run", "alohamini_duel", "duel_referee",
                "--arena", str(arena_path), "--map", str(map_path), "--domains", *map(str, domains),
            ],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        resources.callback(stop_process, process)
        endpoints = [
            attach_domain(
                resources, domain, lambda context: Node("duel_referee_test", context=context),
            )
            for domain in domains
        ]
        nodes, executors = zip(*endpoints, strict=True)
        statuses = [node.create_publisher(String, "/duel/local_status", 1) for node in nodes]
        choices = [node.create_publisher(String, "/duel/choice", 10) for node in nodes]
        for index, node in enumerate(nodes):
            node.create_subscription(
                String, "/duel/scoreboard",
                lambda message, slot=index: boards.update({slot: json.loads(message.data)}), 1,
            )
        seq = 0

        def wait_for(round_id, ready, pending, scores, messages=()):
            nonlocal seq
            deadline = time.monotonic() + 5
            expected = {"round": round_id, "ready": ready, "choices_pending": pending, "scores": scores}
            while time.monotonic() < deadline and process.poll() is None:
                seq += 1
                for index, (publisher, robot) in enumerate(zip(statuses, ROBOT_IDS, strict=True)):
                    publisher.publish(String(data=json.dumps({
                        "robot_id": robot, "arena_id": arena.fingerprint, "session_id": "回归",
                        "seq": seq, "pose": poses[index], "online": online[index],
                    })))
                for index, choice in messages:
                    choices[index].publish(String(data=choice))
                for executor in executors:
                    executor.spin_once(timeout_sec=0.02)
                if len(boards) == 2 and all(
                    all(board[key] == value for key, value in expected.items()) for board in boards.values()
                ):
                    return
            pytest.fail(f"未观察到裁判状态 {expected}。收到 {boards}。{log_path.read_text()}")

        wait_for(1, True, 0, zero)
        wait_for(2, True, 0, facing_score, ((0, "1:left"), (1, "1:left")))
        assert all(board["result"] == "A 车获得正向得分" for board in boards.values())

        online[1] = False
        wait_for(3, False, 0, facing_score)
        poses[1], online[1] = (2.0, 1.4, math.pi / 2), True
        wait_for(3, True, 0, facing_score)
        wait_for(4, True, 0, side_score, ((0, "3:left"), (1, "3:right")))
        assert all(board["result"] == "A 车获得侧向得分" for board in boards.values())

        wait_for(4, True, 1, side_score, ((0, "4:right"),))
        online[1] = False
        wait_for(5, False, 0, side_score)
        assert all(board["result"] == "联机中断，回合已暂停" for board in boards.values())
        poses[1], online[1] = (2.0, 1.4, math.pi), True
        wait_for(5, True, 0, side_score)
        wait_for(5, True, 1, side_score, ((0, "4:right"), (1, "5:left")))
        wait_for(6, True, 0, side_score | {"sword_a": 4}, ((0, "5:left"),))


def test_acceptance_rejects_simultaneous_runs_with_one_shared_domain(
    tmp_path, duel_package_lookup,
):
    domain_lock = Path(tempfile.gettempdir()) / "alohamini-duel-acceptance-74.lock"
    output = tmp_path / "report"
    command = [
        "ros2", "run", "alohamini_duel", "duel_accept_sim", "--no-nav2",
        "--output", str(output), "--domains", "75", "74",
    ]
    with domain_lock.open("a") as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        process = subprocess.run(command, capture_output=True, text=True, timeout=10, check=False)
    assert (output / "report.json").is_file(), process.stdout + process.stderr
    report = json.loads((output / "report.json").read_text(encoding="utf-8"))
    assert process.returncode == 1
    assert not report["通过"]
    assert report["失败原因"] == "ROS 域 74 已有双车验收在运行"
    assert not (output / "duel_sim.log").exists()


@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM])
def test_dual_domain_shutdown_waits_for_executor_loop(signum):
    pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_duel.ros_domains import watch_shutdown

    previous = signal.getsignal(signum)
    with ExitStack() as resources:
        requested = watch_shutdown(resources)
        assert not requested()
        signal.raise_signal(signum)
        assert requested()
    assert signal.getsignal(signum) == previous


@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM])
def test_single_domain_shutdown_preserves_inflight_ros_publication(signum):
    rclpy = pytest.importorskip("rclpy", reason="需要项目的 ROS 2 运行环境")
    from alohamini_duel.ros_domains import spin_until_shutdown
    from rclpy.node import Node
    from std_msgs.msg import String

    published = []

    def create_node():
        node = Node("duel_shutdown_test")
        publisher = node.create_publisher(String, "/duel/shutdown_test", 1)

        def publish_during_shutdown():
            signal.raise_signal(signum)
            publisher.publish(String(data="关停回调完成"))
            published.append(rclpy.ok())

        node.create_timer(0.02, publish_during_shutdown)
        return node

    spin_until_shutdown(create_node, [])
    assert published == [True]
    assert not rclpy.ok()


def test_dual_hw_rounds_simulation_completes_four_rounds(tmp_path, duel_package_lookup):
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory("alohamini_duel")) / "config"
    report_path = tmp_path / "dual_hw_sim_report.json"
    sim_log = tmp_path / "sim.log"
    sim_env = {k: v for k, v in os.environ.items() if k not in ("CYCLONEDDS_URI", "ROS_LOCALHOST_ONLY")}
    sim_env["ROS_LOCALHOST_ONLY"] = "1"
    sim_env["CYCLONEDDS_URI"] = (share / "cyclonedds_sim.xml").read_text(encoding="utf-8")
    with sim_log.open("w", encoding="utf-8") as log_file:
        sim = subprocess.Popen(
            [
                "ros2", "launch", "alohamini_duel", "duel_sim.launch.py",
                "domain_a:=77", "domain_b:=78", "port_a:=5777", "port_b:=5778",
            ],
            stdout=log_file, stderr=subprocess.STDOUT, env=sim_env,
        )
        try:
            runner = subprocess.run(
                [
                    "ros2", "run", "alohamini_duel", "duel_hw_rounds",
                    "--simulation",
                    "--arena", str(share / "arena_example.yaml"),
                    "--map", str(share / "duel_arena_map.yaml"),
                    "--domains", "77", "78",
                    "--rounds", "4",
                    "--report", str(report_path),
                ],
                capture_output=True, text=True, timeout=75, env=sim_env,
            )
        finally:
            sim.send_signal(signal.SIGINT)
            try:
                sim.wait(timeout=10)
            except subprocess.TimeoutExpired:
                sim.kill()
                sim.wait(timeout=5)
    assert runner.returncode == 0 and report_path.is_file(), (
        runner.stdout + runner.stderr + "\n---SIM LOG---\n" + sim_log.read_text(encoding="utf-8")[-4000:]
    )
    report = json.loads(report_path.read_text(encoding="utf-8"))
    assert report["通过"], report
    assert report["双车停稳并禁用"] is True
    assert report["最小中心距_m"] >= 0.95
    rounds = report["完成回合"]
    assert [r["回合"] for r in rounds] == [1, 2, 3, 4]
    assert [r["结果"] for r in rounds] == ["格挡", "落空", "主动让开", "落空"]
    assert rounds[2]["双车运动"]["shield_b"] is None
    assert rounds[2]["双车运动"]["sword_a"] is not None
    for idx in (0, 1, 3):
        for rid in ("sword_a", "shield_b"):
            assert rounds[idx]["双车运动"][rid]["定位位移_m"] > 0.01
            assert rounds[idx]["双车运动"][rid]["零速到首帧静止_s"] <= 0.50
