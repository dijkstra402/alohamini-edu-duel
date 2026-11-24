"""启动两辆仿真车、共享世界及选定的回合程序。"""

import os
import uuid
from ipaddress import IPv4Address
from pathlib import Path

from alohamini_duel.arena import ROBOT_IDS
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def _nodes(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    arena, map_file = (str(Path(value(key)).expanduser().resolve()) for key in ("arena", "map"))
    domains = value("domain_a"), value("domain_b")
    ports = value("port_a"), value("port_b")
    if any(not 0 <= int(domain) <= 101 for domain in domains) or len(set(map(int, domains))) != 2:
        raise ValueError("两辆仿真车需要不同的 ROS 域编号，范围为 0 至 101")
    if any(not 1024 <= int(port) <= 65535 for port in ports) or len(set(map(int, ports))) != 2:
        raise ValueError("两辆仿真车需要不同的 UDP 端口，范围为 1024 至 65535")
    peers = (value("peer_port_a") or ports[1], value("peer_port_b") or ports[0])
    if any(not 1024 <= int(port) <= 65535 for port in peers):
        raise ValueError("仿真对端 UDP 端口必须在 1024 至 65535")
    rounds = int(value("autonomous_rounds"))
    distributed = value("distributed_autonomy").lower() == "true"
    report = value("autonomous_report")
    hybrid_report = value("hybrid_report")
    hybrid_preflight = value("hybrid_preflight_only").lower() == "true"
    inject_disconnect = value("hybrid_inject_disconnect").lower() == "true"
    if rounds < 0 or (rounds and (
        not report or value("use_nav2").lower() != "false" or value("start_base_b").lower() != "true"
    )):
        raise ValueError("自主回合需要非负回合数，启用时须提供报告路径、启动双底盘并关闭 Nav2")
    if distributed and not rounds:
        raise ValueError("分车执行需要启用自主回合")
    if ((inject_disconnect or hybrid_preflight) and not hybrid_report) or (hybrid_report and (
        rounds or peers != (ports[1], ports[0]) or value("use_nav2").lower() != "false"
        or value("start_base_b").lower() != "true" or (hybrid_preflight and inject_disconnect)
    )):
        raise ValueError("混合联调使用独立回环端口、只启动 B 车仲裁并关闭 Nav2，静态预检不能注入断联")
    loopback = IPv4Address(value("hybrid_loopback_ip") if hybrid_report else "127.0.0.1")
    if not loopback.is_loopback:
        raise ValueError("混合联调只允许使用 IPv4 回环地址")
    cyclone_config = Path(get_package_share_directory("alohamini_duel"))
    local_env = {
        "ROS_LOCALHOST_ONLY": "1",
        "CYCLONEDDS_URI": os.environ.get("CYCLONEDDS_URI")
        or (cyclone_config / "config/cyclonedds_sim.xml").read_text(encoding="utf-8"),
    }
    world = Node(
        package="alohamini_duel",
        executable="shared_duel_sim",
        arguments=[
            "--arena", arena, "--map", map_file, "--domains", *domains,
            *(["--lidar-from-map"] if value("lidar_from_map").lower() == "true" else []),
        ],
        additional_env=local_env,
        output="screen",
    )
    players = []
    if distributed:
        run_id = uuid.uuid4().hex
        shared_args = ["--arena", arena, "--map", map_file, "--run-id", run_id]
        round_program = Node(
            package="alohamini_duel", executable="duel_sim_conductor",
            arguments=[
                *shared_args, "--domains", *domains, "--rounds", str(rounds),
                "--report", str(Path(report).expanduser().resolve()),
            ],
            additional_env=local_env | {"ROS_DOMAIN_ID": domains[1]}, output="screen",
        )
        players = [
            Node(
                package="alohamini_duel", executable="duel_sim_player",
                arguments=[*shared_args, "--robot", robot, "--domain", domain],
                additional_env=local_env | {"ROS_DOMAIN_ID": domain}, output="screen",
            )
            for robot, domain in zip(ROBOT_IDS, domains, strict=True)
        ]
    elif hybrid_report:
        round_program = Node(
            package="alohamini_duel",
            executable="duel_hybrid",
            arguments=[
                "--arena", arena, "--map", map_file, "--simulation", "--domain", domains[1],
                "--port-a", ports[0], "--port-b", ports[1],
                "--loopback-ip", str(loopback),
                "--report", str(Path(hybrid_report).expanduser().resolve()),
                *(["--preflight-only"] if hybrid_preflight else []),
                *(["--inject-disconnect"] if inject_disconnect else []),
            ],
            additional_env=local_env,
            output="screen",
        )
    else:
        round_program = Node(
            package="alohamini_duel",
            executable="duel_autonomous_sim" if rounds else "duel_referee",
            arguments=[
                "--arena", arena, "--map", map_file, "--domains", *domains,
                *(["--rounds", str(rounds), "--report", str(Path(report).expanduser().resolve())] if rounds else []),
            ],
            additional_env=local_env,
            output="screen",
        )
    vehicles = [
        ExecuteProcess(
            cmd=[
                "ros2", "launch", "alohamini_duel", "duel_vehicle_sim.launch.py",
                f"robot_id:={robot_id}", f"arena:={arena}", f"map:={map_file}",
                f"bind_ip:={loopback}", f"bind_port:={ports[index]}",
                f"peer_ip:={loopback}", f"peer_port:={peers[index]}",
                f"start_base:={'true' if index == 0 else value('start_base_b')}",
                f"use_nav2:={value('use_nav2')}",
                f"radar_diagnostics:={value('radar_diagnostics')}",
                f"lidar_from_map:={value('lidar_from_map')}",
                f"use_rviz:={value('use_rviz')}",
            ],
            name=f"duel_{robot_id}",
            additional_env=local_env | {"ROS_DOMAIN_ID": domains[index]},
            output="screen",
        )
        for index, robot_id in enumerate(ROBOT_IDS)
        if not hybrid_report or index == 1
    ]
    processes = (world, round_program, *players, *vehicles)
    return [
        *[
            RegisterEventHandler(
                OnProcessExit(
                    target_action=process,
                    on_exit=[EmitEvent(event=Shutdown(reason="双车仿真组件已退出"))],
                )
            )
            for process in processes
        ],
        *processes,
    ]


def generate_launch_description():
    config = Path(get_package_share_directory("alohamini_duel")) / "config"
    defaults = {
        "arena": str(config / "arena_example.yaml"),
        "map": str(config / "duel_arena_map.yaml"),
        "domain_a": "45",
        "domain_b": "46",
        "port_a": "5588",
        "port_b": "5589",
        "peer_port_a": "",
        "peer_port_b": "",
        "start_base_b": "true",
        "use_rviz": "false",
        "use_nav2": "false",
        "radar_diagnostics": "false",
        "lidar_from_map": "false",
        "autonomous_rounds": "0",
        "distributed_autonomy": "false",
        "autonomous_report": "",
        "hybrid_report": "",
        "hybrid_loopback_ip": "127.0.0.1",
        "hybrid_preflight_only": "false",
        "hybrid_inject_disconnect": "false",
    }
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
            OpaqueFunction(function=_nodes),
        ]
    )
