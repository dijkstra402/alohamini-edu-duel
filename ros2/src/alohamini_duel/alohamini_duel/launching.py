"""组合单车定位、碰撞监测和底盘通信。"""

from pathlib import Path

import yaml
from alohamini_navigation.launching import configured_file, include, model_config, navigation_nodes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

from .arena import BASE_RADIUS, ROBOT_IDS, Arena
from .cmd_vel_arbiter import COMMAND_TIMEOUT, LOOKAHEAD, MAX_SPEED, MAX_YAW_SPEED
from .peer_sync import LINK_STOP_TIMEOUT
from .status import MAX_SCAN_AGE, SCAN_TIMEOUT


def _nodes(context, *, simulation):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    robot_id = value("robot_id")
    if robot_id not in ROBOT_IDS:
        raise ValueError(f"robot_id 必须是 {ROBOT_IDS}")
    if not value("peer_ip"):
        raise ValueError("必须指定对端 PC 的地址")
    use_map = value("use_map").lower() == "true"
    sim_time = {"use_sim_time": simulation}
    runtime_extra = {}
    if value("collision_params"):
        runtime_extra["collision_params"] = value("collision_params")
    if value("ekf_params"):
        runtime_extra["ekf_params"] = value("ekf_params")
    runtime_node = include(
        "alohamini_navigation",
        "runtime.launch.py",
        robot_model="alohamini2edu",
        host=value("host"),
        start_sensors="false" if simulation else value("start_sensors"),
        use_rviz=value("use_rviz"),
        base_only="true" if simulation else value("base_only"),
        runtime_mode="simulation" if simulation else "hardware",
        command_timeout_sec="" if simulation else str(COMMAND_TIMEOUT),
        use_sim_time=str(simulation).lower(),
        **runtime_extra,
    )
    radar_nodes = (
        [
            Node(
                package="alohamini_duel",
                executable="duel_radar",
                parameters=[sim_time],
                output="screen",
            )
        ]
        if value("radar_diagnostics").lower() == "true"
        else []
    )
    if not use_map:
        return [runtime_node, *radar_nodes]

    map_path = Path(value("map")).expanduser().resolve()
    arena_path = Path(value("arena")).expanduser().resolve()
    if not map_path.is_file() or map_path.suffix not in (".yaml", ".yml"):
        raise ValueError("map 必须指向双车共用的地图 YAML 文件")
    arena = Arena.load(arena_path, map_path)
    x, y, yaw = arena.starts[robot_id]
    nav2_params = value("nav2_params") if not simulation else ""
    params, cleanup = configured_file(nav2_params or model_config("alohamini2edu", "nav2"), "nav2")
    configured = ParameterFile(params, allow_substs=True)
    nav_enabled = value("use_nav2").lower() == "true"
    amcl_sensor_parameters = {}
    if simulation and value("lidar_from_map").lower() == "true":
        # 占用格生成的回波误差来自栅格化，按地图分辨率设定匹配尺度。
        amcl_sensor_parameters["sigma_hit"] = float(yaml.safe_load(map_path.read_bytes())["resolution"])
    return [
        cleanup,
        runtime_node,
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            parameters=[configured, sim_time, {"yaml_filename": str(map_path)}],
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            parameters=[
                configured,
                sim_time,
                {
                    "set_initial_pose": True,
                    "laser_model_type": "likelihood_field_prob",
                    "do_beamskip": True,
                    "initial_pose.x": float(x),
                    "initial_pose.y": float(y),
                    "initial_pose.yaw": float(yaw),
                    **amcl_sensor_parameters,
                },
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            parameters=[sim_time, {"autostart": True, "node_names": ["map_server", "amcl"]}],
        ),
        *(
            [
                Node(
                    package="alohamini_duel",
                    executable="duel_base",
                    name="alohamini_duel_base",
                    parameters=[
                        sim_time,
                        {
                            "simulation_controls": simulation,
                            "referee_status": value("referee_status").lower() == "true",
                            "robot_id": robot_id,
                            "arena": str(arena_path),
                            "map": str(map_path),
                            "bind_ip": value("bind_ip"),
                            "bind_port": int(value("bind_port")),
                            "peer_ip": value("peer_ip"),
                            "peer_port": int(value("peer_port")),
                            "max_speed": float(value("max_speed")),
                            "max_yaw_speed": float(value("max_yaw_speed")),
                            "base_radius": float(value("base_radius")),
                            "lookahead": float(value("lookahead")),
                            "scan_timeout": float(value("scan_timeout")),
                            "max_scan_age": float(value("max_scan_age")),
                            "link_timeout": float(value("link_timeout")),
                        }
                    ],
                    output="screen",
                )
            ]
            if value("start_base").lower() == "true"
            else []
        ),
        *(
            navigation_nodes(
                configured, simulation, cmd_vel_out="/cmd_vel_nav_out",
                waypoint_follower=False,
            )
            if nav_enabled
            else []
        ),
        *radar_nodes,
    ]


def vehicle_launch(*, simulation):
    host_argument = (
        DeclareLaunchArgument("host", default_value="127.0.0.1")
        if simulation
        else DeclareLaunchArgument("host")
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_id"),
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("arena", default_value=""),
            DeclareLaunchArgument("use_map", default_value="true"),
            host_argument,
            DeclareLaunchArgument("peer_ip"),
            DeclareLaunchArgument("bind_ip", default_value="0.0.0.0"),
            DeclareLaunchArgument("bind_port", default_value="5588"),
            DeclareLaunchArgument("peer_port", default_value="5588"),
            DeclareLaunchArgument("start_sensors", default_value="false"),
            DeclareLaunchArgument("referee_status", default_value=str(simulation).lower()),
            DeclareLaunchArgument("use_nav2", default_value="false"),
            DeclareLaunchArgument("radar_diagnostics", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("base_only", default_value="true"),
            DeclareLaunchArgument("collision_params", default_value=""),
            DeclareLaunchArgument("ekf_params", default_value=""),
            DeclareLaunchArgument("max_speed", default_value=str(MAX_SPEED)),
            DeclareLaunchArgument("max_yaw_speed", default_value=str(MAX_YAW_SPEED)),
            DeclareLaunchArgument("base_radius", default_value=str(BASE_RADIUS)),
            DeclareLaunchArgument("lookahead", default_value=str(LOOKAHEAD)),
            DeclareLaunchArgument("scan_timeout", default_value=str(SCAN_TIMEOUT)),
            DeclareLaunchArgument("max_scan_age", default_value=str(MAX_SCAN_AGE)),
            DeclareLaunchArgument("link_timeout", default_value=str(LINK_STOP_TIMEOUT)),
            DeclareLaunchArgument("start_base", default_value="true"),
            *(
                [
                    DeclareLaunchArgument("lidar_from_map", default_value="false"),
                ]
                if simulation
                else [
                    DeclareLaunchArgument(
                        "nav2_params", default_value="", description="本车的完整 Nav2 参数文件",
                    )
                ]
            ),
            OpaqueFunction(function=_nodes, kwargs={"simulation": simulation}),
        ]
    )
