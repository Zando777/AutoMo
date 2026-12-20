"""One drive owner. Bench is default, autonomous tracking requires explicit setup."""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from automo_navigation.coverage import load
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

CONFIG = Path(get_package_share_directory("automo_navigation")) / "config"


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg("mode")
    with open(arg("robot"), encoding="utf8") as src:
        robot = yaml.safe_load(src)
    if mode in ("map", "localize", "coverage") and robot.get("measured") is not True:
        raise ValueError("Measure the robot and sensor offsets first. See config/robot.yaml.")
    auto = mode == "coverage"
    drive = {key: robot[key] for key in ("wheel_radius", "wheel_track", "ticks_per_turn")}
    drive["port"] = robot["drive_port"]
    nodes = [
        Node(
            package="automo_drive",
            executable="drive",
            parameters=[drive],
            remappings=[("cmd_vel", "mission/cmd_vel" if auto else "cmd_vel")],
        )
    ]
    if mode == "bench":
        return nodes
    imu_model = robot.get("imu_model", "bmi160")
    if imu_model not in ("bmi160", "mpu6050"):
        raise ValueError("imu_model must be bmi160 or mpu6050")
    if robot["lidar_port"] == robot["drive_port"]:
        raise ValueError("Drive and LD06 require separate serial ports")
    for frame in ("imu_link", "laser"):
        coords = robot[frame]
        if len(coords) != 6 or not all(math.isfinite(x) for x in coords):
            raise ValueError("Invalid sensor mount")
        args = ["--frame-id", "base_link", "--child-frame-id", frame]
        for key, val in zip(("x", "y", "z", "roll", "pitch", "yaw"), coords):
            args.extend(["--" + key, str(val)])
        nodes.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="mount_" + frame,
                arguments=args,
            )
        )
    nodes.extend(
        [
            Node(
                package="automo_drive",
                executable="ld06",
                parameters=[{"port": robot["lidar_port"]}],
            ),
            Node(
                package="automo_drive",
                executable=imu_model,
                parameters=[{"bus": robot["imu_bus"], "address": robot["imu_address"]}],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                parameters=[str(CONFIG / "ekf.yaml")],
            ),
        ]
    )
    managed = []
    if mode == "map":
        nodes.append(
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                parameters=[str(CONFIG / "mapping.yaml")],
            )
        )
        managed.append("slam_toolbox")
    if mode in ("localize", "coverage"):
        map_path = Path(arg("map")).expanduser().resolve()
        if not map_path.is_file():
            raise ValueError("Pass map:=/absolute/path/to/map.yaml")
        nodes.extend(
            [
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name="map_server",
                    parameters=[{"yaml_filename": str(map_path)}],
                ),
                Node(
                    package="nav2_amcl",
                    executable="amcl",
                    name="amcl",
                    parameters=[str(CONFIG / "nav.yaml")],
                ),
            ]
        )
        managed.extend(["map_server", "amcl"])
    if auto:
        garden = Path(arg("garden")).expanduser().resolve()
        plan = load(garden)
        if plan.example is not False:
            raise ValueError("Survey the lawn in this map. Example geometry is preview only.")
        if not math.isclose(plan.radius, float(robot["body_radius"]), abs_tol=0.001):
            raise ValueError("Garden and robot must use the same measured swept radius")
        params = RewrittenYaml(
            source_file=str(CONFIG / "nav.yaml"),
            convert_types=True,
            param_rewrites={
                "robot_radius": str(plan.radius),
                "inflation_radius": str(plan.radius + 0.2),
            },
        )
        nodes.extend(
            [
                Node(
                    package="nav2_controller",
                    executable="controller_server",
                    parameters=[ParameterFile(params)],
                    remappings=[("cmd_vel", "nav/cmd_vel")],
                ),
                Node(
                    package="automo_navigation",
                    executable="mission",
                    parameters=[
                        {"garden": str(garden), "laser_offset": list(map(float, robot["laser"]))}
                    ],
                ),
            ]
        )
        managed.append("controller_server")
    if managed:
        nodes.append(
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="automo_lifecycle",
                parameters=[
                    {
                        "autostart": True,
                        "node_names": managed,
                        "attempt_respawn_reconnection": False,
                    }
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            # Local ROS control and a single physical USB serial drive link.
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            UnsetEnvironmentVariable("ROS_STATIC_PEERS"),
            DeclareLaunchArgument(
                "mode",
                default_value="bench",
                choices=["bench", "sensors", "map", "localize", "coverage"],
            ),
            DeclareLaunchArgument("robot", default_value=str(CONFIG / "robot.yaml")),
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("garden", default_value=""),
            OpaqueFunction(function=setup),
        ]
    )
