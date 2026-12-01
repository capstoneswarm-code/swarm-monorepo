"""Launch the single physical robot in live-SLAM exploration mode."""

import os
import json
from pathlib import Path
import sys
import socket

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FOLDER = Path(__file__).resolve().parent

sys.path.insert(0, str(FOLDER))
from navigation_profile import configure

ROBOT_DOMAIN_ID = str({
    "swarm1": 79,
    "swarm2": 78,
}[socket.gethostname().split(".", 1)[0]])

os.environ["ROS_DOMAIN_ID"] = ROBOT_DOMAIN_ID


def bringup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    robot = socket.gethostname().split(".", 1)[0]
    if robot not in ("swarm1", "swarm2"):
        raise RuntimeError(f"Unknown robot hostname: {robot!r}")

    profile = arg("profile")
    switch = arg("orientation_aware").strip().lower()
    if switch not in ("true", "false"):
        raise ValueError("Use orientation_aware:=true or orientation_aware:=false")
    oriented = switch == "true"
    radius = float(arg("robot_radius")) if arg("robot_radius") else None
    chassis = Path(arg("chassis_config")).expanduser() if arg("chassis_config") else None

    hardware = Path(arg("hardware_config")).expanduser().resolve()
    if not hardware.is_file():
        raise RuntimeError(f"Hardware configuration not found: {hardware}")

    mapping = FOLDER / "mapping.launch.py"
    if not mapping.is_file():
        raise RuntimeError(f"Missing your existing live-SLAM launch: {mapping}")

    config_path = FOLDER / f"nav2_params_{robot}.yaml"
    if not config_path.is_file():
        raise RuntimeError(f"Missing navigation configuration: {config_path}")

    config, clearance = configure(config_path, profile, radius, chassis, oriented)
    explorer_args = ["--radius", str(clearance), "--profile", profile]
    if oriented:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
        try:
            get_package_share_directory("nav2_smac_planner")
        except PackageNotFoundError as error:
            raise RuntimeError("Smac is missing. Install ros-kilted-nav2-smac-planner on this Pi.") from error
        global_map = config["global_costmap"]["global_costmap"]["ros__parameters"]
        explorer_args += ["--footprint", global_map["footprint"], "--padding", str(global_map["footprint_padding"]),
                          "--stop-zone", json.dumps(config["collision_monitor"]["ros__parameters"]["StopZone"])]

    navigator = config["bt_navigator"]["ros__parameters"]
    for key in ("default_nav_to_pose_bt_xml", "default_nav_through_poses_bt_xml"):
        if navigator.get(key):
            tree = Path(navigator[key]).expanduser()
            if not tree.is_absolute():
                tree = FOLDER / tree
            tree = tree.resolve()
            if not tree.is_file():
                raise RuntimeError(f"Missing behavior-tree file: {tree}")
            navigator[key] = str(tree)

    params = FOLDER / f"nav2.generated.{robot}.yaml"
    params.write_text(yaml.safe_dump(config, sort_keys=False))

    bridge = ExecuteProcess(
        cmd=[sys.executable, "-u", str(FOLDER / "robot_demo.py"), "--nav2",
             "--domain-id", ROBOT_DOMAIN_ID,
             "--config", str(hardware)],
        output="screen", name="robot_hardware",
    )
    explorer = ExecuteProcess(
        cmd=[sys.executable, "-u", str(FOLDER / "frontier_explorer.py"),
             *explorer_args],
        output="screen", name="frontier_explorer",
        condition=IfCondition(LaunchConfiguration("explore")),
    )

    # Wire the command chain explicitly. The hardware listens only to
    # Collision Monitor's final output, never to raw controller commands.
    raw_command = [("cmd_vel", "/nav2_cmd_vel")]
    specs = [
        ("nav2_planner", "planner_server", "planner_server", []),
        ("nav2_controller", "controller_server", "controller_server", raw_command),
        ("nav2_behaviors", "behavior_server", "behavior_server", raw_command),
        ("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother", raw_command),
        ("nav2_collision_monitor", "collision_monitor", "collision_monitor", []),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator", []),
    ]
    nodes = [Node(package=package, executable=executable, name=name,
                  parameters=[str(params)], remappings=remaps, output="screen")
             for package, executable, name, remaps in specs]

    return [
        RegisterEventHandler(OnProcessExit(
            target_action=bridge,
            on_exit=[EmitEvent(event=Shutdown(reason="Robot hardware bridge exited"))],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=explorer,
            on_exit=[EmitEvent(event=Shutdown(reason="Frontier explorer exited"))],
        )),
        bridge,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mapping))),
        *nodes,
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_nav", output="screen", parameters=[{
                 "use_sim_time": False, "autostart": True,
                 "node_names": [name for _, _, name, _ in specs],
             }]),
        explorer,
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("profile", default_value="standard"),
        DeclareLaunchArgument("orientation_aware", default_value="false",
                              description="Use the 2 cm differential-drive lattice in mini_demo"),
        DeclareLaunchArgument("chassis_config", default_value=""),
        DeclareLaunchArgument("robot_radius", default_value="", description="Measured footprint radius in meters"),
        DeclareLaunchArgument("explore", default_value="true",
                              description="Automatically send reachable frontier goals"),
        DeclareLaunchArgument("hardware_config", default_value=str(FOLDER / "hardware.yaml")),
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=bringup)])
