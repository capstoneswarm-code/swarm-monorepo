"""Launch one cooperative robot with its prepared navigation profile."""

import math
import os
import socket
import sys
from pathlib import Path

import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from navigation_clearance import configure_clearance

FOLDER = Path(__file__).resolve().parent

ROBOT_DOMAIN_ID = str({
    "swarm1": 79,
    "swarm2": 78,
}[socket.gethostname().split(".", 1)[0]])

os.environ["ROS_DOMAIN_ID"] = ROBOT_DOMAIN_ID


def configured_params(defaults: Path, radius: float) -> dict:
    config = yaml.safe_load(defaults.read_text(encoding="utf-8"))
    configure_clearance(config, radius)
    return config


def bringup(context: LaunchContext) -> list:
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    robot = socket.gethostname().split(".", 1)[0]
    if robot not in ("swarm1", "swarm2"):
        raise RuntimeError(f"Unknown robot hostname: {robot!r}")

    radius = float(arg("robot_radius"))
    if not math.isfinite(radius) or not 0.03 <= radius <= 1.0:
        raise ValueError(
            "Use a measured footprint radius in meters between 0.03 and 1.0"
        )

    hardware = Path(arg("hardware_config")).expanduser().resolve()
    if not hardware.is_file():
        raise RuntimeError(f"Hardware configuration not found: {hardware}")

    mapping = FOLDER / "mapping.launch.py"
    if not mapping.is_file():
        raise RuntimeError(f"Missing prepared cooperative SLAM launch: {mapping}")

    config_path = FOLDER / f"nav2_params_{robot}.yaml"
    if not config_path.is_file():
        raise RuntimeError(f"Missing navigation configuration: {config_path}")

    config = configured_params(config_path, radius)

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
    params.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")

    bridge = ExecuteProcess(
        cmd=[sys.executable, "-u", str(FOLDER / "robot_demo.py"), "--nav2",
             "--domain-id", ROBOT_DOMAIN_ID,
             "--config", str(hardware)],
        output="screen", name="robot_hardware",
    )
    explorer = ExecuteProcess(
        cmd=[sys.executable, "-u", str(FOLDER / "frontier_explorer.py"),
             "--radius", str(radius)],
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

    lifecycle = Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_nav", output="screen", parameters=[{
                         "use_sim_time": False, "autostart": True,
                         "node_names": [name for _, _, name, _ in specs],
                     }])
    startup = FOLDER.parent.parent / "startup_ready.py"
    odom_gate = ExecuteProcess(
        cmd=[sys.executable, "-u", str(startup), "odom"], name="wait_for_odom", output="screen",
    )
    map_gate = ExecuteProcess(
        cmd=[sys.executable, "-u", str(startup), "map"], name="wait_for_map", output="screen",
    )

    def after_ready(gate: ExecuteProcess, phase: str, actions: list) -> RegisterEventHandler:
        def next_stage(event, launch_context: LaunchContext) -> list:
            if launch_context.is_shutdown:
                return []
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason=f"Cooperative {phase} startup failed"))]
            return actions

        return RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=next_stage))

    return [
        RegisterEventHandler(OnProcessExit(
            target_action=bridge,
            on_exit=[EmitEvent(event=Shutdown(reason="Robot hardware bridge exited"))],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=explorer,
            on_exit=[EmitEvent(event=Shutdown(reason="Frontier explorer exited"))],
        )),
        after_ready(odom_gate, "odometry", [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mapping))), map_gate,
        ]),
        after_ready(map_gate, "mapping", [*nodes, lifecycle, explorer]),
        bridge,
        odom_gate,
    ]


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument("robot_radius", description="Measured footprint radius in meters"),
        DeclareLaunchArgument("explore", default_value="true",
                              description="Automatically send reachable frontier goals"),
        DeclareLaunchArgument(
            "hardware_config",
            default_value=str(FOLDER.parent.parent / "config/hardware.yaml"),
            description="Path to the robot's calibration",
        ),
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=bringup)])
