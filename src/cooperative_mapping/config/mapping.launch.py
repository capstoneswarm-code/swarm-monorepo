"""Start the cooperative LiDAR and SLAM with the prepared local parameters."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

FOLDER = Path(__file__).resolve().parent


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("slam_toolbox"))
    lidar = yaml.safe_load((FOLDER / "lidar.yaml").read_text(encoding="utf-8"))
    mount, driver = lidar["mount"], lidar["driver"]
    return LaunchDescription([
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_laser",
            output="screen",
            arguments=[
                *[arg for axis in ("x", "y", "z", "yaw", "pitch", "roll")
                  for arg in (f"--{axis}", str(mount[axis]))],
                "--frame-id", "base_link",
                "--child-frame-id", driver["frame_id"],
            ],
        ),
        Node(
            package="sllidar_ros2",
            executable="sllidar_node",
            name="sllidar_node",
            output="screen",
            parameters=[driver],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/online_async_launch.py")),
            launch_arguments={
                "slam_params_file": str(FOLDER / "slam_mapping.yaml"),
                "use_sim_time": "false",
                "autostart": "true",
                "use_lifecycle_manager": "false",
            }.items(),
        ),
    ])
