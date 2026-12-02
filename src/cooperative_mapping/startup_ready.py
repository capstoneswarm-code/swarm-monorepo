"""Gate cooperative bringup on the robot's live odometry and mapping data."""
import argparse
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class StartupProbe(Node):
    def __init__(self, phase: str) -> None:
        super().__init__(f"cooperative_startup_{phase}")
        self.phase = phase
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.scan: LaserScan | None = None
        self.maps: dict[str, float] = {}
        if phase == "map":
            sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(LaserScan, "/scan", self.on_scan, sensor)
            for topic in ("/map", "/swarm/merged_map"):
                self.create_subscription(
                    OccupancyGrid, topic, lambda msg, topic=topic: self.on_map(topic, msg), sensor
                )

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def on_map(self, topic: str, msg: OccupancyGrid) -> None:
        cells = msg.info.width * msg.info.height
        if msg.header.frame_id == "map" and cells and cells == len(msg.data):
            self.maps[topic] = time.monotonic()

    def missing_tf(self, target: str, source: str) -> str | None:
        try:
            tf = self.tf.lookup_transform(target, source, Time())
        except TransformException as exc:
            return f"{target} <- {source} unavailable ({exc})"
        age = (self.get_clock().now().nanoseconds - Time.from_msg(tf.header.stamp).nanoseconds) * 1e-9
        return f"{target} <- {source} stale (age {age:.2f} s)" if not -1.0 <= age <= 2.0 else None

    def missing(self) -> list[str]:
        odom = self.missing_tf("odom", "base_link")
        missing = [odom] if odom else []
        if self.phase == "odom":
            return missing
        map_tf = self.missing_tf("map", "odom")
        if map_tf:
            missing.append(map_tf)
        now = time.monotonic()
        for topic in ("/map", "/swarm/merged_map"):
            if now - self.maps.get(topic, float("-inf")) > 6.0:
                missing.append(f"no recent {topic}")
        if self.scan is None:
            missing.append("no /scan received")
        elif missing:
            # For diagnosis only: the newest scan can be slightly ahead of
            # the current TF sample even when SLAM has a working map.
            try:
                self.tf.lookup_transform("odom", self.scan.header.frame_id,
                                         Time.from_msg(self.scan.header.stamp))
            except TransformException as exc:
                missing.append(f"scan cannot transform into odom at its timestamp ({exc})")
        return missing


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("odom", "map"))
    phase = parser.parse_args().phase
    rclpy.init(args=[])
    probe = StartupProbe(phase)
    deadline = time.monotonic() + 30.0
    next_status = time.monotonic() + 3.0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.10)
            missing = probe.missing()
            if not missing:
                print(f"Startup {phase} ready", flush=True)
                return 0
            now = time.monotonic()
            if now >= next_status:
                print(f"Waiting for {phase}: " + "; ".join(missing), flush=True)
                next_status = now + 5.0
        print(f"Startup {phase} timed out: " + "; ".join(probe.missing()),
              file=sys.stderr, flush=True)
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
