#!/usr/bin/env python3
"""Gate locally collision-checked commands using registered peer positions."""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from motion_policy import unsafe_motion


class Guard(Node):
    def __init__(self, radius: float) -> None:
        super().__init__("cooperative_guard")
        self.radius = radius
        self.linked = False
        self.state = {}
        self.state_at = -math.inf
        self.reason = None
        self.output = self.create_publisher(TwistStamped, "/hardware_demo/nav_cmd_vel", 1)
        self.status = self.create_publisher(String, "/swarm/guard",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/swarm/peer", self.on_peer, 1)
        self.create_subscription(TwistStamped, "/swarm/checked_cmd_vel", self.command, 1)

    def on_peer(self, msg: String) -> None:
        state = json.loads(msg.data)
        self.linked |= bool(state.get("registered"))
        self.state, self.state_at = state, time.monotonic()

    def command(self, msg: TwistStamped) -> None:
        now = self.get_clock().now()
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (now.nanoseconds-stamp) * 1e-9
        v, w = msg.twist.linear.x, msg.twist.angular.z
        reason = ""
        if not (-0.05 <= age < 0.25 and math.isfinite(v) and math.isfinite(w)):
            reason = "Stale or invalid motion command"
        elif time.monotonic()-self.state_at > 0.7:
            reason = "Cooperative supervisor unavailable"
        elif self.linked:
            state = self.state
            if not state.get("ready") or not state.get("pose") or not state.get("local_pose"):
                reason = "Shared alignment or peer pose is stale"
            elif unsafe_motion(state["local_pose"], state["pose"], v, w,
                               self.radius + state["radius"] + 0.52):
                reason = "Yielding: peer is inside the predicted travel envelope"
        if reason != self.reason:
            self.status.publish(String(data=reason))
            self.get_logger().info(reason or "Peer motion guard clear")
            self.reason = reason
        if reason:
            msg.twist = Twist()
            msg.header.stamp = now.to_msg()
        # No buffering or timer-based replay of a motion command.
        self.output.publish(msg)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--radius", type=float, required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Guard(args.radius)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
