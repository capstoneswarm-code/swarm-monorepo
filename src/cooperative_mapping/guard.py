#!/usr/bin/env python3
"""Gate locally collision-checked commands using registered peer positions."""
import argparse
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String

from motion_policy import unsafe_motion, unsafe_pull_aside, yield_permissions


class Guard(Node):
    def __init__(self, radius: float) -> None:
        super().__init__("cooperative_guard")
        self.radius = radius
        self.robot = os.environ["SWARM_ROBOT_ID"]
        self.stopped = False
        self.odom_at = -math.inf
        self.stopped_since = math.inf
        self.linked = False
        self.state = {}
        self.state_at = -math.inf
        self.reason = None
        self.output = self.create_publisher(TwistStamped, "/hardware_demo/nav_cmd_vel", 1)
        self.status = self.create_publisher(String, "/swarm/guard",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/swarm/peer", self.on_peer, 1)
        self.create_subscription(TwistStamped, "/swarm/checked_cmd_vel", self.command, 1)
        self.create_subscription(Odometry, "/hardware_demo/odometry/filtered", self.on_odom,
                                 qos_profile_sensor_data)
        self.hold_pub = self.create_publisher(String, "/swarm/yield_hold", 1)
        self.create_timer(0.10, self.report_hold)

    def on_peer(self, msg: String) -> None:
        state = json.loads(msg.data)
        self.linked |= bool(state.get("registered"))
        self.state, self.state_at = state, time.monotonic()

    def on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if not -0.05 <= (self.get_clock().now().nanoseconds-stamp)*1e-9 < 0.3:
            return
        now = time.monotonic()
        twist = msg.twist.twist
        still = math.hypot(twist.linear.x, twist.linear.y) <= 0.025 and abs(twist.angular.z) <= 0.12
        if not still or not self.stopped or now-self.odom_at > 0.3:
            self.stopped_since = now
        self.stopped, self.odom_at = still, now

    def report_hold(self) -> None:
        token, _, _ = yield_permissions(self.state, self.robot)
        fresh = time.monotonic()-self.state_at <= 0.7
        poses = self.state.get("ready") and self.state.get("local_pose") and self.state.get("pose")
        still = (self.stopped and time.monotonic()-self.odom_at < 0.3
                 and time.monotonic()-self.stopped_since >= 0.2)
        self.hold_pub.publish(String(data=token if token and fresh and poses and still else ""))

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
            else:
                pause_for, owns, ready = yield_permissions(state, self.robot)
                body_clearance = self.radius + state["radius"]
                soft_clearance = body_clearance + 0.52
                if pause_for:
                    reason = "Holding still while peer pulls aside"
                elif owns and not ready:
                    reason = "Waiting for the peer to come to a stop"
                elif owns and unsafe_pull_aside(state["local_pose"], state["pose"], v, w,
                                               soft_clearance, body_clearance+0.18):
                    reason = "Pull-aside path is too close to peer"
                elif not owns and unsafe_motion(state["local_pose"], state["pose"], v, w,
                                               soft_clearance):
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
