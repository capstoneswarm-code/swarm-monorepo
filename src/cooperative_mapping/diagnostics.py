"""Capture viewer diagnostics without putting them on the coordination channel."""
import math
import time

from geometry_msgs.msg import PolygonStamped, TwistStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, LaserScan
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from nav2_msgs.msg import CollisionMonitorState, Costmap
from tf2_ros import TransformException

from clearance_overlay import footprint_radius
from map_analysis import scan_points
from wall_escape import body_stop_radius
from web_map import navigation_points, validate_frontiers


def body_scan_summary(points: list[list[float]], radius: float) -> dict:
    """Report near returns in base_link without modifying the scan."""
    near = [(math.hypot(x, y), x, y) for x, y in points if x*x+y*y < radius*radius]
    near.sort()
    return {
        "radius_m": round(radius, 3),
        "inside": len(near),
        "points": [{"range_m": round(distance, 3), "x_m": round(x, 3), "y_m": round(y, 3)}
                   for distance, x, y in near[:4]],
    }


class Diagnostics:
    def __init__(self, node) -> None:
        self.node = node
        self.values = {}
        self.plan = None
        self.status = ""
        self.motion = {}
        self.wheel_targets = None
        self.body_radius = body_stop_radius(node.radius)
        self.body_scan_at = -math.inf
        self.global_costmap = None
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        display = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Path, "/plan", self.on_plan, sensor)
        node.create_subscription(String, "/exploration/frontiers", self.on_frontiers, display)
        node.create_subscription(String, "/exploration/status", self.on_status, display)
        for name, topic in (
            ("Nav2", "/nav2_cmd_vel"),
            ("Smoothed", "/cmd_vel_smoothed"),
            ("After collision check", "/swarm/checked_cmd_vel"),
            ("To wheel bridge", "/hardware_demo/nav_cmd_vel"),
        ):
            node.create_subscription(TwistStamped, topic,
                lambda msg, name=name: self.on_motion(name, msg.twist, msg.header), sensor)
        for name, topic in (("Wheel odometry", "/hardware_demo/wheel_odom"),
                            ("EKF odometry", "/hardware_demo/odometry/filtered")):
            node.create_subscription(Odometry, topic,
                lambda msg, name=name: self.on_motion(name, msg.twist.twist, msg.header), sensor)
        node.create_subscription(CollisionMonitorState, "/collision_monitor_state",
                                 self.on_collision, sensor)
        node.create_subscription(LaserScan, "/scan", self.on_body_scan, sensor)
        node.create_subscription(Costmap, "/global_costmap/costmap_raw", self.on_global_costmap, sensor)
        node.create_subscription(Vector3Stamped, "/hardware_demo/wheel_targets",
                                 self.on_wheel_targets, sensor)
        node.create_subscription(Imu, "/hardware_demo/imu/data_raw", self.on_gyro, sensor)
        for name in ("local", "global"):
            node.create_subscription(PolygonStamped, f"/{name}_costmap/published_footprint",
                                     lambda msg, name=name: self.on_footprint(msg, name), sensor)
        node.create_timer(0.5, self.render_plan)

    def on_motion(self, name, twist, header) -> None:
        v, w = twist.linear.x, twist.angular.z
        age = (self.node.get_clock().now().nanoseconds-Time.from_msg(header.stamp).nanoseconds)*1e-9
        if math.isfinite(v) and math.isfinite(w) and -0.1 <= age < 0.8:
            self.motion[name] = [round(v, 3), round(w, 3)], time.monotonic()+0.9

    def on_wheel_targets(self, msg: Vector3Stamped) -> None:
        v = msg.vector
        if all(math.isfinite(x) for x in (v.x, v.y, v.z)) and 0.03 <= v.z <= 1.0:
            self.wheel_targets = (v.x, v.y, v.z, time.monotonic()+0.5)

    def on_gyro(self, msg: Imu) -> None:
        w = msg.angular_velocity.z
        if math.isfinite(w):
            self.motion["IMU gyro"] = [None, round(w, 3)], time.monotonic()+0.6

    def on_collision(self, msg) -> None:
        self.values["collision"] = dict(action=int(msg.action_type),
                                        zone=msg.polygon_name), time.monotonic()+1.5

    def on_global_costmap(self, msg: Costmap) -> None:
        info = msg.metadata
        if (msg.header.frame_id == "map" and math.isfinite(info.resolution) and info.resolution > 0
                and len(msg.data) == info.size_x * info.size_y):
            self.global_costmap = msg, time.monotonic()

    def global_cost(self, position: tuple[float, float] | None) -> int | None:
        sample = self.global_costmap
        if position is None or sample is None or time.monotonic()-sample[1] >= 3.0:
            return None
        msg = sample[0]
        info = msg.metadata
        p, q = info.origin.position, info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        dx, dy = position[0]-p.x, position[1]-p.y
        if not all(math.isfinite(v) for v in (dx, dy, yaw)):
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        col = math.floor((c*dx+s*dy)/info.resolution)
        row = math.floor((-s*dx+c*dy)/info.resolution)
        if 0 <= col < info.size_x and 0 <= row < info.size_y:
            return int(msg.data[row*info.size_x+col])
        return None

    def on_body_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        if now - self.body_scan_at < 0.08 or not msg.header.frame_id:
            return
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.node.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
        if not -0.05 <= age < 0.4:
            return
        try:
            tf = self.node.tf.lookup_transform("base_link", msg.header.frame_id, stamp)
            t, q = tf.transform.translation, tf.transform.rotation
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                 msg.range_max, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        except (TransformException, ValueError):
            return
        self.body_scan_at = now
        if not points:
            self.values.pop("body_scan", None)
            return
        summary = body_scan_summary(points, self.body_radius)
        self.values["body_scan"] = summary, now + 0.6
        # Retain a multi-return sample long enough to see it in the viewer,
        # even when the monitor's stop state flips between refreshes.
        if summary["inside"] >= 2:
            self.values["body_scan_recent_hit"] = summary, now + 30.0

    def on_status(self, msg: String) -> None:
        self.status = msg.data

    def on_plan(self, msg: Path) -> None:
        self.plan = msg

    def render_plan(self) -> None:
        msg, self.plan = self.plan, None
        if msg is None:
            return
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.node.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
        if not msg.poses or not msg.header.frame_id or not -0.5 <= age <= 8.0:
            self.values.pop("navigation", None)
            return
        try:
            tf = (None if msg.header.frame_id == "map" else
                  self.node.tf.lookup_transform("map", msg.header.frame_id, stamp))
            points = navigation_points(msg, tf)
            self.values["navigation"] = (dict(points=points, source_points=len(msg.poses),
                                              frame="map", topic="/plan"), time.monotonic()+8.0)
        except (TransformException, ValueError):
            self.values.pop("navigation", None)

    def on_frontiers(self, msg: String) -> None:
        try:
            f = validate_frontiers(msg.data, 0, self.node.get_clock().now().nanoseconds)
            # Bound independent viewer traffic without changing reported counts.
            for group in f["groups"].values():
                points = group["points"]
                group["points"] = points[::max(1, math.ceil(len(points)/600))]
            self.values["frontiers"] = f, time.monotonic()+5.0
        except (ValueError, TypeError, KeyError, OverflowError):
            pass

    def on_footprint(self, msg: PolygonStamped, name: str) -> None:
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.node.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
        if not msg.header.frame_id or not -0.5 <= age <= 5.0:
            return
        try:
            trans, quat = (0, 0, 0), (0, 0, 0, 1)
            if msg.header.frame_id != "base_link":
                tf = self.node.tf.lookup_transform("base_link", msg.header.frame_id, stamp)
                t, q = tf.transform.translation, tf.transform.rotation
                trans, quat = (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)
            radius = footprint_radius([(p.x,p.y,p.z) for p in msg.polygon.points], trans, quat)
            self.values[name] = dict(radius=radius), time.monotonic()+5.0
        except (TransformException, ValueError):
            pass

    def state(self) -> dict:
        now = time.monotonic()
        values = {name: value for name, (value, expiry) in self.values.copy().items()
                  if expiry > now}
        values["clearance"] = {k: values.pop(k) for k in ("local", "global") if k in values}
        values["status"] = self.status
        values["motion"] = {name: value for name, (value, expiry) in self.motion.copy().items()
                            if expiry > now}
        targets = self.wheel_targets
        if targets and targets[3] > now:
            left, right, width, _ = targets
            measured = values["motion"].get("Wheel odometry")
            values["wheels"] = dict(target=[left, right])
            if measured:
                v, yaw = measured
                values["wheels"]["measured"] = [v-yaw*width/2, v+yaw*width/2]
        return values
