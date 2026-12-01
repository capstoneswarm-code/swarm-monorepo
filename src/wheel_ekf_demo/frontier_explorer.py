#!/usr/bin/env python3
"""Propose known-free frontier goals; let Nav2 plan and drive them."""

import argparse
from copy import deepcopy
import json
from frontier_overlay import display_groups, lattice_groups
import math
from pathlib import Path
import time
from collections import deque

import numpy as np
from scipy import ndimage as ndi
from lattice_frontiers import FootprintGrid, angle_delta, fitting_headings, plan_poses, pose_fits, swept_path_fits, swept_path_problem, remaining_path, stopping_path_problem
from navigation_profile import LATTICE_FILE, LATTICE_RESOLUTION, ORIENTED_GOAL_MARGIN, ORIENTED_GOAL_TOLERANCE


# SLAM Toolbox's default grid publication interval is 5 seconds.
MAP_STALE_S = 15.0
POSE_STALE_S = 1.0
PREFERRED_GOAL_M = 3.0
RETRY_AFTER_S = 60.0
MINI_RETRY_S = 5.0
MINI_EXHAUSTED_S = 15.0
MINI_NO_PROGRESS_S = 45.0


class StopWindow:
    """Treat brief releases as part of the same block until clear for 1 s."""

    def __init__(self):
        self.stopped = False
        self.blocked_since = self.clear_since = None

    def start_goal(self, now):
        self.blocked_since = now if self.stopped else None
        self.clear_since = None

    def observe(self, now, stopped):
        if stopped:
            if (self.blocked_since is None
                    or (self.clear_since is not None and now - self.clear_since >= 1.0)):
                self.blocked_since = now
            self.clear_since = None
        elif self.stopped:
            self.clear_since = now
        self.stopped = stopped

    def blocked(self, now):
        if self.clear_since is not None and now - self.clear_since >= 1.0:
            self.blocked_since = self.clear_since = None
        return self.blocked_since is not None and now - self.blocked_since >= 3.0


def adjacent(mask, outside=False):
    padded = np.pad(mask, 1, constant_values=outside)
    return (padded[:-2, 1:-1] | padded[2:, 1:-1]
            | padded[1:-1, :-2] | padded[1:-1, 2:])


def large_frontiers(mask, min_cells):
    labels, _ = ndi.label(mask, structure=np.ones((3, 3), dtype=bool))
    counts = np.bincount(labels.ravel())
    keep = counts >= min_cells
    keep[0] = False
    return keep[labels]


def footprint_clear(free, cells):
    """Require the whole circular footprint to be observed free."""
    h, w = free.shape
    padded = np.pad(free, cells, constant_values=False)
    result = free.copy()
    for dy in range(-cells, cells + 1):
        span = math.isqrt(cells * cells - dy * dy)
        row = cells + dy
        for dx in range(-span, span + 1):
            col = cells + dx
            result &= padded[row:row+h, col:col+w]
    return result


def frontier_band(grid, resolution, radius, frontier_size):
    free = grid == 0
    frontier = free & adjacent(grid < 0, outside=True)
    band = large_frontiers(frontier, max(3, math.ceil(frontier_size / resolution)))
    if not band.any():
        return band
    # Move back from the unknown boundary through observed free cells.
    for _ in range(math.ceil((radius + 0.20) / resolution)):
        band |= adjacent(band) & free
    return band


def approach_mask(grid, resolution, radius, extra=.02, frontier_size=.15):
    band = frontier_band(grid, resolution, radius, frontier_size)
    return band & footprint_clear(grid == 0, math.ceil((radius + extra) / resolution))


def world_points(rows, cols, geometry):
    resolution, ox, oy, yaw = geometry
    gx, gy = (cols + 0.5) * resolution, (rows + 0.5) * resolution
    c, s = math.cos(yaw), math.sin(yaw)
    return ox + c*gx - s*gy, oy + s*gx + c*gy


def grid_cell(x, y, geometry, offset=0.0):
    resolution, ox, oy, yaw = geometry
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - ox, y - oy
    return math.floor((-s*dx + c*dy) / resolution + offset), math.floor((c*dx + s*dy) / resolution + offset)


def scored_goals(mask, geometry, robot_x, robot_y, excluded, exclusion_radius,
                 robot_yaw, min_distance, preferred_distance=PREFERRED_GOAL_M):
    rows, cols = np.nonzero(mask)
    xs, ys = world_points(rows, cols, geometry)
    distance = np.hypot(xs - robot_x, ys - robot_y)
    eligible = np.isfinite(distance) & (distance >= min_distance)
    for x, y in excluded:
        eligible &= (xs-x)**2 + (ys-y)**2 >= exclusion_radius**2
    bearings = np.arctan2(ys - robot_y, xs - robot_x)
    # Prefer a useful forward leg over short hops or reversals. Nearby and
    # behind-the-robot frontiers remain eligible when space is limited.
    score = np.abs(distance - preferred_distance) + 0.65 * (1 - np.cos(bearings - robot_yaw))
    return xs[eligible], ys[eligible], bearings[eligible], distance[eligible], score[eligible]


def choose_goal(mask, geometry, robot_x, robot_y, excluded, exclusion_radius,
                robot_yaw=0.0, min_distance=0.0):
    xs, ys, bearings, distances, scores = scored_goals(
        mask, geometry, robot_x, robot_y, excluded, exclusion_radius, robot_yaw, min_distance)
    if not len(xs):
        return None
    longer = distances >= 1.5
    best = np.argmin(np.where(longer, scores, np.inf) if longer.any() else scores)
    return float(xs[best]), float(ys[best]), float(bearings[best])


def costmap_reachability(costs, geometry, x, y):
    row, col = grid_cell(x, y, geometry, .5)
    if not (0 < row < costs.shape[0]-1 and 0 < col < costs.shape[1]-1):
        return None, None
    walkable = costs < 253
    # NavFn also clears its single starting cell; leave surrounding cells alone.
    walkable[[0, -1], :] = False
    walkable[:, [0, -1]] = False
    walkable[row, col] = True
    labels, _ = ndi.label(walkable, structure=ndi.generate_binary_structure(2, 1))
    return labels == labels[row, col], int(costs[row, col])


def connected_candidates(mask, geometry, reachable, cost_geometry):
    rows, cols = np.nonzero(mask)
    result = np.zeros_like(mask)
    if not len(rows):
        return result
    xs, ys = world_points(rows, cols, geometry)
    resolution, ox, oy, yaw = cost_geometry
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = xs - ox, ys - oy
    cr = np.floor((-s*dx + c*dy)/resolution + .5).astype(int)
    cc = np.floor((c*dx + s*dy)/resolution + .5).astype(int)
    valid = ((cr >= 0) & (cc >= 0) & (cr < reachable.shape[0]) & (cc < reachable.shape[1]))
    index = np.flatnonzero(valid)
    index = index[reachable[cr[index], cc[index]]]
    result[rows[index], cols[index]] = True
    return result


def neighborhood(grid, geometry, x, y, radius):
    """Sample a world-aligned 5x5 neighborhood independent of map origin shifts."""
    values = []
    for dy in np.linspace(-radius, radius, 5):
        for dx in np.linspace(-radius, radius, 5):
            r, c = grid_cell(x + dx, y + dy, geometry)
            value = grid[r,c] if 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] else -1
            values.append(-1 if value < 0 else int(value > 0))
    return tuple(values)


def arrival_heading(path, fallback):
    """Face along the last part of the planned approach, even after a detour."""
    end = path[-1].pose.position
    for waypoint in reversed(path[:-1]):
        pos = waypoint.pose.position
        dx, dy = end.x - pos.x, end.y - pos.y
        if math.hypot(dx, dy) >= 0.20:
            return math.atan2(dy, dx)
    return fallback


def transient_navigation_failure(status, code, message='', cancel_reason=''):
    """An action status alone does not establish that a destination is blocked."""
    text = (str(message) + ' ' + str(cancel_reason)).lower()
    # Controller/planner TF_ERROR and newer navigator TF_ERROR values.
    if cancel_reason in ("map or map pose stale", "scan unavailable", "global costmap unavailable"):
        return True
    if code == 208 or cancel_reason in ("repeated Collision Monitor stops", "goal timeout", "validated route invalidated by map update"):
        return False
    return (status == 5 or code in (102, 202, 9002)
            or any(word in text for word in (
                'extrapolat', 'unable to transform', 'failed to transform',
                'transform lookup', 'tf error', 'tf_error', 'map or map pose stale')))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--radius", required=True, type=float)
    parser.add_argument("--profile", choices=("standard", "mini_demo"), default="standard")
    parser.add_argument("--footprint", help="Unpadded axle-relative rectangle from the active lattice costmap")
    parser.add_argument("--padding", type=float, default=0.)
    parser.add_argument("--stop-zone", help="Exact configured velocity polygons for oriented preflight")
    args = parser.parse_args()
    mini = args.profile == "mini_demo"
    min_distance = .10 if mini else 0.0
    extra = .01 if mini else .02
    frontier_size = .10 if mini else .15
    exclusion_radius = max(.20 if mini else .8, args.radius * 1.5)
    if not math.isfinite(args.radius) or not 0.03 <= args.radius <= 1.2:
        parser.error("Supply the planning footprint radius in meters")
    oriented = args.footprint is not None
    stop_zone = json.loads(args.stop_zone) if args.stop_zone else None
    if stop_zone and not oriented:
        parser.error("StopZone preflight requires oriented mini_demo")
    if oriented:
        if not mini or not math.isfinite(args.padding) or args.padding < 0:
            parser.error("A rectangular preflight requires mini_demo and nonnegative padding")
        points = json.loads(args.footprint)
        xs, ys = zip(*points)
        extents = tuple(v + args.padding for v in (max(xs), -min(xs), max(ys), -min(ys)))
        if len(points) != 4 or any(not math.isfinite(v) or v <= 0 for v in extents):
            parser.error("Invalid axle-relative rectangle")
        headings = json.loads(LATTICE_FILE.read_text())["lattice_metadata"]["heading_angles"]

    import rclpy
    from action_msgs.msg import GoalStatus
    from sensor_msgs.msg import LaserScan
    from rcl_interfaces.msg import ParameterDescriptor
    from std_msgs.msg import String
    from geometry_msgs.msg import PoseStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import ComputePathToPose, NavigateToPose, FollowPath
    from nav2_msgs.msg import CollisionMonitorState, Costmap
    from nav_msgs.msg import OccupancyGrid, Path as NavPath
    from rclpy.action import ActionClient
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    class Explorer(Node):
        def __init__(self):
            super().__init__("frontier_explorer")
            clearance_param = ("padded_extents_m", list(extents)) if oriented else ("goal_clearance_m", args.radius + extra)
            for key, value in (("profile", args.profile), ("orientation_aware", oriented), clearance_param,
                               ("min_frontier_m", frontier_size), ("min_goal_distance_m", min_distance), ("exclusion_radius_m", exclusion_radius)):
                self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
            self.scan_stamp = None
            self.scan_sub = self.create_subscription(
                LaserScan, "/scan", self.on_scan,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.invalid_source = False
            self.invalid_reported = -math.inf
            self.failed_regions = []
            self.home = None
            self.no_frontier_since = None
            self.home_requested = False
            self.home_reason = None
            self.exhausted_since = None
            self.last_frontier_progress = None
            self.map_revision = 0
            self.route_poses = None
            self.route_index = 0
            self.route_revision = None
            self.route_published_at = -math.inf
            self.returning_home = False
            self.home_attempts = 0
            self.mission_done = False
            self.grid = self.geometry = self.mask = None
            self.map_received = -math.inf
            self.costs = self.cost_geometry = self.reach_cache = None
            self.cost_received = -math.inf
            self.cost_revision = 0
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.map_sub = self.create_subscription(
                OccupancyGrid, "/map", self.on_map,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
            self.stop_window = StopWindow()
            self.cost_sub = self.create_subscription(
                Costmap, "/global_costmap/costmap_raw", self.on_costmap,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.stop_sub = self.create_subscription(
                CollisionMonitorState, "/collision_monitor_state", self.on_stop_state, 10)
            display_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.goal_pub = self.create_publisher(PoseStamped, "/exploration/goal", display_qos)
            self.status_pub = self.create_publisher(String, "/exploration/status", display_qos)
            self.goal_budget_s = 60.0
            self.last_ready = -math.inf
            self.navigate = ActionClient(self, NavigateToPose, "/navigate_to_pose")
            if oriented:
                self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
                self.follow = ActionClient(self, FollowPath, "/follow_path")
                self.route_pub = self.create_publisher(NavPath, "/exploration/validated_path", display_qos)
                self.map_grid = self.cost_grid = None
                self.goal_search = self.confirmed = None
                self.heading_options = []
            self.lifecycle = self.create_client(GetState, "/controller_server/get_state" if oriented else "/bt_navigator/get_state")
            self.probe = self.future = self._goal_handle = self.goal = None
            self.phase = "idle"
            self.phase_since = self.next_goal = 0.0
            self.cancel_since = None
            self.excluded = deque(maxlen=128)
            self.rejected = deque(maxlen=128)
            self.idle_message = None
            self.frontier_pub = self.create_publisher(String, '/exploration/frontiers', display_qos)
            self.frontier_timer = self.create_timer(2.0, self.publish_frontiers)
            self.timer = self.create_timer(0.25, self.step)

        def on_scan(self, msg):
            self.scan_stamp = Time.from_msg(msg.header.stamp).nanoseconds if len(msg.ranges) else None

        def fresh_scan(self):
            return (self.scan_stamp is not None and
                    0 <= self.get_clock().now().nanoseconds - self.scan_stamp <= 500_000_000)

        def on_stop_state(self, msg):
            now = time.monotonic()
            self.invalid_source = msg.polygon_name == "invalid source"
            if self.invalid_source:
                self.invalid_reported = now
            self.stop_window.observe(now, msg.action_type == CollisionMonitorState.STOP)

        def on_costmap(self, msg):
            info = msg.metadata
            if (msg.header.frame_id != "map" or not info.size_x or not info.size_y
                    or len(msg.data) != info.size_x*info.size_y or info.resolution <= 0):
                return
            q = info.origin.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            geometry = info.resolution, info.origin.position.x, info.origin.position.y, yaw
            received = self.received_time(msg, 5.0)
            if not all(math.isfinite(v) for v in geometry) or received is None:
                return
            grid = np.asarray(msg.data, dtype=np.uint8).reshape(info.size_y, info.size_x)
            self.cost_received = received
            if geometry != self.cost_geometry or not np.array_equal(grid, self.costs):
                self.costs, self.cost_geometry = grid, geometry
                self.cost_revision += 1
                self.reach_cache = None
                if oriented:
                    self.cost_grid = FootprintGrid(grid < 254, geometry, raw=grid)
                    self.cost_obstacles = FootprintGrid(grid != 254, geometry, raw=grid, outside_free=True)

        def on_map(self, msg):
            w, h, res = msg.info.width, msg.info.height, msg.info.resolution
            if (msg.header.frame_id != "map" or not w or not h
                    or not 0.01 <= res <= 0.20 or len(msg.data) != w*h):
                return
            origin = msg.info.origin
            q = origin.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            geometry = res, origin.position.x, origin.position.y, yaw
            received = self.received_time(msg, MAP_STALE_S)
            if not all(math.isfinite(v) for v in geometry) or received is None:
                return
            grid = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
            self.map_received = received
            if geometry != self.geometry or not np.array_equal(grid, self.grid):
                self.geometry, self.grid, self.mask = geometry, grid, None
                self.map_revision += 1
                if oriented:
                    # The global costmap must certify every touched cell as observed
                    # and nonlethal. SLAM remains an independent occupied-cell and
                    # boundary veto; a ray-cleared costmap cell may fill a SLAM hole.
                    self.map_grid = FootprintGrid(grid <= 0, geometry, raw=grid)
                    self.map_obstacles = FootprintGrid(grid <= 0, geometry, raw=grid, outside_free=True)

        def received_time(self, msg, limit):
            now = time.monotonic()
            if not oriented:
                return now
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            return now - age if 0 <= age <= limit else None

        def note(self, message):
            if message != self.idle_message:
                self.get_logger().info(message)
                self.idle_message = message
                self.status_pub.publish(String(data=message))

        def nav_ready(self):
            if not ((self.follow if oriented else self.navigate).server_is_ready() and self.lifecycle.service_is_ready()):
                return False
            if time.monotonic() - self.last_ready < 2.0:
                return True
            if self.probe is None:
                self.probe = self.lifecycle.call_async(GetState.Request())
                return False
            if not self.probe.done():
                return False
            reply = self.probe.result()
            self.probe = None
            ready = reply.current_state.id == State.PRIMARY_STATE_ACTIVE
            if ready:
                self.last_ready = time.monotonic()
            return ready

        def pose(self):
            x, y, yaw = self.goal
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            return pose

        def failed_goal_zones(self, x, y):
            # Two tries per region. Reopen after moving a body length or when
            # at least four local occupancy samples change class.
            keep = []
            for gx, gy, sx, sy, sample, attempts in self.failed_regions:
                if math.hypot(x-sx, y-sy) >= max(.25, 2*args.radius):
                    continue
                current = neighborhood(self.grid, self.geometry, gx, gy, exclusion_radius)
                if sum(a != b for a, b in zip(sample, current)) < 4:
                    keep.append((gx, gy, sx, sy, sample, attempts))
            self.failed_regions = keep
            return [(gx, gy) for gx, gy, *_, attempts in keep if attempts >= 2]

        def record_failure(self, now):
            gx, gy = self.goal[:2]
            for index, (x,y,sx,sy,sample,count) in enumerate(self.failed_regions):
                if math.hypot(gx-x, gy-y) < exclusion_radius:
                    self.failed_regions[index] = (x,y,sx,sy,sample,count+1)
                    return
            sample = neighborhood(self.grid, self.geometry, gx, gy, exclusion_radius)
            self.failed_regions.append((gx,gy,*self.dispatch_position,sample,1))
            self.rejected.append((gx, gy, now + (MINI_RETRY_S if oriented else RETRY_AFTER_S)))

        def candidates(self):
            if self.mask is None:
                if oriented:
                    # A disk contained inside the rectangle is a cheap necessary test only.
                    band = frontier_band(self.grid, self.geometry[0], args.radius, frontier_size)
                    self.mask = band & footprint_clear(self.grid <= 0, math.floor(min(extents)/self.geometry[0]))
                else:
                    self.mask = approach_mask(self.grid, self.geometry[0], args.radius, extra, frontier_size)
            return self.mask

        def live_pose(self):
            try:
                tf = self.tf.lookup_transform("map", "base_link", Time())
            except TransformException:
                return None
            stamp = tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            if oriented:
                p, q = tf.transform.translation, tf.transform.rotation
                norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
                if age < 0 or not all(math.isfinite(v) for v in (p.x, p.y, norm)) or abs(norm-1.) > .01:
                    return None
            return tf if abs(age) <= POSE_STALE_S else None
        
        def publish_frontiers(self):
            now = time.monotonic()
            if (self.grid is None or self.costs is None
                    or now-self.map_received > MAP_STALE_S
                    or now-self.cost_received > 5.0):
                return
            tf = self.live_pose()
            if tf is None:
                return
            pos = tf.transform.translation
            approaches = self.candidates()
            if oriented:
                connected = approaches
            else:
                reachable, _ = self.navfn_reach(pos.x, pos.y)
                connected = (np.zeros_like(approaches) if reachable is None else
                             connected_candidates(approaches, self.geometry, reachable, self.cost_geometry))
            boundary = large_frontiers(
                (self.grid == 0) & adjacent(self.grid < 0, outside=True),
                max(3, math.ceil(frontier_size/self.geometry[0])))
            excluded = [(x,y) for x,y,expiry
                        in list(self.excluded)+list(self.rejected) if expiry > now]
            excluded += self.failed_goal_zones(pos.x, pos.y)
            groups = display_groups(approaches, connected, boundary,
                                    self.geometry, pos.x, pos.y, excluded,
                                    exclusion_radius, min_distance)
            if oriented:
                checking = self.goal if self.phase.startswith("plan_") and not self.plan_invalid else None
                lattice_groups(groups, checking, self.confirmed)
            payload = dict(schema=2 if oriented else 1, frame='map',
                           stamp_ns=self.get_clock().now().nanoseconds,
                           groups=groups)
            self.frontier_pub.publish(String(data=json.dumps(
                payload, separators=(',', ':'), allow_nan=False)))

        def navfn_reach(self, x, y):
            key = (self.cost_revision, *grid_cell(x, y, self.cost_geometry, .5))
            if self.reach_cache is None or self.reach_cache[0] != key:
                self.reach_cache = (key, *costmap_reachability(self.costs, self.cost_geometry, x, y))
            return self.reach_cache[1:]

        def no_frontier(self, now, x, y):
            if self.no_frontier_since is None:
                self.no_frontier_since = now

            if now - self.no_frontier_since < 10.0:
                self.note("No eligible frontier; waiting before returning home")
                return

            self.home_requested = True
            self.start_home(now, x, y)

        def start_home(self, now, x, y):
            if self.home is None:
                self.note("Cannot return home: starting pose was not recorded")
                return

            if self.home_attempts >= 3:
                if oriented:
                    self.mission_done = True
                self.note(
                    "Return home failed after 3 attempts; parked"
                )
                return

            self.goal = self.home

            self.goal_budget_s = max(
                90.0,
                30.0 + math.hypot(self.home[0] - x, self.home[1] - y) / 0.10,
            )

            self.home_attempts += 1
            self.returning_home = True

            self.get_logger().info(
                f"Returning home: x={self.home[0]:.2f}, "
                f"y={self.home[1]:.2f}, "
                f"yaw={math.degrees(self.home[2]):.1f} deg "
                f"(attempt {self.home_attempts}/3)"
            )

            if oriented:
                live = self.live_pose()
                if live is not None:
                    q = live.transform.rotation
                    yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    if math.dist((x,y),self.home[:2]) <= .05 and abs(angle_delta(yaw,self.home[2])) <= .10:
                        self.finish(now, "Already at base", reached=True)
                        return
                if not pose_fits(self.home, extents, (self.map_grid, self.cost_grid)):
                    self.get_logger().warn("The padded home footprint is obstructed at its recorded heading")
                    self.finish(now, "Home footprint obstructed")
                    return
                self.begin_plan(now)
            else:
                self.send_navigation(now)

        def send_navigation(self, now):
            if oriented:
                # Do not submit a pose to a second planner. Follow precisely the
                # accepted path; map changes trigger cancellation before replanning.
                request = FollowPath.Goal()
                request.path = self.accepted_path
                request.controller_id = "HomeFollowPath" if self.returning_home else "FollowPath"
                request.goal_checker_id = "home_goal_checker" if self.returning_home else "explore_goal_checker"
                request.progress_checker_id = "progress_checker"
                self.route_pub.publish(request.path)
                self.route_published_at = now
                message = "Following validated home route" if self.returning_home else "Following validated frontier route"
                self.get_logger().info(message)
                self.status_pub.publish(String(data=message))
                self.goal_pub.publish(self.pose())
                self._cancel_reason = ""
                self.stop_window.start_goal(now)
                self.future = self.follow.send_goal_async(request)
                self.phase, self.phase_since = "nav_handle", now
                return
            tree = Path(__file__).with_name("home_nav.xml" if self.returning_home else "exploration_nav.xml")
            if not tree.is_file():
                raise RuntimeError(f"Missing navigation behavior tree: {tree}")
            request = NavigateToPose.Goal()
            request.pose = self.pose()
            request.behavior_tree = str(tree.resolve())
            self.status_pub.publish(String(data="Navigating"))
            self.goal_pub.publish(request.pose)

            self._cancel_reason = ""
            self.stop_window.start_goal(now)
            self.future = self.navigate.send_goal_async(request)
            self.phase, self.phase_since = "nav_handle", now

        def finish(self, now, message, *, reached=False, retry=True):
            if oriented:
                self.confirmed = self.goal_search = None
                self.heading_options.clear()
                self.route_poses = None
                self.route_pub.publish(NavPath())
            # Infrastructure failures and cancellations do not imply blocked space.
            if not reached and not retry:
                if self.returning_home:
                    self.home_attempts = max(0, self.home_attempts - 1)
                self.returning_home = False
                self.future = self._goal_handle = self.goal = None
                self.phase = "idle"
                self.cancel_since = None
                self.no_frontier_since = None
                self.next_goal = now + 1.0
                self.idle_message = None
                self.note(message)
                return
            if self.returning_home:
                self.returning_home = False
                self.future = self._goal_handle = self.goal = None
                self.phase = "idle"
                self.cancel_since = None

                if reached:
                    self.mission_done = True
                    message = "Returned to starting position and orientation; parked"
                    if oriented and self.home_reason:
                        message += "; " + self.home_reason
                else:
                    message = (
                        "Return home unsuccessful; retrying in 10 seconds"
                        if self.home_attempts < 3
                        else "Return home failed after 3 attempts; parked"
                    )

                if not reached and self.home_attempts >= 3 and oriented:
                    self.mission_done = True
                    message = "Return home failed after 3 attempts; stopped away from base"
                self.next_goal = now + 10.0
                self.idle_message = None
                self.note(message)
                return
            if reached:
                if oriented:
                    self.exhausted_since = None
                    self.last_frontier_progress = now
                    self.no_frontier_since = None
                self.excluded.append((*self.goal[:2], now + RETRY_AFTER_S))
            elif retry:
                self.record_failure(now)
            self.get_logger().info(message)
            self.status_pub.publish(String(data=message))
            self.future = self._goal_handle = self.goal = None
            self.phase = "idle"
            self.next_goal = now + (2.0 if self.cancel_since is not None else 0.1)
            self.cancel_since = self.idle_message = None

        def step(self):
            if self.mission_done:
                return
            now = time.monotonic()
            fresh_map = self.grid is not None and now - self.map_received <= MAP_STALE_S
            if self.future is not None:
                if self.phase.startswith("plan_"):
                    self.advance_plan(now)
                else:
                    self.advance(now, fresh_map)
                return
            if now < self.next_goal:
                return
            if not fresh_map:
                self.note("Waiting for a fresh live /map")
                return
            if not self.fresh_scan():
                self.note("Waiting for a fresh /scan")
                return
            if not self.nav_ready():
                self.note("Waiting for active Nav2")
                return
            tf = self.live_pose()
            if tf is None:
                self.note("Waiting for a fresh map -> base_link")
                return
            pos = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            if self.home is None:
                self.home = (pos.x, pos.y, yaw)
                self.last_frontier_progress = now
                self.get_logger().info(
                    f"Saved starting pose: x={pos.x:.2f}, "
                    f"y={pos.y:.2f}, yaw={math.degrees(yaw):.1f} deg"
                )

            if oriented:
                start = (pos.x, pos.y, yaw)
                reason = self.plan_input_problem(now, start)
                if reason:
                    self.note(reason)
                    return
                exhausted = self.exhausted_since is not None and now-self.exhausted_since >= MINI_EXHAUSTED_S
                no_progress = self.last_frontier_progress is not None and now-self.last_frontier_progress >= MINI_NO_PROGRESS_S
                if self.home_requested or exhausted or no_progress:
                    if not self.home_requested:
                        boundary = large_frontiers((self.grid == 0) & adjacent(self.grid < 0, outside=True),
                                                   max(3, math.ceil(frontier_size/self.geometry[0])))
                        self.home_reason = ("Exploration incomplete: remaining frontiers not reached" if boundary.any()
                                            else "No qualifying map frontiers remain; coverage not guaranteed")
                        self.note(self.home_reason + "; returning home")
                    self.home_requested = True
                    self.start_home(now, pos.x, pos.y)
                else:
                    self.find_lattice_goal(now, start)
                return
            if self.home_requested:
                self.start_home(now, pos.x, pos.y)
                return
            if self.costs is None or now - self.cost_received > 5.0:
                self.note("Waiting for a fresh global costmap")
                return
            reachable, start_cost = self.navfn_reach(pos.x, pos.y)
            if reachable is None:
                self.note("Robot pose is on or outside the global costmap border")
                return
            if start_cost >= 253 and reachable.sum() == 1:
                self.note(f"Start cell cost {start_cost}; no traversable adjacent global cell")
                return
            mask = connected_candidates(self.candidates(), self.geometry, reachable, self.cost_geometry)
            if not mask.any():
                self.no_frontier(now, pos.x, pos.y)
                return
            while self.rejected and self.rejected[0][2] <= now:
                self.rejected.popleft()
            while self.excluded and self.excluded[0][2] <= now:
                self.excluded.popleft()
            excluded = [(x, y) for x, y, _ in self.excluded]
            excluded += [(x, y) for x, y, _ in self.rejected]
            held = self.failed_goal_zones(pos.x, pos.y)
            self.goal = choose_goal(mask, self.geometry, pos.x, pos.y, excluded + held,
                                    exclusion_radius, yaw, min_distance)
            if self.goal is None:
                # Test the same candidates without temporary exclusion circles.
                # Do not mistake cooldowns (60/120 s) for completed exploration.
                available_later = choose_goal(
                    mask, self.geometry, pos.x, pos.y,
                    held + [(x, y) for x, y, _ in self.excluded], exclusion_radius, yaw, min_distance)
                if available_later is not None:
                    expiries = [expiry for _, _, expiry
                                in list(self.excluded) + list(self.rejected)
                                if expiry > now]
                    if expiries:
                        self.no_frontier_since = None
                        self.next_goal = now + 1.0
                        remaining = max(0, min(expiries) - now)
                        self.note(
                            f"Frontiers temporarily excluded; next cooldown expires "
                            f"in {remaining:.0f} s. Continuing exploration afterward.")
                        return
                self.no_frontier(now, pos.x, pos.y)
                return
            self.no_frontier_since = None
            self.dispatch_position = (pos.x, pos.y)
            self.goal_budget_s = max(60.0, 20.0 + math.hypot(
                self.goal[0]-pos.x, self.goal[1]-pos.y)/0.10)
            self.get_logger().info(f"Exploring toward map ({self.goal[0]:.2f}, {self.goal[1]:.2f}) m")
            self.send_navigation(now)

        def plan_input_problem(self, now, start):
            if start is None:
                return "Waiting for a fresh map -> base_link"
            if self.map_grid is None or now - self.map_received > MAP_STALE_S:
                return "Waiting for a fresh live /map"
            if self.cost_grid is None or now - self.cost_received > 5.0:
                return "Waiting for a fresh global costmap"
            # An idle monitor can retain its last transition until the next command.
            # Fresh scans gate every probe. The monitor checks the actual command again.
            if not self.fresh_scan() or (self.invalid_source and now - self.invalid_reported <= .5):
                return "Waiting for fresh scan data after a Collision Monitor source interruption"
            if not all(math.isclose(grid.res, LATTICE_RESOLUTION, abs_tol=1e-7)
                       for grid in (self.map_grid, self.cost_grid)):
                return "Lattice requires 0.02 m cells in both the map and global costmap"
            if not self.planner.server_is_ready() or not self.follow.server_is_ready():
                return "Waiting for /compute_path_to_pose and /follow_path"
            if not pose_fits(start, extents, (self.map_grid, self.cost_grid)):
                return "Start footprint intersects occupied, unknown or out-of-map space"
            return None

        def find_lattice_goal(self, now, start):
            x, y, yaw = start
            grids = self.map_grid, self.cost_grid
            held = self.failed_goal_zones(x, y)
            excluded = held + [(gx, gy) for gx, gy, until in (*self.excluded, *self.rejected) if until > now]
            mask = self.candidates()
            geometry_key = self.geometry, mask.shape
            if (self.goal_search is None or self.search_geometry != geometry_key
                    or math.dist(start[:2], self.search_start[:2]) > .05
                    or abs(angle_delta(yaw, self.search_start[2])) > .15):
                xs, ys, _, distances, scores = scored_goals(
                    mask, self.geometry, x, y, excluded, exclusion_radius, yaw, min_distance,
                    preferred_distance=.45)
                order = np.argsort(scores, kind="stable")
                self.goal_search = iter(zip(xs[order], ys[order]))
                self.search_start, self.search_geometry = start, geometry_key
            # Yield to scan, costmap and TF subscriptions between small selection batches.
            for _ in range(16):
                if not self.heading_options:
                    point = next(self.goal_search, None)
                    if point is None:
                        self.goal_search = None
                        if self.exhausted_since is None:
                            self.exhausted_since = now
                        self.next_goal = now + 1.
                        self.note("No eligible frontier; retrying briefly before return home")
                        return
                    gx, gy = map(float, point)
                    if not mask[grid_cell(gx, gy, self.geometry)]:
                        continue
                    self.heading_options = fitting_headings(gx, gy, start, headings, extents, grids, ORIENTED_GOAL_MARGIN)
                while self.heading_options:
                    candidate = self.heading_options.pop(0)
                    cell = grid_cell(*candidate[:2], self.geometry)
                    if not (0 <= cell[0] < mask.shape[0] and 0 <= cell[1] < mask.shape[1] and mask[cell]):
                        continue
                    if math.dist(candidate[:2], start[:2]) < min_distance:
                        continue
                    if any(math.dist(candidate[:2], p) < exclusion_radius for p in excluded):
                        continue
                    cr, cc = grid_cell(*candidate[:2], self.cost_geometry)
                    if not (0 <= cr < self.costs.shape[0] and 0 <= cc < self.costs.shape[1] and self.costs[cr,cc] < 253):
                        continue
                    if not pose_fits(candidate, extents, grids, ORIENTED_GOAL_MARGIN):
                        continue
                    self.goal = candidate
                    self.dispatch_position = start[:2]
                    self.no_frontier_since = None
                    self.goal_budget_s = max(60., 20. + math.dist(candidate[:2], start[:2]) / .10)
                    self.begin_plan(now)
                    return
            self.note("Checking rectangle headings at frontier approaches")

        def begin_plan(self, now):
            request = ComputePathToPose.Goal()
            request.goal = self.pose()
            request.planner_id = "GridBased"
            request.use_start = False
            self.plan_invalid = None
            self.plan_deadline = now + 4.0
            self.plan_handle = None
            self.future = self.planner.send_goal_async(request)
            self.phase = "plan_handle"
            self.note(f"Checking lattice path to ({self.goal[0]:.2f}, {self.goal[1]:.2f}) "
                      f"at {math.degrees(self.goal[2]):.0f} degrees")

        def abandon_plan(self, now, reason):
            # A slow acknowledgement can still deliver a handle after our deadline.
            if self.phase == "plan_handle":
                def cancel_late(future):
                    if not future.cancelled() and future.exception() is None:
                        handle = future.result()
                        if handle is not None and handle.accepted:
                            handle.cancel_goal_async()
                self.future.add_done_callback(cancel_late)
            self.finish(now, reason, retry=False)
            self.next_goal = now + 2.

        def decline_heading(self, now, reason):
            if self.heading_options and not self.returning_home:
                self.note(f"{reason}. Trying another approach heading")
                self.future = self.goal = None
                self.phase, self.next_goal = "idle", now + .25
            else:
                self.finish(now, reason)
                self.next_goal = max(self.next_goal, now + .25)

        def advance_plan(self, now):
            tf = self.live_pose()
            start = None
            if tf is not None:
                p, q = tf.transform.translation, tf.transform.rotation
                start = (p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))
            reason = self.plan_input_problem(now, start)
            if now >= self.plan_deadline:
                reason = reason or "Lattice preflight timed out"
            if reason and self.plan_invalid is None:
                self.plan_invalid = reason
                if self.plan_handle is not None:
                    self.plan_handle.cancel_goal_async()
                self.note(reason)
            if not self.future.done():
                if now >= self.plan_deadline + 2.0 or not self.planner.server_is_ready():
                    self.abandon_plan(now, self.plan_invalid or "Planner disconnected")
                return
            if self.future.cancelled() or self.future.exception() is not None:
                self.abandon_plan(now, "Lattice action transport interrupted")
                return
            reply = self.future.result()
            if reply is None:
                self.abandon_plan(now, "Planner connection ended without a reply")
                return
            if self.phase == "plan_handle":
                if not reply.accepted:
                    self.abandon_plan(now, "Planner rejected preflight; waiting for active Nav2")
                    return
                self.plan_handle = reply
                self.phase = "plan_result"
                self.future = reply.get_result_async()
                if self.plan_invalid:
                    reply.cancel_goal_async()
                return
            if self.plan_invalid:
                self.abandon_plan(now, self.plan_invalid)
                return
            code = int(reply.result.error_code)
            if reply.status != GoalStatus.STATUS_SUCCEEDED or code:
                message = f"Lattice preflight status={reply.status}, error={code}: {reply.result.error_msg}"
                if reply.status == GoalStatus.STATUS_ABORTED and code in (206, 208):
                    self.decline_heading(now, message)
                else:
                    self.abandon_plan(now, message)
                return
            poses = plan_poses(reply.result.path, start, self.goal, ORIENTED_GOAL_TOLERANCE + LATTICE_RESOLUTION)
            if not poses:
                self.abandon_plan(now, "Planner returned an empty, stale or inconsistent map path")
                return
            problem = swept_path_problem(poses, extents, (self.map_grid, self.cost_grid))
            if problem:
                self.decline_heading(now, f"Lattice path blocked: {problem}")
                return
            if stop_zone:
                problem = stopping_path_problem(poses[1:], stop_zone, (self.map_obstacles, self.cost_obstacles))
                if problem:
                    self.decline_heading(now, f"Lattice path blocked: {problem}")
                    return
            # A tolerance endpoint is still subject to the same approach clearance.
            if not self.returning_home and not pose_fits(poses[-1], extents, (self.map_grid, self.cost_grid), ORIENTED_GOAL_MARGIN):
                self.decline_heading(now, "Planner endpoint lacks approach clearance")
                return
            if self.returning_home and (math.dist(poses[-1][:2], self.home[:2]) > .06 or
                                        abs(angle_delta(poses[-1][2], self.home[2])) > .10):
                self.decline_heading(now, "Planner endpoint does not satisfy home pose")
                return
            if not self.fresh_scan() or self.live_pose() is None or not self.follow.server_is_ready():
                self.abandon_plan(now, "Navigation, scan or transform unavailable after checking the path")
                return
            if not self.returning_home:
                r, c = grid_cell(*self.goal[:2], self.geometry)
                mask = self.candidates()
                if not (0 <= r < mask.shape[0] and 0 <= c < mask.shape[1] and mask[r, c]):
                    self.abandon_plan(now, "Frontier changed during lattice preflight")
                    return
                self.confirmed = self.goal
            self.get_logger().info(f"Lattice preflight passed ({len(poses)-1} planner poses)")
            self.accepted_path = reply.result.path
            self.route_poses, self.route_index = poses, 0
            self.route_revision = (self.map_revision, self.cost_revision)
            self.send_navigation(now)

        def advance(self, now, fresh_map):
            if not self.future.done():
                if self.phase == "nav_result":
                    if self.cancel_since is not None:
                        if now-self.cancel_since > 5.0:
                            raise RuntimeError("Navigation did not finish canceling; shutting down")
                    else:
                        reason = None
                        if not fresh_map or self.live_pose() is None:
                            reason = "map or map pose stale"
                        elif oriented and (now - self.cost_received > 5.0 or
                                           not math.isclose(self.cost_geometry[0], LATTICE_RESOLUTION, abs_tol=1e-7)):
                            reason = "global costmap unavailable"
                        elif not self.fresh_scan() or self.invalid_source and self.stop_window.blocked(now):
                            reason = "scan unavailable"
                        elif self.stop_window.blocked(now):
                            reason = "repeated Collision Monitor stops"
                        elif now-self.phase_since > self.goal_budget_s:
                            reason = "goal timeout"
                        if not reason and oriented:
                            tf = self.live_pose()
                            if tf is None:
                                reason = "map or map pose stale"
                            else:
                                p, q = tf.transform.translation, tf.transform.rotation
                                start = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
                                self.route_index, remaining = remaining_path(self.route_poses, start, self.route_index, extents)
                                if now-self.route_published_at >= 2.0:
                                    display_path = deepcopy(self.accepted_path)
                                    display_path.header.stamp = self.get_clock().now().to_msg()
                                    self.route_pub.publish(display_path)
                                    self.route_published_at = now
                                revision = (self.map_revision, self.cost_revision)
                                if revision != self.route_revision:
                                    self.route_revision = revision
                                    problem = swept_path_problem(remaining, extents, (self.map_grid, self.cost_grid))
                                    if not problem and stop_zone:
                                        problem = stopping_path_problem(remaining[1:], stop_zone, (self.map_obstacles, self.cost_obstacles))
                                    if problem:
                                        self.get_logger().info(f"Updated map invalidated route: {problem}")
                                        reason = "validated route invalidated by map update"
                        if reason:
                            self.get_logger().warn(f"Canceling goal: {reason}")
                            self._cancel_reason = reason
                            self._goal_handle.cancel_goal_async()
                            self.cancel_since = now
                elif now-self.phase_since > 10.0:
                    raise RuntimeError(f"Nav2 action timed out in {self.phase}; shutting down")
                return

            reply = self.future.result()
            if self.phase == "nav_handle":
                if not reply.accepted:
                    self.finish(now, f"Nav2 rejected {self.phase}; waiting for Nav2", retry=False)
                    return
                self._goal_handle = reply
                self.future = reply.get_result_async()
                self.phase = "nav_result"
                self.phase_since = now
            else:
                reached = reply.status == GoalStatus.STATUS_SUCCEEDED
                result = reply.result
                code = int(getattr(result, 'error_code', 0))
                detail = str(getattr(result, 'error_msg', ''))
                transient = (not reached and transient_navigation_failure(
                    reply.status, code, detail, getattr(self, '_cancel_reason', '')))
                if oriented and code in (201, 202, 203, 204, 205, 207):
                    transient = True
                if reached and oriented and self.returning_home:
                    tf = self.live_pose()
                    if tf is None:
                        reached, transient = False, True
                    else:
                        p, q = tf.transform.translation, tf.transform.rotation
                        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                        reached = math.dist((p.x,p.y), self.home[:2]) <= .10 and abs(angle_delta(yaw,self.home[2])) <= .12
                if reached:
                    message = "Reached frontier approach"
                elif transient:
                    message = (
                        f"Navigation interrupted (status={reply.status}, error={code}): "
                        f"{detail or getattr(self, '_cancel_reason', '') or 'canceled'}. "
                        "No frontier excluded; retry after 1 s when navigation data is fresh.")
                else:
                    message = (
                        f"Navigation failed (status={reply.status}, error={code}): "
                        f"{detail or 'unspecified failure'}; applying regional retry limit")
                self.finish(now, message, reached=reached, retry=not transient)

    rclpy.init(args=[])
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
