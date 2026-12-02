#!/usr/bin/env python3
"""Exchange local SLAM submaps, pose, intent and reciprocal scan constraints."""
import argparse
import json
import math
import os
import threading
import time
from collections import deque
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import ProxyHandler, Request, build_opener

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from core import Grid, MAX_BODY, SEPARATION, agreement, inverse, merge, near_transform, register, transform
from distributed import ScanMatcher, compose, consensus, worthwhile_refinement
from diagnostics import Diagnostics
from inspection import Inspector, pose_state
from map_archive import SharedArchive
from map_clearance import (
    RecentFreeEvidence, cell_corners, cell_values, nearby_occupied_cells,
    observed_free_cells, peer_only_body_cells, scan_corroborates_clearance,
)
from navigation_clearance import PHYSICAL_FOOTPRINT_TOPIC, body_polygon
from peer_scan import MAPPING_SCAN_TOPIC, peer_returns
from route_priority import remaining_route

PROTOCOL = 2
POSE_TTL = 0.9
MAP_TTL = 15.0


def json_bytes(obj: object) -> bytes:
    return json.dumps(obj, allow_nan=False, separators=(",", ":")).encode()


def pose_ok(pose: object) -> bool:
    return (isinstance(pose, (list, tuple)) and len(pose) == 3
            and all(type(x) in (int, float) and math.isfinite(x) for x in pose))


def tf_pose(tf: object) -> tuple:
    p, q = tf.transform.translation, tf.transform.rotation
    return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class PeerNode(Node):
    def __init__(self, robot: str, url: str, port: int, run_id: str, radius: float) -> None:
        super().__init__("cooperative_peer")
        self.robot = robot
        self.peer = "swarm2" if robot == "swarm1" else "swarm1"
        self.url, self.run_id, self.radius = url.rstrip("/"), run_id, radius
        self.owner = robot == "swarm1"
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.raw_msg = self.raw = self.packet = self.remote_map = None
        self.last_map_pub_at = -math.inf
        self.last_map_revision = None
        self.raw_at = self.pose_at = self.peer_at = self.intent_at = -math.inf
        self.pose = self.intent = self.remote = self.alignment = self.output = None
        self.scan = self.edge = None
        self.navigation_scans = deque(maxlen=3)
        self.recent_free = RecentFreeEvidence()
        self.free_evidence_transform = None
        self.navigation_map_status = None
        self.navigation_home = None
        self.mapping_scan_skipped = 0
        self.peer_pose_sample = None
        self.peer_stable_since = None
        self.peer_round_trip = math.inf
        self.pose_tf_age = math.inf
        self.remote_debug = None
        self.registration = {"reason": "Waiting for two local maps"}
        self.last_scan = self.edge_at = -math.inf
        self.previous_seed = self.checked = None
        self.registered = False
        self.generation = self.closures = 0
        self.last_pair = None
        self.mode = "Waiting for local SLAM"
        self.guard_status = ""
        self.guard_hold = None
        self.guard_hold_at = -math.inf
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.map_pub = self.create_publisher(OccupancyGrid, "/swarm/merged_map", qos)
        self.mapping_scan_pub = self.create_publisher(LaserScan, MAPPING_SCAN_TOPIC, 1)
        self.setup_body_footprint()
        self.peer_pub = self.create_publisher(String, "/swarm/peer", qos)
        self.status_pub = self.create_publisher(String, "/swarm/status", qos)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, sensor)
        self.create_subscription(LaserScan, "/scan", self.on_scan, sensor)
        from geometry_msgs.msg import PoseStamped
        self.create_subscription(PoseStamped, "/swarm/home_pose", self.on_navigation_home, qos)
        self.create_subscription(String, "/swarm/reservation", self.on_intent, 10)
        self.create_subscription(String, "/swarm/guard", self.on_guard, qos)
        self.create_subscription(String, "/swarm/yield_hold", self.on_guard_hold, 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_timer(0.10, self.publish_state)
        self.create_timer(0.75, self.publish_map)
        self.debug = Diagnostics(self)
        archive_path = Path(__file__).with_name("runtime") / self.robot / "last_shared.json"
        self.archive = SharedArchive(archive_path)
        self.inspector = Inspector(self)
        self.http = ThreadingHTTPServer(("127.0.0.1", port), self.handler())
        self.threads = [threading.Thread(target=f, daemon=True) for f in (
            self.http.serve_forever, self.state_loop, self.map_loop, self.debug_loop,
            self.registration_loop, self.archive_loop)]
        for thread in self.threads:
            thread.start()

    def setup_body_footprint(self) -> None:
        from geometry_msgs.msg import Point32, PolygonStamped

        publisher = self.create_publisher(PolygonStamped, PHYSICAL_FOOTPRINT_TOPIC, 1)
        message = PolygonStamped()
        message.header.frame_id = "base_link"
        message.polygon.points = [Point32(x=x, y=y) for x, y in body_polygon(self.radius)]

        def publish() -> None:
            message.header.stamp = self.get_clock().now().to_msg()
            publisher.publish(message)

        self.create_timer(0.10, publish)

    def handler(self) -> type:
        node = self
        html = Path(__file__).with_name("viewer.html").read_bytes()
        js = Path(__file__).with_name("viewer.js").read_bytes()

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                self.connection.settimeout(3)
                if self.path.startswith("/inspect/"):
                    try:
                        payload, mime, filename = node.inspector.get(self.path)
                    except (ValueError, KeyError, TypeError) as error:
                        self.reply(400, json_bytes({"error": str(error)}), "application/json")
                        return
                    self.reply(200, payload if isinstance(payload, bytes) else json_bytes(payload),
                               mime, filename)
                    return
                with node.lock:
                    if self.path == "/state":
                        obj = node.state()
                    elif self.path == "/map" and node.packet:
                        obj = dict(run_id=node.run_id, grid=node.packet)
                    elif self.path == "/view":
                        obj = node.view()
                    elif self.path == "/debug":
                        obj = node.debug_state()
                    else:
                        obj = None
                if obj is not None:
                    body, mime = json_bytes(obj), "application/json"
                elif self.path == "/":
                    body, mime = html, "text/html; charset=utf-8"
                elif self.path == "/viewer.js":
                    body, mime = js, "text/javascript; charset=utf-8"
                else:
                    self.send_error(404)
                    return
                self.reply(200, body, mime)

            def reply(self, code, body, mime, filename=None):
                self.send_response(code)
                if filename:
                    self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
                self.send_header("Content-Type", mime)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except OSError:
                    pass

            def log_message(self, *_: object) -> None:
                pass

        return Handler

    def state(self) -> dict:
        now = time.monotonic()
        intent = self.intent if now-self.intent_at < 1.0 else None
        if intent and intent.get("goal") and self.output:
            plan = self.debug.state().get("navigation") or {}
            route = remaining_route(plan.get("points"), self.pose, intent["goal"])
        else:
            route = None
        remote_intent = (self.remote or {}).get("intent")
        return dict(protocol=PROTOCOL, robot=self.robot, run_id=self.run_id,
                    radius=self.radius, revision=self.packet["revision"] if self.packet else None,
                    map_age=now-self.raw_at if self.packet else None,
                    pose=self.pose if now-self.pose_at < 0.35 else None,
                    pose_age=(self.pose_tf_age+now-self.pose_at
                              if self.pose is not None and now-self.pose_at < 0.35 else None),
                    intent=intent, route=route,
                    held_for=self.guard_hold if now-self.guard_hold_at < 0.4 else None,
                    seen_intent=remote_intent.get("token") if remote_intent and now-self.peer_at < POSE_TTL else None,
                    alignment=self.alignment if self.owner else None,
                    accepted=self.output["alignment"]["id"] if self.output else None,
                    edge=self.edge if self.edge and now-self.edge_at < 3.0 else None,
                    lineage=self.output["alignment"]["lineage"] if self.output else None,
                    guard=self.guard_status)

    def on_map(self, msg: OccupancyGrid) -> None:
        if msg.header.frame_id == "map":
            with self.lock:
                self.raw_msg = msg, time.monotonic()

    def on_navigation_home(self, msg) -> None:
        point = msg.pose.position
        if msg.header.frame_id == "map" and all(math.isfinite(v) for v in (point.x, point.y)):
            self.navigation_home = (point.x, point.y)

    def on_guard_hold(self, msg: String) -> None:
        with self.lock:
            self.guard_hold = msg.data or None
            self.guard_hold_at = time.monotonic()

    def on_guard(self, msg: String) -> None:
        self.guard_status = msg.data

    def on_intent(self, msg: String) -> None:
        try:
            intent = json.loads(msg.data)
            if intent["run_id"] == self.run_id and (intent["goal"] is None or pose_ok(intent["goal"])):
                with self.lock:
                    self.intent, self.intent_at = intent, time.monotonic()
        except (ValueError, TypeError, KeyError):
            pass

    def scan_for_mapping(self, msg: LaserScan, now: float) -> LaserScan:
        with self.lock:
            if not self.paired(now):
                return msg
            remote, output = self.remote, self.output
            received, stable_since = self.peer_at, self.peer_stable_since
            round_trip = self.peer_round_trip
        pose, age = remote.get("pose"), remote.get("pose_age")
        if (not pose_ok(pose) or type(age) not in (int, float)
                or not -0.05 <= age <= 0.20 or now-received+round_trip+age >= 0.32
                or stable_since is None or received-stable_since < 0.15
                or remote.get("accepted") != output["alignment"]["id"]):
            return msg
        try:
            stamp = Time.from_msg(msg.header.stamp)
            scan_age = (self.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
            if not -0.03 <= scan_age < 0.24:
                return msg
            scanner = compose(tf_pose(self.tf.lookup_transform("map", "odom", Time())),
                              tf_pose(self.tf.lookup_transform("odom", msg.header.frame_id, stamp)))
        except (TransformException, ValueError):
            return msg
        local_peer = compose(output["pose"], pose)
        x, y = transform([local_peer[:2]], inverse(scanner))[0]
        values = np.asarray(msg.ranges)
        hits = peer_returns(values, msg.angle_min, msg.angle_increment, msg.range_min,
                            msg.range_max, (x, y), remote["radius"])
        self.mapping_scan_skipped = int(np.count_nonzero(hits))
        if not self.mapping_scan_skipped:
            return msg
        # Use a finite, below-minimum no-return for the mapping copy; do not
        # replace with max range, which could mark space behind the peer free.
        filtered = deepcopy(msg)
        values = values.copy()
        values[hits] = 0.0
        filtered.ranges = values.tolist()
        return filtered

    def on_scan(self, msg: LaserScan) -> None:
        now = time.monotonic()
        self.navigation_scans.append(msg)
        self.mapping_scan_skipped = 0
        msg = self.scan_for_mapping(msg, now)
        self.mapping_scan_pub.publish(msg)
        if now-self.last_scan < 0.8:
            return
        try:
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
            if not -0.03 <= age < 0.35:
                return
            # Put scan endpoints in odom at acquisition time. Apply the latest
            # map correction only when matching the keyframe.
            scan_pose = tf_pose(self.tf.lookup_transform("odom", msg.header.frame_id, stamp))
            map_from_odom = tf_pose(self.tf.lookup_transform("map", "odom", Time()))
            ranges = np.asarray(msg.ranges, dtype=float)
            a = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
            keep = np.isfinite(ranges) & (ranges > max(0.18, msg.range_min))
            keep &= ranges < min(8.0, msg.range_max-0.05)
            a, ranges = a[keep], ranges[keep]
            step = max(1, math.ceil(len(ranges)/400))
            xy = np.column_stack((ranges*np.cos(a), ranges*np.sin(a)))[::step]
            points = transform(xy, scan_pose)
            with self.lock:
                self.scan = (str(stamp.nanoseconds), points, map_from_odom, now)
            self.last_scan = now
        except TransformException:
            return  # drop that keyframe rather than pairing a scan with the wrong pose

    def fetch(self, endpoint: str, timeout: float) -> dict:
        request = Request(self.url+endpoint, headers={"Accept": "application/json"})
        with build_opener(ProxyHandler({})).open(request, timeout=timeout) as response:
            body = response.read(MAX_BODY+1)
        if len(body) > MAX_BODY:
            raise ValueError("Peer response too large")
        return json.loads(body)

    def state_loop(self) -> None:
        while not self.stop.is_set():
            try:
                requested = time.monotonic()
                state = self.fetch("/state", 0.45)
                received = time.monotonic()
                if (state["protocol"] != PROTOCOL or state["robot"] != self.peer
                        or not isinstance(state["run_id"], str)
                        or not 0.03 <= state["radius"] <= 1.0
                        or state["pose"] is not None and not pose_ok(state["pose"])):
                    raise ValueError("Wrong robot or protocol")
                with self.lock:
                    if self.remote and self.remote["run_id"] != state["run_id"]:
                        self.alignment = self.output = self.edge = self.remote_map = None
                        self.previous_seed = self.checked = self.last_pair = None
                        self.closures = 0
                        self.remote_debug = None
                        self.registration = {"reason": "Peer restarted; waiting for new maps"}
                    sample = self.peer_pose_sample
                    pose = state["pose"]
                    if not pose_ok(pose):
                        self.peer_stable_since = None
                    elif (sample is None or sample[0] != state["run_id"] or received-sample[2] > 0.40
                          or math.dist(sample[1][:2], pose[:2]) > 0.025):
                        self.peer_stable_since = received
                    self.peer_pose_sample = (state["run_id"], pose, received) if pose_ok(pose) else None
                    self.remote, self.peer_at = state, received
                    self.peer_round_trip = received-requested
            except (OSError, ValueError, KeyError, TypeError):
                pass
            self.stop.wait(0.16)

    def map_loop(self) -> None:
        while not self.stop.is_set():
            try:
                with self.lock:
                    raw = self.raw_msg
                    self.raw_msg = None
                    remote, cached = self.remote, self.remote_map
                if raw is not None:
                    msg, at = raw
                    origin = msg.info.origin
                    q = origin.orientation
                    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
                    grid = Grid(data, msg.info.resolution, origin.position.x, origin.position.y, yaw)
                    packet = grid.packet()
                    with self.lock:
                        self.raw, self.packet, self.raw_at = grid, packet, at
                if remote and remote["revision"] and (not cached or
                        (cached[0], cached[1]["revision"]) != (remote["run_id"], remote["revision"])):
                    response = self.fetch("/map", 1.5)
                    grid = Grid.unpack(response["grid"])
                    with self.lock:
                        # A newer revision in the same run is valid. Fetching
                        # map data does not delay the independent state channel.
                        if self.remote and response["run_id"] == self.remote["run_id"]:
                            self.remote_map = response["run_id"], response["grid"], grid, time.monotonic()
            except (OSError, ValueError, KeyError, TypeError) as error:
                self.get_logger().warn(f"Map transfer or conversion: {error}", throttle_duration_sec=5.0)
            self.stop.wait(0.65)

    def snapshot(self) -> tuple | None:
        with self.lock:
            now = time.monotonic()
            remote, cached = self.remote, self.remote_map
            if (self.raw is None or not remote or not cached or cached[0] != remote["run_id"]
                    or now-self.raw_at > MAP_TTL or now-self.peer_at > POSE_TTL
                    or remote["map_age"] is None or remote["map_age"] + now-self.peer_at > MAP_TTL
                    or cached[1]["revision"] != remote["revision"] and now-cached[3] > 5.0):
                return None
            epochs = {self.robot: self.run_id, self.peer: remote["run_id"]}
            return self.raw, cached[2], (self.packet["revision"], cached[1]["revision"]), epochs, remote

    def registration_loop(self) -> None:
        while not self.stop.is_set():
            try:
                self.update_registration()
            except (ValueError, TypeError, KeyError, OverflowError, np.linalg.LinAlgError) as error:
                self.get_logger().warn(f"Alignment refused: {error}", throttle_duration_sec=5.0)
                with self.lock:
                    self.output = None
            self.stop.wait(1.5 if self.registered else 3.0)

    def update_registration(self) -> None:
        snap = self.snapshot()
        if snap is None:
            return
        local, peer, key, epochs, remote = snap
        with self.lock:
            active = self.alignment if self.owner else remote.get("alignment")
            scan, old_output = self.scan, self.output
        if active and (active["epochs"] != epochs or not pose_ok(active["pose"])):
            active = None
        if self.owner and active is None and key != self.checked:
            self.checked = key
            report = {}
            result = register(local, peer, report)
            self.registration = report
            if result is not None:
                pose, quality = result
                previous = self.previous_seed
                if previous and previous[0] == epochs and near_transform(previous[1], pose):
                    self.generation += 1
                    active = dict(epochs=epochs, pose=pose, id=self.generation,
                                  lineage=self.generation, closures=0)
                    self.registration = {**report, "reason": "Overlap verified; waiting for peer validation"}
                    self.get_logger().info(f"Overlap accepted: {quality}")
                else:
                    self.registration = {**report, "reason": "First fit passed; waiting for a second consistent snapshot pair"}
                self.previous_seed = epochs, pose
            else:
                self.previous_seed = None
        if active is None:
            if not self.owner:
                with self.lock:
                    self.output = self.edge = None
            return
        canonical = tuple(active["pose"])
        local_from_peer = canonical if self.owner else inverse(canonical)
        output_key = (key, active["id"])
        if not old_output or old_output["key"] != output_key:
            report = {}
            if agreement(local, peer, local_from_peer, report) is None:
                with self.lock:
                    self.registration = {**report, "reason": "Map agreement fell below threshold"}
                    self.output = self.edge = None
                    if self.owner:
                        self.alignment = self.previous_seed = None
                return
            grid, votes = merge(local, peer, local_from_peer, with_votes=True)
            packet = grid.packet()
            vote_packet = votes.packet()
            with self.lock:
                if not self.remote or self.remote["run_id"] != epochs[self.peer]:
                    return
                self.output = dict(key=output_key, alignment=active, pose=local_from_peer,
                                   grid=grid, packet=packet, votes=vote_packet)
                if self.owner:
                    self.alignment = active
                self.registration = {**self.registration, **report,
                                     "reason": "Overlap accepted"}

        # Each Pi computes a constraint from its own live LiDAR against the
        # other Pi's independently optimized submap. Commit only reciprocal,
        # same-generation edges agreeing in the swarm1<-swarm2 convention.
        if not scan or time.monotonic()-scan[3] > 3.0:
            return
        scan_id, points_odom, map_from_odom, _ = scan
        if self.edge and (self.edge["scan"], self.edge["id"]) == (scan_id, active["id"]):
            return
        estimate = ScanMatcher(peer).fit(transform(points_odom, map_from_odom),
                                         inverse(local_from_peer))
        edge = None
        if estimate is not None:
            edge = dict(id=active["id"], scan=scan_id, epochs=epochs,
                        pose=inverse(estimate) if self.owner else estimate)
        with self.lock:
            self.edge, self.edge_at = edge, scan[3]
        remote_edge = remote.get("edge")
        if (not self.owner or edge is None or not remote_edge or remote_edge["epochs"] != epochs
                or remote.get("accepted") != active["id"] or remote.get("lineage") != active["lineage"]
                or remote_edge["id"] != active["id"] or not pose_ok(remote_edge["pose"])):
            return
        pair = scan_id, remote_edge["scan"]
        if self.last_pair and (pair[0] == self.last_pair[0] or pair[1] == self.last_pair[1]):
            return
        refined = consensus(canonical, edge["pose"], remote_edge["pose"])
        if (refined is None or not worthwhile_refinement(canonical, refined)
                or agreement(local, peer, refined) is None):
            return
        self.last_pair = pair
        grid, votes = merge(local, peer, refined, with_votes=True)
        packet = grid.packet()
        vote_packet = votes.packet()
        self.generation += 1
        self.closures += 1
        active = dict(epochs=epochs, pose=refined, id=self.generation,
                      lineage=active["lineage"], closures=self.closures)
        with self.lock:
            if not self.remote or self.remote["run_id"] != epochs[self.peer]:
                return
            self.alignment = active
            self.output = dict(key=(key, active["id"]), alignment=active,
                               pose=refined, grid=grid, packet=packet, votes=vote_packet)

    def paired(self, now: float) -> bool:
        state, output = self.remote, self.output
        if not (state and output and now-self.peer_at < POSE_TTL and now-self.raw_at < MAP_TTL
                and state["map_age"] is not None and state["map_age"]+now-self.peer_at < MAP_TTL
                and output["alignment"]["epochs"][self.peer] == state["run_id"]):
            return False
        # Permit a one-generation lag during reciprocal refinements. The guard
        # has extra spacing for the bounded correction in flight.
        other = state.get("accepted")
        return (state.get("lineage") == output["alignment"]["lineage"]
                and type(other) is int and abs(other-output["alignment"]["id"]) <= 1)

    def publish_state(self) -> None:
        now = time.monotonic()
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
            age = (self.get_clock().now().nanoseconds
                   - tf.header.stamp.sec*10**9-tf.header.stamp.nanosec)*1e-9
            pose = tf_pose(tf) if -0.4 <= age < 0.55 else None
        except TransformException:
            pose = None
        with self.lock:
            self.pose, self.pose_at = pose if pose_ok(pose) else None, now
            self.pose_tf_age = age if pose is not None else math.inf
            state, output = self.remote, self.output
            paired = self.paired(now)
            self.registered |= self.output is not None
            fresh = bool(state and now-self.peer_at < POSE_TTL)
            intent = state.get("intent") if fresh else None
            own = self.intent if now-self.intent_at < 1.0 else None
            info = dict(robot=self.peer, registered=self.registered, ready=paired,
                        local_pose=self.pose, pose=None, goal=None, kind=None, separation_m=SEPARATION,
                        exploring=bool(intent and intent.get("kind") in ("explore", "yield")),
                        local_kind=own.get("kind") if own else None,
                        local_token=own.get("token") if own else None,
                        peer_held_for=state.get("held_for") if paired else None,
                        seen_intent=state.get("seen_intent") if fresh else None)
            if paired:
                if pose_ok(state["pose"]):
                    info.update(pose=compose(output["pose"], state["pose"]), radius=state["radius"])
                marker = intent.get("blocked_approach") if isinstance(intent, dict) else None
                if isinstance(marker, dict) and all(pose_ok(marker.get(key)) for key in ("at", "goal")):
                    info["blocked_approach"] = {
                        key: compose(output["pose"], marker[key]) for key in ("at", "goal")
                    }
                if intent and pose_ok(intent["goal"]):
                    info.update(goal=compose(output["pose"], intent["goal"]), kind=intent["kind"],
                                peer_token=intent.get("token"))
                    route = state.get("route")
                    if (isinstance(route, list) and 2 <= len(route) <= 33
                            and all(isinstance(p, list) and len(p) == 2 and
                                    all(type(v) in (int, float) and math.isfinite(v) for v in p)
                                    for p in route)):
                        info["route"] = transform(route, output["pose"]).tolist()
            if paired:
                count = output["alignment"]["closures"]
                mode = (f"Shared map · reciprocal SLAM constraints accepted: {count}"
                        if count else "Maps merged · matching live scans against peer submaps")
            elif self.registered:
                mode = "Shared alignment or link unavailable · cooperative motion held"
            elif fresh:
                mode = "Solo mapping · searching for distinctive overlap"
            else:
                mode = "Solo mapping · waiting for peer"
            if paired:
                self.archive.remember(output, self.run_id, state["run_id"])
        self.peer_pub.publish(String(data=json_bytes(info).decode()))
        if mode != self.mode:
            self.mode = mode
            self.get_logger().info(mode)
            self.status_pub.publish(String(data=mode))

    def scans_confirm_body_clear(self, pose: tuple) -> bool:
        scans = tuple(self.navigation_scans)[-2:]
        if len(scans) != 2:
            return False
        now = self.get_clock().now().nanoseconds
        previous_stamp = -1
        try:
            map_from_odom = tf_pose(self.tf.lookup_transform("map", "odom", Time()))
            for message in scans:
                stamp = Time.from_msg(message.header.stamp)
                if (stamp.nanoseconds <= previous_stamp
                        or not -0.03 <= (now-stamp.nanoseconds)*1e-9 < 0.5):
                    return False
                previous_stamp = stamp.nanoseconds
                base = tf_pose(self.tf.lookup_transform("odom", "base_link", stamp))
                if math.dist(compose(map_from_odom, base)[:2], pose[:2]) > 0.035:
                    return False
                sensor = tf_pose(self.tf.lookup_transform("base_link", message.header.frame_id, stamp))
                # Account for the sensor offset and reserve room outside the body.
                required = self.radius + 0.12 + math.hypot(*sensor[:2])
                if not scan_corroborates_clearance(np.asarray(message.ranges), message.angle_increment,
                                                   message.range_min, message.range_max, required):
                    return False
        except (TransformException, ValueError):
            return False
        return True

    def home_cells_with_free_rays(self, grid: Grid, cells: np.ndarray) -> np.ndarray:
        scans = tuple(self.navigation_scans)[-2:]
        if not len(cells) or len(scans) != 2:
            return cells[:0]
        half = grid.resolution/2
        corners = grid.points(*cells.T)[:, None, :] + np.array(
            [[-half, -half], [-half, half], [half, -half], [half, half]])
        now = self.get_clock().now().nanoseconds
        valid = np.ones(len(cells), dtype=bool)
        previous = -1
        try:
            correction = tf_pose(self.tf.lookup_transform("map", "odom", Time()))
            for msg in scans:
                stamp = Time.from_msg(msg.header.stamp)
                if stamp.nanoseconds <= previous or not -0.03 <= (now-stamp.nanoseconds)*1e-9 < 0.5:
                    return cells[:0]
                previous = stamp.nanoseconds
                scanner = compose(correction,
                    tf_pose(self.tf.lookup_transform("odom", msg.header.frame_id, stamp)))
                projected = transform(corners.reshape(-1, 2), inverse(scanner)).reshape(-1, 4, 2)
                valid &= observed_free_cells(projected, np.asarray(msg.ranges), msg.angle_min,
                                             msg.angle_increment, msg.range_min, msg.range_max)
        except (TransformException, ValueError):
            return cells[:0]
        return cells[valid]

    def clear_stale_observations(
        self, grid: Grid, pose: tuple, alignment: tuple, peer: tuple | None,
    ) -> np.ndarray:
        candidates = nearby_occupied_cells(grid, pose, 1.6)
        scans = tuple(self.navigation_scans)
        if not len(candidates) or len(scans) != 3:
            return candidates[:0]
        if len(candidates) > 900:
            distances = np.linalg.norm(grid.points(*candidates.T)-pose[:2], axis=1)
            candidates = candidates[np.argsort(distances, kind="stable")[:900]]
        corners = cell_corners(grid, candidates)
        now = self.get_clock().now().nanoseconds
        clear = np.ones(len(candidates), dtype=bool)
        new_hits = []
        previous = -1
        try:
            correction = tf_pose(self.tf.lookup_transform("map", "odom", Time()))
            old = self.free_evidence_transform
            if (old is None or math.dist(old[:2], correction[:2]) > 0.05
                    or abs(math.remainder(old[2]-correction[2], math.tau)) > 0.04):
                self.recent_free.cells.clear()
                self.free_evidence_transform = correction
            for i, msg in enumerate(scans):
                stamp = Time.from_msg(msg.header.stamp)
                age = (now-stamp.nanoseconds)*1e-9
                if (stamp.nanoseconds <= previous or not -0.03 <= age < 0.75
                        or i == len(scans)-1 and age >= 0.30):
                    return candidates[:0]
                previous = stamp.nanoseconds
                scanner = compose(correction,
                    tf_pose(self.tf.lookup_transform("odom", msg.header.frame_id, stamp)))
                ranges = np.asarray(msg.ranges, dtype=float)
                angles = msg.angle_min+np.arange(len(ranges))*msg.angle_increment
                valid = (np.isfinite(ranges) & np.isfinite(angles)
                         & (ranges >= msg.range_min) & (ranges > 0)
                         & (ranges <= msg.range_max))
                if np.count_nonzero(valid) < 12:
                    return candidates[:0]
                near = valid & (ranges <= 4.0)
                local_hits = np.column_stack((ranges[near]*np.cos(angles[near]),
                                              ranges[near]*np.sin(angles[near])))
                new_hits.append(transform(local_hits, scanner))
                projected = transform(corners.reshape(-1, 2), inverse(scanner)).reshape(-1, 4, 2)
                clear &= observed_free_cells(projected, ranges, msg.angle_min,
                                             msg.angle_increment, msg.range_min, msg.range_max)
        except (TransformException, ValueError):
            return candidates[:0]
        return self.recent_free.apply(grid, candidates, clear, np.vstack(new_hits), time.monotonic(),
                                      alignment, peer)

    def navigation_grid(self, grid: Grid, local: Grid, pose: tuple, alignment: tuple,
                        peer: tuple | None) -> tuple[Grid, tuple]:
        start = np.array([pose[:2]])
        original = int(cell_values(grid, start)[0])
        local_value = int(cell_values(local, start)[0])
        cells = peer_only_body_cells(grid, local, pose, self.radius)
        cleared = bool(len(cells) and self.scans_confirm_body_clear(pose))
        changes = cells if cleared else cells[:0]
        home = self.navigation_home
        home_cells = peer_only_body_cells(grid, local, home, self.radius) if home is not None else cells[:0]
        home_clear = self.home_cells_with_free_rays(grid, home_cells)
        scan_clear = self.clear_stale_observations(grid, pose, alignment, peer)
        changes = np.unique(np.vstack((changes, home_clear, scan_clear)), axis=0)
        if len(changes):
            data = grid.data.copy()
            data[changes[:, 0], changes[:, 1]] = 0
            grid = Grid(data, *grid.geometry)
        self.navigation_map_status = dict(local_cell=local_value, shared_cell=original,
            navigation_cell=int(cell_values(grid, start)[0]),
            peer_candidates=len(cells), peer_cleared=len(cells) if cleared else 0,
            home_candidates=len(home_cells), home_cleared=len(home_clear),
            scan_cleared=len(scan_clear))
        if home is not None:
            self.navigation_map_status["home_cell"] = int(cell_values(grid, np.array([home]))[0])
        return grid, tuple(map(tuple, changes))

    def publish_map(self) -> None:
        with self.lock:
            now = time.monotonic()
            paired = self.paired(now)
            grid = self.output["grid"] if paired else self.raw
            packet = self.output["packet"] if paired else self.packet
            if grid is None or packet is None or now-self.raw_at > MAP_TTL:
                return
            local = self.raw
            local_fresh = now-self.raw_at < 6.0
            pose = self.pose if now-self.pose_at < 0.35 else None
            alignment = None
            peer = None
            if paired:
                output = self.output
                alignment = (output["alignment"]["lineage"], output["alignment"]["id"])
                if pose_ok(self.remote["pose"]):
                    xy = compose(output["pose"], self.remote["pose"])[:2]
                    peer = (*xy, self.remote["radius"])
        cleared = ()
        if paired and local_fresh and local is not None and pose_ok(pose):
            grid, cleared = self.navigation_grid(grid, local, pose, alignment, peer)
        else:
            self.navigation_map_status = None
            self.recent_free.cells.clear()
        revision = (paired, packet["revision"], cleared)
        with self.lock:
            # Keep the explorer's freshness heartbeat, but avoid repeatedly
            # rebuilding Nav2's static layer for the same occupancy grid.
            if revision == self.last_map_revision and now-self.last_map_pub_at < 4.0:
                return
            self.last_map_revision, self.last_map_pub_at = revision, now
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(grid.resolution)
        msg.info.height, msg.info.width = grid.data.shape
        msg.info.origin.position.x, msg.info.origin.position.y = grid.x, grid.y
        msg.info.origin.orientation.z = math.sin(grid.yaw/2)
        msg.info.origin.orientation.w = math.cos(grid.yaw/2)
        msg.data = grid.data.ravel().tolist()
        self.map_pub.publish(msg)

    def view(self) -> dict:
        now = time.monotonic()
        remote, cached = self.remote, self.remote_map
        paired = self.paired(now)
        local = self.state()
        local["debug"] = self.debug_state()
        online = bool(remote and now-self.peer_at < POSE_TTL)
        debug = self.cached_debug(now) if online else {}
        registration = self.registration if self.owner or paired else debug.get("registration", self.registration)
        archive = self.archive.for_session(self.run_id, remote["run_id"] if remote else None)
        display = self.output if paired else archive
        peer = {**remote, "online": online, "debug": debug} if remote else dict(robot=self.peer, online=False)
        if display and not paired:
            # Preserve the shared picture and trails, but hide live overlays
            # until both robots agree on a fresh shared frame.
            local["online"] = peer["online"] = False
        return dict(
            mode=self.mode if not (archive and not paired) else
                "Last verified shared map · live alignment unavailable",
            local=local, remote=peer, registration=registration,
            archived=bool(archive and not paired),
            has_archive=self.archive.latest is not None,
            grids={self.robot: None if display else self.packet,
                   self.peer: cached[1] if cached and not display else None,
                   "shared": display["packet"] if display else None},
            shared=display["pose"] if display else None,
            votes=display.get("votes") if display else None,
        )

    def archive_loop(self) -> None:
        while not self.stop.wait(8.0):
            self.flush_archive()

    def flush_archive(self) -> None:
        try:
            self.archive.flush()
        except (OSError, ValueError) as error:
            self.get_logger().warn(f"Could not save last shared map: {error}", throttle_duration_sec=15.0)

    def debug_state(self) -> dict:
        debug = self.debug.state()
        if self.mapping_scan_skipped:
            debug["mapping_peer_returns"] = self.mapping_scan_skipped
        if self.navigation_map_status:
            debug["navigation_map"] = self.navigation_map_status
        scan = self.scan
        if scan and time.monotonic()-scan[3] < 1.8:
            debug["scan"] = transform(scan[1], scan[2]).round(4).tolist()
        return dict(debug, registration=self.registration, run_id=self.run_id)

    def cached_debug(self, now: float) -> dict:
        stored = self.remote_debug
        if stored and self.remote and stored[0]["run_id"] == self.remote["run_id"] and now-stored[1] < 2.5:
            return stored[0]
        return {}

    def debug_loop(self) -> None:
        while not self.stop.is_set():
            with self.lock:
                online = self.remote and time.monotonic()-self.peer_at < POSE_TTL
            if online:
                try:
                    data = self.fetch("/debug", 0.6)
                    with self.lock:
                        if self.remote and data.get("run_id") == self.remote["run_id"]:
                            self.remote_debug = data, time.monotonic()
                except (OSError, ValueError, KeyError, TypeError):
                    pass  # A missing debug channel has no effect on motion.
            self.stop.wait(0.85)

    def inspection_data(self, key: str) -> tuple:
        with self.lock:
            now = time.monotonic()
            local = self.state()
            remote = self.remote if self.remote and now-self.peer_at < POSE_TTL else None
            cached = self.remote_map
            paired = self.paired(now)
            if key == "last-shared" or (key == "shared" and not paired):
                archive = (self.archive.latest if key == "last-shared" else
                           self.archive.for_session(self.run_id, self.remote["run_id"] if self.remote else None))
                grid = archive["grid"] if archive else None
                version = archive["packet"]["revision"] if archive else None
                return grid, version, dict(version=version, radius=self.radius,
                    run_id=archive["run_id"] if archive else "", viewer_id=f"archive/{key}",
                    status=f"Recorded shared map · {archive['captured']}" if archive else
                           "No verified shared map has been recorded yet"), None
            if key == "shared":
                output = self.output
                grid, packet = (output["grid"], output["packet"]) if output else (None, None)
                robot, debug = local, self.debug_state()
                state = pose_state(robot, debug)
                scans = list(debug.get("scan", []))
                if output and remote:
                    peer_debug = self.cached_debug(now)
                    state["peer"] = pose_state(remote, peer_debug, output["pose"])
                    points = peer_debug.get("scan")
                    if points:
                        scans += transform(points, output["pose"]).tolist()
            elif key == self.robot:
                grid, packet = self.raw, self.packet
                robot, debug = local, self.debug_state()
                state = pose_state(robot, debug)
                scans = debug.get("scan", [])
            else:
                grid, packet = (cached[2], cached[1]) if cached else (None, None)
                robot, debug = remote or {}, self.cached_debug(now) if remote else {}
                state = pose_state(robot, debug)
                scans = debug.get("scan", [])
            version = packet["revision"] if packet else None
            state.update(version=version, run_id=robot.get("run_id", ""),
                         viewer_id=f"{self.run_id}/{key}")
            return grid, version, state, dict(points=scans, frame="map") if scans else None

    def close(self) -> None:
        self.stop.set()
        self.http.shutdown()
        self.http.server_close()
        for thread in self.threads:
            thread.join(timeout=2.0)
        self.flush_archive()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True, choices=("swarm1", "swarm2"))
    parser.add_argument("--peer-url", default="http://127.0.0.1:8769")
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument("--radius", required=True, type=float)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = PeerNode(args.robot, args.peer_url, args.port, os.environ["SWARM_RUN_ID"], args.radius)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
