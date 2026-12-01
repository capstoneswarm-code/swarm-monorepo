#!/usr/bin/env python3
"""Loopback live map, 2D points, distance/area inspection and offline exports.

Run from ~/Documents/swarm-mono with Kilted sourced. Forward TCP 8765 over SSH.
Publishes /robot_pose (geometry_msgs/PoseStamped) at 5 Hz while TF is fresh.
Map PNGs update at most once a second and transfer only when the grid changes.
"""

import argparse
from collections import OrderedDict
from copy import deepcopy
from pathlib import Path
import os
import socket
from urllib.parse import parse_qs, urlsplit

from clearance_overlay import footprint_geometry
from map_analysis import snapshot_payload, export_zip, validate_map, MAX_CELLS, scan_points
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import struct
from threading import Lock, Thread
import time
import zlib
from uuid import uuid4

import numpy as np


PAGE = Path(__file__).with_name('map_viewer.html').read_text()


def png_grid(grid):
    """A small grayscale PNG encoder; no plotting library required."""
    pixels = np.where(grid < 0, 127, 255 - np.clip(grid.astype(np.int16), 0, 100)*255//100).astype(np.uint8)
    h, w = pixels.shape
    rows = np.zeros((h, w+1), dtype=np.uint8)
    rows[:, 1:] = pixels[::-1]
    def chunk(kind, data):
        return struct.pack('!I', len(data)) + kind + data + struct.pack('!I', zlib.crc32(kind+data)&0xffffffff)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!2I5B', w, h, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(rows.tobytes(), 2)) + chunk(b'IEND', b''))


class Shared:
    def __init__(self, radius, body=None):
        self.lock = Lock()
        self.radius, self.version = radius, 0
        self.body = body
        self.pose = self.goal = self.map_json = None
        self.status = ''
        self.invalid_source = False
        self.stop_zone = None
        self.stop_zone_until = -math.inf
        self.clearance = {}
        self.frontiers = None
        self.frontiers_received = -math.inf
        self.plan = None
        self.plan_received = -math.inf
        self.run_id = ''
        self.viewer_id = str(uuid4())
        self.grid = self.meta = self.scan = None
        self.snapshots = OrderedDict()
        self.export_lock = Lock()

    def state_unlocked(self):
        return json.dumps(dict(version=self.version, radius=self.radius, body=self.body,
            pose=self.pose, goal=self.goal, status=self.status,
            run_id=self.run_id, viewer_id=self.viewer_id,
            navigation=(self.plan if time.monotonic()-self.plan_received < 15.0 else None),
            frontiers=(self.frontiers if time.monotonic()-self.frontiers_received < 6.0 else None),
            stop_zone=(self.stop_zone if not self.invalid_source and time.monotonic() < self.stop_zone_until else None),
            clearance={k:v['geometry'] for k,v in self.clearance.items()
                       if time.monotonic() < v['until']}), allow_nan=False).encode()

    def state(self):
        with self.lock:
            return self.state_unlocked()


def handler_for(shared):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_GET(self):
            request = urlsplit(self.path)
            code, kind, disposition = 200, 'application/json', None
            try:
                if request.path == '/':
                    body, kind = PAGE.encode(), 'text/html; charset=utf-8'
                elif request.path == '/state':
                    body = shared.state()
                elif request.path == '/map':
                    with shared.lock:
                        body = shared.map_json
                    if body is None:
                        code, body = 503, b'{"error":"Waiting for map"}'
                elif request.path == '/snapshot':
                    with shared.lock:
                        if shared.grid is None:
                            raise ValueError('Waiting for a fresh map')
                        # Pin one immutable grid version; live rendering continues independently.
                        grid, meta = shared.grid, shared.meta
                        state = json.loads(shared.state_unlocked())
                        cloud = deepcopy(shared.scan)
                        if cloud and time.monotonic()-cloud.pop('_received_monotonic') > 1.5:
                            cloud = None
                        payload = snapshot_payload(grid, meta, state, cloud)
                        payload['token'] = uuid4().hex
                        shared.snapshots[payload['token']] = payload
                        while len(shared.snapshots) > 3:
                            shared.snapshots.popitem(last=False)
                    body = json.dumps(payload, separators=(',', ':'), allow_nan=False).encode()
                elif request.path == '/export':
                    token = parse_qs(request.query).get('token', [''])[0]
                    with shared.lock:
                        payload = shared.snapshots.get(token)
                    if payload is None:
                        code, body = 409, b'{"error":"Snapshot expired or new run started. Resume live and pause again."}'
                    elif not shared.export_lock.acquire(blocking=False):
                        code, body = 429, b'{"error":"An export is already running. Try again shortly."}'
                    else:
                        try:
                            body = export_zip(payload, PAGE)
                            kind = 'application/zip'
                            disposition = 'attachment; filename="swarm-map-export.zip"'
                        finally:
                            shared.export_lock.release()
                else:
                    code, body = 404, b'{"error":"Not found"}'
            except (ValueError, KeyError, TypeError) as error:
                code, body = 400, json.dumps({'error': str(error)}).encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            if disposition:
                self.send_header('Content-Disposition', disposition)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass
    return Handler


def validate_frontiers(text, after_ns, now_ns):
    if len(text) > 1_000_000:
        raise ValueError('Frontier display payload too large')
    payload = json.loads(text)
    if not isinstance(payload, dict) or payload.get('frame') != 'map' or payload.get('schema') not in (1, 2):
        raise ValueError('Invalid frontier frame or schema')
    stamp = payload['stamp_ns']
    if type(stamp) is not int or stamp < after_ns or not -.5e9 <= now_ns-stamp <= 6e9:
        raise ValueError('Stale frontier display')
    total = 0
    names = (('boundary', 'eligible', 'filtered', 'unreachable') if payload['schema'] == 1 else
             ('boundary', 'candidate', 'filtered', 'checking', 'confirmed'))
    for name in names:
        group = payload['groups'][name]
        if type(group['count']) is not int or group['count'] < 0:
            raise ValueError('Invalid frontier count')
        points = group['points']
        if not isinstance(points, list) or len(points) > 1500 or group['count'] < len(points):
            raise ValueError('Invalid frontier points')
        if name in ('checking', 'confirmed') and (group['count'] != len(points) or len(points) > 1):
            raise ValueError('Invalid planner marker')
        for p in points:
            if (not isinstance(p, list) or len(p) != 2
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in p)):
                raise ValueError('Invalid frontier coordinate')
        total += len(points)
    if total > 6000:
        raise ValueError('Too many frontier display points')
    return payload


def navigation_points(msg, transform=None, limit=500):
    """Bound display payloads and transform path samples into map coordinates."""
    count = len(msg.poses)
    if limit < 2:
        raise ValueError('Path display limit must be at least two')
    indices = (range(count) if count <= limit else
               [round(i*(count-1)/(limit-1)) for i in range(limit)])
    points = []
    for index in indices:
        item = msg.poses[index]
        if item.header.frame_id and item.header.frame_id != msg.header.frame_id:
            raise ValueError('Mixed path frames')
        p = item.pose.position
        x, y, z = p.x, p.y, p.z
        if not all(math.isfinite(v) for v in (x, y, z)):
            raise ValueError('Non-finite path')
        if transform is not None:
            t, q = transform.transform.translation, transform.transform.rotation
            # Quaternion rotation, retaining projection from tilted source frames.
            norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            if not math.isfinite(norm) or norm < 1e-9:
                raise ValueError('Invalid path transform')
            a, b, c, d = q.x/norm, q.y/norm, q.z/norm, q.w/norm
            u, v, w = 2*(b*z-c*y), 2*(c*x-a*z), 2*(a*y-b*x)
            x, y = x+d*u+b*w-c*v+t.x, y+d*v+c*u-a*w+t.y
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('Invalid transformed path')
        points.append([round(x, 4), round(y, 4)])
    return points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--plan-topic', default='/plan', help='Nav2 nav_msgs/Path topic')
    parser.add_argument('--radius', type=float, help='Measured enclosing radius in meters for the blue disk')
    parser.add_argument('--chassis-config', type=Path, help='Use the chassis measurements supplied to navigation')
    parser.add_argument('--domain-id', type=int, default=None, help='Default: ROS_DOMAIN_ID, otherwise swarm1=79 / swarm2=78')
    args = parser.parse_args()
    if args.domain_id is not None:
        if not 0 <= args.domain_id <= 232:
            parser.error('Use a ROS domain from 0 to 232')
        os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    elif 'ROS_DOMAIN_ID' not in os.environ:
        os.environ['ROS_DOMAIN_ID'] = str({'swarm1': 79, 'swarm2': 78}.get(socket.gethostname().split('.')[0], 78))
    if not 1024 <= args.port <= 65535 or (args.radius is not None and (not math.isfinite(args.radius) or args.radius <= 0)):
        parser.error('Use a valid port and positive radius')
    import rclpy
    from geometry_msgs.msg import PoseStamped, PolygonStamped
    from nav2_msgs.msg import CollisionMonitorState
    from nav_msgs.msg import OccupancyGrid, Path as NavPath
    from std_msgs.msg import String
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.time import Time
    from rclpy.executors import ExternalShutdownException
    from tf2_ros import Buffer, TransformException, TransformListener

    body = None
    if args.radius is None or args.chassis_config is not None:
        import yaml
        chassis = args.chassis_config or Path(__file__).with_name("swarm_chassis.yaml")
        g = yaml.safe_load(chassis.expanduser().read_text())
        front, rear, left, right = (float(g[k]) for k in ("front_m", "rear_m", "left_m", "right_m"))
        if not all(math.isfinite(v) and v > 0 for v in (front, rear, left, right)):
            parser.error("Invalid chassis dimensions")
        body = [[front,left],[-rear,left],[-rear,-right],[front,-right]]
        if args.radius is None:
            args.radius = math.hypot(max(front, rear), max(left, right))
    shared = Shared(args.radius, body)

    class Viewer(Node):
        def __init__(self):
            super().__init__('swarm_map_viewer')
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose', 10)
            self.pending = None
            self.scan_pending = None
            self.previous_grid = self.previous_geometry = None
            self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            display_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.goal_sub = self.create_subscription(PoseStamped, '/exploration/goal', self.on_goal, display_qos)
            self.status_sub = self.create_subscription(String, '/exploration/status', self.on_status, display_qos)
            self.pose_after_ns = 0
            self.run_sub = self.create_subscription(String, '/navigation/run_id', self.on_run, display_qos)
            self.pose_timer = self.create_timer(0.2, self.publish_pose)
            self.map_timer = self.create_timer(1.0, self.render_map)
            self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.scan_timer = self.create_timer(1.0, self.render_scan)
            self.plan_pending = None
            self.plan_sub = self.create_subscription(
                NavPath, args.plan_topic, self.on_plan,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.plan_timer = self.create_timer(0.5, self.render_plan)
            self.frontier_sub = self.create_subscription(
                String, '/exploration/frontiers', self.on_frontiers, display_qos)
            self.monitor_sub = self.create_subscription(
                CollisionMonitorState, "/collision_monitor_state", self.on_monitor_state, 10)
            self.stop_zone_sub = self.create_subscription(
                PolygonStamped, "/collision_monitor/stop_zone", self.on_stop_zone,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.clearance_subs = [self.create_subscription(
                PolygonStamped, f'/{name}_costmap/published_footprint',
                lambda msg, name=name: self.on_clearance(msg, name),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
                for name in ('local', 'global')]

        def on_map(self, msg):
            if (msg.header.frame_id == 'map' and msg.info.width and msg.info.height
                    and len(msg.data) == msg.info.width*msg.info.height
                    and len(msg.data) <= MAX_CELLS
                    and msg.header.stamp.sec*10**9+msg.header.stamp.nanosec >= self.pose_after_ns):
                self.pending = msg

        def on_goal(self, msg):
            if msg.header.frame_id == 'map':
                with shared.lock:
                    shared.goal = dict(x=msg.pose.position.x, y=msg.pose.position.y)
                    shared.plan = None

        def on_run(self, msg):
            with shared.lock:
                if shared.run_id == msg.data:
                    return
                shared.run_id = msg.data
                shared.pose = shared.goal = shared.plan = shared.frontiers = None
                shared.frontiers_received = -math.inf
                shared.stop_zone = None
                shared.invalid_source = False
                shared.clearance.clear()
                shared.plan_received = -math.inf
                shared.status = 'New run: waiting for fresh pose'
                shared.grid = shared.meta = shared.map_json = shared.scan = None
                shared.snapshots.clear()
                shared.version += 1
            self.pending = self.scan_pending = self.plan_pending = None
            self.previous_grid = self.previous_geometry = None
            self.pose_after_ns = self.get_clock().now().nanoseconds

        def on_status(self, msg):
            with shared.lock:
                shared.status = msg.data
                if msg.data != 'Navigating':
                    shared.plan = None

        def publish_pose(self):
            try:
                tf = self.tf.lookup_transform('map', 'base_link', Time())
                stamp = tf.header.stamp.sec*10**9 + tf.header.stamp.nanosec
                if stamp < self.pose_after_ns:
                    raise ValueError('Waiting for pose from the new run')
                if abs((self.get_clock().now().nanoseconds-stamp)*1e-9) > 1.0:
                    raise ValueError('Stale map pose')
                q, p = tf.transform.rotation, tf.transform.translation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                if not all(math.isfinite(v) for v in (p.x,p.y,yaw)):
                    raise ValueError('Invalid map pose')
                msg = PoseStamped()
                msg.header = tf.header
                msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p.x, p.y, p.z
                msg.pose.orientation = q
                self.pose_pub.publish(msg)
                with shared.lock:
                    shared.pose = dict(x=p.x, y=p.y, yaw=yaw)
            except (TransformException, ValueError):
                with shared.lock:
                    shared.pose = None

        def on_monitor_state(self, msg):
            with shared.lock:
                shared.invalid_source = msg.polygon_name == "invalid source"
                if shared.invalid_source:
                    shared.stop_zone = None

        def on_stop_zone(self, msg):
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            points = [(p.x, p.y) for p in msg.polygon.points]
            valid = (msg.header.frame_id == "base_link" and stamp >= self.pose_after_ns
                     and 0 <= age < .5 and len(points) >= 3
                     and all(math.isfinite(v) for point in points for v in point))
            with shared.lock:
                shared.stop_zone = points if valid else None
                shared.stop_zone_until = time.monotonic() + .5 - age if valid else -math.inf

        def on_clearance(self, msg, name):
            stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            now = self.get_clock().now().nanoseconds
            if (stamp < self.pose_after_ns or not -.5e9 <= now-stamp <= 5e9
                    or not msg.header.frame_id):
                return
            try:
                translation, quaternion = (0,0,0), (0,0,0,1)
                if msg.header.frame_id != 'base_link':
                    tf = self.tf.lookup_transform(
                        'base_link', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                    t, q = tf.transform.translation, tf.transform.rotation
                    translation, quaternion = (t.x,t.y,t.z), (q.x,q.y,q.z,q.w)
                geometry = footprint_geometry(
                    [(p.x,p.y,p.z) for p in msg.polygon.points], translation, quaternion)
                with shared.lock:
                    shared.clearance[name] = dict(geometry=geometry, until=time.monotonic() + 5.0
                                                  - max(0., (now-stamp)*1e-9))
            except (ValueError, TransformException):
                with shared.lock:
                    shared.clearance.pop(name, None)

        def on_frontiers(self, msg):
            try:
                payload = validate_frontiers(msg.data, self.pose_after_ns,
                                             self.get_clock().now().nanoseconds)
            except (ValueError, TypeError, KeyError, OverflowError):
                return
            with shared.lock:
                shared.frontiers = payload
                shared.frontiers_received = time.monotonic()

        def on_plan(self, msg):
            self.plan_pending = msg

        def render_plan(self):
            msg, self.plan_pending = self.plan_pending, None
            if msg is None:
                return
            stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds-stamp)*1e-9
            with shared.lock:
                shared.plan = None
            if (not msg.poses or not msg.header.frame_id
                    or stamp < self.pose_after_ns or not -0.5 <= age <= 15.0):
                return
            try:
                transform = None
                if msg.header.frame_id != 'map':
                    transform = self.tf.lookup_transform(
                        'map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                points = navigation_points(msg, transform)
                with shared.lock:
                    shared.plan = dict(points=points, source_points=len(msg.poses),
                                       frame='map', topic=args.plan_topic)
                    shared.plan_received = time.monotonic()
            except (TransformException, ValueError):
                pass

        def on_scan(self, msg):
            self.scan_pending = msg

        def render_scan(self):
            msg, self.scan_pending = self.scan_pending, None
            if msg is None:
                return
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if (stamp < self.pose_after_ns or abs(self.get_clock().now().nanoseconds-stamp)>1_500_000_000
                    or not msg.header.frame_id):
                return
            try:
                tf = self.tf.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                q, t = tf.transform.rotation, tf.transform.translation
                points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                    msg.range_min, msg.range_max, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
                cloud = {'points': points, 'stamp_sec': msg.header.stamp.sec,
                    'stamp_nanosec': msg.header.stamp.nanosec, 'frame': 'map',
                    'source_frame': msg.header.frame_id, '_received_monotonic': time.monotonic()}
                with shared.lock:
                    shared.scan = cloud
            except (TransformException, ValueError):
                pass  # Never project a scan using the latest pose instead of its acquisition time.

        def render_map(self):
            if self.pending is None:
                return
            msg, self.pending = self.pending, None
            info = msg.info
            p, q = info.origin.position, info.origin.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            geometry = info.resolution, p.x, p.y, yaw
            if info.resolution <= 0 or not all(math.isfinite(v) for v in geometry):
                return
            grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
            if geometry == self.previous_geometry and np.array_equal(grid, self.previous_grid):
                return
            try:
                validate_map(grid, dict(width=info.width, height=info.height, resolution=info.resolution, ox=p.x, oy=p.y, yaw=yaw))
            except ValueError:
                return
            grid.setflags(write=False)
            png = base64.b64encode(png_grid(grid)).decode()
            with shared.lock:
                version = shared.version+1
                shared.meta = dict(version=version, width=info.width, height=info.height,
                    resolution=info.resolution, ox=p.x, oy=p.y, yaw=yaw, png=png,
                    stamp_sec=msg.header.stamp.sec, stamp_nanosec=msg.header.stamp.nanosec)
                shared.grid = grid
                shared.map_json = json.dumps(shared.meta, allow_nan=False).encode()
                shared.version = version
            self.previous_grid, self.previous_geometry = grid, geometry

    rclpy.init(args=[])
    node = Viewer()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler_for(shared))
    server.daemon_threads = True
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    print(f'Map viewer: http://127.0.0.1:{args.port}; publishing /robot_pose at 5 Hz', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
