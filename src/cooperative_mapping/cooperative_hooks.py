"""Small adapter for the existing explorer; no wheel/IMU/control changes."""
from collections import deque
from concurrent.futures import Future
from types import SimpleNamespace
from uuid import uuid4
import json
import math
import os
import time

from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

from core import SEPARATION, must_yield, separation_mask
from retry_selection import ApproachHistory, open_area_goal


class Cooperation:
    def __init__(self, node):
        self.node = node
        self.robot = os.environ['SWARM_ROBOT_ID']
        self.run_id = os.environ['SWARM_RUN_ID']
        self.peer = None
        self.registered = False
        self.peer_at = -math.inf
        self.goal = None
        self.kind = None
        self.token = None
        self.pending = None
        self.approaches = ApproachHistory()
        self.reposition_start = None
        self.reposition_visited = deque(maxlen=8)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(String, '/swarm/reservation', 10)
        self.subscription = node.create_subscription(String, '/swarm/peer', self.on_peer, qos)
        self.timer = node.create_timer(0.15, self.tick)

    def on_peer(self, msg):
        try:
            peer = json.loads(msg.data)
            goal = peer.get('goal')
            if peer.get('robot') not in ('swarm1', 'swarm2') or peer['robot'] == self.robot:
                return
            if goal is not None and (len(goal) != 3 or not all(math.isfinite(v) for v in goal)):
                return
            self.peer, self.peer_at = peer, time.monotonic()
            self.registered |= bool(peer.get("registered"))
        except (ValueError, TypeError):
            pass

    def active_peer(self):
        if self.peer and self.peer.get('ready') and time.monotonic()-self.peer_at < 0.75:
            return self.peer
        return None

    def dispatch_allowed(self) -> bool:
        return not self.registered or self.active_peer() is not None

    def peer_exploring(self):
        # Peer activity can postpone mission completion even before geometric
        # alignment; it must never be used as a spatial reservation until aligned.
        return bool(self.peer and time.monotonic()-self.peer_at < 0.75
                    and self.peer.get('exploring'))

    def publish(self):
        data = dict(robot=self.robot, run_id=self.run_id, goal=self.goal, kind=self.kind, token=self.token)
        self.publisher.publish(String(data=json.dumps(data, allow_nan=False)))

    def send_goal(self, client, request, explorer, **kwargs):
        p, q = request.pose.pose.position, request.pose.pose.orientation
        self.goal = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
        self.kind = 'home' if getattr(explorer, 'returning_home', False) else 'explore'
        self.token = uuid4().hex
        self.publish()
        if self.kind == 'explore' and self.active_peer():
            future = Future()
            self.pending = (client, request, kwargs, future, time.monotonic())
            return future
        return client.send_goal_async(request, **kwargs)

    def tick(self):
        self.publish()
        if self.pending is None:
            return
        client, request, kwargs, future, started = self.pending
        peer = self.active_peer()
        acknowledged = peer and peer.get('seen_intent') == self.token
        conflict = peer and peer.get('kind') == 'explore' and must_yield(
            self.robot, peer['robot'], self.goal, peer.get('goal'), SEPARATION)
        if conflict or time.monotonic()-started > 3.0:
            self.pending = None
            future.set_result(SimpleNamespace(accepted=False))
        elif acknowledged:
            self.pending = None
            inner = client.send_goal_async(request, **kwargs)

            def relay(result):
                try:
                    future.set_result(result.result())
                except Exception as error:
                    future.set_exception(error)

            inner.add_done_callback(relay)

    def release(self):
        self.reposition_start = None
        self.pending = None
        self.goal = self.kind = self.token = None
        self.publish()

    def filter(self, mask, geometry):
        peer = self.active_peer()
        if not peer:
            return mask, False
        result = mask
        if peer.get('kind') == 'explore' and peer.get('goal') is not None:
            result = separation_mask(result, geometry, peer['goal'], SEPARATION)
        if peer.get('pose') is not None:
            result = separation_mask(result, geometry, peer['pose'], 1.0)
        return result, bool(mask.any() and not result.any())

    def choose_open_area(self, explorer, robot, radius, reachable, connected_candidates):
        def allowed(mask, geometry):
            connected = connected_candidates(mask, geometry, reachable, explorer.cost_geometry)
            return self.filter(connected, geometry)[0]

        goal = open_area_goal(explorer.grid, explorer.geometry, robot, radius, explorer.goal,
                              tuple(self.reposition_visited), allowed)
        if goal is not None:
            self.reposition_start = robot
        return goal

    def observe_result(self, explorer, reached: bool, code: int, pose) -> None:
        if self.kind != 'explore':
            return
        if self.reposition_start is not None:
            if self.goal is not None and (reached or code in (105, 106, 208)):
                self.reposition_visited.extend((self.reposition_start, tuple(self.goal[:2])))
            if reached:
                self.approaches.reset()
            return
        if reached:
            self.approaches.reset()
            self.reposition_visited.clear()
            return
        if code not in (105, 106, 208) or self.goal is None or pose is None:
            return
        p = pose.transform.translation
        self.approaches.failed((p.x, p.y), tuple(self.goal[:2]), explorer.cost_revision)
        self.node.get_logger().info(
            'Navigation rejected this approach; prefer another path on the next selection')

    def before_step(self, explorer):
        peer = self.active_peer()
        if (self.kind == 'explore' and peer and peer.get('kind') == 'explore'
                and must_yield(self.robot, peer['robot'], self.goal, peer.get('goal'), SEPARATION)
                and explorer.phase == 'nav_result' and explorer._goal_handle is not None
                and explorer.cancel_since is None):
            self.node.get_logger().info('Goal conflict within 2.05 m: yielding to swarm1 and choosing again')
            explorer._goal_handle.cancel_goal_async()
            explorer.cancel_since = time.monotonic()
        # Existing action advancement handles the cancel acknowledgement. Never
        # issue a replacement before the old action has actually terminated.

