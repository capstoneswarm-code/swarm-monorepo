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
from motion_policy import (
    PEER_BLOCKED, PEER_PIVOT_MARGIN, PEER_RETREAT_MARGIN, PEER_TRAVEL_MARGIN, RETREAT_DISTANCE,
)
from retry_selection import ApproachHistory, open_area_goal, straight_retreat
from route_priority import FrontierProgress, PeerRouteBlock, approach_still_occupied, detour_waypoint
from wall_escape import SHORT_RETREAT_M, WallEscape, closest_return, outer_stop_clear


POSE_LOOKUP_GAP_S = 0.35
WALL_SCAN_MAX_AGE_S = 0.40
PEER_ROUTE_CANCELED = 'Peer blocks the current route; checking for a pull-aside'
MONITOR_STOP = 'Collision Monitor stopped motion'
CONTROLLER_STOP = 'Nav2 rejected motion before progress (106)'
REPOSITION_STOP = 'Nav2 rejected repositioning before progress (106)'
FRONTIER_STALLED = 'Frontier approach made no net progress; trying another route'
HOME_STALLED = 'Return home made no net progress; checking for another viewpoint'
HANDOFF_RADIUS = 0.85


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
        self.yielding = False
        self.yield_direction = 0
        self.yield_distance = RETREAT_DISTANCE
        self.yield_start = self.failed_yield = None
        self.route_block = PeerRouteBlock()
        self.wall = WallEscape()
        self.wall_move = None
        self.wall_stop_at = None
        self.wall_stop_reason = ''
        self.wall_scan = None
        self.wall_clear_since = None
        self.wall_recovery_status = ''
        self.peer_blocked_since: float | None = None
        self.navigation_start = None
        self.no_motion_success = False
        self.local_pose_missing_since: float | None = None
        self.reposition_visited = deque(maxlen=8)
        self.nearby_escape_requested = False
        self.active_path: list[tuple[float, float]] = []
        self.route_retry: tuple | None = None
        self.is_detour = False
        self.detours_tried: list[tuple] = []
        self.detour_anchor: tuple | None = None
        self.frontier_progress = FrontierProgress()
        self.blocked_approach: dict | None = None
        self.recent_corner_failure: tuple | None = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(String, '/swarm/reservation', 10)
        self.subscription = node.create_subscription(String, '/swarm/peer', self.on_peer, qos)
        self.guard_subscription = node.create_subscription(String, '/swarm/guard', self.on_guard, qos)
        self.timer = node.create_timer(0.15, self.tick)

    def on_guard(self, msg: String) -> None:
        if msg.data != PEER_BLOCKED:
            self.peer_blocked_since = None
        elif self.peer_blocked_since is None:
            self.peer_blocked_since = time.monotonic()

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

    def peer_pulling_aside(self) -> bool:
        peer = self.active_peer()
        return bool(peer and peer.get('kind') == 'yield')

    def peer_reserving(self) -> bool:
        peer = self.active_peer()
        return bool(peer and peer.get('kind') == 'explore' and peer.get('goal') is not None)

    def publish(self):
        data = dict(robot=self.robot, run_id=self.run_id, goal=self.goal, kind=self.kind,
                    token=self.token, blocked_approach=self.blocked_approach)
        self.publisher.publish(String(data=json.dumps(data, allow_nan=False)))

    def send_goal(self, client, request, explorer, *, destination=None, **kwargs):
        pose = request.pose if destination is None else destination
        p, q = pose.pose.position, pose.pose.orientation
        self.goal = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
        self.kind = ('escape' if self.wall_move is not None
                     else 'home' if getattr(explorer, 'returning_home', False)
                     else 'yield' if self.yielding else 'explore')
        if self.kind == 'explore' and getattr(explorer, 'rescan_active', False):
            self.kind = 'rescan'
        self.navigation_start = self.position(getattr(explorer, 'live_pose', lambda: None)())
        self.active_path = []
        self.frontier_progress = FrontierProgress()
        if self.kind not in ('escape', 'yield'):
            self.route_retry = None
        self.is_detour = destination is not None
        self.nearby_escape_requested = False
        self.no_motion_success = False
        self.local_pose_missing_since = None
        self.token = uuid4().hex
        self.publish()
        if self.kind == 'yield' or (self.kind in ('explore', 'rescan') and self.active_peer()):
            future = Future()
            self.pending = (client, request, kwargs, future, time.monotonic())
            return future
        return client.send_goal_async(request, **kwargs)

    def observe_path(self, points: list[tuple[float, float]]) -> None:
        if (self.goal is not None and len(points) >= 2
                and all(math.isfinite(v) for p in points for v in p)
                and math.dist(points[-1], self.goal[:2]) <= 0.15):
            self.active_path = points

    def choose_detour(self, reachable, geometry, pose, start_cost):
        if self.route_retry is None or reachable is None or start_cost is None or start_cost >= 253:
            return None
        target, failed_path, kind = self.route_retry
        peer = self.active_peer()
        if peer and kind == 'explore':
            if (peer.get('goal') and peer.get('kind') in ('explore', 'yield')
                    and math.dist(target[:2], peer['goal'][:2]) < SEPARATION):
                return None
            if peer.get('pose') and math.dist(target[:2], peer['pose'][:2]) < 1.0:
                return None
            if self.peer_occupies_approach(peer, target):
                return None
        waypoint = detour_waypoint(reachable, geometry, pose, target, failed_path,
                                   peer.get('pose') if peer else None, self.peer_route())
        if waypoint is None:
            return None
        self.route_retry = None
        self.detours_tried.append(target[:2])
        return waypoint, target, kind

    def tick(self):
        self.publish()
        if self.pending is None:
            return
        client, request, kwargs, future, started = self.pending
        peer = self.active_peer()
        acknowledged = peer and peer.get('seen_intent') == self.token
        conflict = peer and peer.get('kind') in ('explore', 'rescan') and must_yield(
            self.robot, peer['robot'], self.goal, peer.get('goal'), SEPARATION)
        if peer and self.kind == 'explore' and self.peer_occupies_approach(peer, self.goal):
            conflict = True
        if peer and self.kind == 'yield':
            conflict = peer.get('kind') == 'yield' and self.robot == 'swarm1'
            acknowledged = acknowledged and peer.get('peer_held_for') == self.token
        timeout = 4.0 if self.kind == 'yield' else 3.0
        if conflict or time.monotonic()-started > timeout:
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
        self.yielding = False
        self.yield_direction = 0
        self.yield_distance = RETREAT_DISTANCE
        self.yield_start = None
        self.wall_move = None
        self.reposition_start = None
        self.pending = None
        self.local_pose_missing_since = None
        self.active_path = []
        self.is_detour = False
        self.goal = self.kind = self.token = None
        self.publish()

    def filter(self, mask, geometry):
        peer = self.active_peer()
        if not peer:
            return mask, False
        result = mask
        if peer.get('kind') in ('explore', 'yield', 'rescan') and peer.get('goal') is not None:
            result = separation_mask(result, geometry, peer['goal'], SEPARATION)
        if peer.get('pose') is not None:
            result = separation_mask(result, geometry, peer['pose'], 1.0)
        marker = peer.get('blocked_approach')
        if approach_still_occupied(marker, peer.get('pose')):
            result = separation_mask(result, geometry, marker['goal'], HANDOFF_RADIUS)
        return result, bool(mask.any() and not result.any())

    @staticmethod
    def peer_occupies_approach(peer: dict, target: tuple | list | None) -> bool:
        marker = peer.get('blocked_approach')
        return (target is not None and approach_still_occupied(marker, peer.get('pose'))
                and math.dist(target[:2], marker['goal'][:2]) < HANDOFF_RADIUS)

    def retry_sites(self, x: float, y: float) -> tuple:
        sites = self.approaches.at(x, y)
        if self.blocked_approach is not None:
            goal = tuple(self.blocked_approach['goal'][:2])
            if goal not in sites:
                return (*sites, goal)
        return sites

    def keep_approach_until_clear(self, robot: tuple, code: int, stalled: bool) -> None:
        """Share repeated corner failures while the robot is still near the failed approach."""
        target = tuple(self.goal)
        if math.dist(robot, target[:2]) > 2.0:
            return
        previous = self.recent_corner_failure
        repeated = (previous is not None and math.dist(previous[0], robot) < 0.65
                    and math.dist(previous[1], target[:2]) < HANDOFF_RADIUS)
        if stalled or (code in (105, 106, 208) and repeated):
            self.blocked_approach = {'at': [*robot, 0.0], 'goal': list(target)}
        if stalled or code in (105, 106, 208):
            self.recent_corner_failure = robot, target[:2]

    def peer_route(self):
        peer = self.active_peer()
        if not peer or peer.get('kind') != 'explore':
            return None
        if peer.get('route'):
            return peer['route']
        if peer.get('pose') and peer.get('goal'):
            return [peer['pose'][:2], peer['goal'][:2]]
        return None

    def peer_is_close(self, pose: tuple | list, radius: float) -> bool:
        peer = self.active_peer()
        return bool(peer and peer.get('pose')
                    and math.dist(pose[:2], peer['pose'][:2])
                    <= radius+peer['radius']+PEER_TRAVEL_MARGIN)

    def needs_peer_yield(self, pose: tuple | list, radius: float) -> bool:
        peer = self.active_peer()
        if not peer or not peer.get('pose'):
            return False
        blocked = self.route_block.active(pose, peer['pose'])
        return blocked or self.peer_is_close(pose, radius)

    def outward_frontiers(self, mask, geometry, pose):
        peer = self.active_peer()
        if not peer or not peer.get('pose'):
            return mask
        return self.route_block.alternatives(mask, geometry, pose, peer['pose'])

    def choose_peer_yield(self, explorer, pose, radius, reachable, connected_candidates):
        peer = self.active_peer()
        if not peer or peer.get('kind') == 'yield' or not self.needs_peer_yield(pose, radius):
            return None
        robot, other = pose[:2], tuple(peer['pose'][:2])
        distance = math.dist(robot, other)
        footprint = radius+peer['radius']
        if distance <= footprint+PEER_RETREAT_MARGIN:
            return None
        if self.failed_yield is not None:
            previous, previous_peer = self.failed_yield
            angle = pose[2]-previous[2]
            if (math.dist(robot, previous[:2]) < 0.14 and math.dist(other, previous_peer) < 0.14
                    and abs(math.atan2(math.sin(angle), math.cos(angle))) < 0.3):
                return None
            self.failed_yield = None

        length = RETREAT_DISTANCE
        retreat = straight_retreat(explorer.grid, explorer.geometry, pose, peer['pose'], radius, length)
        if retreat is None:
            length = SHORT_RETREAT_M
            retreat = straight_retreat(explorer.grid, explorer.geometry, pose, peer['pose'], radius, length)
        if retreat is not None:
            goal, direction = retreat
        elif reachable is not None and distance > footprint+PEER_PIVOT_MARGIN:
            # This is a temporary maneuver, not a new exploration reservation.
            # Keep away from the stopped peer without applying the 2.05 m goal gap.
            def allowed(mask, geometry):
                eligible = connected_candidates(mask, geometry, reachable, explorer.cost_geometry)
                eligible = self.route_block.alternatives(eligible, geometry, pose, peer['pose'])
                return separation_mask(eligible, geometry, peer['pose'], distance+0.25)

            goal = open_area_goal(explorer.grid, explorer.geometry, robot, radius, other,
                                  tuple(self.reposition_visited), allowed, min_distance=0.40)
            direction = 0
        else:
            return None

        if goal is not None:
            self.yield_start = pose, other
            self.yield_direction = direction
            self.yield_distance = length
            self.reposition_start = robot
            self.yielding = True
        return goal

    def choose_open_area(self, explorer, robot, radius, reachable, connected_candidates):
        def allowed(mask, geometry):
            connected = connected_candidates(mask, geometry, reachable, explorer.cost_geometry)
            return self.filter(connected, geometry)[0]

        blocked_direction = self.approaches.last_blocked_goal or explorer.goal
        self.approaches.at(*robot)
        args = (explorer.grid, explorer.geometry, robot, radius, blocked_direction,
                tuple(self.approaches.reposition_sites), allowed)
        goal = open_area_goal(*args)
        if goal is None:
            goal = open_area_goal(*args, min_distance=0.35)
        if goal is not None:
            self.reposition_start = robot
        return goal

    def choose_scan_viewpoint(self, explorer, pose, radius, reachable, connected_candidates):
        peer = self.active_peer()

        def allowed(mask, geometry):
            connected = connected_candidates(mask, geometry, reachable, explorer.cost_geometry)
            if peer and peer.get('pose'):
                connected = self.route_block.alternatives(connected, geometry, pose, peer['pose'])
            return self.filter(connected, geometry)[0]

        blocked = self.approaches.last_blocked_goal
        if blocked is None and explorer.home_requested:
            blocked = explorer.home
        visited = tuple(explorer.rescan_sites)
        target = open_area_goal(explorer.grid, explorer.geometry, pose[:2], radius, blocked,
                                visited, allowed, change_view=True)
        if target is None:
            target = open_area_goal(explorer.grid, explorer.geometry, pose[:2], radius, blocked,
                                    visited, allowed, min_distance=0.40, change_view=True)
        return target

    def choose_nearby_escape(self, explorer, pose, radius, reachable, start_cost):
        """Check the physical footprint when normal planning finds no destination."""
        self.nearby_escape_requested = True
        now = time.monotonic()
        prefix = f'No connected reposition route (start cost {start_cost})'
        if self.wall_scan is None or now-self.wall_scan[0] >= WALL_SCAN_MAX_AGE_S:
            self.wall_recovery_status = f'{prefix}; waiting for a fresh scan for escape'
            return None
        if now-explorer.cost_received > 2.0:
            self.wall_recovery_status = f'{prefix}; waiting for a fresh global costmap'
            return None
        scan = self.wall_scan[1]
        move = self.wall.choose(explorer.costs, explorer.cost_geometry, pose, radius,
                                scan=scan, reachable=reachable)
        if move is None:
            self.wall_recovery_status = f'{prefix}; {self.wall.rejection}; {closest_return(scan)}'
            return None
        self.wall_move = pose, move[1], move[2]
        self.reposition_start = pose[:2]
        return move

    def observe_wall_scan(self, points, received: float, radius: float) -> None:
        if self.wall_scan is not None and received <= self.wall_scan[0]:
            return
        if self.wall_scan is None or received-self.wall_scan[0] >= WALL_SCAN_MAX_AGE_S:
            self.wall_clear_since = None
        self.wall_scan = received, points
        if not outer_stop_clear(points, radius):
            self.wall_clear_since = None
        elif self.wall_clear_since is None:
            self.wall_clear_since = received

    def clear_wall_stop(self, *, keep_attempts: bool = False) -> None:
        self.wall_stop_at = self.wall_scan = self.wall_clear_since = None
        self.wall_stop_reason = self.wall_recovery_status = ''
        if not keep_attempts:
            self.wall = WallEscape()

    def choose_wall_escape(self, explorer, pose: tuple, radius: float, start_cost: int | None):
        self.wall_recovery_status = ''
        self.approaches.at(*pose[:2])
        if self.nearby_escape_requested and self.wall_stop_at is None:
            return None
        if self.wall_stop_at is not None and math.dist(self.wall_stop_at, pose[:2]) >= 0.40:
            self.clear_wall_stop()
        scan = None
        clear = False
        if self.wall_stop_at is not None:
            reason = self.wall_stop_reason
            self.wall_recovery_status = f'{reason}; waiting for a fresh local scan'
            if self.wall_scan is None or time.monotonic()-self.wall_scan[0] >= WALL_SCAN_MAX_AGE_S:
                return None
            received, scan = self.wall_scan
            if self.wall_clear_since is not None:
                clear = received-self.wall_clear_since >= 0.20
                if not clear:
                    self.wall_recovery_status = f'{reason}; confirming clearance'
                    return None
                if reason == MONITOR_STOP:
                    blocked_goal = self.approaches.last_blocked_goal
                    self.clear_wall_stop()
                    self.approaches.reset()
                    if blocked_goal is not None:
                        self.approaches.anchor = pose[:2]
                        self.approaches.sites.append(blocked_goal)
                    return None
                if reason == CONTROLLER_STOP:
                    # The immediate footprint is clear. Let Nav2 try a different
                    # path before considering a straight reposition.
                    self.clear_wall_stop(keep_attempts=True)
                    return None
            self.wall_recovery_status = f'{reason}; no verified straight escape'
        if (start_cost != 253 and self.wall_stop_at is None
                and not self.approaches.collision_count and not self.approaches.planner_failure_count):
            return None
        move = self.wall.choose(explorer.grid, explorer.geometry, pose, radius, scan=scan)
        if move is not None:
            goal, direction, distance = move
            self.wall_move = pose, direction, distance
            self.reposition_start = pose[:2]
        elif scan is not None:
            self.wall_recovery_status += f': {self.wall.rejection}; {closest_return(scan)}'
            if clear:
                # An ordinary shorter path may still work even when neither
                # straight direction is suitable. Keep the attempted moves.
                self.clear_wall_stop(keep_attempts=True)
        return move

    @staticmethod
    def position(pose) -> tuple | None:
        if pose is None:
            return None
        p = pose.transform.translation
        return p.x, p.y

    def active_pose_lost(self, pose: object | None, now: float) -> bool:
        """Keep the goal on an isolated miss; never supply a cached pose to Nav2."""
        if pose is not None:
            self.local_pose_missing_since = None
            return False
        if self.local_pose_missing_since is None:
            self.local_pose_missing_since = now
        return now - self.local_pose_missing_since >= POSE_LOOKUP_GAP_S

    def observe_result(self, explorer, reached: bool, code: int, pose,
                       cancel_reason: str = '') -> None:
        robot = self.position(pose)
        if cancel_reason == PEER_ROUTE_CANCELED and robot is not None and self.goal is not None:
            peer = self.active_peer()
            if peer and peer.get('pose'):
                self.route_block.remember(robot, peer['pose'], self.goal)
        if cancel_reason == 'repeated Collision Monitor stops' and self.wall_stop_reason != MONITOR_STOP:
            self.wall_stop_at = robot or self.navigation_start
            self.wall_stop_reason = MONITOR_STOP
            self.wall_scan = self.wall_clear_since = None
        if self.kind == 'escape' and self.wall_move is not None:
            origin, direction, distance = self.wall_move
            along = (0.0 if robot is None else direction*(
                (robot[0]-origin[0])*math.cos(origin[2]) + (robot[1]-origin[1])*math.sin(origin[2])))
            if along >= min(0.12, distance*0.8):
                blocked_goal = self.approaches.last_blocked_goal
                self.approaches.reset()
                if blocked_goal is not None:
                    # Give a different frontier priority after escaping; keep all eligible.
                    self.approaches.anchor = robot
                    self.approaches.sites.append(blocked_goal)
                if self.wall_stop_at is not None:
                    # After a retreat, recheck around the new pose before
                    # dispatching ordinary navigation, including on partial motion.
                    self.wall_stop_at = robot
                    if self.wall_stop_reason == REPOSITION_STOP:
                        self.wall_stop_reason = CONTROLLER_STOP
                    self.wall_scan = self.wall_clear_since = None
            elif code not in (102, 202, 9002) and cancel_reason != 'Holding still for the peer pull-aside':
                self.wall.record(origin, direction, distance)
                self.no_motion_success = True
            return
        if self.kind not in ('explore', 'yield', 'home', 'rescan'):
            return
        stalled = cancel_reason == FRONTIER_STALLED
        if (self.kind == 'home' and not reached
                and (code in (105, 106, 208)
                     or cancel_reason in ('repeated Collision Monitor stops', 'goal timeout',
                                          HOME_STALLED, PEER_ROUTE_CANCELED))
                and hasattr(explorer, 'home_needs_rescan')):
            explorer.home_needs_rescan = True
        if (not reached and self.kind == 'explore' and self.reposition_start is None
                and robot is not None and self.goal is not None):
            self.keep_approach_until_clear(robot, code, stalled)
        if (not reached and robot is not None and self.goal is not None
                and self.kind in ('explore', 'home') and self.reposition_start is None
                and not self.is_detour and self.active_path
                and (code in (105, 106)
                     or cancel_reason in ('repeated Collision Monitor stops', 'goal timeout',
                                          FRONTIER_STALLED, HOME_STALLED))):
            if self.detour_anchor is None or math.dist(self.detour_anchor, robot) >= 0.40:
                self.detour_anchor = robot
                self.detours_tried.clear()
            if not any(math.dist(self.goal[:2], prior) < 0.20 for prior in self.detours_tried):
                self.route_retry = tuple(self.goal), list(self.active_path), self.kind
        start = self.reposition_start or self.navigation_start
        progress = start is not None and robot is not None and math.dist(start, robot) >= 0.12
        self.no_motion_success = reached and start is not None and robot is not None and not progress
        if (not reached and code == 106 and start is not None and robot is not None
                and not progress and self.kind != 'yield' and self.wall_stop_reason != MONITOR_STOP):
            self.wall_stop_at = robot
            self.wall_stop_reason = REPOSITION_STOP if self.reposition_start is not None else CONTROLLER_STOP
            self.wall_scan = self.wall_clear_since = None
        if self.yield_start is not None and robot is not None and code not in (102, 202, 9002):
            origin, other = self.yield_start
            if math.dist(robot, other) < math.dist(origin[:2], other)+0.12:
                self.failed_yield = self.yield_start
                self.node.get_logger().info('No clearance gained; leaving the next pull-aside to the peer')
            else:
                self.failed_yield = None
        if self.reposition_start is not None:
            if self.goal is not None and (self.no_motion_success or code in (105, 106, 208)):
                target = tuple(self.goal[:2])
                if self.kind == 'yield':
                    self.reposition_visited.extend((self.reposition_start, target))
                else:
                    self.approaches.reposition_failed(self.reposition_start, target)
            if reached and progress:
                self.approaches.reset()
            return
        if reached and progress:
            self.approaches.reset()
            self.reposition_visited.clear()
            self.recent_corner_failure = None
            if self.blocked_approach and self.goal and math.dist(
                    self.goal[:2], self.blocked_approach['goal'][:2]) < HANDOFF_RADIUS:
                self.blocked_approach = None
            return
        if self.goal is None or robot is None:
            return
        if self.no_motion_success:
            # A goal accepted inside tolerance does not clear collision evidence
            # at this pose. Give another approach priority on the next pass.
            self.approaches.failed(robot, tuple(self.goal[:2]), explorer.cost_revision)
        elif code in (105, 106, 208) or stalled or cancel_reason == 'repeated Collision Monitor stops':
            self.approaches.failed(robot, tuple(self.goal[:2]), explorer.cost_revision,
                                   collision=code == 106 or cancel_reason == 'repeated Collision Monitor stops',
                                   planner_failure=code == 208, stalled=stalled)
            self.node.get_logger().info(
                'Navigation rejected this approach; prefer another path on the next selection')

    def reached_message(self) -> str:
        if self.no_motion_success:
            return "Goal within tolerance without useful motion; trying another approach"
        if self.reposition_start is not None:
            return "Repositioned; checking frontiers again"
        return "Reached frontier approach"

    def before_step(self, explorer) -> None:
        peer = self.active_peer()
        if self.blocked_approach is not None:
            live_pose = getattr(explorer, 'live_pose', None)
            current = self.position(live_pose()) if live_pose else None
            if current is not None and not approach_still_occupied(self.blocked_approach, current):
                self.blocked_approach = None
        if (self.kind not in ('explore', 'home', 'escape', 'rescan') or explorer.phase != 'nav_result'
                or explorer._goal_handle is None or explorer.cancel_since is not None):
            return
        now = time.monotonic()
        reason = None
        if peer and peer.get('kind') == 'yield':
            reason = 'Holding still for the peer pull-aside'
        elif (peer and self.kind != 'escape' and peer.get('pose') and self.peer_blocked_since is not None
                and now-self.peer_blocked_since >= 0.6):
            reason = PEER_ROUTE_CANCELED
            local = peer.get('local_pose') or self.navigation_start
            if local is not None and self.goal is not None:
                self.route_block.remember(local, peer['pose'], self.goal)
        elif (peer and self.kind in ('explore', 'rescan') and peer.get('kind') in ('explore', 'rescan')
              and must_yield(self.robot, peer['robot'], self.goal, peer.get('goal'), SEPARATION)):
            reason = 'Goal conflict within 2.05 m: yielding to swarm1 and choosing again'
        elif peer and self.kind == 'explore' and self.peer_occupies_approach(peer, self.goal):
            reason = 'Waiting for the previous robot to clear the frontier approach'
        elif self.kind in ('explore', 'home') and self.reposition_start is None and self.goal is not None:
            live_pose = getattr(explorer, 'live_pose', None)
            position = self.position(live_pose()) if live_pose is not None else None
            if position is not None and self.frontier_progress.stalled(
                    position, self.goal, self.active_path, now):
                reason = HOME_STALLED if self.kind == 'home' else FRONTIER_STALLED
        if reason:
            self.node.get_logger().info(reason)
            explorer._cancel_reason = reason
            explorer._goal_handle.cancel_goal_async()
            explorer.cancel_since = now
        # Existing action advancement handles the cancel acknowledgement. Never
        # issue a replacement before the old action has actually terminated.

