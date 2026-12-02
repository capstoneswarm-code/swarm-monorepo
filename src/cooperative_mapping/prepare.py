"""Create a cooperative runtime COPY; never write to wheel_ekf_demo."""
import ast
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import yaml

from motion_policy import RETREAT_DISTANCE
from peer_scan import A1M8_MIN_RANGE_M, MAPPING_SCAN_TOPIC, RAW_SCAN_TOPIC
from wall_escape import RETREAT_SPEED, SHORT_RETREAT_M, VERY_SHORT_RETREAT_M


ROLLING_VELOCITY_M_S = 0.14
SWARM1_PIVOT_LIMIT_RAD_S = 2.4
YAW_BRAKING_RAD_S2 = 3.0
PIVOT_SETTLE_S = 0.20
REPLAN_MAX_AGE_S = 6.0
MIN_FRONTIER_CELLS = 10


def statements(code):
    return ast.parse(code).body


def set_frontier_minimum(function: ast.FunctionDef) -> None:
    """Apply the same connected-cell threshold to planning and the viewer."""
    calls = [
        call for call in ast.walk(function)
        if isinstance(call, ast.Call) and isinstance(call.func, ast.Name)
        and call.func.id == 'large_frontiers'
    ]
    if len(calls) != 1 or len(calls[0].args) != 2:
        raise ValueError(f'Unexpected frontier grouping in {function.name}')
    calls[0].args[1] = ast.Constant(MIN_FRONTIER_CELLS)


class ExplorerPatch(ast.NodeTransformer):
    def __init__(self):
        self.counts = dict(init=0, map=0, step=0, finish=0, choose=0, send=0)
        self.in_explorer = False
        self.use_retry_sites = False

    def visit_ClassDef(self, node):
        if node.name != 'Explorer':
            return self.generic_visit(node)
        self.in_explorer = True
        node = self.generic_visit(node)
        self.in_explorer = False
        if self.use_retry_sites:
            node.body.extend(statements('''
def try_peer_pull_aside(self, now, pose, reachable):
    goal = self.cooperation.choose_peer_yield(
        self, pose, args.radius, reachable, connected_candidates)
    if goal is None:
        return False
    tree = "reposition_nav.xml"
    if self.cooperation.yield_direction:
        name = "forward" if self.cooperation.yield_direction > 0 else "reverse"
        suffix = "_short" if self.cooperation.yield_distance < 0.4 else ""
        tree = f"yield_{name}{suffix}_nav.xml"
    return self.begin_cooperative_reposition(
        now, goal, "Making room for peer; waiting for the peer to stop", tree)

def try_local_reposition(self, now, pose, reachable, start_cost):
    robot = pose[:2]
    self.cooperation.approaches.at(*robot)
    if not self.cooperation.approaches.blocked_nearby():
        return False
    goal = self.cooperation.choose_open_area(self, robot, args.radius, reachable, connected_candidates)
    if goal is None:
        return self.try_nearby_escape(now, pose, reachable, start_cost)
    return self.begin_cooperative_reposition(now, goal, "Repositioning after repeated navigation failures")

def try_scan_viewpoint(self, now, pose, reachable, start_cost):
    if (reachable is None or start_cost is None or start_cost >= 253
            or self.rescan_attempts >= 3):
        return False
    goal = self.cooperation.choose_scan_viewpoint(
        self, pose, args.radius + NAVIGATION_MARGIN_M, reachable, connected_candidates)
    if goal is None:
        return False
    if not self.rescan_sites:
        self.rescan_sites.append(pose[:2])
    self.rescan_sites.append(goal[:2])
    self.rescan_attempts += 1
    self.rescan_active = True
    self.cooperation.reposition_start = pose[:2]
    return self.begin_cooperative_reposition(now, goal, "Moving to open space for a different scan angle")

def wait_for_viewpoint_scan(self):
    if self.rescan_after is None:
        return False
    if self.rescan_scan_at is None or self.cost_received < self.rescan_scan_at:
        self.note("Waiting for a fresh scan and costmap from the new viewpoint")
        return True
    self.rescan_after = self.rescan_scan_at = None
    self.home_needs_rescan = False
    if self.home_requested:
        # A changed viewpoint earns another home attempt even at the normal limit.
        self.home_attempts = min(self.home_attempts, 2)
    return False

def reset_scan_viewpoints(self):
    self.rescan_attempts = 0
    self.rescan_sites.clear()
    self.home_needs_rescan = False

def return_home_or_rescan(self, now, pose, reachable, start_cost):
    connected = self.home_route_available(reachable, start_cost)
    if connected and not self.home_needs_rescan and self.home_attempts < 3:
        self.start_home(now, *pose[:2])
        return
    if self.try_scan_viewpoint(now, pose, reachable, start_cost):
        return
    if connected and self.home_attempts < 3:
        self.home_needs_rescan = False
        self.start_home(now, *pose[:2])
    elif not connected and self.try_home_staging(now, pose, reachable, start_cost):
        return
    elif start_cost == 253:
        self.try_nearby_escape(now, pose, reachable, start_cost)
    else:
        self.note("No return-home route or untried open viewpoint; holding")

def try_wall_escape(self, now, pose, start_cost):
    move = self.cooperation.choose_wall_escape(self, pose, args.radius, start_cost)
    if move is None:
        return False
    return self.begin_wall_escape(now, move)

def try_nearby_escape(self, now, pose, reachable, start_cost):
    move = self.cooperation.choose_nearby_escape(self, pose, args.radius, reachable, start_cost)
    if move is not None:
        return self.begin_wall_escape(now, move)
    self.note(self.cooperation.wall_recovery_status)
    return True

def home_route_available(self, reachable, start_cost):
    # The reachability grid always seeds the robot's cell, even if occupied.
    if self.home is None or reachable is None or start_cost is None or start_cost >= 253:
        return False
    row, col = grid_cell(*self.home[:2], self.cost_geometry)
    height, width = reachable.shape
    return (0 <= row < height and 0 <= col < width and bool(reachable[row, col]))

def try_home_staging(self, now, pose, reachable, start_cost):
    if (self.home is None or reachable is None or start_cost is None or start_cost >= 253
            or len(self.home_staging_tried) >= 2):
        return False
    row, col = grid_cell(*self.home[:2], self.cost_geometry)
    n = math.ceil(1.2/self.cost_geometry[0])
    h, w = reachable.shape
    r0, r1 = max(0, row-n), min(h, row+n+1)
    c0, c1 = max(0, col-n), min(w, col+n+1)
    if r0 >= r1 or c0 >= c1:
        return False
    allowed, _ = self.cooperation.filter(reachable, self.cost_geometry)
    rows, cols = np.nonzero(allowed[r0:r1, c0:c1])
    xs, ys = world_points(rows+r0, cols+c0, self.cost_geometry)
    distance = np.hypot(xs-self.home[0], ys-self.home[1])
    eligible = (distance >= 0.34) & (distance <= 1.2)
    eligible &= np.hypot(xs-pose[0], ys-pose[1]) >= 0.36
    for x, y in self.home_staging_tried:
        eligible &= np.hypot(xs-x, ys-y) >= 0.35
    if not eligible.any():
        return False
    idx = int(np.argmin(np.where(eligible, distance, np.inf)))
    x, y = float(xs[idx]), float(ys[idx])
    self.home_staging_tried.append((x, y))
    self.home_requested = True
    self.cooperation.reposition_start = pose[:2]
    heading = math.atan2(self.home[1]-y, self.home[0]-x)
    return self.begin_cooperative_reposition(now, (x, y, heading),
                                            "Approaching a clear pose near home to recheck it")

def handle_no_reachable_frontier(self, now, pose, reachable, start_cost, approach_count):
    if self.home_route_available(reachable, start_cost):
        if self.home_requested:
            self.return_home_or_rescan(now, pose, reachable, start_cost)
        else:
            self.no_frontier(now, *pose[:2], disconnected=bool(approach_count))
        return
    if self.try_scan_viewpoint(now, pose, reachable, start_cost):
        return
    if start_cost is not None and start_cost < 253 and (
            self.home_requested or approach_count or not self.cooperation.peer_exploring()):
        if self.no_frontier_since is None:
            self.no_frontier_since = now
        if self.home_requested or now-self.no_frontier_since >= 10.0:
            if self.try_home_staging(now, pose, reachable, start_cost):
                return
    else:
        self.no_frontier_since = None
    if self.rescan_attempts < 3 and self.try_local_reposition(now, pose, reachable, start_cost):
        return
    if start_cost == 253:
        self.try_nearby_escape(now, pose, reachable, start_cost)
        return
    self.note(f"No reachable frontier or return-home route (start cell cost {start_cost}); holding")

def begin_wall_escape(self, now, move):
    goal, direction, distance = move
    name = "forward" if direction > 0 else "reverse"
    suffix = "_very_short" if distance < 0.2 else "_short" if distance < 0.4 else ""
    tree = f"yield_{name}{suffix}_nav.xml"
    return self.begin_cooperative_reposition(
        now, goal, f"Moving {name} {distance:.2f} m to clear a nearby obstacle", tree)

def on_recovery_scan(self, msg):
    waiting = self.rescan_after is not None and self.rescan_scan_at is None
    wall_scan = self.cooperation.wall_stop_at is not None or self.cooperation.nearby_escape_requested
    if not waiting and not wall_scan:
        return
    from map_analysis import scan_points
    stamp = Time.from_msg(msg.header.stamp)
    age = (self.get_clock().now().nanoseconds-stamp.nanoseconds)*1e-9
    if (not -0.05 <= age < 0.28 or len(msg.ranges)*abs(msg.angle_increment) < 5.5
            or msg.range_min > args.radius+0.02):
        return
    try:
        tf = self.tf.lookup_transform("base_link", msg.header.frame_id, stamp)
        p, q = tf.transform.translation, tf.transform.rotation
        points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                             msg.range_min, msg.range_max, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    except (TransformException, ValueError):
        return
    if len(points) >= 12:
        received = time.monotonic()-max(age, 0.0)
        if waiting and received >= self.rescan_after:
            self.rescan_scan_at = received
        if wall_scan:
            self.cooperation.observe_wall_scan(np.asarray(points), received, args.radius)

def on_retry_plan(self, msg):
    if msg.header.frame_id != "map" or self.future is None or len(msg.poses) < 2:
        return
    stride = max(1, math.ceil(len(msg.poses) / 100))
    samples = msg.poses[:-1:stride] + [msg.poses[-1]]
    self.cooperation.observe_path([(p.pose.position.x, p.pose.position.y) for p in samples])

def try_alternate_route(self, now, pose, reachable, start_cost):
    if self.cooperation.route_retry is None or not self.navigate_detour.server_is_ready():
        return False
    retry = self.cooperation.choose_detour(reachable, self.cost_geometry, pose, start_cost)
    if retry is None:
        return False
    from nav2_msgs.action import NavigateThroughPoses
    waypoint, goal, kind = retry
    self.goal = waypoint
    via = self.pose()
    self.goal = goal
    destination = self.pose()
    request = NavigateThroughPoses.Goal()
    if hasattr(request.poses, "goals"):
        request.poses.header = destination.header
        request.poses.goals = [via, destination]
    else:
        request.poses = [via, destination]
    self.returning_home = kind == "home"
    tree = "alternate_home.xml" if self.returning_home else "alternate_frontier.xml"
    request.behavior_tree = str(Path(__file__).with_name(tree))
    length = math.dist(pose[:2], waypoint[:2]) + math.dist(waypoint[:2], goal[:2])
    self.goal_budget_s = max(60.0, 20.0 + length / 0.10)
    self.no_frontier_since = None
    self.note(f"Trying a different route to ({goal[0]:.2f}, {goal[1]:.2f}) via ({waypoint[0]:.2f}, {waypoint[1]:.2f})")
    self.goal_pub.publish(destination)
    self._cancel_reason = ""
    self.stop_window.start_goal(now)
    self.future = self.cooperation.send_goal(self.navigate_detour, request, self, destination=destination)
    self.phase, self.phase_since = "nav_handle", now
    return True

def begin_cooperative_reposition(self, now, goal, reason, tree="reposition_nav.xml"):
    self.goal = goal
    self.no_frontier_since = None
    request = NavigateToPose.Goal()
    request.pose = self.pose()
    request.behavior_tree = str(Path(__file__).with_name(tree))
    self.goal_budget_s = 20.0
    self.status_pub.publish(String(data=reason))
    self.get_logger().info(reason)
    self.goal_pub.publish(request.pose)
    self._cancel_reason = ""
    self.stop_window.start_goal(now)
    self.future = self.cooperation.send_goal(self.navigate, request, self)
    self.phase, self.phase_since = "nav_handle", now
    return True
'''))
        return node

    def visit_FunctionDef(self, node):
        if not self.in_explorer:
            return self.generic_visit(node)
        node = self.generic_visit(node)
        if node.name == '__init__':
            # Place after ordinary state initialization, before the step timer.
            i = next((i for i, item in enumerate(node.body)
                if isinstance(item, ast.Assign) and any(
                    isinstance(t, ast.Attribute) and t.attr == 'timer' for t in item.targets)), None)
            if i is None:
                raise ValueError('Explorer.__init__ has no recognized timer assignment')
            node.body[i:i] = statements('self.cooperation = Cooperation(self)')
            if self.use_retry_sites:
                node.body[i+1:i+1] = statements('''
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Path as NavPath
self.navigate_detour = ActionClient(self, NavigateThroughPoses, "/navigate_through_poses")
self.home_staging_tried = []
self.peer_home = self.peer_home_parked = False
self.home_needs_rescan = self.rescan_active = False
self.rescan_sites = []
self.rescan_attempts = 0
self.rescan_after = self.rescan_scan_at = None
self.home_pub = self.create_publisher(PoseStamped, "/swarm/home_pose", display_qos)
self.retry_plan_sub = self.create_subscription(
    NavPath, "/plan", self.on_retry_plan,
    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
self.recovery_scan_sub = self.create_subscription(
    LaserScan, "/scan", self.on_recovery_scan,
    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
''')
            self.counts['init'] += 1
            for call in ast.walk(node):
                if (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                        and call.func.attr == 'create_subscription' and len(call.args) >= 3
                        and isinstance(call.args[2], ast.Attribute) and call.args[2].attr == 'on_map'):
                    call.args[1] = ast.Constant('/swarm/merged_map')
                    self.counts['map'] += 1
        elif node.name == 'candidates':
            # Only normal frontier destinations use the extra planning radius.
            for call in ast.walk(node):
                if (isinstance(call, ast.Call) and isinstance(call.func, ast.Name)
                        and call.func.id == 'approach_mask'):
                    call.args[2] = ast.parse('args.radius + NAVIGATION_MARGIN_M', mode='eval').body
        elif node.name == 'step':
            node.body[0:0] = statements('''
self.cooperation.before_step(self)
if self.future is None and not self.cooperation.dispatch_allowed():
    self.note("Waiting for a fresh peer alignment")
    return
if self.future is None and self.cooperation.peer_pulling_aside():
    self.note("Holding still while peer makes room")
    return
''')
            home = None
            capture_home = readiness = None
            for i, statement in enumerate(node.body):
                if isinstance(statement, ast.If) and ast.unparse(statement.test) == 'not self.nav_ready()':
                    readiness = statement
                if (self.use_retry_sites and isinstance(statement, ast.If)
                        and ast.unparse(statement.test) == 'self.home is None'):
                    capture_home = statement
                    statement.body.extend(statements('''
saved = PoseStamped()
saved.header.frame_id = "map"
saved.header.stamp = self.get_clock().now().to_msg()
saved.pose.position.x, saved.pose.position.y = self.home[:2]
saved.pose.orientation.w = 1.0
self.home_pub.publish(saved)
'''))
                if isinstance(statement, ast.If) and ast.unparse(statement.test) == 'self.home_requested':
                    home = statement
                if isinstance(statement, ast.If) and ast.unparse(statement.test) == 'reachable is None':
                    recovery = statements('''
if self.wait_for_viewpoint_scan():
    return
peer_blocked = self.cooperation.needs_peer_yield((pos.x, pos.y, yaw), args.radius)
if peer_blocked:
    if self.try_peer_pull_aside(now, (pos.x, pos.y, yaw), reachable):
        return
if not peer_blocked and not self.peer_home_parked:
    escape_first = self.cooperation.wall_stop_at is not None or start_cost == 253
    if escape_first:
        if self.try_wall_escape(now, (pos.x, pos.y, yaw), start_cost):
            return
        if self.cooperation.wall_recovery_status:
            self.note(self.cooperation.wall_recovery_status)
            return
    if self.try_alternate_route(now, (pos.x, pos.y, yaw), reachable, start_cost):
        return
    if not escape_first:
        if self.try_wall_escape(now, (pos.x, pos.y, yaw), start_cost):
            return
        if self.cooperation.wall_recovery_status:
            self.note(self.cooperation.wall_recovery_status)
            return
''')
                    if home is not None:
                        node.body.remove(home)
                        i -= 1
                    node.body[i:i] = recovery
                    break
            if capture_home is not None and readiness is not None:
                # Publish the built-in home as soon as a mapped pose exists,
                # while the controller is still coming up.
                node.body.remove(readiness)
                node.body.insert(node.body.index(capture_home)+1, readiness)
            for i, statement in enumerate(node.body):
                if (isinstance(statement, ast.Assign) and isinstance(statement.value, ast.Call)
                        and isinstance(statement.value.func, ast.Name)
                        and statement.value.func.id == 'connected_candidates'):
                    node.body[i+1:i+1] = statements('''
mask, peer_reserved_all = self.cooperation.filter(mask, self.geometry)
if mask.any() and self.peer_home:
    self.peer_home = self.peer_home_parked = self.home_requested = False
    self.home_attempts = 0
    self.home_needs_rescan = False
elif self.peer_home_parked:
    self.note("At home; waiting for an available frontier")
    return
elif peer_reserved_all and self.cooperation.peer_reserving() and not self.home_requested:
    self.peer_home = self.home_requested = True
    self.no_frontier_since = None
    self.note("Peer reserved the remaining frontiers; returning home")
if peer_blocked:
    if self.cooperation.peer_is_close((pos.x, pos.y, yaw), args.radius):
        self.note("Peer is close; no verified pull-aside yet")
        return
    mask = self.cooperation.outward_frontiers(mask, self.geometry, (pos.x, pos.y))
    if not mask.any():
        if self.try_scan_viewpoint(now, (pos.x, pos.y, yaw), reachable, start_cost):
            return
        self.note("Peer blocks the route; no alternate outward approach is reachable")
        return
elif self.home_requested:
    self.return_home_or_rescan(now, (pos.x, pos.y, yaw), reachable, start_cost)
    return
if not mask.any():
    self.handle_no_reachable_frontier(now, (pos.x, pos.y, yaw), reachable, start_cost,
                                     int(self.candidates().sum()))
    return
''')
                    break
            for item in ast.walk(node):
                if isinstance(item, ast.Constant) and item.value == "Waiting for active Nav2":
                    item.value = "Checking Nav2 readiness"

            self.counts['step'] += 1
        elif node.name == 'advance':
            for block in ast.walk(node):
                if not isinstance(block, ast.If):
                    continue
                if ast.unparse(block.test) == 'not fresh_map or self.live_pose() is None':
                    block.test = ast.parse(
                        'not fresh_map or self.cooperation.active_pose_lost(self.live_pose(), now)',
                        mode='eval').body
                for body in (block.body, block.orelse):
                    for i, stmt in enumerate(body):
                        if (isinstance(stmt, ast.Assign) and any(
                            isinstance(t, ast.Name) and t.id == 'code' for t in stmt.targets)):
                            body[i+1:i+1] = statements(
                                'self.cooperation.observe_result(self, reached, code, self.live_pose(), '
                                'getattr(self, "_cancel_reason", ""))')
                            break
            for condition in ast.walk(node):
                if not isinstance(condition, ast.If):
                    continue
                for stmt in condition.body:
                    if isinstance(stmt, ast.Assign) and isinstance(stmt.value, ast.Constant) and stmt.value.value == 'Reached frontier approach':
                        stmt.value = ast.parse('self.cooperation.reached_message()', mode='eval').body
            for item in ast.walk(node):
                if (isinstance(item, ast.Constant)
                        and isinstance(item.value, str)
                        and 'retry after 1 s when navigation data is fresh' in item.value):
                    item.value = item.value.replace(
                        'No frontier excluded; retry after 1 s when navigation data is fresh.',
                        'Rechecking routes on the next usable navigation update.')
        elif node.name == 'publish_frontiers':
            set_frontier_minimum(node)
            for call in ast.walk(node):
                if (isinstance(call, ast.Call) and isinstance(call.func, ast.Name)
                        and call.func.id == 'display_groups'):
                    expr = ast.parse('self.cooperation.filter(connected, self.geometry)[0]',
                                     mode='eval').body
                    call.keywords.append(ast.keyword(arg='allowed_connected', value=expr))
        elif node.name == 'finish':
            node.body[0:0] = statements('self.cooperation.release()')
            if self.use_retry_sites:
                node.body[0:0] = statements('''
if self.rescan_active:
    self.rescan_active = False
    position = self.cooperation.position(self.live_pose())
    origin = self.cooperation.reposition_start
    if origin is not None and position is not None and math.dist(origin, position) >= 0.18:
        self.rescan_after, self.rescan_scan_at = now, None
elif reached and (self.returning_home or (
        self.cooperation.kind == "explore" and self.cooperation.reposition_start is None
        and not self.cooperation.no_motion_success)):
    self.reset_scan_viewpoints()
''')
            for item in ast.walk(node):
                if (isinstance(item, ast.Assign)
                        and any(ast.unparse(t) == 'self.next_goal' for t in item.targets)
                        and ast.unparse(item.value) == 'now + 10.0'):
                    item.value = ast.parse(
                        ('now + (0.25 if reached and self.peer_home else '
                         '0.1 if self.cooperation.route_retry or self.home_needs_rescan else 10.0)'
                         if self.use_retry_sites else 'now + (0.1 if self.cooperation.route_retry else 10.0)'),
                        mode='eval').body
                if self.use_retry_sites and isinstance(item, ast.If) and ast.unparse(item.test) == 'reached':
                    for index, stmt in enumerate(item.body):
                        if isinstance(stmt, ast.Assign) and ast.unparse(stmt.targets[0]) == 'self.mission_done':
                            item.body[index:index+2] = statements('''
self.mission_done = not self.peer_home
self.peer_home_parked = self.peer_home
message = ("At home; waiting for an available frontier" if self.peer_home
           else "Returned to starting position and orientation; parked")
''')
                            break
            self.counts['finish'] += 1
        elif node.name == 'no_frontier':
            node.args.kwonlyargs.append(ast.arg(arg='disconnected'))
            node.args.kw_defaults.append(ast.Constant(False))
            node.body[0:0] = statements('''
if not disconnected and not self.home_requested and self.cooperation.peer_exploring():
    self.no_frontier_since = None
    self.note("No usable frontier approach for this robot; peer has an active reservation")
    return
''')
            for item in ast.walk(node):
                if (isinstance(item, ast.Call)
                        and item.args and isinstance(item.args[0], ast.Constant)
                        and item.args[0].value == "No eligible frontier; waiting before returning home"):
                    item.args[0] = ast.parse(
                        '("No reachable frontier; waiting before returning home" if disconnected '
                        'else "No eligible frontier; waiting before returning home")', mode='eval').body
        elif node.name == 'start_home' and self.use_retry_sites:
            node.body[0:0] = statements('''
if self.reach_cache is None or not self.home_route_available(*self.reach_cache[1:]):
    self.note("No connected route to the saved home pose; holding")
    return
''')
        return node

    def visit_Assign(self, node):
        if (self.in_explorer and isinstance(node.value, ast.Call)
                and isinstance(node.value.func, ast.Name) and node.value.func.id == 'choose_goal'
                and any(isinstance(t, ast.Attribute) and t.attr == 'goal' for t in node.targets)):
            first = node.value.args[0]
            if not isinstance(first, ast.Name):
                raise ValueError('Expected a named candidate mask in choose_goal')
            name = first.id
            self.counts['choose'] += 1
            if len(node.value.args) >= 4 and self.use_retry_sites:
                x, y = (ast.unparse(x) for x in node.value.args[2:4])
                arg = ast.parse(f'self.cooperation.retry_sites({x}, {y})', mode='eval').body
                node.value.keywords.append(ast.keyword(arg='retry_sites', value=arg))
                peer_route = ast.parse('self.cooperation.peer_route()', mode='eval').body
                node.value.keywords.append(ast.keyword(arg='peer_route', value=peer_route))
            defer = statements('''
if not peer_blocked and self.cooperation.approaches.needs_reposition(self.goal, self.cost_revision):
    if self.try_scan_viewpoint(now, (pos.x, pos.y, yaw), reachable, start_cost):
        return
    return self.try_nearby_escape(now, (pos.x, pos.y, yaw), reachable, start_cost)
''') if self.use_retry_sites else []
            if self.use_retry_sites:
                return [self.generic_visit(node)] + defer
            return statements(f'''
{name}, peer_reserved_all = self.cooperation.filter({name}, self.geometry)
if peer_reserved_all:
    self.no_frontier_since = None
    self.note("Waiting: peer reserved or still occupies the remaining frontiers")
    return
''') + [self.generic_visit(node)] + defer
        return self.generic_visit(node)

    def visit_Constant(self, node):
        if self.in_explorer and node.value == 'exploration_nav.xml':
            tree = ast.parse(
                "'reposition_nav.xml' if self.cooperation.reposition_start is not None "
                "else 'exploration_nav.xml'", mode='eval').body
            return ast.copy_location(tree, node)
        return node

    def visit_Call(self, node):
        if (self.in_explorer and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'send_goal_async'
                and isinstance(node.func.value, ast.Attribute)
                and node.func.value.attr == 'navigate' and len(node.args) == 1):
            self.counts['send'] += 1
            return ast.Call(func=ast.Attribute(value=ast.Attribute(value=ast.Name(id='self', ctx=ast.Load()),
                attr='cooperation', ctx=ast.Load()), attr='send_goal', ctx=ast.Load()),
                args=[node.func.value, node.args[0], ast.Name(id='self', ctx=ast.Load())], keywords=node.keywords)
        return self.generic_visit(node)


def patch_explorer(source):
    tree = ast.parse(source)
    if any(isinstance(n, ast.Attribute) and n.attr == 'cooperation' for n in ast.walk(tree)):
        raise ValueError('Source explorer is already patched; use the unmodified single-robot source')
    patch = ExplorerPatch()
    for function in tree.body:
        if not isinstance(function, ast.FunctionDef):
            continue
        if function.name == 'approach_mask':
            set_frontier_minimum(function)
        if function.name != 'choose_goal':
            continue
        # Keep the normal ordering until an actual navigation result fails.
        original = ast.unparse(function)
        if 'if longer.any():' not in original or 'best = int(np.argmin' not in original:
            raise ValueError('Unexpected frontier scoring layout')
        body = original.replace('robot_yaw=0.0):', 'robot_yaw=0.0, *, retry_sites=(), peer_route=None):', 1)
        if body == original:
            raise ValueError('Unexpected frontier scoring signature')
        body = body.replace('if longer.any():', 'if longer.any() and not retry_sites and not peer_route:', 1)
        body = body.replace('    best = int(np.argmin', '    if retry_sites:\n        score += retry_penalty(xs, ys, retry_sites) + np.where(distance < 1.5, 1.5, 0.0)\n    best = int(np.argmin', 1)
        body = body.replace('    best = int(np.argmin',
            '    if peer_route:\n        score += crossing_cost(xs, ys, (robot_x, robot_y), peer_route)\n'
            '        if not retry_sites:\n            score += np.where(distance < 1.5, 1.5, 0.0)\n'
            '    best = int(np.argmin', 1)
        tree.body[tree.body.index(function)] = ast.parse(body).body[0]
        patch.use_retry_sites = True
    tree = patch.visit(tree)
    for name in ('init', 'map', 'step', 'finish', 'choose'):
        if patch.counts[name] != 1:
            raise ValueError(f'Explorer layout changed: expected one {name}, found {patch.counts[name]}')
    if patch.counts['send'] < 1:
        raise ValueError('Explorer has no recognized Nav2 goal submission')
    # Keep module docstring and __future__ imports in their required positions.
    i = 0
    while i < len(tree.body) and (isinstance(tree.body[i], ast.Expr)
            and isinstance(tree.body[i].value, ast.Constant) and isinstance(tree.body[i].value.value, str)
            or isinstance(tree.body[i], ast.ImportFrom) and tree.body[i].module == '__future__'):
        i += 1
    tree.body[i:i] = statements(
        'from cooperative_hooks import Cooperation\n'
        'from navigation_clearance import NAVIGATION_MARGIN_M\n'
        'from retry_selection import retry_penalty\nfrom route_priority import crossing_cost')
    ast.fix_missing_locations(tree)
    result = ast.unparse(tree)+'\n'
    compile(result, '<cooperative explorer>', 'exec')
    return result


def prefer_valid_path(navigation: ET.Element) -> None:
    """Keep a recently computed path for the same goal while it is still valid."""
    planner = navigation.find(".//RecoveryNode[@name='ComputePathToPose']")
    follower = navigation.find(".//RecoveryNode[@name='FollowPath']")
    if planner is None or follower is None or len(follower) != 2 or follower[1].tag != 'Sequence':
        return
    if len(planner) != 2 or planner[0].tag != 'ComputePathToPose':
        return
    compute = planner[0]
    path = compute.attrib['path']
    planner.remove(compute)
    fallback = ET.Element('Fallback', name='PreferStillValidPath')
    keep = ET.SubElement(fallback, 'ReactiveSequence', name='KeepActivePath')
    ET.SubElement(ET.SubElement(keep, 'Inverter'), 'GlobalUpdatedGoal')
    ET.SubElement(keep, 'ScriptCondition', code='cooperative_keep_path == 1')
    ET.SubElement(ET.SubElement(keep, 'Inverter'), 'PathExpiringTimer',
                  seconds=str(REPLAN_MAX_AGE_S), path=path)
    ET.SubElement(keep, 'IsPathValid', path=path, server_timeout='100')
    refresh = ET.SubElement(fallback, 'Sequence', name='ComputeFreshPath')
    ET.SubElement(refresh, 'Script', code='cooperative_keep_path = 0')
    refresh.append(compute)
    ET.SubElement(refresh, 'Script', code='cooperative_keep_path = 1')
    planner.insert(0, fallback)
    # A new path is needed after tracking fails, even if the old one looks
    # clear in the global grid. Local tracking and collision checks are unchanged.
    follower[1].insert(0, ET.Element('Script', code='cooperative_keep_path = 0'))


def guard_backup(tree_path: Path) -> None:
    """A planner-only failure may clear or wait, but must not trigger reverse."""
    tree = ET.parse(tree_path)
    for parent in list(tree.iter()):
        for i, child in enumerate(list(parent)):
            if child.tag != 'BackUp':
                continue
            gate = ET.Element('Sequence', name='BackUpOnlyForControllerFailure')
            planner = ET.SubElement(gate, 'Inverter')
            ET.SubElement(planner, 'WouldAPlannerRecoveryHelp', error_code='{compute_path_error_code}')
            ET.SubElement(gate, 'WouldAControllerRecoveryHelp', error_code='{follow_path_error_code}')
            # In Nav2, 105 means a real FollowPath progress failure. A predicted
            # collision/no valid control (106) is not permission to back up.
            ET.SubElement(gate, 'ScriptCondition', code='follow_path_error_code == 105')
            parent.remove(child)
            gate.append(child)
            parent.insert(i, gate)
    # A Wait recovery remains available once per action. A failure after that
    # returns to frontier selection instead of repeating the same wait cycle.
    bt = tree.getroot().find('BehaviorTree')
    if bt is not None and len(bt) == 1 and bt[0].tag == 'RecoveryNode':
        original = bt[0]
        bt.remove(original)
        sequence = ET.SubElement(bt, 'Sequence', name='CooperativeRecovery')
        prefer_valid_path(original)
        ET.SubElement(sequence, 'Script', code='cooperative_wait_used := 0; cooperative_keep_path := 0')
        sequence.append(original)
        for clearing in original.findall(".//Sequence[@name='ClearingActions']"):
            # Clearing before the single Wait is useful. After that wait and
            # the next failed attempt, let the explorer change approaches.
            # This does not change the separate progress-failure BackUp branch.
            clearing.insert(0, ET.Element('ScriptCondition', code='cooperative_wait_used == 0'))
        for parent in list(original.iter()):
            for index, child in enumerate(list(parent)):
                if child.tag != 'Wait':
                    continue
                if float(child.get('wait_duration', '1.0')) > 1.0:
                    child.set('wait_duration', '1.0')
                gate = ET.Element('Sequence', name='OneWaitPerGoal')
                ET.SubElement(gate, 'ScriptCondition', code='cooperative_wait_used == 0')
                ET.SubElement(gate, 'Script', code='cooperative_wait_used = 1')
                parent.remove(child)
                gate.append(child)
                parent.insert(index, gate)
    ET.indent(tree, space='  ')
    tree.write(tree_path, encoding='unicode')


def reposition_profile(config: dict) -> None:
    params = config["controller_server"]["ros__parameters"]
    params.setdefault("controller_plugins", ["FollowPath"]).append("RepositionFollowPath")
    params.setdefault("goal_checker_plugins", ["explore_goal_checker"]).append("reposition_goal_checker")
    profile = dict(params["FollowPath"])
    profile.update(
        desired_linear_vel=min(profile["desired_linear_vel"], 0.18),
        lookahead_dist=min(profile["lookahead_dist"], 0.40),
        use_velocity_scaled_lookahead_dist=False,
        use_collision_detection=True,
    )
    params["RepositionFollowPath"] = profile
    params["reposition_goal_checker"] = dict(
        plugin="nav2_controller::SimpleGoalChecker", xy_goal_tolerance=0.20,
        yaw_goal_tolerance=3.141592653589793, stateful=True,
    )


def reposition_tree(source: Path, output: Path) -> None:
    """Plan and follow one short escape attempt through the normal Nav2 chain."""
    original = ET.parse(source)
    planner = original.find(".//ComputePathToPose")
    follow = original.find(".//FollowPath")
    if planner is None or follow is None:
        raise ValueError(f"Cannot build reposition behavior tree from {source}")
    root = ET.Element("root", BTCPP_format="4", main_tree_to_execute="MainTree")
    bt = ET.SubElement(root, "BehaviorTree", ID="MainTree")
    seq = ET.SubElement(bt, "Sequence", name="Reposition")
    planner.set("planner_id", "GridBased")
    follow.set("controller_id", "RepositionFollowPath")
    follow.set("goal_checker_id", "reposition_goal_checker")
    seq.extend((planner, follow))
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(output, encoding="unicode")


def retreat_trees(folder: Path) -> None:
    """Use bounded straight Nav2 behaviors and their default collision checking."""
    for distance, suffix in ((RETREAT_DISTANCE, ""), (SHORT_RETREAT_M, "_short"),
                             (VERY_SHORT_RETREAT_M, "_very_short")):
        for forward in (True, False):
            root = ET.Element("root", BTCPP_format="4", main_tree_to_execute="MainTree")
            bt = ET.SubElement(root, "BehaviorTree", ID="MainTree")
            if forward:
                ET.SubElement(bt, "DriveOnHeading", dist_to_travel=str(distance),
                              speed=str(RETREAT_SPEED), time_allowance="15.0")
            else:
                ET.SubElement(bt, "BackUp", backup_dist=str(-distance), backup_speed=str(RETREAT_SPEED),
                              time_allowance="15.0", error_code_id="{backup_error_code}",
                              error_msg="{backup_error_msg}")
            ET.indent(root, space="  ")
            direction = "forward" if forward else "reverse"
            ET.ElementTree(root).write(folder/f"yield_{direction}{suffix}_nav.xml", encoding="unicode")


def alternate_trees(folder: Path) -> None:
    """Compute one path through the detour and the unchanged destination."""
    for mode, controller, checker in (
        ('frontier', 'FollowPath', 'explore_goal_checker'),
        ('home', 'HomeFollowPath', 'home_goal_checker'),
    ):
        root = ET.Element('root', BTCPP_format='4', main_tree_to_execute='MainTree')
        bt = ET.SubElement(root, 'BehaviorTree', ID='MainTree')
        sequence = ET.SubElement(bt, 'Sequence', name='FollowAlternateRoute')
        ET.SubElement(sequence, 'ComputePathThroughPoses', goals='{goals}', path='{path}',
                      planner_id='GridBased', error_code_id='{compute_path_error_code}',
                      error_msg='{compute_path_error_msg}')
        ET.SubElement(sequence, 'FollowPath', path='{path}', controller_id=controller,
                      goal_checker_id=checker, progress_checker_id='progress_checker',
                      error_code_id='{follow_path_error_code}', error_msg='{follow_path_error_msg}')
        ET.indent(root, space='  ')
        ET.ElementTree(root).write(folder/f'alternate_{mode}.xml', encoding='unicode')


def steer_profile(config: dict, robot: str) -> None:
    """Prefer rolling arcs and avoid repeatedly asking for sub-deadband speed."""
    server = config['controller_server']['ros__parameters']
    smoother = config['velocity_smoother']['ros__parameters']
    smoother['min_velocity'][0] = -RETREAT_SPEED
    if 'max_decel' in smoother:
        # Drop residual yaw command faster as the controller exits a pivot.
        smoother['max_decel'][2] = min(smoother['max_decel'][2], -YAW_BRAKING_RAD_S2)
    if robot == 'swarm1':
        smoother['max_velocity'][2] = SWARM1_PIVOT_LIMIT_RAD_S
        smoother['min_velocity'][2] = -SWARM1_PIVOT_LIMIT_RAD_S
    for name in ('FollowPath', 'HomeFollowPath'):
        profile = server[name]
        profile['rotate_to_heading_min_angle'] = max(profile.get('rotate_to_heading_min_angle', 0.2), 0.65)
        # RPP also uses max_angular_accel to decide when to brake a pivot.
        # Keep the source profile's value so it starts braking earlier than v17.
        if robot == 'swarm1':
            profile['rotate_to_heading_angular_vel'] = SWARM1_PIVOT_LIMIT_RAD_S
            profile['lookahead_dist'] = min(profile['lookahead_dist'], 0.9)
        floor = min(ROLLING_VELOCITY_M_S, profile['desired_linear_vel'])
        for key in ('min_approach_linear_velocity', 'regulated_linear_scaling_min_speed'):
            profile[key] = min(profile['desired_linear_vel'], max(profile.get(key, 0.0), floor))


def align_navigation_frames(config: dict) -> None:
    """Use one planning frame without changing the LiDAR command gate's odom frame."""
    local = config['local_costmap']['local_costmap']['ros__parameters']
    global_map = config['global_costmap']['global_costmap']['ros__parameters']
    # RPP obtains the robot pose from the rolling costmap. In the path frame
    # it can use the latest common TF instead of an odom-only pose stamped
    # newer than the available map TF. Backup checks this same rolling grid.
    local['global_frame'] = global_map['global_frame']
    config['behavior_server']['ros__parameters']['local_frame'] = local['global_frame']


def patch_bridge(source: str, robot: str) -> str:
    """Preserve the per-robot pivot cap and settle briefly after a real pivot."""
    source = source.replace(
        'default=Path(__file__).with_name("hardware.yaml")',
        'default=Path(__file__).resolve().parents[2] / "config/hardware.yaml"',
        1,
    )
    if robot == 'swarm1':
        anchor = 'abs(angular) / 2.0'
        if source.count(anchor) != 1:
            raise ValueError(f'Unexpected {robot} bridge angular limit; inspect robot_demo.py')
        source = source.replace(anchor,
                                f'abs(angular) / ({SWARM1_PIVOT_LIMIT_RAD_S} if abs(linear) <= 0.02 else 2.0)', 1)
    source = source.replace('    TURN_PAUSE_S = 0.35\n', f'    TURN_PAUSE_S = {PIVOT_SETTLE_S:.2f}\n', 1)
    probes = (
        ('            if nav2:\n                self.nav_velocity = NavVelocity',
         '            if nav2:\n                from geometry_msgs.msg import Vector3Stamped\n                self.wheel_target_pub = self.create_publisher(Vector3Stamped, "wheel_targets", 1)\n                self.wheel_target_next = 0.0\n                self.nav_velocity = NavVelocity'),
        ('                elif browser is None:',
         '                    if now >= node.wheel_target_next:\n                        from geometry_msgs.msg import Vector3Stamped\n                        sample = Vector3Stamped()\n                        sample.header.stamp = node.get_clock().now().to_msg()\n                        sample.header.frame_id = "base_link"\n                        sample.vector.x, sample.vector.y = previous_targets\n                        sample.vector.z = config["track_width_m"]\n                        node.wheel_target_pub.publish(sample)\n                        node.wheel_target_next = now + 0.1\n                elif browser is None:'),
    )
    for old, new in probes:
        if source.count(old) != 1:
            raise ValueError('Unexpected hardware bridge layout; cannot add wheel-target diagnostics')
        source = source.replace(old, new, 1)
    startup = '            imu = stack.enter_context(MPU6050(config))'
    if source.count(startup) == 1:
        source = source.replace(startup, '            from hardware_startup import open_imu\n'
                                '            imu = stack.enter_context(open_imu(MPU6050, config))', 1)
    compile(source, '<cooperative robot_demo>', 'exec')
    return source


def config_file(config_dir: Path, robot: str, name: str) -> Path:
    """Select the robot's local YAML/XML override, if present."""
    local = config_dir/'local'/robot/name
    if local.suffix in ('.yaml', '.xml') and local.is_file():
        return local
    return config_dir/name


def validate_lidar(path: Path) -> None:
    """Catch invalid mount values before bringup can start the hardware."""
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    mount = config.get('mount') if isinstance(config, dict) else None
    if not isinstance(mount, dict) or any(
            type(mount.get(axis)) not in (int, float) or not math.isfinite(mount[axis])
            for axis in ('x', 'y', 'z', 'yaw', 'pitch', 'roll')):
        raise ValueError(f'{path}: mount must define finite x, y, z, yaw, pitch and roll')
    driver = config.get('driver')
    if not isinstance(driver, dict) or not isinstance(driver.get('frame_id'), str) or not driver['frame_id']:
        raise ValueError(f'{path}: driver must define a nonempty frame_id')


def mapping_launch_with_raw_scan(source: str) -> str:
    """Keep the vendor output separate from the range-validated scan."""
    tree = ast.parse(source)
    driver = [
        node for node in ast.walk(tree) if isinstance(node, ast.Call)
        and any(kw.arg == 'package' and isinstance(kw.value, ast.Constant)
                and kw.value.value == 'sllidar_ros2' for kw in node.keywords)
    ]
    if len(driver) != 1 or any(kw.arg == 'remappings' for kw in driver[0].keywords):
        raise ValueError('Expected one sllidar_ros2 driver without existing remappings')
    driver[0].keywords.append(ast.keyword(
        arg='remappings', value=ast.parse(repr([('/scan', RAW_SCAN_TOPIC)]), mode='eval').body))
    ast.fix_missing_locations(tree)
    patch = ast.unparse(tree)+'\n'
    compile(patch, '<cooperative mapping launch>', 'exec')
    return patch


def prepare(root: Path | str, robot: str) -> Path:
    if robot not in ('swarm1', 'swarm2'):
        raise ValueError(f'Unknown robot: {robot}')
    root = Path(root).resolve()
    source = root/'src/wheel_ekf_demo'
    cooperative = root/'src/cooperative_mapping'
    config_dir = cooperative/'config'
    folder = cooperative/'runtime'/robot
    required_configs = [
        'nav2.launch.py', 'mapping.launch.py', 'ekf.yaml', 'slam_mapping.yaml',
        'lidar.yaml', f'nav2_params_{robot}.yaml',
        'manual_nav.xml', 'exploration_nav.xml', 'home_nav.xml',
    ]
    assets = {name: config_file(config_dir, robot, name) for name in required_configs}
    for path in assets.values():
        if not path.is_file():
            raise FileNotFoundError(f'Missing cooperative configuration: {path}')
    for name in ('frontier_explorer.py', 'robot_demo.py', 'hardware.py', 'demo_core.py'):
        if not (source/name).is_file():
            raise FileNotFoundError(f'Missing shared single-robot module: {source/name}')
    patched = patch_explorer((source/'frontier_explorer.py').read_text())
    validate_lidar(assets['lidar.yaml'])
    config_path = assets[f'nav2_params_{robot}.yaml']
    config = yaml.safe_load(config_path.read_text())
    slam_path = assets['slam_mapping.yaml']
    slam = yaml.safe_load(slam_path.read_text(encoding='utf-8'))
    slam['slam_toolbox']['ros__parameters']['scan_topic'] = MAPPING_SCAN_TOPIC
    # Masked beams use zero, which must be below the SLAM sensor's usable range.
    slam_params = slam['slam_toolbox']['ros__parameters']
    slam_params['min_laser_range'] = max(A1M8_MIN_RANGE_M, slam_params.get('min_laser_range', 0.0))
    config['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'] = '/swarm/merged_map'
    align_navigation_frames(config)
    monitor = config['collision_monitor']['ros__parameters']
    if (monitor.get('cmd_vel_out_topic') != '/hardware_demo/nav_cmd_vel'
            or not monitor.get('enable_stamped_cmd_vel') or not monitor.get('enabled')
            or not 0 < monitor.get('source_timeout', 0) <= 1.0
            or not monitor.get('scan', {}).get('enabled')
            or '/scan' != monitor['scan'].get('topic')):
        raise ValueError('Expected enabled, stamped LiDAR Collision Monitor in the single-robot profile')
    monitor['cmd_vel_out_topic'] = '/swarm/checked_cmd_vel'
    smoothing = config['velocity_smoother']['ros__parameters']
    server = config['controller_server']['ros__parameters']
    # Give the Pi time for the control cycle alongside scan matching and TF.
    server['controller_frequency'] = min(10.0, server.get('controller_frequency', 20.0))
    for name in ('FollowPath', 'HomeFollowPath'):
        controller = server[name]
        controller['desired_linear_vel'] = min(
            controller['desired_linear_vel'], smoothing['max_velocity'][0])
    steer_profile(config, robot)
    reposition_profile(config)
    behaviors = config['behavior_server']['ros__parameters']
    plugins = behaviors.setdefault('behavior_plugins', ['backup', 'wait'])
    if 'drive_on_heading' not in plugins:
        plugins.append('drive_on_heading')
        behaviors['drive_on_heading'] = {'plugin': 'nav2_behaviors::DriveOnHeading'}
    for name in ('backup', 'drive_on_heading'):
        behaviors.setdefault(name, {})['minimum_speed'] = min(ROLLING_VELOCITY_M_S, RETREAT_SPEED)
    # Normalize behavior-tree paths without touching hardware calibration.
    nav = config['bt_navigator']['ros__parameters']
    navigators = nav.setdefault('navigators', ['navigate_to_pose'])
    if 'navigate_through_poses' not in navigators:
        navigators.append('navigate_through_poses')
    nav.setdefault('navigate_through_poses', {'plugin': 'nav2_bt_navigator::NavigateThroughPosesNavigator'})
    config.get('planner_server', {}).get('ros__parameters', {})['allow_partial_planning'] = False
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        if nav.get(key):
            name = Path(nav[key]).name
            path = config_file(config_dir, robot, name)
            if path.suffix != '.xml' or not path.is_file():
                raise FileNotFoundError(f'Missing cooperative behavior tree: {path}')
            assets[name] = path
            nav[key] = str(folder/name)
    folder.mkdir(parents=True, exist_ok=True)
    for path in source.iterdir():
        if (path.is_file() and path.suffix in ('.py', '.html')
                and not path.name.endswith('.launch.py')):
            shutil.copy2(path, folder/path.name)
    for name, path in assets.items():
        if path not in (config_path, slam_path):
            shutil.copy2(path, folder/name)
    source_launch = assets['mapping.launch.py'].read_text(encoding='utf-8')
    (folder/'mapping.launch.py').write_text(mapping_launch_with_raw_scan(source_launch), encoding='utf-8')
    (folder/'slam_mapping.yaml').write_text(yaml.safe_dump(slam, sort_keys=False), encoding='utf-8')
    bridge = folder/'robot_demo.py'
    if 'class NavVelocity:' in bridge.read_text():
        bridge.write_text(patch_bridge(bridge.read_text(), robot))
    trees = {'exploration_nav.xml', 'home_nav.xml', 'manual_nav.xml'}
    if nav.get('default_nav_to_pose_bt_xml'):
        trees.add(Path(nav['default_nav_to_pose_bt_xml']).name)
    for name in sorted(trees):
        if (folder/name).is_file():
            guard_backup(folder/name)
    reposition_tree(folder/'exploration_nav.xml', folder/'reposition_nav.xml')
    retreat_trees(folder)
    alternate_trees(folder)
    overlay = folder/'frontier_overlay.py'
    if overlay.is_file():
        code = overlay.read_text()
        old = 'excluded, exclusion_radius):'
        marker = '    masks = dict(boundary=boundary, eligible=eligible,'
        if code.count(old) != 1 or code.count(marker) != 1:
            raise ValueError('Unexpected frontier overlay signature in single-robot source')
        code = code.replace(old, 'excluded, exclusion_radius, allowed_connected=None):', 1)
        code = code.replace(marker, '    if allowed_connected is not None:\n'
                            '        eligible &= allowed_connected\n' + marker, 1)
        overlay.write_text(code)
    (folder/'frontier_explorer.py').write_text(patched)
    (folder/config_path.name).write_text(yaml.safe_dump(config, sort_keys=False))
    # Compatibility with launch versions that still load the unsuffixed name.
    (folder/'nav2_params.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    viewer = folder/'web_map.py'
    if viewer.is_file():
        class ViewerMap(ast.NodeTransformer):
            def visit_Constant(self, node):
                if node.value == '/map':
                    return ast.copy_location(ast.Constant('/swarm/merged_map'), node)
                return node
        tree = ViewerMap().visit(ast.parse(viewer.read_text()))
        ast.fix_missing_locations(tree)
        viewer.write_text(ast.unparse(tree)+'\n')
    return folder
