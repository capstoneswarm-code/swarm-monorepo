"""Create a cooperative runtime COPY; never write to wheel_ekf_demo."""
import ast
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import yaml

from motion_policy import RETREAT_DISTANCE
from wall_escape import RETREAT_SPEED, SHORT_RETREAT_M, VERY_SHORT_RETREAT_M


ROLLING_VELOCITY_M_S = 0.14
SWARM1_PIVOT_LIMIT_RAD_S = 2.4
YAW_BRAKING_RAD_S2 = 3.0
PIVOT_SETTLE_S = 0.20
REPLAN_MAX_AGE_S = 6.0


def statements(code):
    return ast.parse(code).body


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

def try_local_reposition(self, now, pos, reachable):
    robot = (pos.x, pos.y)
    self.cooperation.approaches.at(*robot)
    if not self.cooperation.approaches.blocked_nearby():
        return False
    goal = self.cooperation.choose_open_area(self, robot, args.radius, reachable, connected_candidates)
    if goal is None:
        self.note("No safe route to a nearby reposition target; holding")
        return True
    return self.begin_cooperative_reposition(now, goal, "Repositioning after repeated navigation failures")

def try_wall_escape(self, now, pose, start_cost):
    move = self.cooperation.choose_wall_escape(self, pose, args.radius, start_cost)
    if move is None:
        return False
    goal, direction, distance = move
    name = "forward" if direction > 0 else "reverse"
    suffix = "_very_short" if distance < 0.2 else "_short" if distance < 0.4 else ""
    tree = f"yield_{name}{suffix}_nav.xml"
    return self.begin_cooperative_reposition(
        now, goal, f"Moving {name} {distance:.2f} m to clear a nearby obstacle", tree)

def on_recovery_scan(self, msg):
    if self.cooperation.wall_stop_at is None:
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
        self.cooperation.observe_wall_scan(np.asarray(points), time.monotonic()-max(age, 0.0), args.radius)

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
            for i, statement in enumerate(node.body):
                if isinstance(statement, ast.If) and ast.unparse(statement.test) == 'self.home_requested':
                    home = statement
                if isinstance(statement, ast.If) and ast.unparse(statement.test) == 'reachable is None':
                    recovery = statements('''
peer_blocked = self.cooperation.needs_peer_yield((pos.x, pos.y, yaw), args.radius)
if peer_blocked:
    if self.try_peer_pull_aside(now, (pos.x, pos.y, yaw), reachable):
        return
if not peer_blocked:
    if self.try_wall_escape(now, (pos.x, pos.y, yaw), start_cost):
        return
    if self.cooperation.wall_recovery_status:
        self.note(self.cooperation.wall_recovery_status)
        return
''')
                    if home is not None:
                        node.body.remove(home)
                        home.test = ast.parse('self.home_requested and not peer_blocked', mode='eval').body
                        recovery.append(home)
                        i -= 1
                    node.body[i:i] = recovery
                    break
            for i, statement in enumerate(node.body):
                if (isinstance(statement, ast.Assign) and isinstance(statement.value, ast.Call)
                        and isinstance(statement.value.func, ast.Name)
                        and statement.value.func.id == 'connected_candidates'):
                    node.body[i+1:i+1] = statements('''
if peer_blocked:
    if self.cooperation.peer_is_close((pos.x, pos.y, yaw), args.radius):
        self.note("Peer is close; no verified pull-aside yet")
        return
    mask = self.cooperation.outward_frontiers(mask, self.geometry, (pos.x, pos.y))
    if not mask.any():
        self.note("Peer blocks the route; no alternate outward approach is reachable")
        return
if not mask.any():
    if self.try_local_reposition(now, pos, reachable):
        return
    approach_count = int(self.candidates().sum())
    if approach_count:
        if start_cost == 253:
            self.note("No reachable frontier: the global costmap puts the robot inside the inflated obstacle footprint (253)")
        else:
            self.note(f"No reachable frontier: {approach_count} approach cells disconnected in the global costmap "
                      f"(start cell cost {start_cost})")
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
            for call in ast.walk(node):
                if (isinstance(call, ast.Call) and isinstance(call.func, ast.Name)
                        and call.func.id == 'display_groups'):
                    expr = ast.parse('self.cooperation.filter(connected, self.geometry)[0]',
                                     mode='eval').body
                    call.keywords.append(ast.keyword(arg='allowed_connected', value=expr))
        elif node.name == 'finish':
            node.body[0:0] = statements('self.cooperation.release()')
            self.counts['finish'] += 1
        elif node.name == 'no_frontier':
            node.body[0:0] = statements('''
if self.cooperation.peer_exploring():
    self.no_frontier_since = None
    self.note("No usable frontier approach for this robot; peer has an active reservation")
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
                arg = ast.parse(f'self.cooperation.approaches.at({x}, {y})', mode='eval').body
                node.value.keywords.append(ast.keyword(arg='retry_sites', value=arg))
                peer_route = ast.parse('self.cooperation.peer_route()', mode='eval').body
                node.value.keywords.append(ast.keyword(arg='peer_route', value=peer_route))
            defer = statements('''
if not peer_blocked and self.cooperation.approaches.needs_reposition(self.goal, self.cost_revision):
    self.goal = self.cooperation.choose_open_area(
        self, (pos.x, pos.y), args.radius, reachable, connected_candidates)
    if self.goal is None:
        self.note("No safe nearby reposition target on this costmap")
        return
    self.get_logger().info(f"Repositioning in open space at ({self.goal[0]:.2f}, {self.goal[1]:.2f}) m")
''') if self.use_retry_sites else []
            return statements(f'''
{name}, peer_reserved_all = self.cooperation.filter({name}, self.geometry)
if peer_reserved_all:
    self.no_frontier_since = None
    self.note("Waiting: peer reserved the remaining frontiers")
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
        if not isinstance(function, ast.FunctionDef) or function.name != 'choose_goal':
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
    tree.body[i:i] = statements('from cooperative_hooks import Cooperation\nfrom retry_selection import retry_penalty\nfrom route_priority import crossing_cost')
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


def use_measured_planning_footprint(launch: str) -> str:
    """Cooperative planning uses the measured footprint and the existing padding."""
    if 'def configured_params(' not in launch:
        return launch
    radius = 'radius + 0.04 if name == "global_costmap" else radius'
    explorer = 'str(radius + 0.04)'
    stop = '    config["collision_monitor"]["ros__parameters"]["StopZone"]["radius"] = radius + 0.07'
    if launch.count(radius) != 1 or launch.count(explorer) != 1 or launch.count(stop) != 1:
        raise ValueError('Unexpected planning radius calculation in nav2.launch.py')
    result = launch.replace(radius, 'radius', 1).replace(explorer, 'str(radius)', 1)
    result = result.replace(stop, stop+'\n    from wall_escape import configure_escape_stop\n'
                           '    configure_escape_stop(config, radius)', 1)
    compile(result, '<cooperative nav2.launch>', 'exec')
    return result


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


def reduce_mapping_load(launch: str) -> str:
    """Reduce scan matching and grid work in the cooperative runtime only."""
    anchor = '    params = folder / "slam_mapping.generated.yaml"'
    if launch.count(anchor) != 1:
        raise ValueError('Unexpected SLAM parameter output in mapping.launch.py')
    tuning = """    slam = config["slam_toolbox"]["ros__parameters"]
    slam["resolution"] = max(0.05, slam["resolution"])
    slam["map_update_interval"] = max(2.0, slam["map_update_interval"])
    slam["minimum_travel_distance"] = max(0.05, slam["minimum_travel_distance"])
    slam["minimum_travel_heading"] = max(0.05, slam["minimum_travel_heading"])

"""
    result = launch.replace(anchor, tuning + anchor, 1)
    compile(result, '<cooperative mapping.launch>', 'exec')
    return result


def patch_bridge(source: str, robot: str) -> str:
    """Preserve the per-robot pivot cap and settle briefly after a real pivot."""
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


def prepare(root, robot):
    root = Path(root).resolve()
    source = root/'src/wheel_ekf_demo'
    folder = root/'src/cooperative_mapping/runtime'/robot
    required = ['nav2.launch.py', 'mapping.launch.py', 'frontier_explorer.py',
                'robot_demo.py', 'hardware.py', 'demo_core.py', 'ekf.yaml',
                f'nav2_params_{robot}.yaml', 'manual_nav.xml', 'exploration_nav.xml']
    for name in required:
        if not (source/name).is_file():
            raise FileNotFoundError(f'Missing current single-robot file: {source/name}')
    patched = patch_explorer((source/'frontier_explorer.py').read_text())
    launch_source = (source/'nav2.launch.py').read_text()
    mapping = reduce_mapping_load((source/'mapping.launch.py').read_text())
    launch_tree = ast.parse(launch_source)
    roots = [n for n in launch_tree.body if isinstance(n, ast.Assign)
             and any(isinstance(t, ast.Name) and t.id == 'FOLDER' for t in n.targets)]
    if len(roots) != 1 or '__file__' not in ast.unparse(roots[0].value):
        raise ValueError('Expected launch FOLDER to derive from __file__; refusing to risk writing outside the runtime copy')
    # All validation before creating/updating the cooperative runtime.
    config_path = source/f'nav2_params_{robot}.yaml'
    config = yaml.safe_load(config_path.read_text())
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
    # First two-robot runs use a modest cooperative cruise cap, independent of
    # the wheel calibration and of the normal single-robot speed.
    smoothing = config['velocity_smoother']['ros__parameters']
    smoothing['max_velocity'][0] = min(0.35, smoothing['max_velocity'][0])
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
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        if nav.get(key):
            name = Path(nav[key]).name
            if not (source/name).is_file():
                raise FileNotFoundError(f'Missing behavior tree: {source/name}')
            nav[key] = str(folder/name)
    folder.mkdir(parents=True, exist_ok=True)
    for path in source.iterdir():
        if path.is_file() and path.suffix in ('.py', '.yaml', '.xml', '.sh', '.html') and 'generated' not in path.name:
            shutil.copy2(path, folder/path.name)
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
    (folder/'nav2.launch.py').write_text(use_measured_planning_footprint(launch_source))
    (folder/'mapping.launch.py').write_text(mapping)
    (folder/config_path.name).write_text(yaml.safe_dump(config, sort_keys=False))
    # Compatibility with launch versions that still load the unsuffixed name.
    (folder/'nav2_params.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    # Some launch files use a different parameter source; refuse a mismatch.
    launch = (folder/'nav2.launch.py').read_text()
    if 'nav2_params' not in launch:
        raise ValueError('Launch file does not select a recognized Nav2 parameter file')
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
