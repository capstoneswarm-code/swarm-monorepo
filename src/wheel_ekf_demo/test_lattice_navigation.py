"""Offline regressions for the 2 cm SWARM lattice, preflight and viewer."""

import importlib.util
import io
import json
import math
import os
from concurrent.futures import Future
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import warnings
import zipfile
from collections import deque

import numpy as np
from scipy.ndimage import distance_transform_edt
import yaml

import frontier_explorer as fe
from clearance_overlay import footprint_geometry
from lattice_frontiers import FootprintGrid, angle_delta, fitting_headings, plan_poses, swept_path_fits, stopping_path_problem, remaining_path
from map_analysis import export_zip, snapshot_payload
from navigation_profile import LATTICE_FILE, configure, ORIENTED_PADDING
from web_map import Shared, validate_frontiers

HERE = Path(__file__).resolve().parent
MOTION = json.loads(LATTICE_FILE.read_text())
ANGLES = MOTION["lattice_metadata"]["heading_angles"]
GEO = (.02, 0., 0., 0.)
BODY = (.197325, .0862, .0862, .0862)
START, GOAL = (.33, .35, 0.), (1.35, .35, 0.)


def corridor():
    free = np.zeros((58, 120), dtype=bool)
    free[12:24, 10:100] = True
    return free


def occupied_cost(free, radius):
    distances = distance_transform_edt(free) * GEO[0]
    return np.where(~free, 254, np.where(distances <= radius, 253, 0)).astype(np.uint8)


def stamped(x, y, yaw):
    return NS(header=NS(frame_id="map"), pose=NS(position=NS(x=x, y=y),
              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))))


def path(*poses):
    return NS(header=NS(frame_id="map"), poses=[stamped(*pose) for pose in poses])


def future(value):
    result = Future()
    result.set_result(value)
    return result


class GeometryTests(unittest.TestCase):
    def test_motion_set_and_grid_endpoints(self):
        primitives = MOTION["primitives"]
        self.assertEqual(len(ANGLES), 16)
        self.assertEqual(len(primitives), MOTION["lattice_metadata"]["number_of_trajectories"])
        for i, primitive in enumerate(primitives):
            self.assertEqual(primitive["trajectory_id"], i)
        for index, heading in enumerate(ANGLES):
            moves = [p for p in primitives if p["start_angle_index"] == index]
            self.assertEqual(len(moves), 5)
            self.assertEqual(sum(p["trajectory_length"] == 0 for p in moves), 2)
            self.assertEqual(sum(p["arc_length"] > 0 for p in moves), 2)
            for p in moves:
                poses = [(0., 0., heading), *p["poses"]]
                x, y, last = poses[-1]
                self.assertAlmostEqual(angle_delta(last, ANGLES[p["end_angle_index"]]), 0., places=7)
                self.assertAlmostEqual(x/.02, round(x/.02), places=6)
                self.assertAlmostEqual(y/.02, round(y/.02), places=6)
                for a, b in zip(poses, poses[1:]):
                    dx, dy = b[0]-a[0], b[1]-a[1]
                    distance = math.hypot(dx,dy)
                    turn = angle_delta(b[2], a[2])
                    if not p["trajectory_length"]:
                        self.assertEqual(distance, 0.)
                        self.assertLessEqual(abs(turn), math.radians(3)+1e-8)
                    elif distance > 1e-8:
                        self.assertLessEqual(distance, .0100001)
                        self.assertAlmostEqual(angle_delta(math.atan2(dy,dx), a[2]+turn/2), 0., places=5)
                        if abs(turn) > 1e-6:
                            self.assertAlmostEqual(distance/(2*math.sin(abs(turn)/2)), .24, places=6)

    def test_rear_wall_and_narrow_corridor(self):
        free = corridor()
        original = occupied_cost(free, math.hypot(BODY[0], BODY[2]))
        reachable, cost = fe.costmap_reachability(original, GEO, *START[:2])
        self.assertEqual((cost, reachable.sum()), (253, 1))
        grid = FootprintGrid(free, GEO)
        raw = FootprintGrid(occupied_cost(free, min(BODY)) < 254, GEO)
        self.assertTrue(swept_path_fits([START, GOAL], BODY, [grid, raw]))
        self.assertFalse(swept_path_fits([START, (*START[:2], math.pi/2)], BODY, [grid, raw]))
        self.assertTrue(fitting_headings(*GOAL[:2], START, ANGLES, BODY, [grid,raw]))
        free[12:24,42] = False
        self.assertFalse(swept_path_fits([START, GOAL], BODY, [grid]))

    def test_pivot_sweep_between_clear_endpoints(self):
        free = np.ones((65,65), dtype=bool)
        free[33,33] = False
        grid = FootprintGrid(free, GEO)
        start, end = (.53,.53,0.), (.53,.53,math.pi/2)
        self.assertTrue(grid.fits(start, BODY))
        self.assertTrue(grid.fits(end, BODY))
        self.assertFalse(swept_path_fits([start,end], BODY, [grid]))

    def test_search_packaged_primitives_in_closed_corridor(self):
        # Small reference graph search. The separate on-Pi test runs the Nav2 plugin itself.
        moves = [[p for p in MOTION["primitives"] if p["start_angle_index"] == h]
                 for h in range(len(ANGLES))]
        start = (16,17,0)
        goal = (31,17,0)
        def reaches(free):
            grid = FootprintGrid(free,GEO)
            seen, queue = {start}, deque([start])
            while queue:
                j,i,h = queue.popleft()
                if (j,i,h) == goal:
                    return True
                x,y = (j+.5)*.02,(i+.5)*.02
                for p in moves[h]:
                    dx,dy,_ = p["poses"][-1]
                    next_state = j+round(dx/.02),i+round(dy/.02),p["end_angle_index"]
                    if next_state in seen:
                        continue
                    sweep = [(x,y,ANGLES[h]), *((x+u,y+v,w) for u,v,w in p["poses"])]
                    if swept_path_fits(sweep,BODY,[grid]):
                        seen.add(next_state)
                        queue.append(next_state)
            return False
        free = corridor()
        self.assertTrue(reaches(free))
        free[12:24,28] = False
        self.assertFalse(reaches(free))

    def test_unknown_interior_rotated_grid_and_map_edges(self):
        free = np.ones((35,45), dtype=bool)
        grid = FootprintGrid(free, (.02, 2.,-1.,math.pi/2))
        pose = (2.-.31, -1.+.31, math.pi/2)
        self.assertTrue(grid.fits(pose, BODY))
        free[15,19] = False
        self.assertFalse(grid.fits(pose, BODY))
        self.assertFalse(grid.fits((2.,-1.,0.), BODY))
        self.assertFalse(FootprintGrid(corridor(), GEO).fits((.20+.08,.35,0.), BODY))

    def test_paths_need_valid_frame_endpoints_and_quaternions(self):
        self.assertTrue(plan_poses(path(START,GOAL), START, GOAL,.07))
        for msg in (path(),path(GOAL,GOAL),path(START,START)):
            self.assertFalse(plan_poses(msg, START, GOAL,.07))
        msg = path(START, GOAL)
        msg.poses[1].header.frame_id = "odom"
        self.assertFalse(plan_poses(msg, START, GOAL,.07))
        msg = path(START, GOAL)
        msg.poses[1].pose.orientation.w = float("nan")
        self.assertFalse(plan_poses(msg, START, GOAL,.07))


class ProfileTests(unittest.TestCase):
    def test_modes_and_stopping_estimates(self):
        with tempfile.TemporaryDirectory() as folder:
            calibration = Path(folder)/"chassis.yaml"
            data = yaml.safe_load((HERE/"swarm_chassis.yaml").read_text())
            pending = Path(folder)/"pending.yaml"
            data.update(stop_travel_m=None, stop_time_s=None)
            pending.write_text(yaml.safe_dump(data))
            data.update(stop_travel_m=.12,stop_time_s=.8)
            calibration.write_text(yaml.safe_dump(data))
            for robot in ("swarm1","swarm2"):
                template = HERE/f"nav2_params_{robot}.yaml"
                standard, _ = configure(template,"standard",None,None)
                legacy, _ = configure(template,"mini_demo",None,calibration)
                with self.assertWarnsRegex(UserWarning,"provisional"):
                    demo, _ = configure(template,"mini_demo",None,pending,True)
                measured, _ = configure(template,"mini_demo",None,calibration,True)
                self.assertNotEqual(measured["collision_monitor"],legacy["collision_monitor"])
                for old in (standard,legacy):
                    g = old["global_costmap"]["global_costmap"]["ros__parameters"]
                    self.assertNotIn("footprint", g)
                    self.assertIn("NavfnPlanner", old["planner_server"]["ros__parameters"]["GridBased"]["plugin"])
                planner = demo["planner_server"]["ros__parameters"]["GridBased"]
                self.assertTrue(planner["plugin"].endswith("::SmacPlannerLattice"))
                self.assertEqual(Path(planner["lattice_filepath"]),LATTICE_FILE)
                self.assertFalse(planner["smooth_path"] or planner["allow_reverse_expansion"] or planner["allow_unknown"])
                for name in ("local_costmap","global_costmap"):
                    g = demo[name][name]["ros__parameters"]
                    self.assertEqual(g["resolution"], .02)
                    self.assertEqual(g["footprint_padding"], ORIENTED_PADDING)
                    self.assertEqual(json.loads(g["footprint"])[0], [.187325,.0762])
                zone = demo["collision_monitor"]["ros__parameters"]["StopZone"]
                self.assertAlmostEqual(json.loads(zone["straight_ahead"]["points"])[0][0],BODY[0]+.07+ORIENTED_PADDING-.01)
                self.assertEqual(demo["controller_server"]["ros__parameters"]["FollowPath"]["lookahead_dist"], .12)
                self.assertEqual(legacy["controller_server"]["ros__parameters"]["FollowPath"]["lookahead_dist"], .22)
                self.assertEqual(demo["velocity_smoother"],legacy["velocity_smoother"])
                with self.assertRaisesRegex(ValueError,"requires profile"):
                    configure(template,"standard",None,None,True)
            data["stop_travel_m"] = None
            calibration.write_text(yaml.safe_dump(data))
            with self.assertRaises(ValueError):
                configure(template,"mini_demo",None,calibration,True)

    def test_directional_stopping_geometry(self):
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)
            cfg, _ = configure(HERE/"nav2_params_swarm1.yaml", "mini_demo", None, None, True)
        smooth = cfg["velocity_smoother"]["ros__parameters"]
        zone = cfg["collision_monitor"]["ros__parameters"]["StopZone"]
        body = tuple(v+ORIENTED_PADDING-.01 for v in BODY)
        for name in ("global_costmap", "local_costmap"):
            params = cfg[name][name]["ros__parameters"]
            self.assertNotIn("robot_radius", params)
            points = np.array(json.loads(params["footprint"]))
            pad = params["footprint_padding"]
            self.assertTrue(np.allclose(points.max(0)+pad, [body[0], body[2]]))
            self.assertTrue(np.allclose(points.min(0)-pad, [-body[1], -body[3]]))
        corners = np.array([[body[0], body[2]], [-body[1], body[2]],
                            [-body[1], -body[3]], [body[0], -body[3]]])
        for v in np.linspace(smooth["min_velocity"][0], smooth["max_velocity"][0], 15):
            for w in np.linspace(-.4, .4, 17):
                name = next(n for n in zone["velocity_polygons"]
                            if zone[n]["linear_min"] <= v <= zone[n]["linear_max"]
                            and zone[n]["theta_min"] <= w <= zone[n]["theta_max"])
                self.assertNotEqual(name, "swept")
                poly = np.array(json.loads(zone[name]["points"]))
                low, high = poly.min(0), poly.max(0)
                for theta in np.linspace(-abs(w)*.5, abs(w)*.5, 7):
                    c, t = math.cos(theta), math.sin(theta)
                    rotated = corners @ np.array([[c,t],[-t,c]])
                    for d in (0., .07):
                        for heading in (-abs(w)*.5, 0., abs(w)*.5):
                            if v == 0 and w == 0:
                                shift = np.zeros(2)
                            else:
                                shift = np.array([math.cos(heading), math.sin(heading)])*d*(1 if v >= 0 else -1)
                            self.assertTrue(np.all(rotated+shift >= low-1e-9))
                            self.assertTrue(np.all(rotated+shift <= high+1e-9))
        full = np.array(json.loads(zone["ahead_full"]["points"]))
        self.assertLess(np.ptp(full[:,1]), .32)
        self.assertGreater(full[:,0].max(), BODY[0]+.07)
        self.assertGreater(full[:,0].min(), -.14)
        self.assertEqual(zone["min_points"], 1)

    def test_no_fabricated_goal_segment(self):
        near = (GOAL[0]-.035, GOAL[1], 0.)
        poses = plan_poses(path(START, near), START, GOAL, .07)
        self.assertEqual(poses[-1], near)
        self.assertEqual(len(poses), 3)

    def test_launch_wires_matching_extents_and_enables_exploration(self):
        from shutil import copy
        ros = {n:Mock() for n in ("launch","launch.actions","launch.events","launch.event_handlers",
              "launch.launch_description_sources","launch.substitutions","launch.conditions","launch_ros.actions",
              "ament_index_python.packages")}
        ros["launch.substitutions"].LaunchConfiguration = lambda name: NS(perform=lambda context: context[name])
        ros["ament_index_python.packages"].PackageNotFoundError = LookupError
        for robot in ("swarm1","swarm2"):
            with tempfile.TemporaryDirectory() as temp, patch.dict(sys.modules,ros), patch.dict(os.environ), patch("socket.gethostname",return_value=robot):
                spec = importlib.util.spec_from_file_location("lattice_launch", HERE/"nav2.launch.py")
                launch = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(launch)
                launch.FOLDER = dest = Path(temp)
                for item in ("mapping.launch.py","hardware.yaml",f"nav2_params_{robot}.yaml","manual_nav.xml",
                             "no_spin_default_nav_to_pose_bt_xml.xml","no_spin_default_nav_through_poses_bt_xml.xml"):
                    copy(HERE/item, dest/item)
                cfg = dest/f"nav2_params_{robot}.yaml"
                cfg.write_text(cfg.read_text().replace("/home/swarm2/Documents/swarm-mono/src/wheel_ekf_demo",str(dest)))
                args = dict(profile="mini_demo", orientation_aware="true", robot_radius="", chassis_config="",
                            hardware_config=str(dest/"hardware.yaml"))
                with warnings.catch_warnings():
                    warnings.simplefilter("ignore", UserWarning)
                    launch.bringup(args)
                    with patch.object(ros["ament_index_python.packages"],"get_package_share_directory",side_effect=LookupError):
                        with self.assertRaisesRegex(RuntimeError,"ros-kilted-nav2-smac-planner"):
                            launch.bringup(args)
                cmd = ros["launch.actions"].ExecuteProcess.call_args.kwargs["cmd"]
                generated = yaml.safe_load((dest/f"nav2.generated.{robot}.yaml").read_text())
                g = generated["global_costmap"]["global_costmap"]["ros__parameters"]
                self.assertEqual(cmd[cmd.index("--footprint")+1],g["footprint"])
                self.assertEqual(float(cmd[cmd.index("--padding")+1]),g["footprint_padding"])
                launch.generate_launch_description()
                values = {c.args[0]:c.kwargs["default_value"] for c in ros["launch.actions"].DeclareLaunchArgument.call_args_list}
                self.assertEqual((values["explore"],values["orientation_aware"]),("true","false"))


class ActionTests(unittest.TestCase):
    def setUp(self):
        names = ("rclpy","rclpy.action","rclpy.executors","rclpy.node","rclpy.qos","rclpy.time",
                 "action_msgs.msg","geometry_msgs.msg","lifecycle_msgs.msg","lifecycle_msgs.srv",
                 "nav2_msgs.action","nav2_msgs.msg","nav_msgs.msg","rcl_interfaces.msg",
                 "sensor_msgs.msg","std_msgs.msg","tf2_ros")
        modules = {name:Mock() for name in names}
        class Node:
            def __init__(self,name):
                pass
            def __getattr__(self,name):
                return Mock()
        modules["rclpy.node"].Node = Node
        modules["action_msgs.msg"].GoalStatus = NS(STATUS_SUCCEEDED=4, STATUS_ABORTED=6)
        modules["geometry_msgs.msg"].PoseStamped = lambda: stamped(0.,0.,0.)
        modules["nav2_msgs.action"].ComputePathToPose.Goal = NS
        modules["nav2_msgs.action"].NavigateToPose.Goal = NS
        modules["nav2_msgs.action"].FollowPath.Goal = NS
        rect = "[[0.187325,0.0762],[-0.0762,0.0762],[-0.0762,-0.0762],[0.187325,-0.0762]]"
        with patch.dict(sys.modules,modules), patch.object(sys,"argv",[
                "explorer","--radius",".20223","--profile","mini_demo","--footprint",rect,"--padding",".01"]):
            fe.main()
        n = self.n = modules["rclpy"].spin.call_args.args[0]
        n.planner, n.navigate, n.follow = Mock(), Mock(), Mock()
        n.planner.server_is_ready.return_value = True
        n.follow.server_is_ready.return_value = True
        n.live_pose = lambda: NS(transform=NS(translation=NS(x=START[0],y=START[1]), rotation=stamped(*START).pose.orientation))
        n.fresh_scan, n.nav_ready = lambda: True, lambda: True
        n.map_received = n.cost_received = 100.
        n.geometry = n.cost_geometry = GEO
        free = corridor()
        n.grid = np.where(free,0,100).astype(np.int8)
        n.costs = occupied_cost(free,min(BODY))
        n.map_grid, n.cost_grid = FootprintGrid(free,GEO), FootprintGrid(n.costs < 254,GEO)
        n.mask = np.zeros_like(free)
        n.mask[fe.grid_cell(*GOAL[:2],GEO)] = True

    def select(self):
        with patch.object(fe.time,"monotonic",return_value=100.):
            self.n.step()
        self.assertEqual(self.n.phase,"plan_handle")
        self.n.navigate.send_goal_async.assert_not_called()
        self.n.follow.send_goal_async.assert_not_called()

    def complete(self, status, code, planner_path=None):
        n = self.n
        reply = NS(status=status,result=NS(error_code=code,error_msg="test",path=planner_path))
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = future(reply)
        n.future = future(handle)
        n.advance_plan(100.25)
        self.assertEqual(n.phase,"plan_result")
        n.advance_plan(100.5)
        return handle

    def test_only_confirmed_route_dispatches(self):
        self.select()
        n = self.n
        request = n.planner.send_goal_async.call_args.args[0]
        self.assertFalse(request.use_start)
        self.assertEqual(request.planner_id,"GridBased")
        planned = path(START,GOAL)
        self.complete(4,0,planned)
        self.assertEqual(n.phase,"nav_handle")
        self.assertEqual(n.confirmed,n.goal)
        nav = n.follow.send_goal_async.call_args.args[0]
        self.assertIs(nav.path, planned)
        self.assertEqual(nav.controller_id, "FollowPath")
        self.assertEqual(nav.goal_checker_id, "explore_goal_checker")
        n.navigate.send_goal_async.assert_not_called()

    def test_stale_scan_and_late_ack_never_dispatch(self):
        self.select()
        n = self.n
        n.fresh_scan = lambda: False
        pending = n.future = Future()
        n.advance_plan(106.5)
        self.assertEqual(n.phase,"idle")
        handle = Mock(accepted=True)
        pending.set_result(handle)
        handle.cancel_goal_async.assert_called_once()
        n.navigate.send_goal_async.assert_not_called()
        self.assertFalse(n.failed_regions)

    def test_tf_timeout_and_bad_results_do_not_exclude(self):
        for status, code, planner_path in ((6,202,None),(6,205,None),(6,207,None),(5,0,None),(4,0,path())):
            with self.subTest(status=status,code=code):
                self.n.next_goal=0
                self.select()
                self.complete(status,code,planner_path)
                self.assertFalse(self.n.failed_regions)
                self.n.navigate.send_goal_async.assert_not_called()
                self.n.follow.send_goal_async.assert_not_called()

    def test_no_path_retries_headings_then_another_location(self):
        n = self.n
        n.mask[fe.grid_cell(.69,.35,GEO)] = True
        self.select()
        first = n.goal[:2]
        for i in range(4):
            self.complete(6,208)
            if n.failed_regions:
                break
            with patch.object(fe.time,"monotonic",return_value=101.):
                n.step()
            self.assertEqual(n.goal[:2],first)
        self.assertEqual(len(n.failed_regions),1)
        with patch.object(fe.time,"monotonic",return_value=102.):
            n.step()
        self.assertNotEqual(n.goal[:2],first)
        self.assertEqual(n.phase,"plan_handle")
        n.navigate.send_goal_async.assert_not_called()
        n.follow.send_goal_async.assert_not_called()

    def test_obstructed_path_and_wrong_resolution(self):
        n = self.n
        n.cost_grid.res = .05
        with patch.object(fe.time,"monotonic",return_value=100.):
            n.step()
        n.planner.send_goal_async.assert_not_called()
        n.cost_grid.res = .02
        self.select()
        n.cost_grid.free[12:24,42] = False
        self.complete(4,0,path(START,GOAL))
        n.navigate.send_goal_async.assert_not_called()
        n.follow.send_goal_async.assert_not_called()

    def test_home_preflights_exact_heading_and_preserves_attempt_budget(self):
        n = self.n
        n.home_requested = True
        n.home = (*GOAL[:2], .03)
        self.select()
        self.complete(6,202)
        self.assertEqual(n.home_attempts,0)
        n.next_goal=0
        self.select()
        self.complete(4,0,path(START,n.home))
        nav = n.follow.send_goal_async.call_args.args[0]
        self.assertEqual(nav.controller_id, "HomeFollowPath")
        self.assertEqual(nav.goal_checker_id, "home_goal_checker")
        self.assertAlmostEqual(nav.path.poses[-1].pose.orientation.z,math.sin(.015))
        n.finish(101.,"home",reached=True)
        self.assertTrue(n.mission_done)


    def test_cooldown_cannot_prevent_return_home(self):
        n = self.n
        n.home = (0.,0.,0.)
        n.exhausted_since = 100.
        n.rejected.append((.7,.35,160.))
        n.start_home = Mock()
        with patch.object(fe.time,"monotonic",return_value=116.):
            n.map_received = n.cost_received = 116.
            n.step()
        self.assertTrue(n.home_requested)
        n.start_home.assert_called_once()

    def test_invalidated_route_cancels_before_replacement(self):
        self.select()
        n = self.n
        self.complete(4,0,path(START,GOAL))
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = Future()
        n.future = future(handle)
        n.advance(100.6,True)
        n.cost_grid.free[12:24,42] = False
        n.cost_revision += 1
        n.advance(100.8,True)
        handle.cancel_goal_async.assert_called_once()
        self.assertEqual(n._cancel_reason,"validated route invalidated by map update")
        self.assertEqual(n.follow.send_goal_async.call_count,1)


class ViewerTests(unittest.TestCase):
    def test_transformed_polygon_and_snapshot(self):
        points = [(1.,1.,0.),(-1.,1.,0.),(-1.,-1.,0.),(1.,-1.,0.)]
        geom = footprint_geometry(points,(.5,0.,0.),(0.,0.,math.sin(math.pi/4),math.cos(math.pi/4)))
        np.testing.assert_allclose(geom["vertices"][0],[-.5,1.])
        self.assertAlmostEqual(geom["radius"],math.hypot(1.5,1.))
        s = Shared(.20223)
        s.clearance["global"] = dict(geometry=geom,until=2.)
        with patch("web_map.time.monotonic",return_value=1.):
            state=json.loads(s.state())
        with patch("web_map.time.monotonic",return_value=3.):
            self.assertFalse(json.loads(s.state())["clearance"])
        meta=dict(width=2,height=2,ox=0.,oy=0.,yaw=0.,resolution=.02)
        payload = snapshot_payload(np.zeros((2,2),dtype=np.int8),meta,state)
        with zipfile.ZipFile(io.BytesIO(export_zip(payload,(HERE/"map_viewer.html").read_text()))) as archive:
            self.assertEqual(json.loads(archive.read("snapshot.json"))["state"]["clearance"]["global"], geom)

    def test_both_frontier_schemas(self):
        groups = {name:dict(count=0,points=[]) for name in ("eligible","filtered","boundary","unreachable")}
        data = dict(schema=1,frame="map",stamp_ns=11,groups=groups)
        validate_frontiers(json.dumps(data),0,12)
        fe.lattice_groups(groups,None,GOAL)
        data["schema"]=2
        checked=validate_frontiers(json.dumps(data),0,12)["groups"]
        self.assertEqual(checked["confirmed"]["points"],[list(GOAL[:2])])
        self.assertNotIn("unreachable",checked)
        with self.assertRaises(ValueError):
            validate_frontiers(json.dumps(data),12,13)




class Update4Tests(unittest.TestCase):
    def test_known_free_costmap_can_fill_slam_hole_but_not_occupied(self):
        geometry = (.02, -1., -1., 0.)
        raw = np.zeros((100,100),dtype=np.int8)
        cost = np.zeros_like(raw,dtype=np.uint8)
        raw[50,55] = -1
        extent = BODY
        def fits():
            return swept_path_fits([(0.,0.,0.)],extent,(FootprintGrid(raw<=0,geometry),FootprintGrid(cost<254,geometry)))
        self.assertTrue(fits())
        cost[50,55]=255
        self.assertFalse(fits())
        cost[50,55]=0; raw[50,55]=100
        self.assertFalse(fits())

    def test_predicted_stop_clearance_and_rear_wall_departure(self):
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)
            cfg,_ = configure(HERE/"nav2_params_swarm1.yaml","mini_demo",None,None,True)
        zone = cfg["collision_monitor"]["ros__parameters"]["StopZone"]
        geometry = (.01,-.50,-.50,0.)
        raw = np.zeros((100,150),dtype=np.uint8)
        # rear wall is 13 cm behind axle; forward path is physically clear.
        raw[:,36:37]=254
        def grid(): return FootprintGrid(raw!=254,geometry,raw=raw,outside_free=True)
        self.assertIsNone(stopping_path_problem([(0.,0.,0.),(.12,0.,0.)],zone,(grid(),)))
        self.assertIn("predicted StopZone", stopping_path_problem([(0.,0.,0.),(0.,0.,.2)],zone,(grid(),)))
        raw[:,83:84]=254  # x=.33; a .08 m target fits chassis but not stopping envelope
        self.assertTrue(swept_path_fits([(0.,0.,0.),(.08,0.,0.)],BODY,(grid(),)))
        self.assertIn("predicted StopZone", stopping_path_problem([(0.,0.,0.),(.08,0.,0.)],zone,(grid(),)))

    def test_route_progress_does_not_jump_to_far_loop(self):
        poses = [(0.,0.,0.),(.2,0.,0.),(.4,0.,0.),(.6,0.,0.),(.01,0.,0.)]
        index, suffix = remaining_path(poses,(.01,0.,0.),0,BODY)
        self.assertEqual(index,0)
        self.assertEqual(suffix[-1],poses[-1])
        index,_ = remaining_path(poses,(.4,0.,0.),1,BODY)
        self.assertEqual(index,2)


if __name__ == "__main__":
    unittest.main()
