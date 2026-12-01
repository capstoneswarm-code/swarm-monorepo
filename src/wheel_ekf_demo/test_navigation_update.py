"""Offline navigation regressions. Run from the wheel_ekf_demo folder."""
import io
import json
import zipfile
import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch
import sys
import os
import shutil
import types

import numpy as np
import yaml

import frontier_explorer as fe
from map_analysis import export_zip, snapshot_payload
from navigation_profile import configure
from web_map import Shared

FOLDER = Path(__file__).resolve().parent


class NavigationTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.chassis = Path(temp.name) / "measurements.yaml"
        self.chassis.write_text("front_m: 0.187325\nrear_m: 0.11\nleft_m: 0.09\nright_m: 0.09\nstop_travel_m: 0.10\nstop_time_s: 1.0\n")
        self.defaults = FOLDER / "nav2_params_swarm1.yaml"
        self.config, self.radius = configure(self.defaults, "mini_demo", None, self.chassis)
        self.zone = self.config["collision_monitor"]["ros__parameters"]["StopZone"]

    def selected(self, vx, wz):
        for name in self.zone["velocity_polygons"]:
            band = self.zone[name]
            if band["linear_min"] <= vx <= band["linear_max"] and band["theta_min"] <= wz <= band["theta_max"]:
                return name, np.array(json.loads(band["points"]))
        self.fail("Uncovered velocity")

    def test_full_range_and_chassis(self):
        for vx in np.linspace(-.05, .08, 21):
            for wz in np.linspace(-.40, .40, 21):
                _, points = self.selected(vx, wz)
                self.assertTrue(np.all(points.max(0) >= [.15, .09]))
                self.assertTrue(np.all(points.min(0) <= [-.11, -.09]))

    def test_stationary_departure_and_obstacles(self):
        def contains(command, point):
            _, points = self.selected(*command)
            return np.all(point > points.min(0)) and np.all(point < points.max(0))
        self.assertEqual(self.selected(0.,0.)[0], "rest")
        rear_wall = np.array([-.14, .01])
        self.assertFalse(contains((.00001,0), rear_wall))
        self.assertTrue(contains((-.00001,0), rear_wall))
        self.assertTrue(contains((.08,0), np.array([.22,0.])))
        self.assertTrue(contains((0,.4), np.array([0., self.radius-.001])))
        self.assertEqual(self.selected(.07,.03)[0], "shallow_ahead")
        self.assertFalse(contains((.07,.03), rear_wall))
        self.assertTrue(contains((.07,-.3), np.array([.23,-.12])))

    def test_both_profiles_and_robots(self):
        for robot in ("swarm1","swarm2"):
            source = FOLDER / f"nav2_params_{robot}.yaml"
            for profile in ("standard","mini_demo"):
                config, radius = configure(source, profile, .23, self.chassis)
                self.assertEqual(config, yaml.safe_load(yaml.safe_dump(config)))
                self.assertAlmostEqual(radius,.27 if profile=="standard" else .23)
                monitor = config["collision_monitor"]["ros__parameters"]
                self.assertEqual(monitor["source_timeout"], .5)
                self.assertTrue(monitor["FootprintApproach"]["enabled"])
                self.assertEqual(monitor["cmd_vel_out_topic"], "/hardware_demo/nav_cmd_vel")

    def test_launch_bringup(self):
        # Execute the launch callback and inspect the actual generated YAML and process argv.
        names = ("launch", "launch.actions", "launch.event_handlers", "launch.events",
                 "launch.conditions", "launch.launch_description_sources", "launch.substitutions",
                 "launch_ros.actions")
        modules = {name: Mock() for name in names}
        class Argument:
            def __init__(self, key):
                self.key = key
            def perform(self, context):
                return context[self.key]
        modules["launch.substitutions"].LaunchConfiguration = Argument
        for robot, domain in (("swarm1", "79"), ("swarm2", "78")):
            for profile in ("standard","mini_demo"):
                with self.subTest(robot=robot,profile=profile), patch.dict(sys.modules,modules), patch.dict(os.environ), patch("socket.gethostname", return_value=robot):
                    spec = importlib.util.spec_from_file_location("test_bringup", FOLDER / "nav2.launch.py")
                    launch = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(launch)
                    launch.FOLDER = self.chassis.parent
                    for name in ("mapping.launch.py","hardware.yaml",f"nav2_params_{robot}.yaml",
                                 "no_spin_default_nav_to_pose_bt_xml.xml","no_spin_default_nav_through_poses_bt_xml.xml","manual_nav.xml"):
                        shutil.copy(FOLDER / name, launch.FOLDER / name)
                    # swarm2 has its Pi-specific absolute tree path. Translate it into the fixture.
                    source = launch.FOLDER / f"nav2_params_{robot}.yaml"
                    source.write_text(source.read_text().replace("/home/swarm2/Documents/swarm-mono/src/wheel_ekf_demo/", str(launch.FOLDER)+"/"))
                    launch.bringup({"profile":profile,"orientation_aware":"false","chassis_config":str(self.chassis),
                                    "robot_radius":"","hardware_config":str(launch.FOLDER/"hardware.yaml")})
                    self.assertEqual(os.environ["ROS_DOMAIN_ID"],domain)
                    config=yaml.safe_load((launch.FOLDER/f"nav2.generated.{robot}.yaml").read_text())
                    zone=config["collision_monitor"]["ros__parameters"]["StopZone"]
                    self.assertEqual(zone["type"],"velocity_polygon" if profile=="mini_demo" else "circle")
                    calls=modules["launch.actions"].ExecuteProcess.call_args_list
                    self.assertIn(domain,calls[-2].kwargs["cmd"])
                    self.assertEqual(calls[-1].kwargs["cmd"][-2:],["--profile",profile])

    def test_invalid_geometry(self):
        pending = self.chassis.with_name("pending.yaml")
        geometry = yaml.safe_load(self.chassis.read_text())
        geometry.update(stop_time_s=None, stop_travel_m=None)
        pending.write_text(yaml.safe_dump(geometry))
        for profile, radius, chassis in (("standard", .14, None), ("mini_demo", None, pending),
                                         ("mini_demo", .155, self.chassis)):
            with self.assertRaises(ValueError):
                configure(self.defaults, profile, radius, chassis)

    def test_costmap_and_alternative_goal(self):
        geo = (.02, 0., 0., 0.)
        costs = np.zeros((20,20),dtype=np.uint8)
        costs[:,10] = 254
        costs[4,4] = 253
        reachable, start_cost = fe.costmap_reachability(costs,geo,.079,.079)
        self.assertEqual(start_cost,253)
        self.assertFalse(reachable[:,0].any())
        self.assertFalse(reachable[:,11:].any())
        mask = np.zeros_like(reachable)
        mask[4,[3,7,15]] = True
        mask = fe.connected_candidates(mask,geo,reachable,geo)
        goal = fe.choose_goal(mask,geo,.079,.079,[(.15,.09)],.03)
        self.assertAlmostEqual(goal[0],.07)

    def test_failure_reasons(self):
        self.assertFalse(fe.transient_navigation_failure(5,208,"","repeated Collision Monitor stops"))
        self.assertTrue(fe.transient_navigation_failure(5,208,"","scan unavailable"))
        self.assertTrue(fe.transient_navigation_failure(6,202))
        self.assertTrue(fe.transient_navigation_failure(5,0))

    def test_viewer_expiry(self):
        shared = Shared(.18)
        shared.stop_zone = [[1,0],[0,1],[0,0]]
        shared.stop_zone_until = 2
        with patch("web_map.time.monotonic",return_value=1):
            self.assertEqual(json.loads(shared.state())["stop_zone"],shared.stop_zone)
        with patch("web_map.time.monotonic",return_value=3):
            self.assertIsNone(json.loads(shared.state())["stop_zone"])

    def test_snapshot_round_trip(self):
        template = (FOLDER / "map_viewer.html").read_text()
        meta = dict(width=2,height=2,ox=0.,oy=0.,yaw=0.,resolution=.02)
        grid = np.array([[0,100],[0,-1]],dtype=np.int8)
        for state in ({"radius":.18}, {"radius":.18,"stop_zone":[[.2,.1],[-.1,.1],[0.,-.1]]}):
            payload = snapshot_payload(grid, meta, state)
            with zipfile.ZipFile(io.BytesIO(export_zip(payload,template))) as archive:
                self.assertEqual(json.loads(archive.read("snapshot.json"))["state"],state)
                self.assertIn(b"function drawClearance", archive.read("viewer.html"))
                self.assertIn("regions.csv",archive.namelist())

    def test_explorer_state_machine(self):
        # Capture the real node with ROS transport replaced, drive its result handlers.
        modules = {}
        for name in ("rclpy", "rclpy.action", "rclpy.executors", "rclpy.node", "rclpy.qos",
                     "rclpy.time", "action_msgs.msg", "std_msgs.msg", "sensor_msgs.msg",
                     "rcl_interfaces.msg", "geometry_msgs.msg", "lifecycle_msgs.msg",
                     "lifecycle_msgs.srv", "nav2_msgs.action", "nav2_msgs.msg",
                     "nav_msgs.msg", "tf2_ros"):
            modules[name] = Mock()
        class Node:
            def __init__(self, name):
                pass
            def __getattr__(self, name):
                return Mock()
        modules["rclpy.node"].Node = Node
        with patch.dict(sys.modules,modules), patch.object(sys,"argv",["explorer","--radius",".18","--profile","mini_demo"]):
            fe.main()
        node = modules["rclpy"].spin.call_args.args[0]
        node.geometry = (.02,0,0,0)
        node.grid = np.zeros((60,60),dtype=np.int8)
        node.dispatch_position = (.1,.1)
        node.scan_stamp = None
        self.assertFalse(node.fresh_scan())
        node.scan_stamp = 1_000_000_000
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=2_000_000_000))
        self.assertFalse(node.fresh_scan())
        for attempt in range(2):
            node.goal = (.6,.6,0.)
            node.finish(61.*attempt,"blocked")
        self.assertEqual(len(node.rejected),1)
        self.assertEqual(node.failed_goal_zones(.1,.1),[(.6,.6)])
        node.grid[:] = -1
        self.assertEqual(node.failed_goal_zones(.1,.1),[])
        node.returning_home = True
        node.finish(130.,"home", reached=True)
        self.assertTrue(node.mission_done)


if __name__ == "__main__":
    unittest.main()
