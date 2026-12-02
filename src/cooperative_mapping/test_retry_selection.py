"""Regression checks for repeated collision recovery and transient IMU startup."""
import errno
import json
import math
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import yaml

from hardware_startup import open_imu
from navigation_clearance import PHYSICAL_FOOTPRINT_TOPIC, body_polygon, configure_clearance
from retry_selection import ApproachHistory, open_area_goal, retry_penalty
from wall_escape import SHORT_RETREAT_M, VERY_SHORT_RETREAT_M, WallEscape, configure_escape_stop


class RetryTests(unittest.TestCase):
    def test_wall_escape_moves_away_with_no_room_for_a_long_backup(self):
        grid = np.zeros((60, 60), dtype=np.int8)
        grid[:, 34] = 100  # front wall 20 cm away
        grid[:, 17] = 100  # rear wall 60 cm away; safe short move only
        geometry = (0.05, -1.5, -1.5, 0.0)
        pose = (0.0, 0.0, 0.0)
        escape = WallEscape()
        goal, direction, distance = escape.choose(grid, geometry, pose, 0.14)
        self.assertEqual((direction, distance), (-1, SHORT_RETREAT_M))
        self.assertEqual(goal[:2], (-SHORT_RETREAT_M, 0.0))
        escape.record(pose, direction, distance)
        _, direction, distance = escape.choose(grid, geometry, pose, 0.14)
        self.assertEqual((direction, distance), (-1, VERY_SHORT_RETREAT_M))
        escape.record(pose, direction, distance)
        self.assertIsNone(escape.choose(grid, geometry, pose, 0.14))
        grid[:, 17] = 0
        self.assertLess(escape.choose(grid, geometry, pose, 0.14)[0][0], -SHORT_RETREAT_M)

    def test_wall_escape_rejects_unknown_rear_and_inset_obstacle(self):
        grid = np.zeros((60, 60), dtype=np.int8)
        grid[:, 34] = 100
        geometry = (0.05, -1.5, -1.5, 0.0)
        grid[:, :26] = -1
        self.assertIsNone(WallEscape().choose(grid, geometry, (0., 0., 0.), 0.14))
        grid[:, :26] = 0
        grid[30, 32] = 100  # intersects the hard footprint at the start
        self.assertIsNone(WallEscape().choose(grid, geometry, (0., 0., 0.), 0.14))

    def test_navigation_buffer_does_not_prevent_a_checked_escape(self):
        model = Path(__file__).with_name('config') / 'nav2_params_swarm1.yaml'
        config = yaml.safe_load(model.read_text(encoding='utf-8'))
        configure_clearance(config, 0.14)
        for name in ('local_costmap', 'global_costmap'):
            costmap = config[name][name]['ros__parameters']
            self.assertAlmostEqual(costmap['robot_radius'] + costmap['footprint_padding'], 0.24)
            self.assertFalse(costmap['obstacle_layer']['footprint_clearing_enabled'])
        behavior = config['behavior_server']['ros__parameters']
        self.assertEqual(behavior['local_footprint_topic'], PHYSICAL_FOOTPRINT_TOPIC)
        self.assertEqual(behavior['global_footprint_topic'], PHYSICAL_FOOTPRINT_TOPIC)
        vertices = body_polygon(0.14)
        # The center of each polygon edge is at the measured radius.
        for (x, y), (a, b) in zip(vertices, vertices[1:] + vertices[:1]):
            self.assertAlmostEqual(math.hypot(x+a, y+b)/2, 0.14)

        grid = np.zeros((60, 60), dtype=np.int8)
        grid[:, 33] = 100  # Wall starts 15 cm ahead in the raster; live return is 19 cm away.
        geometry, pose = (0.05, -1.5, -1.5, 0.), (0., 0., 0.)
        scan = np.array([(0.19, 0.), (-0.42, 0.)])
        escape = WallEscape().choose(grid, geometry, pose, 0.14, scan=scan)
        self.assertEqual(escape[1:], (-1, VERY_SHORT_RETREAT_M))
        self.assertIsNone(WallEscape().choose(grid, geometry, pose, 0.24, scan=scan))
        scan[0, 0] = 0.15  # The live body stop still prevents an unsafe escape.
        self.assertIsNone(WallEscape().choose(grid, geometry, pose, 0.14, scan=scan))

    def test_live_chair_missing_from_map_allows_only_a_clear_retreat(self):
        grid = np.zeros((60, 60), dtype=np.int8)
        geometry = (0.05, -1.5, -1.5, 0.0)
        pose = (0., 0., 0.)
        escape = WallEscape()
        self.assertIsNone(escape.choose(grid, geometry, pose, 0.14))
        # Front chair clipped the stop zone; a rear obstacle blocks the long retreat.
        scan = np.array([(0.19, 0.0), (-0.42, 0.0)])
        goal, direction, distance = escape.choose(grid, geometry, pose, 0.14, scan=scan)
        self.assertEqual((direction, distance), (-1, VERY_SHORT_RETREAT_M))
        self.assertAlmostEqual(goal[0], -VERY_SHORT_RETREAT_M)
        scan[1, 0] = -0.22
        self.assertIsNone(escape.choose(grid, geometry, pose, 0.14, scan=scan))
        scan[1, 0] = -0.80
        scan[0, 0] = 0.15  # inside the hard body stop: no automatic motion
        self.assertIsNone(escape.choose(grid, geometry, pose, 0.14, scan=scan))

    def test_body_escape_can_cross_inflation_only_to_open_a_route(self):
        costs = np.zeros((60, 60), dtype=np.uint8)
        costs[34:, :] = 254
        costs[:, 31:36] = np.maximum(costs[:, 31:36], 253)
        reachable = costs < 253
        reachable[:, 31:] = False
        geometry, pose = (0.05, -1.5, -1.5, 0.), (0., 0., 0.)
        x = np.arange(-1., 1., 0.05)
        scan = np.column_stack((x, np.full_like(x, 0.19)))
        escape = WallEscape()
        # On its own a parallel step does not make the nearest LiDAR point
        # farther away, but the step can reach another connected component.
        self.assertIsNone(escape.choose(costs, geometry, pose, 0.14, reachable=reachable))
        goal, direction, _ = escape.choose(
            costs, geometry, pose, 0.14, scan=scan, reachable=reachable)
        self.assertEqual(direction, 1)
        self.assertGreater(goal[0], 0.30)
        costs[:, 31:36] = 255
        self.assertIsNone(escape.choose(
            costs, geometry, pose, 0.14, scan=scan, reachable=reachable))

    def test_stop_envelope_keeps_body_stop_and_mirrors_clearance(self):
        params = {'polygons': ['StopZone', 'FootprintApproach'],
                  'StopZone': dict(type='circle', action_type='stop', radius=0.21),
                  'FootprintApproach': {'enabled': True}}
        configure_escape_stop({'collision_monitor': {'ros__parameters': params}}, 0.14)
        self.assertAlmostEqual(params['BodyStop']['radius'], 0.16)
        self.assertEqual(params['FootprintApproach'], {'enabled': True})
        stop = params['StopZone']
        self.assertEqual(stop['velocity_polygons'], ['crawl_forward', 'crawl_reverse', 'full'])
        forward, reverse, full = (np.array(json.loads(stop[d]['points']))
                                  for d in stop['velocity_polygons'])
        self.assertGreaterEqual(forward[:, 0].max(), 0.21)
        self.assertLessEqual(reverse[:, 0].min(), -0.21)
        self.assertGreater(forward[:, 0].min(), -0.18)
        self.assertLess(reverse[:, 0].max(), 0.18)
        self.assertGreaterEqual(full[:, 1].max(), 0.21)
        self.assertLessEqual(full[:, 1].min(), -0.21)

    def test_failed_goal_gets_soft_cost_and_stops_repeating_on_identical_grid(self):
        history = ApproachHistory()
        self.assertFalse(history.at(1.24, 0.41))
        history.failed((1.24, 0.41), (4.21, 0.85), 30)
        sites = history.at(1.24, 0.41)
        costs = retry_penalty(np.array([4.21, 2.0]), np.array([0.85, 1.0]), sites)
        self.assertTrue(np.isfinite(costs).all())
        self.assertGreater(costs[0], costs[1] + 5)
        self.assertTrue(history.repeats_failed_approach((4.25, 0.86, 0.0), 30))
        self.assertFalse(history.repeats_failed_approach((4.25, 0.86, 0.0), 31))
        self.assertFalse(history.repeats_failed_approach((2.0, 1.0, 0.0), 30))
        self.assertFalse(history.at(2.0, 0.41))

    def test_repeated_no_path_triggers_reposition_across_costmap_updates(self):
        history = ApproachHistory()
        robot = (3.14, 2.35)
        target = (-0.83, -0.27, 0.0)
        history.failed(robot, target[:2], 301, planner_failure=True)
        self.assertFalse(history.needs_reposition(target, 302))
        history.failed(robot, target[:2], 302, planner_failure=True)
        self.assertTrue(history.needs_reposition(target, 303))
        self.assertEqual(history.last_blocked_goal, target[:2])
        self.assertTrue(history.blocked_nearby())
        history.at(3.14, 2.85)
        self.assertFalse(history.blocked_nearby())

    def test_open_area_uses_only_known_clear_and_connected_space(self):
        import math

        grid = np.full((100, 100), -1, dtype=np.int8)
        grid[18:82, 18:82] = 0
        grid[44:56, 29:31] = 100
        geometry = (0.05, 2.0, -2.5, math.pi/2)
        robot = (-0.525, 0.025)
        failed = (0.5, 0.025)
        seen = []
        def connected(mask, geometry):
            # Simulate a peer reservation / blocked costmap in the top half.
            out = mask.copy()
            out[out.shape[0]//2:] = False
            seen.append((mask, geometry, out))
            return out
        goal = open_area_goal(grid, geometry, robot, 0.18, failed, (), connected)
        self.assertIsNotNone(goal)
        self.assertGreaterEqual(math.dist(goal[:2], robot), 0.70)
        self.assertLessEqual(math.dist(goal[:2], robot), 1.40)
        _, crop, allowed = seen[-1]
        row = math.floor((crop[1]-goal[0])/crop[0])
        col = math.floor((goal[1]-crop[2])/crop[0])
        self.assertTrue(allowed[row, col])
        second = open_area_goal(grid, geometry, robot, 0.18, failed, (goal[:2],), connected)
        self.assertIsNotNone(second)
        self.assertGreaterEqual(math.dist(second[:2], goal[:2]), 0.50)
        self.assertIsNone(open_area_goal(grid, geometry, robot, 0.18, failed, (),
                                         lambda m, _: np.zeros_like(m)))
        self.assertIsNone(open_area_goal(np.full_like(grid,-1), geometry, robot,
                                         0.18, failed, (), lambda m, _: m))

    @patch("hardware_startup.time.sleep")
    def test_transient_error_retries_and_persistent_failure_reports_imu(self, sleep):
        config = {"i2c_bus": 1, "imu_address": 0x68}
        imu = object()
        intermittent = Mock(side_effect=[OSError(errno.EREMOTEIO, "Remote I/O"), imu])
        self.assertIs(open_imu(intermittent, config), imu)
        persistent = Mock(side_effect=OSError(errno.EREMOTEIO, "Remote I/O"))
        with self.assertRaisesRegex(RuntimeError, r"bus 1 at address 0x68"):
            open_imu(persistent, config)
        self.assertEqual(persistent.call_count, 3)
