"""Regression checks for repeated collision recovery and transient IMU startup."""
import errno
import unittest
from unittest.mock import Mock, patch

import numpy as np

from hardware_startup import open_imu
from retry_selection import ApproachHistory, open_area_goal, retry_penalty


class RetryTests(unittest.TestCase):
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
