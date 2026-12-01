import math
import unittest

import numpy as np

from core import Grid, inverse, transform
from distributed import ScanMatcher, compose, consensus
from motion_policy import unsafe_motion


class DistributedTests(unittest.TestCase):
    def test_refine_real_metric_scan_without_overwriting_local_frames(self):
        data = np.zeros((260, 260), dtype=np.int8)
        data[34, 35:210] = 100
        data[34:160, 208] = 100
        data[156, 144:209] = 100
        data[155:213, 143] = 100
        grid = Grid(data, 0.02, -2.0, -2.0)
        rows, cols = np.nonzero(data)
        reference_points = grid.points(rows, cols)[::2]
        true = (0.40, -0.25, 0.38)
        scan = transform(reference_points, inverse(true))
        initial = (0.49, -0.31, 0.42)
        estimate = ScanMatcher(grid).fit(scan, initial)
        self.assertIsNotNone(estimate)
        self.assertLess(math.dist(estimate[:2], true[:2]), 0.04)
        self.assertLess(abs(estimate[2]-true[2]), 0.025)
        refined = consensus(initial, estimate, true)
        self.assertLess(math.dist(refined[:2], true[:2]), math.dist(initial[:2], true[:2]))
        self.assertIsNone(consensus(initial, estimate, (0.65, -0.17, 0.43)))
        np.testing.assert_allclose(compose(true, inverse(true)), [0, 0, 0], atol=1e-9)

    def test_parallel_corridor_does_not_supply_false_constraint(self):
        data = np.zeros((180, 250), dtype=np.int8)
        data[[40, 140], 20:230] = 100
        grid = Grid(data, 0.02, -2.0, -2.0)
        rows, cols = np.nonzero(data)
        scan = grid.points(rows, cols)[::2]
        self.assertIsNone(ScanMatcher(grid).fit(scan, (0.10, 0.04, 0.01)))

    def test_peer_stop_checks_forward_reverse_and_curved_commands(self):
        origin = [0, 0, 0]
        self.assertTrue(unsafe_motion(origin, [1, 0, 0], 0.35, 0.0, 0.8))
        self.assertTrue(unsafe_motion(origin, [-1, 0, 0], -0.35, 0.0, 0.8))
        self.assertFalse(unsafe_motion(origin, [0.6, 0, 0], -0.35, 0.0, 0.8))
        self.assertTrue(unsafe_motion(origin, [0.3, 0.9, 0], 0.35, 1.8, 0.8))
        self.assertFalse(unsafe_motion(origin, [3.0, 0, 0], 0.35, 0.0, 0.8))
