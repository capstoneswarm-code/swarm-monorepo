"""Run with python3 -m unittest discover -s src/cooperative_mapping -v."""
import ast
import hashlib
import importlib
import json
from concurrent.futures import Future
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import numpy as np
from scipy import ndimage as ndi

from core import Grid, agreement, inverse, merge, must_yield, register, separation_mask, transform, validate_fit, wall_features
from map_clearance import home_clear_cells, peer_only_body_cells, scan_corroborates_clearance
from peer_scan import a1m8_ranges, established_free, in_established_free, peer_position_at, peer_returns
from prepare import patch_explorer, prepare


def scene(seed=42):
    import cv2
    rng = np.random.default_rng(seed)
    a = np.zeros((500, 650), dtype=np.int8)
    cv2.rectangle(a, (20, 20), (625, 475), 100, 3)
    for _ in range(65):
        x, y = rng.integers([45, 45], [580, 425])
        w, h = rng.integers(5, 35, size=2)
        cv2.rectangle(a, (x, y), (x+w, y+h), 100, 2)
        # Asymmetric tails provide distinct corners rather than identical boxes.
        cv2.line(a, (x+w, y+h), (x+w+int(w/2), y+h+int(h/3)), 100, 2)
    return Grid(a, 0.05, -5.0, -4.0)


def reframe(grid, pose, yaw=0.0):
    """Independent inverse-sampled snapshot in another coordinate frame."""
    # Large enough for arbitrary source offset/rotation in these tests.
    rows, cols = np.mgrid[:850, :850]
    template = Grid(np.zeros((850, 850), dtype=np.int8), 0.05, -12.0, -12.0, yaw)
    points = transform(template.points(rows.ravel(), cols.ravel()), pose)
    cells = grid.cells(points)
    valid = ((cells[:, 0] >= 0) & (cells[:, 1] >= 0)
             & (cells[:, 0] < grid.data.shape[0]) & (cells[:, 1] < grid.data.shape[1]))
    data = np.full(rows.size, -1, dtype=np.int8)
    j = np.flatnonzero(valid)
    data[j] = grid.data[cells[j, 0], cells[j, 1]]
    return Grid(data.reshape(rows.shape), *template.geometry)


HAS_SIFT = importlib.util.find_spec("cv2") is not None


class CoreTests(unittest.TestCase):
    def test_a1m8_short_returns_are_invalid_without_touching_real_returns(self):
        readings = np.array([.104, .105, .1499, .15, .16, .24, np.inf])
        ranges, minimum, dropped = a1m8_ranges(readings, .05, 12.0)
        self.assertEqual((minimum, dropped), (.15, 3))
        np.testing.assert_array_equal(ranges, [0., 0., 0., .15, .16, .24, np.inf])
        self.assertEqual(readings[0], .104)
        self.assertIsNone(a1m8_ranges(np.array([.105, np.inf, np.nan]), .05, 12.0))

    def test_occupied_votes_keep_source_identity_and_nav_conservative(self):
        local = Grid(np.array([[100, 100, 0, -1, 100]], dtype=np.int8), 0.05, 0.0, 0.0)
        peer = Grid(np.array([[100, 0, 100, 100, -1]], dtype=np.int8), 0.05, 0.0, 0.0)
        conservative, votes = merge(local, peer, (0., 0., 0.), with_votes=True)
        np.testing.assert_array_equal(votes.data, [[3, 1, 2, 2, 1]])
        np.testing.assert_array_equal(conservative.data, [[100, 100, 100, 100, 100]])
        np.testing.assert_array_equal(Grid.unpack(votes.packet()).data, votes.data)

    def test_home_clearance_only_selects_cells_in_the_start_disk(self):
        data = np.zeros((30, 30), dtype=np.int8)
        data[10, 10] = 100
        data[10, 14] = -1
        data[10, 15] = 100
        data[14, 14] = 100
        grid = Grid(data, 0.05, -0.5, -0.5)
        cells = home_clear_cells(grid, (0.025, 0.025), 0.24)
        self.assertEqual(set(map(tuple, cells)), {(10, 10), (10, 14)})
        self.assertEqual(grid.data[10, 10], 100)

    def test_off_center_home_clears_the_cells_that_can_inflate_its_goal_cell(self):
        data = np.zeros((30, 30), dtype=np.int8)
        data[12, 14] = data[13, 14] = 100
        grid = Grid(data, .05, -.5, -.5)
        cells = home_clear_cells(grid, (.001, .001), .24)
        self.assertEqual(cells.tolist(), [[12, 14]])

    def test_peer_ghost_correction_keeps_local_occupancy_and_close_scan_hits(self):
        local = np.zeros((20, 20), dtype=np.int8)
        local[10, 11] = 100
        shared = local.copy()
        shared[10, 9] = shared[10, 16] = 100
        geometry = (.05, -.5, -.5)
        cells = peer_only_body_cells(Grid(shared, *geometry), Grid(local, *geometry), (.025, .025), .14)
        self.assertEqual(cells.tolist(), [[10, 9]])
        scan = np.full(360, .62)
        self.assertTrue(scan_corroborates_clearance(scan, math.tau/360, .1, 12., .26))
        scan[90] = .15
        self.assertFalse(scan_corroborates_clearance(scan, math.tau/360, .1, 12., .26))

    def test_dynamic_hit_filter_preserves_walls_unknowns_and_recently_mapped_cells(self):
        data = np.zeros((40, 40), dtype=np.int8)
        data[:, 30] = 100
        data[:8, :] = -1
        prev = data.copy()
        prev[17:24, 17:24] = -1
        current = Grid(data, .05, 0., 0.)
        previous = Grid(prev, *current.geometry)
        points = current.points([24, 20, 5, 20, 20], [10, 28, 10, 20, 30])
        results = in_established_free(points, (
            (current, established_free(current)), (previous, established_free(previous))))
        self.assertEqual(results.tolist(), [True, False, False, False, False])

    def test_mapping_filters_even_single_returns_in_peer_clearance(self):
        peer = (1., 0.)
        ranges = np.array([0.72, 1.18, 1.28, np.inf])
        hits = peer_returns(ranges, -0.03, 0.02, 0.10, 12., peer, 0.24)
        self.assertEqual(np.flatnonzero(hits).tolist(), [1])
        # A very close peer is still handled without dropping a farther wall.
        nearby = peer_returns(np.array([.11, .75]), 0., .01, .10, 12., (.3, 0.), .24)
        self.assertEqual(np.flatnonzero(nearby).tolist(), [0])

    def test_moving_peer_pose_uses_scan_time_and_rejects_stale_or_jumped_positions(self):
        previous = (10.0, (1.0, 0.0))
        latest = (10.2, (1.1, 0.0))
        np.testing.assert_allclose(peer_position_at(previous, latest, 10.1), (1.05, 0.0))
        np.testing.assert_allclose(peer_position_at(previous, latest, 10.3), (1.15, 0.0))
        self.assertIsNone(peer_position_at(previous, latest, 10.5))
        self.assertIsNone(peer_position_at(previous, (10.2, (2., 0.)), 10.1))

    def test_frame_roundtrip(self):
        pose = (3.2, -1.4, 1.2)
        p = np.array([[0, 0], [2.4, -1.7], [-8.1, 4.3]])
        np.testing.assert_allclose(transform(transform(p, pose), inverse(pose)), p, atol=1e-12)

    def test_packet_and_invalid_payloads(self):
        g = Grid(np.array([[-1, 0, 100]], np.int8), 0.05, -2.0, 3.0, 0.4)
        packet = g.packet()
        np.testing.assert_array_equal(Grid.unpack(packet).data, g.data)
        packet['shape'] = [1, 2]
        with self.assertRaises(ValueError):
            Grid.unpack(packet)
        packet = g.packet()
        packet['revision'] = 'bad'
        with self.assertRaises(ValueError):
            Grid.unpack(packet)

    def test_rotated_origin_cells(self):
        g = Grid(np.zeros((20, 25), np.int8), 0.05, -4, 2, math.pi/3)
        r, c = np.mgrid[:20, :25]
        cells = g.cells(g.points(r.ravel(), c.ravel()))
        np.testing.assert_array_equal(cells, np.column_stack([r.ravel(), c.ravel()]))

    def test_merge_unknown_and_obstacle_precedence(self):
        a = Grid(np.array([[0, -1], [100, 0]], np.int8), 0.05, 0, 0)
        b = Grid(np.array([[100, 0], [0, -1]], np.int8), 0.05, 0, 0)
        result = merge(a, b, (0, 0, 0))
        np.testing.assert_array_equal(result.data, [[100, 0], [100, 0]])
        np.testing.assert_array_equal(merge(b, a, (0, 0, 0)).data, result.data)
        self.assertEqual(result.packet()['revision'], merge(a, b, (0, 0, 0)).packet()['revision'])

    def test_merge_offset_and_no_feedback(self):
        a = Grid(np.zeros((3, 3), np.int8), 0.1, 0, 0)
        b = Grid(np.full((3, 3), 100, np.int8), 0.1, 0, 0)
        result = merge(a, b, (1, 0, 0))
        self.assertGreaterEqual(result.data.shape[1], 13)
        self.assertEqual(result.data[0, 5], -1)
        self.assertEqual(result.data[0, 10], 100)
        # A later raw snapshot can remove old obstacles (no accumulated feedback).
        b2 = Grid(np.zeros((3, 3), np.int8), 0.1, 0, 0)
        self.assertEqual(merge(a, b2, (1, 0, 0)).data[0, 10], 0)

    @unittest.skipUnless(HAS_SIFT, "OpenCV is not installed")
    def test_registration_arbitrary_start(self):
        target = scene()
        expected = (1.7, -2.1, 0.52)
        source = reframe(target, expected, yaw=-0.2)
        found = register(target, source)
        self.assertIsNotNone(found)
        pose, quality = found
        self.assertLess(math.hypot(pose[0]-expected[0], pose[1]-expected[1]), 0.12)
        self.assertLess(abs(pose[2]-expected[2]), 0.03)
        self.assertGreater(quality['wall_agreement'], 0.8)
        self.assertIsNotNone(agreement(target, source, pose))
        self.assertIsNone(agreement(target, source, (10, 10, 0)))

    @unittest.skipUnless(HAS_SIFT, "OpenCV is not installed")
    def test_registration_refuses_unrelated_and_empty_maps(self):
        self.assertIsNone(register(scene(42), scene(17)))
        empty = Grid(np.full((100, 100), -1, np.int8), 0.05, 0, 0)
        self.assertIsNone(register(scene(), empty))
        self.assertIsNone(agreement(scene(), empty, (0, 0, 0)))

    @unittest.skipUnless(HAS_SIFT, "OpenCV is not installed")
    def test_registration_partial_overlap_and_unknown_boundaries(self):
        full = scene()
        expected = (-1.1, 2.3, -0.74)
        source = reframe(full, expected)
        a = full.data.copy()
        a[:, 440:] = -1
        target = Grid(a, *full.geometry)
        rr, cc = np.mgrid[:source.data.shape[0], :source.data.shape[1]]
        common_points = transform(source.points(rr.ravel(), cc.ravel()), expected)
        b = source.data.copy().ravel()
        b[common_points[:, 0] < 3.0] = -1
        source = Grid(b.reshape(source.data.shape), *source.geometry)
        found = register(target, source)
        self.assertIsNotNone(found)
        pose, quality = found
        self.assertLess(math.hypot(pose[0]-expected[0], pose[1]-expected[1]), 0.15)
        self.assertLess(abs(pose[2]-expected[2]), 0.03)

    @unittest.skipUnless(HAS_SIFT, "OpenCV is not installed")
    def test_plain_corridor_is_not_enough_for_alignment(self):
        a = np.zeros((100, 700), dtype=np.int8)
        a[5:8, :] = a[92:95, :] = 100
        grid = Grid(a, 0.05, 0, 0)
        self.assertIsNone(register(grid, grid))

    def test_small_known_overlap_passes_only_with_corresponding_walls(self):
        a = np.full((55, 220), -1, dtype=np.int8)
        b = np.full_like(a, -1)
        a[:, :110] = b[:, 104:] = 0
        a[4:51, 106] = b[4:51, 106] = 100
        local, peer = Grid(a, 0.05, 0, 0), Grid(b, 0.05, 0, 0)
        quality = agreement(local, peer, (0., 0., 0.))
        self.assertIsNotNone(quality)
        self.assertGreaterEqual(quality["overlap_fraction"], 0.04)
        self.assertLess(quality["overlap_fraction"], 0.12)
        b[4:51, 106] = 0
        self.assertIsNone(agreement(local, peer, (0., 0., 0.)))

    def test_seven_feature_pairs_align_distinctive_walls(self):
        # Asymmetric room and a hall with a rectangular alcove.
        a = np.zeros((174, 228), dtype=np.int8)
        a[122:124, 10:211] = 100
        a[76:78, 79:151] = 100
        a[64:66, 150:182] = 100
        a[65:78, 150:152] = a[65:78, 180:182] = 100
        a[76:78, 182:211] = 100
        a[19:78, 78:80] = a[19:123, 10:12] = 100
        a[18:20, 10:80] = 100
        target = Grid(a, 0.05, -5, -4)
        pose = (0.23, -0.56, 0.17)
        peer = reframe(target, pose)
        # Seven reciprocal candidates, only four inliers; below v6's 18.
        dst = target.points([123, 77, 19, 65, 36, 60, 90],
                            [186, 101, 41, 152, 22, 80, 42])
        src = transform(dst, inverse(pose))
        src[-3:] += [1.8, -0.3]
        report = {}
        fit = validate_fit(target, peer, src, dst,
                           np.array([True]*4+[False]*3), 1.0, report)
        self.assertIsNotNone(fit, report)
        np.testing.assert_allclose(fit[0], pose, atol=1e-8)
        self.assertEqual(fit[1]["inliers"], 4)
        self.assertEqual(report["min_overlap"], 0.04)

    def test_sparse_parallel_hall_walls_are_rejected_even_with_grid_overlap(self):
        a = np.zeros((120, 210), dtype=np.int8)
        a[32:34, :] = a[88:90, :] = 100
        target = Grid(a, 0.05, -4, -2.5)
        dst = target.points([32, 32, 88, 32, 88, 32, 88],
                            [42, 62, 80, 92, 131, 115, 162])
        self.assertIsNotNone(agreement(target, target, (0., 0., 0.)))
        report = {}
        fit = validate_fit(target, target, dst, dst, np.ones(7, bool), 1.0, report)
        self.assertIsNone(fit)
        self.assertIn("more than one direction", report["reason"])

    def test_wall_features_retain_edges_at_unknown_space(self):
        data = np.full((60, 60), -1, dtype=np.int8)
        data[20:40, 20:40] = 0
        data[20:40, 20] = 100
        wall, mask = wall_features(data)
        self.assertEqual(wall[30, 19], wall[30, 21])
        self.assertLess(wall[30, 20], wall[30, 19])
        self.assertEqual(mask[30, 20], 255)
        self.assertEqual(mask[30, 39], 0)

    def test_reservation_and_tie_break(self):
        mask = np.ones((100, 100), bool)
        filtered = separation_mask(mask, (0.1, -5, -5, 0), [0, 0, 0])
        rows, cols = np.nonzero(filtered)
        p = Grid(np.zeros((1, 1), np.int8), 0.1, -5, -5).points(rows, cols)
        self.assertTrue((np.linalg.norm(p, axis=1) > 2.0).all())
        self.assertTrue(must_yield('swarm2', 'swarm1', [0, 0], [2.0, 0]))
        self.assertFalse(must_yield('swarm1', 'swarm2', [0, 0], [2.0, 0]))
        self.assertFalse(must_yield('swarm2', 'swarm1', [0, 0], [3, 0]))


class IntegrationPreparationTests(unittest.TestCase):
    def source(self):
        # Tiny representative explorer validates AST placement independently of ROS.
        return '''
from __future__ import annotations
class Other: pass
def main():
    class Explorer(Node):
        def __init__(self):
            super().__init__('explorer')
            self.map_sub = self.create_subscription(Grid, '/map', self.on_map, qos)
            self.timer = self.create_timer(.25, self.step)
        def step(self):
            self.goal = choose_goal(mask, self.geometry, 0, 0, [], .5)
            self.future = self.navigate.send_goal_async(request)
        def finish(self, now, msg, reached=False): pass
        def no_frontier(self, now, x, y): self.start_home(now, x, y)
'''

    def test_preserves_return_home_and_wraps_navigation(self):
        code = patch_explorer(self.source())
        compile(code, 'patched', 'exec')
        self.assertIn('self.cooperation.send_goal', code)
        self.assertIn('self.cooperation.before_step', code)
        self.assertIn('self.cooperation.release()', code)
        self.assertIn('self.cooperation.peer_exploring()', code)
        self.assertIn('self.start_home(now, x, y)', code)
        self.assertIn('/swarm/merged_map', code)
        self.assertLess(code.index('from __future__'), code.index('from cooperative_hooks'))
        with self.assertRaises(ValueError):
            patch_explorer(code)

    def test_unknown_explorer_refused(self):
        with self.assertRaises(ValueError):
            patch_explorer('print("not the project explorer")')

    def test_short_frontiers_are_removed_before_approaches_and_display(self):
        source = Path(__file__).resolve().parent.parent/'wheel_ekf_demo/frontier_explorer.py'
        tree = ast.parse(patch_explorer(source.read_text(encoding='utf-8')))
        names = {'adjacent', 'large_frontiers', 'footprint_clear', 'approach_mask'}
        functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
        render = next(n for n in ast.walk(tree)
                      if isinstance(n, ast.FunctionDef) and n.name == 'publish_frontiers')
        boundary = next(n for n in render.body if isinstance(n, ast.Assign)
                        and any(ast.unparse(t) == 'boundary' for t in n.targets))
        grid = np.full((64, 84), 100, dtype=np.int8)
        grid[12:46, 5:36] = grid[12:46, 41:76] = 0
        grid[11, 10:19] = -1  # Nine adjoining frontier cells.
        grid[11, 48:58] = -1  # Ten adjoining frontier cells.
        env = dict(np=np, ndi=ndi, math=math)
        exec(compile(ast.Module(body=functions, type_ignores=[]), '<explorer frontiers>', 'exec'), env)
        for resolution in (0.02, 0.05):
            with self.subTest(resolution=resolution):
                env['self'] = types.SimpleNamespace(grid=grid, geometry=(resolution, 0., 0., 0.))
                exec(compile(ast.Module(body=[boundary], type_ignores=[]), '<viewer frontiers>', 'exec'), env)
                self.assertEqual(np.flatnonzero(env['boundary'][12]).tolist(), list(range(48, 58)))
                approaches = env['approach_mask'](grid, resolution, 0.24)
                self.assertFalse(approaches[:, :40].any())
                self.assertTrue(approaches[:, 40:].any())

    def test_disconnected_frontiers_start_home_only_when_home_is_connected(self):
        shared = Path(__file__).resolve().parent.parent/'wheel_ekf_demo/frontier_explorer.py'
        tree = ast.parse(patch_explorer(shared.read_text(encoding='utf-8')))
        explorer = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == 'Explorer')
        names = {'step', 'home_route_available', 'handle_no_reachable_frontier', 'no_frontier',
                 'return_home_or_rescan', 'try_scan_viewpoint', 'wait_for_viewpoint_scan',
                 'reset_scan_viewpoints', 'finish'}
        explorer.body = [n for n in explorer.body if isinstance(n, ast.FunctionDef) and n.name in names]
        explorer.bases = []
        grid_cell = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'grid_cell')
        module = ast.Module(body=[grid_cell, explorer], type_ignores=[])
        geometry = (1.0, 0.0, 0.0, 0.0)
        costs = np.zeros((3, 5), dtype=np.uint8)

        def connectivity(grid, *_):
            labels, _ = ndi.label(grid < 253)
            return labels == labels[1, 0], int(grid[1, 0])

        env = dict(math=math, args=types.SimpleNamespace(radius=0.14), MAP_STALE_S=5.0,
                   NAVIGATION_MARGIN_M=0.10,
                   time=types.SimpleNamespace(monotonic=lambda: 0.0),
                   costmap_reachability=connectivity,
                   connected_candidates=lambda mask, geom, reachable, cgeom: mask & reachable)
        exec(compile(module, '<cooperative explorer home policy>', 'exec'), env)
        node = env['Explorer']()
        node.grid, node.costs, node.geometry, node.cost_geometry = costs, costs, geometry, geometry
        node.cost_revision = 1
        node.reach_cache = None
        node.home = (1.5, 1.5, 0.0)
        node.future, node.no_frontier_since, node.next_goal = None, None, 0.0
        node.mission_done = node.home_requested = False
        node.peer_home = node.peer_home_parked = node.home_needs_rescan = node.rescan_active = False
        node.home_attempts = node.rescan_attempts = 0
        node.rescan_sites = []
        node.rescan_after = node.rescan_scan_at = None
        node.excluded, node.rejected = [], []
        node.nav_ready = lambda: True
        node.live_pose = lambda: types.SimpleNamespace(transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0.5, y=1.5),
            rotation=types.SimpleNamespace(w=1., x=0., y=0., z=0.)))
        node.cooperation = types.SimpleNamespace(
            before_step=lambda _: None, dispatch_allowed=lambda: True,
            peer_pulling_aside=lambda: False, needs_peer_yield=lambda *_: False,
            wall_stop_at=None, wall_recovery_status='', peer_exploring=lambda: True,
            peer_reserving=lambda: False, filter=lambda mask, _: (mask, False),
            release=lambda: None, route_retry=None, kind='home',
            choose_scan_viewpoint=lambda *_: None)
        node.try_alternate_route = node.try_wall_escape = node.try_local_reposition = lambda *_: False
        node.try_home_staging = lambda *_: False
        node.try_nearby_escape = lambda *_: None
        status, requests = [], []
        node.note = status.append
        node.start_home = lambda _, x, y: requests.append((x, y))
        frontier = np.zeros_like(costs, dtype=bool)
        frontier[1, 4] = True
        node.candidates = lambda: frontier

        def step(now):
            env['time'].monotonic = lambda: now
            node.map_received = node.cost_received = now
            node.step()

        costs[:, 2] = 254
        step(0.0)
        step(9.0)
        self.assertEqual(requests, [])
        self.assertIn('waiting before returning home', status[-1])
        step(10.0)
        self.assertEqual(requests, [(0.5, 1.5)])
        self.assertTrue(node.home_requested)

        costs[:, 1] = 254
        node.cost_revision += 1
        step(11.0)
        self.assertEqual(len(requests), 1)
        self.assertIn('No return-home route or untried open viewpoint', status[-1])

        # A blocked home route sends the robot to a verified viewpoint instead.
        node.cooperation.choose_scan_viewpoint = lambda *_: (0.5, 2.5, 1.57)
        viewpoints = []
        node.begin_cooperative_reposition = lambda _, goal, __: viewpoints.append(goal) or True
        step(11.5)
        self.assertEqual(viewpoints, [(0.5, 2.5, 1.57)])
        self.assertTrue(node.rescan_active)
        node.rescan_active = False
        node.rescan_after, node.rescan_scan_at = 11.5, None
        step(11.75)
        self.assertIn('Waiting for a fresh scan', status[-1])
        node.rescan_scan_at = 11.9

        # The active peer takes the remaining frontier. A return home
        # should park only while the frontier is unavailable.
        costs[:] = 0
        node.cost_revision += 1
        node.home_requested = False
        node.cooperation.peer_reserving = lambda: True
        node.cooperation.filter = lambda mask, _: (np.zeros_like(mask), bool(mask.any()))
        step(12.0)
        self.assertIn('Peer reserved the remaining frontiers', status[-1])
        self.assertIsNone(node.no_frontier_since)
        self.assertEqual(len(requests), 2)
        self.assertTrue(node.peer_home)
        node.returning_home = True
        node.finish(12.1, 'Reached home', reached=True)
        self.assertFalse(node.mission_done)
        self.assertTrue(node.peer_home_parked)
        step(13.0)
        self.assertEqual(len(requests), 2)
        self.assertIn('At home', status[-1])
        node.cooperation.filter = lambda mask, _: (mask, False)
        node.cooperation.retry_sites = lambda *_: ()
        node.cooperation.peer_route = lambda: None
        node.cooperation.approaches = types.SimpleNamespace(needs_reposition=lambda *_: False)
        env['choose_goal'] = lambda *_a, **_kw: None
        step(14.0)
        self.assertFalse(node.peer_home)
        self.assertFalse(node.home_requested)

        # A controller failure can make a seemingly connected home route
        # unusable. Give the viewpoint priority over repeating that goal.
        node.home_requested = node.home_needs_rescan = True
        node.home_attempts = 3
        node.cooperation.choose_scan_viewpoint = lambda *_: (1.5, 2.5, 1.57)
        step(14.5)
        self.assertEqual(viewpoints[-1], (1.5, 2.5, 1.57))
        self.assertEqual(len(requests), 2)
        node.rescan_active = False
        node.rescan_after, node.rescan_scan_at = 14.6, 14.7
        node.cost_received = 14.65
        self.assertTrue(node.wait_for_viewpoint_scan())
        step(15.0)
        self.assertEqual(node.home_attempts, 2)
        self.assertEqual(len(requests), 3)
        node.home_needs_rescan = True
        node.home_attempts = node.rescan_attempts = 3
        step(16.0)
        self.assertEqual(len(viewpoints), 2)
        self.assertEqual(len(requests), 3)

    def test_runtime_copy_does_not_change_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            src = root/'src/wheel_ekf_demo'
            src.mkdir(parents=True)
            configs = root/'src/cooperative_mapping/config'
            configs.mkdir(parents=True)
            for name in ('robot_demo.py', 'hardware.py', 'demo_core.py',
                         'nav2.launch.py', 'mapping.launch.py', 'ekf.yaml'):
                (src/name).write_text('standalone only\n')
            actual = Path(__file__).resolve().parent/'config'
            for name in ('nav2.launch.py', 'mapping.launch.py', 'lidar.yaml',
                         'slam_mapping.yaml', 'ekf.yaml', 'home_nav.xml'):
                (configs/name).write_bytes((actual/name).read_bytes())
            (src/'frontier_explorer.py').write_text(self.source())
            (src/'web_map.py').write_text("TOPIC = '/map'\n")
            (configs/'manual_nav.xml').write_text('<root><BehaviorTree><AlwaysSuccess/></BehaviorTree></root>')
            (configs/'exploration_nav.xml').write_text(
                '<root><RoundRobin><Wait/><BackUp/></RoundRobin>'
                '<ComputePathToPose/><FollowPath/></root>')

            (configs/'nav2_params_swarm1.yaml').write_text('''
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      static_layer: {map_topic: /map}
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom
      rolling_window: true
behavior_server:
  ros__parameters:
    local_frame: odom
collision_monitor:
  ros__parameters:
    cmd_vel_out_topic: /hardware_demo/nav_cmd_vel
    enable_stamped_cmd_vel: true
    source_timeout: 0.5
    enabled: true
    scan: {topic: /scan, enabled: true}
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0.0, 2.0]
    min_velocity: [-0.08, 0.0, -2.0]
controller_server:
  ros__parameters:
    FollowPath: {desired_linear_vel: 0.5, lookahead_dist: 2.0}
    HomeFollowPath: {desired_linear_vel: 0.5, lookahead_dist: 2.0}
bt_navigator:
  ros__parameters:
    default_nav_to_pose_bt_xml: ~/Documents/swarm-mono/src/wheel_ekf_demo/manual_nav.xml
''')
            local = configs/'local/swarm1'
            local.mkdir(parents=True)
            (local/'lidar.yaml').write_text((configs/'lidar.yaml').read_text().replace('  x: 0.0', '  x: 0.06'))
            before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in src.iterdir()}
            folder = prepare(root, 'swarm1')
            after = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in src.iterdir()}
            self.assertEqual(before, after)
            for name in ('nav2.launch.py', 'ekf.yaml'):
                self.assertEqual((configs/name).read_bytes(), (folder/name).read_bytes())
            mapping = (folder/'mapping.launch.py').read_text()
            self.assertIn("remappings=[('/scan', '/swarm/scan_raw')]", mapping)
            self.assertNotIn('/swarm/scan_raw', (configs/'mapping.launch.py').read_text())
            import yaml
            slam = yaml.safe_load((folder/'slam_mapping.yaml').read_text())
            self.assertEqual(slam['slam_toolbox']['ros__parameters']['scan_topic'], '/swarm/mapping_scan')
            self.assertEqual(slam['slam_toolbox']['ros__parameters']['min_laser_range'], .15)
            self.assertEqual((local/'lidar.yaml').read_bytes(), (folder/'lidar.yaml').read_bytes())
            self.assertFalse((folder/'hardware.yaml').exists())
            self.assertIn('/swarm/merged_map', (folder/'nav2_params_swarm1.yaml').read_text())
            self.assertIn('/swarm/checked_cmd_vel', (folder/'nav2_params_swarm1.yaml').read_text())
            prepared = yaml.safe_load((folder/'nav2_params_swarm1.yaml').read_text())
            smoother = prepared['velocity_smoother']['ros__parameters']
            controllers = prepared['controller_server']['ros__parameters']
            self.assertEqual(smoother['max_velocity'][0], 0.5)
            self.assertEqual(controllers['FollowPath']['desired_linear_vel'], 0.5)
            self.assertEqual(controllers['RepositionFollowPath']['desired_linear_vel'], 0.18)
            self.assertIn(str(folder/'manual_nav.xml'), (folder/'nav2_params_swarm1.yaml').read_text())
            self.assertIn('/swarm/merged_map', (folder/'web_map.py').read_text())
            backup = (folder/'exploration_nav.xml').read_text()
            self.assertIn('WouldAPlannerRecoveryHelp', backup)
            self.assertIn('WouldAControllerRecoveryHelp', backup)
            self.assertIn('<Wait', backup)
            self.assertIn('<BackUp', backup)


class ReservationLifecycleTests(unittest.TestCase):
    def setUp(self):
        qos = types.ModuleType('rclpy.qos')
        qos.QoSProfile = lambda **kwargs: kwargs
        qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL=1)
        msg = types.ModuleType('std_msgs.msg')
        msg.String = lambda **kwargs: types.SimpleNamespace(**kwargs)
        self.modules = patch.dict(sys.modules, {'rclpy': types.ModuleType('rclpy'),
            'rclpy.qos': qos, 'std_msgs': types.ModuleType('std_msgs'), 'std_msgs.msg': msg})
        self.modules.start()
        sys.modules.pop('cooperative_hooks', None)
        self.hooks = importlib.import_module('cooperative_hooks')
        self.env = patch.dict(os.environ, SWARM_ROBOT_ID='swarm2', SWARM_RUN_ID='run2')
        self.env.start()
        self.messages = []
        self.node = types.SimpleNamespace(
            create_publisher=lambda *a: types.SimpleNamespace(publish=self.messages.append),
            create_subscription=lambda *a: None, create_timer=lambda *a: None,
            get_logger=lambda: types.SimpleNamespace(info=lambda *a: None))
        self.coop = self.hooks.Cooperation(self.node)

    def tearDown(self):
        self.env.stop()
        sys.modules.pop('cooperative_hooks', None)
        self.modules.stop()

    def receive(self, ready=True, exploring=True):
        import json
        self.coop.on_peer(types.SimpleNamespace(data=json.dumps(dict(
            robot='swarm1', ready=ready, goal=[0, 0, 0], kind='explore', exploring=exploring))))

    def test_unaligned_or_stale_peer_never_filters_geometry(self):
        mask = np.ones((10, 10), bool)
        self.receive(ready=False)
        self.assertTrue(self.coop.peer_exploring())
        np.testing.assert_array_equal(self.coop.filter(mask, (0.1, 0, 0, 0))[0], mask)
        self.receive()
        self.coop.peer_at -= 4.0
        self.assertFalse(self.coop.peer_exploring())
        np.testing.assert_array_equal(self.coop.filter(mask, (0.1, 0, 0, 0))[0], mask)

    def test_cancel_once_only_after_goal_handle_then_release(self):
        import json
        self.receive()
        self.coop.goal, self.coop.kind = [1, 0, 0], 'explore'
        cancels = []
        explorer = types.SimpleNamespace(phase='nav_handle', _goal_handle=None, cancel_since=None)
        self.coop.before_step(explorer)
        self.assertFalse(cancels)
        explorer.phase = 'nav_result'
        explorer._goal_handle = types.SimpleNamespace(cancel_goal_async=lambda: cancels.append(1))
        self.coop.before_step(explorer)
        self.coop.before_step(explorer)
        self.assertEqual(len(cancels), 1)
        self.coop.release()
        self.assertIsNone(json.loads(self.messages[-1].data)['goal'])

    def test_pose_lookup_recovers_without_cancel_and_persistent_loss_still_counts(self):
        self.assertFalse(self.coop.active_pose_lost(None, 10.00))
        self.assertFalse(self.coop.active_pose_lost(None, 10.25))
        self.assertFalse(self.coop.active_pose_lost(object(), 10.50))
        self.assertFalse(self.coop.active_pose_lost(None, 10.75))
        self.assertTrue(self.coop.active_pose_lost(None, 11.25))
        self.coop.release()
        self.assertFalse(self.coop.active_pose_lost(None, 20.00))

    def test_requires_peer_ack_before_dispatch(self):
        self.receive()
        class Client:
            sent = 0
            def send_goal_async(self, request):
                self.sent += 1
                future = Future()
                future.set_result(types.SimpleNamespace(accepted=True))
                return future
        client = Client()
        req = types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=3.0,y=0.0),
            orientation=types.SimpleNamespace(x=0.0,y=0.0,z=0.0,w=1.0))))
        future = self.coop.send_goal(client, req, types.SimpleNamespace(returning_home=False))
        self.coop.tick()
        self.assertFalse(future.done())
        self.assertEqual(client.sent, 0)
        self.coop.peer['seen_intent'] = self.coop.token
        self.coop.tick()
        self.assertTrue(future.result().accepted)
        self.assertEqual(client.sent, 1)

    def test_pull_aside_dispatch_waits_for_stopped_peer_ack(self):
        self.receive()
        self.coop.yielding = True
        class Client:
            sent = 0
            def send_goal_async(self, request):
                self.sent += 1
                future = Future()
                future.set_result(types.SimpleNamespace(accepted=True))
                return future
        client = Client()
        req = types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=3.0,y=0.0),
            orientation=types.SimpleNamespace(x=0.0,y=0.0,z=0.0,w=1.0))))
        future = self.coop.send_goal(client, req, types.SimpleNamespace(returning_home=False))
        self.coop.peer['seen_intent'] = self.coop.token
        self.coop.tick()
        self.assertFalse(future.done())
        self.assertEqual(client.sent, 0)
        self.coop.peer['peer_held_for'] = self.coop.token
        self.coop.tick()
        self.assertTrue(future.result().accepted)
        self.assertEqual(client.sent, 1)

    def test_close_peer_with_no_frontier_can_retreat_without_turning(self):
        self.receive(exploring=False)
        self.coop.peer.update(kind=None, goal=None, pose=[0.40, 0.0, 0.0], radius=0.14)
        grid = np.zeros((60, 60), dtype=np.int8)
        explorer = types.SimpleNamespace(grid=grid, geometry=(0.05, -1.5, -1.5, 0.0))
        choose = lambda: self.coop.choose_peer_yield(explorer, (0., 0., 0.), 0.14, None, None)
        self.assertLess(choose()[0], -0.40)
        self.assertEqual(self.coop.yield_direction, -1)
        self.coop.release()
        grid[:, :23] = 100
        self.assertIsNone(choose())  # no room behind; a pivot here is unsafe
        grid[:, :23] = 0
        self.coop.peer.update(pose=[-0.40, 0.0, 0.0])
        self.assertGreater(choose()[0], 0.40)

    def test_peer_guard_stall_cancels_navigation_before_yield(self):
        self.receive()
        self.coop.peer.update(pose=[0.40, 0.0, 0.0], radius=0.14)
        self.coop.goal, self.coop.kind = [3, 0, 0], 'explore'
        cancels = []
        explorer = types.SimpleNamespace(
            phase='nav_result', cancel_since=None,
            _goal_handle=types.SimpleNamespace(cancel_goal_async=lambda: cancels.append(1)))
        self.coop.on_guard(types.SimpleNamespace(data=self.hooks.PEER_BLOCKED))
        self.coop.before_step(explorer)
        self.assertFalse(cancels)
        self.coop.peer_blocked_since -= 0.65
        self.coop.before_step(explorer)
        self.coop.before_step(explorer)
        self.assertEqual(cancels, [1])

    def test_corner_oscillation_cancels_even_with_no_ownership_conflict(self):
        position = types.SimpleNamespace(x=0.0, y=0.0)
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(translation=position))
        cancellations = []
        action = types.SimpleNamespace(
            phase='nav_result', cancel_since=None, cost_revision=1, live_pose=lambda: pose,
            _goal_handle=types.SimpleNamespace(cancel_goal_async=lambda: cancellations.append(True)))
        self.coop.kind, self.coop.goal = 'explore', [1., 0., 0.]
        self.coop.observe_path([(0., 0.), (0.4, 0.), (1., 0.)])
        for i in range(40):
            position.x = 0.0 if i % 2 == 0 else 0.25
            with patch.object(self.hooks.time, 'monotonic', return_value=float(i)):
                self.coop.before_step(action)
        self.assertEqual(cancellations, [True])
        self.assertEqual(action._cancel_reason, self.hooks.FRONTIER_STALLED)
        self.coop.observe_result(action, False, 0, pose, action._cancel_reason)
        self.coop.release()
        self.assertEqual(self.coop.route_retry[0], (1., 0., 0.))
        intent = json.loads(self.messages[-1].data)
        self.assertIsNone(intent['goal'])
        self.assertEqual(intent['blocked_approach']['goal'], [1., 0., 0.])
        self.assertTrue(self.coop.approaches.blocked_nearby())

    def test_handoff_respects_occupied_corner_after_old_goal_is_released(self):
        self.receive(exploring=False)
        marker = {'at': [0., 0., 0.], 'goal': [1.10, 0., 0.]}
        self.coop.peer.update(kind=None, goal=None, pose=[0., 0., 0.], blocked_approach=marker)
        geometry = (0.1, 0., -0.05, 0.)
        approaches = np.zeros((1, 40), dtype=bool)
        approaches[0, [11, 32]] = True
        current, _ = self.coop.filter(approaches, geometry)
        self.assertEqual(np.flatnonzero(current[0]).tolist(), [32])
        # No time-based lock: as soon as the peer clears the failed approach,
        # the exact same costmap can offer the corner again.
        self.coop.peer['pose'] = [0., -0.75, 0.]
        current, _ = self.coop.filter(approaches, geometry)
        self.assertEqual(np.flatnonzero(current[0]).tolist(), [11, 32])

    def test_predictive_block_latches_outside_static_margin_until_one_robot_moves(self):
        self.receive()
        pose = (0.0, 0.0, 0.0)
        self.coop.peer.update(pose=[0.94, 0.0, 0.0], local_pose=pose, radius=0.14)
        blocked_goal = (3.0, 0.0, 0.0)
        self.coop.goal, self.coop.kind = blocked_goal, 'explore'
        action = types.SimpleNamespace(
            phase='nav_result', cancel_since=None,
            _goal_handle=types.SimpleNamespace(cancel_goal_async=lambda: None))
        self.assertFalse(self.coop.needs_peer_yield(pose, 0.14))
        self.coop.on_guard(types.SimpleNamespace(data=self.hooks.PEER_BLOCKED))
        self.coop.peer_blocked_since -= 0.65
        self.coop.before_step(action)
        self.coop.on_guard(types.SimpleNamespace(data=''))  # after Nav2 publishes zero
        self.coop.release()
        self.assertTrue(self.coop.needs_peer_yield(pose, 0.14))
        grid = np.zeros((60, 100), dtype=np.int8)
        geometry = (0.05, -1.5, -1.5, 0.0)
        grid[:, :19] = 100  # a 45 cm retreat hits this wall, 25 cm stays clear
        explorer = types.SimpleNamespace(grid=grid, geometry=geometry)
        goal = self.coop.choose_peer_yield(explorer, pose, 0.14, None, None)
        self.assertAlmostEqual(goal[0], -0.25)
        self.assertEqual(self.coop.yield_distance, 0.25)
        mask = np.zeros_like(grid, dtype=bool)
        mask[30, [8, 90]] = True
        self.assertEqual(np.flatnonzero(self.coop.outward_frontiers(mask, geometry, pose)[30]).tolist(), [8])
        self.coop.peer['pose'] = [1.12, 0.0, 0.0]
        self.assertFalse(self.coop.needs_peer_yield(pose, 0.14))
        np.testing.assert_array_equal(self.coop.outward_frontiers(mask, geometry, pose), mask)

    def test_corner_collision_loop_survives_in_tolerance_zero_motion_success(self):
        position = types.SimpleNamespace(x=-1.49, y=-1.73)
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(translation=position))
        explorer = types.SimpleNamespace(cost_revision=25)
        self.coop.kind = 'explore'
        self.coop.navigation_start = (position.x, position.y)
        blocked = [-2.05, 1.65, 0.0]
        close = [-1.79, -1.63, 0.0]
        self.coop.goal = blocked
        self.coop.observe_result(explorer, False, 106, pose)
        self.assertFalse(self.coop.approaches.needs_reposition(close, 26))

        explorer.cost_revision = 26
        self.coop.goal = close
        self.coop.observe_result(explorer, True, 0, pose)
        self.assertIn('without useful motion', self.coop.reached_message())
        self.assertEqual(self.coop.approaches.collision_count, 1)

        explorer.cost_revision = 27
        self.coop.goal = blocked
        self.coop.observe_result(explorer, False, 106, pose)
        self.assertTrue(self.coop.approaches.needs_reposition(close, 32))
        self.assertEqual(self.coop.approaches.last_blocked_goal, tuple(blocked[:2]))

        # Actual progress following a later successful run clears the trigger.
        position.y += 0.45
        self.coop.observe_result(explorer, True, 0, pose)
        self.assertFalse(self.coop.approaches.needs_reposition(close, 33))

    def test_monitor_stop_waits_for_fresh_clearance_and_does_not_need_new_goal(self):
        position = types.SimpleNamespace(x=0.0, y=0.0)
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(translation=position))
        explorer = types.SimpleNamespace(
            cost_revision=1, grid=np.zeros((60, 60), dtype=np.int8),
            geometry=(0.05, -1.5, -1.5, 0.0))
        self.coop.kind, self.coop.goal = 'explore', (1., 0., 0.)
        self.coop.observe_result(explorer, False, 0, pose, 'repeated Collision Monitor stops')
        self.coop.release()
        with patch.object(self.hooks.time, 'monotonic', return_value=10.0):
            choose = lambda: self.coop.choose_wall_escape(explorer, (0., 0., 0.), 0.14, 0)
            self.assertIsNone(choose())
            self.assertIn('fresh local scan', self.coop.wall_recovery_status)
            self.coop.observe_wall_scan(np.array([(0.15, 0.)]), 9.70, 0.14)
            self.assertIsNone(choose())
            self.assertIn('6 rejected by live scan', self.coop.wall_recovery_status)
            self.assertIn('closest LiDAR return 0.15 m (x=+0.15, y=+0.00 m)',
                          self.coop.wall_recovery_status)
            self.coop.observe_wall_scan(np.array([(0.50, 0.)]), 9.71, 0.14)
            self.assertIsNone(choose())
            self.assertIn('confirming', self.coop.wall_recovery_status)
            self.coop.observe_wall_scan(np.array([(0.50, 0.)]), 9.99, 0.14)
            self.assertIsNone(choose())
            self.assertEqual(self.coop.wall_recovery_status, '')
            self.assertIsNone(self.coop.wall_stop_at)

    def test_controller_rejection_at_start_checks_live_scan_before_other_goals(self):
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0., y=0.)))
        explorer = types.SimpleNamespace(
            cost_revision=1, grid=np.zeros((60, 60), dtype=np.int8),
            geometry=(0.05, -1.5, -1.5, 0.0))
        self.coop.kind, self.coop.goal = 'explore', (1., 0., 0.)
        self.coop.navigation_start = (0., 0.)
        self.coop.observe_result(explorer, False, 106, pose)
        self.coop.release()
        with patch.object(self.hooks.time, 'monotonic', return_value=10.0):
            args = explorer, (0., 0., 0.), 0.14, 0
            self.assertIsNone(self.coop.choose_wall_escape(*args))
            self.assertIn('Nav2 rejected motion', self.coop.wall_recovery_status)
            self.coop.observe_wall_scan(np.array([(0.19, 0.), (-0.42, 0.)]), 9.96, 0.14)
            _, direction, distance = self.coop.choose_wall_escape(*args)
            self.assertEqual((direction, distance), (-1, 0.15))

    def test_clear_scan_after_early_rejection_preserves_history_and_next_route(self):
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0., y=0.)))
        explorer = types.SimpleNamespace(
            cost_revision=1, grid=np.zeros((60, 60), dtype=np.int8),
            geometry=(0.05, -1.5, -1.5, 0.0))
        self.coop.kind, self.coop.goal = 'explore', (1., 0., 0.)
        self.coop.navigation_start = (0., 0.)
        self.coop.observe_result(explorer, False, 106, pose)
        self.coop.release()
        with patch.object(self.hooks.time, 'monotonic', return_value=10.0):
            self.coop.observe_wall_scan(np.array([(0.80, 0.)]), 9.70, 0.14)
            self.coop.observe_wall_scan(np.array([(0.80, 0.)]), 9.95, 0.14)
            self.assertIsNone(self.coop.choose_wall_escape(explorer, (0., 0., 0.), 0.14, 0))
            self.assertEqual(self.coop.wall_recovery_status, '')
            self.assertEqual(self.coop.approaches.collision_count, 1)

    def test_failed_repositions_do_not_cycle_at_the_same_start(self):
        position = types.SimpleNamespace(x=0., y=0.)
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(translation=position))
        explorer = types.SimpleNamespace(
            cost_revision=1, grid=np.zeros((120, 120), dtype=np.int8),
            cost_geometry=(0.05, -3., -3., 0.), geometry=(0.05, -3., -3., 0.))
        self.coop.approaches.failed((0., 0.), (2., 0.), 1, collision=True)
        targets = []
        for revision in range(2, 40):
            explorer.cost_revision = revision
            target = self.coop.choose_open_area(
                explorer, (0., 0.), 0.14, None, lambda mask, *_: mask)
            if target is None:
                break
            self.assertTrue(all(math.dist(target[:2], prior) >= 0.5 for prior in targets))
            targets.append(target[:2])
            self.coop.goal, self.coop.kind = target, 'explore'
            self.coop.observe_result(explorer, False, 106, pose)
            self.coop.release()
        else:
            self.fail('Reposition targets kept cycling')
        self.assertGreater(len(targets), 4)
        self.assertEqual(self.coop.approaches.reposition_sites, targets)
        self.assertEqual(self.coop.approaches.at(0.5, 0.), ())
        self.assertEqual(self.coop.approaches.reposition_sites, [])

    def test_stationary_reposition_failure_can_take_a_verified_step_then_resume(self):
        position = types.SimpleNamespace(x=0., y=0.)
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(translation=position))
        explorer = types.SimpleNamespace(
            cost_revision=1, grid=np.zeros((60, 60), dtype=np.int8),
            geometry=(0.05, -1.5, -1.5, 0.0))
        self.coop.kind, self.coop.goal = 'explore', (0.8, 0., 0.)
        self.coop.reposition_start = (0., 0.)
        self.coop.observe_result(explorer, False, 106, pose)
        self.coop.release()
        scan = np.array([(0.65, 0.), (-0.29, 0.)])
        with patch.object(self.hooks.time, 'monotonic', return_value=10.0):
            self.coop.observe_wall_scan(scan, 9.70, 0.14)
            self.coop.observe_wall_scan(scan, 9.95, 0.14)
            goal, direction, _ = self.coop.choose_wall_escape(explorer, (0., 0., 0.), 0.14, 0)
            self.assertEqual(direction, 1)
            self.coop.kind = 'escape'
            position.x = goal[0]
            self.coop.observe_result(explorer, True, 0, pose)
            self.coop.release()
        with patch.object(self.hooks.time, 'monotonic', return_value=12.0):
            self.coop.observe_wall_scan(np.array([(0.50, 0.)]), 11.70, 0.14)
            self.coop.observe_wall_scan(np.array([(0.50, 0.)]), 11.95, 0.14)
            self.assertIsNone(self.coop.choose_wall_escape(explorer, goal, 0.14, 0))
            self.assertIsNone(self.coop.wall_stop_at)

    def test_home_goal_does_not_yield_as_frontier(self):
        self.receive()
        self.coop.goal, self.coop.kind = [1, 0, 0], 'home'
        explorer = types.SimpleNamespace(phase='nav_result', _goal_handle=None, cancel_since=None)
        self.coop.before_step(explorer)
        self.assertIsNone(explorer.cancel_since)

    def test_failed_path_retries_the_same_goal_once_via_a_distinct_waypoint(self):
        pose = types.SimpleNamespace(transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0., y=0.)))
        explorer = types.SimpleNamespace(cost_revision=1)
        target = (2., 0., 0.4)
        mask = np.ones((100, 100), dtype=bool)
        geometry = (0.05, -2.5, -2.5, 0.)
        self.coop.kind, self.coop.goal = 'explore', target
        self.coop.navigation_start = (0., 0.)
        self.coop.observe_path([(0., 0.), (1., 0.), (2.1, 1.)])
        self.assertEqual(self.coop.active_path, [])
        self.coop.observe_path([(0., 0.), (1., 0.), target[:2]])
        self.coop.observe_result(explorer, False, 102, pose)
        self.assertIsNone(self.coop.route_retry)
        self.coop.observe_result(explorer, False, 105, pose)
        self.coop.release()
        via, same_goal, kind = self.coop.choose_detour(mask, geometry, (0., 0., 0.), 0)
        self.assertEqual((same_goal, kind), (target, 'explore'))
        self.assertGreaterEqual(abs(via[1]), 0.35)
        self.coop.kind, self.coop.goal = 'explore', target
        self.coop.observe_path([(0., 0.), via[:2], target[:2]])
        self.coop.observe_result(explorer, False, 105, pose)
        self.assertIsNone(self.coop.route_retry)

    def test_short_reposition_when_no_normal_distance_target_fits(self):
        explorer = types.SimpleNamespace(grid=np.zeros((32, 32), dtype=np.int8),
            geometry=(0.05, -0.80, -0.80, 0.), goal=None, cost_geometry=None)
        robot = (0., 0.)
        self.coop.approaches.failed(robot, (2., 0.), 0, planner_failure=True)
        # Only the region within 0.5 m is connected to the robot.
        def nearby(mask, geometry, *_):
            res, ox, oy, _ = geometry
            r, c = np.indices(mask.shape)
            return mask & (np.hypot(ox+(c+0.5)*res, oy+(r+0.5)*res) <= 0.5)
        goal = self.coop.choose_open_area(explorer, robot, 0.14, None, nearby)
        self.assertIsNotNone(goal)
        self.assertLessEqual(math.dist(goal[:2], robot), 0.5)
        self.assertGreaterEqual(math.dist(goal[:2], robot), 0.35)


if __name__ == '__main__':
    unittest.main()
