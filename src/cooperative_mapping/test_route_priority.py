import unittest

import numpy as np

from motion_policy import unsafe_pull_aside, yield_permissions
from route_priority import crossing_cost, remaining_route


class RouteTests(unittest.TestCase):
    def test_crossing_is_costlier_than_non_crossing_but_finite(self):
        costs = crossing_cost(np.array([3., 3.]), np.array([0., -4.0]), (0., 0.),
                              [(1.5, -0.8), (1.5, 1.2)])
        self.assertGreater(costs[0], costs[1]+2)
        self.assertTrue(np.isfinite(costs).all())
        self.assertEqual(costs[1], 0)

    def test_rejects_stale_plan_and_trims_visited_part(self):
        points = [[0., 0.], [1., 0.], [2., 0.]]
        self.assertEqual(remaining_route(points, [1., 0., 0.], [2., 0., 0.]),
                         [[1., 0.],[1., 0.],[2., 0.]])
        self.assertEqual(remaining_route(points, [1., 0., 0.], [-4., 0., 0.]),
                         [[1., 0.],[-4., 0.]])

    def test_pull_aside_needs_the_current_stop_ack(self):
        state = dict(local_kind="yield", local_token="new")
        self.assertEqual(yield_permissions(state, "swarm2"), (None, True, False))
        state["peer_held_for"] = "previous"
        self.assertFalse(yield_permissions(state, "swarm2")[2])
        state["peer_held_for"] = "new"
        self.assertEqual(yield_permissions(state, "swarm2"), (None, True, True))
        state.update(kind="yield", peer_token="other")
        self.assertEqual(yield_permissions(state, "swarm1"), ("other", False, False))
        self.assertEqual(yield_permissions(state, "swarm2"), (None, True, True))

    def test_pull_aside_allows_turn_away_only_above_body_clearance(self):
        local = [0., 0., 0.]
        self.assertFalse(unsafe_pull_aside(local, [.56, 0., 0.], 0., 1.0, .80, .28))
        self.assertTrue(unsafe_pull_aside(local, [.40, 0., 0.], 0., 1.0, .80, .28))
        self.assertTrue(unsafe_pull_aside(local, [.40, 0., 0.], .12, 0., .80, .28))
        self.assertTrue(unsafe_pull_aside(local, [.40, 0., 0.], -.12, .5, .80, .28))
        self.assertFalse(unsafe_pull_aside(local, [.40, 0., 0.], -.12, 0., .80, .28))
        self.assertTrue(unsafe_pull_aside(local, [.32, 0., 0.], -.12, 0., .80, .28))
