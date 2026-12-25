"""Offline fusion tests; source ROS before running unittest discovery."""
import unittest
from types import SimpleNamespace

import numpy as np

from shared_obstacle_manager import SharedObstacleManager


def manager():
    node = object.__new__(SharedObstacleManager)
    node.width = node.height = 15
    node.base_free = np.ones((15, 15), dtype=bool)
    node.base_occupied = np.zeros((15, 15), dtype=bool)
    node.res = 0.05
    node.clearance = 0.10
    node.shared = set()
    node.shared_free = set()
    node.last_evidence_ns = {}
    node.last_occupied_ns = {}
    node.occupied_sources = {}
    node.free_streak = {'robot1': {}, 'robot2': {}}
    node.free_confirmations = 2
    node.max_free_gap_ns = 100
    node.get_logger = lambda: SimpleNamespace(info=lambda *args: None)
    node.report_period = 5.
    node.last_report_time = -float('inf')
    node.report_deleted_ids = set()
    node.report_added_cells = node.report_deleted_cells = 0
    node.report_changes_by_robot = {}
    node.diagnostics = False
    node.input_diagnostics = {}
    node.report_directory = None
    node.map_frame = 'map'
    node.ox = node.oy = 0.
    return node


class FusionTests(unittest.TestCase):
    def test_cross_robot_delete_and_no_deletion_from_absence(self):
        node = manager()
        a = (7, 7)
        node.process_observation('robot1', 10, {a}, set())
        node.process_observation('robot2', 11, set(), set())
        self.assertIn(a, node.shared)
        node.process_observation('robot2', 12, set(), {a})
        self.assertIn(a, node.shared)
        node.process_observation('robot2', 13, set(), {a})
        self.assertNotIn(a, node.shared)
        self.assertIn(a, node.shared_free)
        node.process_observation('robot1', 9, {a}, set())
        self.assertNotIn(a, node.shared)

    def test_free_union_and_occupied_conflict(self):
        node = manager()
        a, b = (3, 3), (8, 8)
        for stamp in (1, 2, 3):
            node.process_observation('robot1', stamp, set(), {a})
            node.process_observation('robot2', stamp, set(), {b})
        self.assertEqual(node.shared_free, {a, b})
        node.process_observation('robot2', 3, {a}, set())
        self.assertIn(a, node.shared)
        self.assertNotIn(a, node.shared_free)
        node.process_observation('robot1', 3, set(), {a})
        self.assertNotIn(a, node.shared_free)

    def test_occupied_resets_free_confirmations(self):
        node = manager()
        a = (7, 7)
        for stamp in (1, 2):
            node.process_observation('robot2', stamp, set(), {a})
        node.process_observation('robot1', 3, {a}, set())
        node.process_observation('robot2', 4, set(), {a})
        self.assertIn(a, node.shared)
        self.assertNotIn(a, node.shared_free)

    def test_unknown_base_is_not_confirmed_free(self):
        node = manager()
        node.base_free[4, 4] = False
        for stamp in (1, 2, 3):
            node.process_observation('robot1', stamp, set(), {(4, 4), (-1, 0)})
        self.assertFalse(node.shared_free)

    def test_safe_region_blocks_obstacles_unknown_and_boundary(self):
        node = manager()
        grid, safe = node.region_arrays()
        self.assertTrue(np.all(grid == -1))
        self.assertTrue(np.all(safe == -1))
        node.shared_free = {(x, y) for x in range(15) for y in range(15)}
        node.base_occupied[7, 7] = True
        node.shared.add((4, 4))
        node.shared_free.remove((10, 10))
        grid, safe = node.region_arrays()
        self.assertEqual(grid[7, 7], 100)
        self.assertEqual(grid[4, 4], 100)
        self.assertEqual(safe[7, 8], 100)
        self.assertEqual(safe[10, 10], -1)
        self.assertEqual(safe[10, 11], 100)
        self.assertEqual(safe[0, 5], 100)
        self.assertEqual(safe[3, 10], 0)


if __name__ == '__main__':
    unittest.main()
