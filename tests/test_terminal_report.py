import unittest
from types import SimpleNamespace
from test_shared_obstacle_manager import manager


class TerminalReportTests(unittest.TestCase):
    def test_compact_summary_aggregates_cell_changes_and_centroid(self):
        node = manager()
        lines = []
        node.get_logger = lambda: SimpleNamespace(info=lines.append)
        node.process_observation('robot1', 1, {(7, 7)}, set())
        self.assertFalse(lines)  # No per-scan INFO spam.
        obj = dict(id=1, centroid=dict(x=.375, y=.375))
        payload = dict(objects=[obj], deleted_ids=[])
        node.report_objects(payload)
        self.assertEqual(lines[0], 'ADD=1 DELETE=0 SHARED_CELLS=1')
        self.assertIn('[robot1] ADD=1 DELETE=0', lines)
        self.assertIn('ID=1 centroid=(0.375, 0.375) m', lines)
        self.assertFalse(any('SAFE_REGION' in line or 'REPORT_FILES' in line for line in lines))
        for stamp in (2, 3, 4):
            node.process_observation('robot2', stamp, set(), {(7, 7)})
        node.report_objects(dict(objects=[], deleted_ids=[1]))
        self.assertEqual(node.report_deleted_ids, {1})
        node.last_report_time = -float('inf')
        node.report_objects(dict(objects=[], deleted_ids=[]))
        self.assertIn('ADD=0 DELETE=1 SHARED_CELLS=0', lines)
        self.assertIn('[robot2] ADD=0 DELETE=1', lines)
        self.assertEqual(lines[-1], 'DELETED_IDS=[1]')

    def test_reobservation_and_old_evidence_are_not_counted_as_add(self):
        node = manager()
        node.process_observation('robot1', 10, {(7, 7)}, set())
        node.process_observation('robot2', 11, {(7, 7)}, set())
        node.process_observation('robot2', 9, {(7, 7)}, set())
        self.assertEqual(node.report_changes_by_robot,
                         {'robot1': {'add': 1, 'delete': 0}})
        node.report_objects(dict(objects=[], deleted_ids=[]))
        self.assertFalse(node.report_changes_by_robot)

    def test_diagnostics_distinguish_uncovered_cells_from_pending_free(self):
        node = manager()
        node.diagnostics = True
        node.process_observation('robot1', 10, {(7, 7)}, set())
        node.process_observation('robot2', 11, set(), {(1, 1)})
        self.assertEqual(node.input_diagnostics['robot2']['shared_free_hits'], 0)
        node.process_observation('robot2', 12, set(), {(7, 7)})
        self.assertEqual(node.input_diagnostics['robot2']['shared_free_hits'], 1)
        self.assertEqual(node.input_diagnostics['robot2']['awaiting_confirmation'], 1)
        node.process_observation('robot2', 13, set(), {(7, 7)})
        self.assertEqual(node.input_diagnostics['robot2']['deleted'], 1)
        node.process_observation('robot2', 14, set(), {(7, 7)})
        self.assertEqual(node.input_diagnostics['robot2']['deleted'], 0)


if __name__ == '__main__':
    unittest.main()
