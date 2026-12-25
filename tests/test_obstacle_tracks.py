import unittest
from obstacle_tracks import CellTracker


class TrackerTests(unittest.TestCase):
    def test_identity_growth_and_removal(self):
        tracker = CellTracker(.05, (-5.901, -2.959), .10, .3)
        a, b = {(0, 0), (1, 0)}, {(30, 30)}
        tracker.update(a | b)
        ids = list(tracker.tracks)
        self.assertEqual(len(ids), 2)
        tracker.update(a | {(2, 0)} | b)
        self.assertEqual(list(tracker.tracks), ids)
        deleted = tracker.update(b)
        self.assertEqual(deleted, [ids[0]])
        self.assertEqual(list(tracker.tracks), [ids[1]])

    def test_centroid_and_duplicate_cells(self):
        tracker = CellTracker(.05, (0, 0))
        tracker.update({(0, 0), (1, 0)})
        record = tracker.records()[0]
        self.assertAlmostEqual(record['centroid']['x'], .05)
        self.assertAlmostEqual(record['centroid']['y'], .025)
        self.assertEqual(len(record['occupied_cells']), 2)

    def test_merge_and_split_never_duplicate_ids(self):
        tracker = CellTracker(.05, (0, 0), .05, .5)
        tracker.update({(0, 0), (2, 0)})
        deleted = tracker.update({(0, 0), (1, 0), (2, 0)})
        self.assertEqual(len(deleted), 1)
        tracker.update({(0, 0), (2, 0)})
        self.assertEqual(len(tracker.tracks), 2)
        self.assertEqual(len(set(tracker.tracks)), 2)

    def test_deleted_identity_returns_without_restoring_old_cells(self):
        tracker = CellTracker(.05, (0, 0))
        tracker.update({(10, 10), (11, 10)})
        self.assertEqual(tracker.update(set()), [1])
        self.assertFalse(tracker.records())
        tracker.update(set())
        tracker.update({(11, 10)})
        self.assertEqual(set(tracker.tracks), {1})
        self.assertEqual(tracker.tracks[1], {(11, 10)})
        self.assertFalse(tracker.retired)

    def test_new_location_does_not_recycle_retired_id(self):
        tracker = CellTracker(.05, (0, 0))
        tracker.update({(0, 0)})
        tracker.update(set())
        tracker.update({(30, 30)})
        self.assertEqual(set(tracker.tracks), {2})
        tracker.update({(0, 0), (30, 30)})
        self.assertEqual(set(tracker.tracks), {1, 2})

    def test_reuse_smallest_free_id_at_a_different_location(self):
        tracker = CellTracker(.05, (0, 0), reuse_deleted_ids=True)
        a, b, c = {(0,0)}, {(40,0)}, {(80,0)}
        tracker.update(a | b | c)
        self.assertEqual(set(tracker.tracks), {1,2,3})
        self.assertEqual(tracker.update(b | c), [1])
        tracker.update(b | c | {(120,0)})
        self.assertEqual(tracker.tracks[1], {(120,0)})
        self.assertEqual(tracker.tracks[2], b)
        self.assertEqual(tracker.tracks[3], c)
        self.assertFalse(tracker.retired)

    def test_reuse_after_all_deleted_and_multiple_new_objects(self):
        tracker = CellTracker(.05, (0, 0), reuse_deleted_ids=True)
        tracker.update({(0,0), (40,0)})
        self.assertEqual(tracker.update(set()), [1,2])
        tracker.update({(100,0), (140,0), (180,0)})
        self.assertEqual(set(tracker.tracks), {1,2,3})
        self.assertEqual(len(set(tracker.tracks)), len(tracker.tracks))

    def test_partial_view_recovers_id_using_cell_overlap(self):
        tracker = CellTracker(.05, (0, 0))
        tracker.update({(x, 0) for x in range(40)})
        tracker.update(set())
        # Centroid shifts 0.50 m, but half the old cells match exactly.
        tracker.update({(x, 0) for x in range(20, 40)})
        self.assertEqual(set(tracker.tracks), {1})


if __name__ == '__main__':
    unittest.main()
