import unittest
from obstacle_details_exporter import describe_snapshot, terminal_lines


def snapshot(objects):
    return dict(schema_version=1, session_id='abc123', frame_id='map',
                stamp=dict(sec=10, nanosec=0), resolution=.05, clearance_m=.10,
                origin=dict(x=0., y=0.), map_width=20, map_height=20, objects=objects)


class ExporterTests(unittest.TestCase):
    def test_area_is_cell_union_not_bbox_area(self):
        obj = dict(id=1, centroid=dict(x=.25, y=.25), occupied_cells=[[4, 4], [5, 5]],
                   source_robots=['robot1'])
        report = describe_snapshot(snapshot([obj]))
        record = report['objects'][0]
        self.assertAlmostEqual(record['occupied_area_m2'], 2 * .05 ** 2)
        self.assertGreater(record['exclusion_cell_count'], 2)
        self.assertTrue({(4, 4), (5, 5)} <= {tuple(c) for c in record['exclusion_cells']})
        lines = terminal_lines(report)
        self.assertTrue(any('ID=1 centroid=' in line for line in lines))
        self.assertTrue(any('[4,4]=(0.225,0.225)m' in line for line in lines))
        self.assertTrue(any('[5,5]=(0.275,0.275)m' in line for line in lines))
        self.assertFalse(any(' EXCLUSION:' in line for line in lines))
        self.assertTrue(any(' EXCLUSION:' in line for line in terminal_lines(report, True)))
        empty = describe_snapshot(snapshot([]))
        empty['deleted_ids_since_previous_export'] = [1]
        self.assertIn('DELETED_IDS=[1]', terminal_lines(empty))
        self.assertIn('No shared occupied objects.', terminal_lines(empty))

    def test_exclusion_clips_map_boundary_and_rejects_invalid_input(self):
        obj = dict(id=1, occupied_cells=[[0, 0]], centroid=dict(x=.025, y=.025))
        report = describe_snapshot(snapshot([obj]))
        self.assertTrue(all(x >= 0 and y >= 0 for x, y in report['objects'][0]['exclusion_cells']))
        with self.assertRaises(ValueError):
            describe_snapshot(dict(snapshot([]), resolution=0))
        with self.assertRaises(ValueError):
            describe_snapshot(snapshot([dict(obj, occupied_cells=[[-1, 0]])]))


if __name__ == '__main__':
    unittest.main()
