import json
import unittest
from types import SimpleNamespace
from std_msgs.msg import Header
from obstacle_tracks import CellTracker
from test_shared_obstacle_manager import manager


class ObjectSnapshotTests(unittest.TestCase):
    def test_snapshot_has_cell_ids_sources_centroid_and_deletion(self):
        node = manager()
        node.tracker = CellTracker(.05, (0., 0.))
        node.session_id = 'test-session'
        node.map_frame = 'map'
        node.ox = node.oy = 0.
        payloads, markers = [], []
        node.objects_pub = SimpleNamespace(publish=payloads.append)
        node.objects_marker_pub = SimpleNamespace(publish=markers.append)
        node.process_observation('robot1', 10, {(3, 3)}, set())
        node.process_observation('robot2', 11, {(3, 3)}, set())
        node.publish_objects(Header(frame_id='map'))
        payload = json.loads(payloads[-1].data)
        record = payload['objects'][0]
        self.assertEqual(record['source_robots'], ['robot1', 'robot2'])
        self.assertEqual(record['cell_ids'], [3 * 15 + 3])
        self.assertEqual(record['last_occupied_stamp_ns'], 11)
        self.assertAlmostEqual(record['centroid']['x'], .175)
        self.assertIn('ID 1', markers[-1].markers[1].text)
        for stamp in (12, 13, 14):
            node.process_observation('robot2', stamp, set(), {(3, 3)})
        node.publish_objects(Header(frame_id='map'))
        payload = json.loads(payloads[-1].data)
        self.assertEqual(payload['objects'], [])
        self.assertEqual(payload['deleted_ids'], [1])
        self.assertEqual(payload['session_id'], 'test-session')


if __name__ == '__main__':
    unittest.main()
