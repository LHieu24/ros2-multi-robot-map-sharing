import unittest
from types import SimpleNamespace
from unittest.mock import patch

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseArray
from rclpy.serialization import serialize_message
from obstacle_pipeline_split import ObstaclePipeline
from shared_obstacle_manager import SharedObstacleManager


class DeliveryTests(unittest.TestCase):
    def test_five_second_sampling_preserves_pair_timestamp_and_empty_free(self):
        node = object.__new__(ObstaclePipeline)
        node.publish_period = 5.
        node.last_region_publication = 0.
        node.map_frame = node.output_frame = 'map'
        node.map_origin_x = node.map_origin_y = 0.
        node.map_resolution = .05
        occupied, free, markers = [], [], []
        node.occupied_pub = SimpleNamespace(publish=occupied.append)
        node.free_pub = SimpleNamespace(publish=free.append)
        node.publish_markers = lambda *args: markers.append(args)
        with patch('obstacle_pipeline_split.time.monotonic', return_value=4.9):
            self.assertFalse(node.publish_regions_if_due({(0, 0)}, set(), Time(sec=10)))
        self.assertFalse(occupied)
        with patch('obstacle_pipeline_split.time.monotonic', return_value=5.):
            self.assertTrue(node.publish_regions_if_due({(1, 1)}, set(), Time(sec=15)))
        self.assertEqual(occupied[0].header.stamp, free[0].header.stamp)
        self.assertEqual(occupied[0].header.stamp.sec, 15)
        self.assertAlmostEqual(occupied[0].poses[0].position.x, .075)
        self.assertFalse(free[0].poses)
        with patch('obstacle_pipeline_split.time.monotonic', return_value=10.):
            node.publish_regions_if_due(set(), {(2, 2)}, Time(sec=20))
        self.assertFalse(occupied[1].poses)
        self.assertEqual(len(markers), 2)

    def test_raw_callback_deserializes_large_free_region(self):
        node = object.__new__(SharedObstacleManager)
        calls = []
        errors = []
        node.on_region = lambda *args: calls.append(args)
        node.get_logger = lambda: SimpleNamespace(error=lambda *args, **kw: errors.append(args))
        msg = PoseArray()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 123
        for i in range(12000):
            p = Pose()
            p.position.x = float(i) * .05
            p.orientation.w = 1.
            msg.poses.append(p)
        node.on_serialized_region('robot1', 'free', serialize_message(msg))
        self.assertEqual(len(calls[0][2].poses), 12000)
        self.assertEqual(calls[0][2].header.stamp.sec, 123)
        self.assertFalse(errors)
        node.on_serialized_region('robot1', 'free', b'bad')
        self.assertEqual(len(calls), 1)
        self.assertTrue(errors)


if __name__ == '__main__':
    unittest.main()
