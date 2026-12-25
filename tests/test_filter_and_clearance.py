import unittest
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from sensor_msgs.msg import LaserScan
from lidar_filter_real import LidarFilterReal
from obstacle_pipeline_split import ObstaclePipeline


class FilterEvidenceTests(unittest.TestCase):
    def filter_node(self):
        node = object.__new__(LidarFilterReal)
        node.min_range, node.max_range = .1, 8.
        node.min_angle_rad, node.max_angle_rad = -3.141593, 0.
        node.enable_median = False
        node.enable_temporal = False
        node.total_temporal_rejected = 0
        node.ror_radius, node.ror_min_neighbors, node.ror_search_window = .12, 2, 5
        node.scans = node.total_input = node.total_valid = 0
        node.total_output = node.total_median_rejected = 0
        self.output = []
        node.pub = SimpleNamespace(publish=self.output.append)
        node.evidence_pub = SimpleNamespace(publish=lambda msg: None)
        return node

    def scan(self, distance):
        msg = LaserScan()
        msg.header.frame_id = 'rplidar_link'
        msg.header.stamp = Time(sec=10)
        msg.angle_min, msg.angle_increment, msg.angle_max = -.1, .01, 0.
        msg.range_min, msg.range_max = .1, 12.
        msg.ranges = [float(distance)] * 11
        return msg

    def test_new_scan_cannot_replay_removed_near_obstacle(self):
        node = self.filter_node()
        node.scan_callback(self.scan(1.))
        node.scan_callback(self.scan(3.))
        self.assertTrue(all(abs(v - 3.) < 1e-6 for v in self.output[-1].ranges))
        self.assertEqual(self.output[-1].header.frame_id, 'rplidar_link')
        self.assertEqual(self.output[-1].header.stamp.sec, 10)

    def test_clear_check_reports_exact_overlaps_not_just_centroid(self):
        node = object.__new__(ObstaclePipeline)
        lines = []
        node.get_logger = lambda: SimpleNamespace(info=lines.append)
        node.robot_namespace = 'robot2'
        node.shared_snapshot_received_at = 0.
        node.shared_object_cells = {1: {(1, 1), (2, 1), (3, 1)}}
        node.is_static_mask_cell = lambda *args: False
        node.is_known_free_base_cell = lambda *args: True
        node.log_clearance_evidence({(1, 1)}, {(2, 1)}, {(1, 1)})
        self.assertIn('ID=1 cells=3 free=1 occupied=1', lines[-1])
        self.assertIn('near_measured_hit=1', lines[-1])
        self.assertIn('not_observed=1', lines[-1])


if __name__ == '__main__':
    unittest.main()
