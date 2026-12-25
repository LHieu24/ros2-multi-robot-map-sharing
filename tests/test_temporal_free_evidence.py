import copy
import math
import unittest
from types import SimpleNamespace as NS
import numpy as np
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from obstacle_pipeline_split import ObstaclePipeline
from lidar_filter_real import LidarFilterReal
import test_filter_and_clearance as filter_tests


class TemporalFreeEvidenceTests(unittest.TestCase):
    def test_output_frame_cannot_be_relabelled_without_transform(self):
        ObstaclePipeline.validate_output_frame('map', 'map')
        with self.assertRaisesRegex(ValueError, 'does not transform'):
            ObstaclePipeline.validate_output_frame('robot2_map', 'robot1_map')

    def test_actual_ray_covers_crossed_cells_without_widening(self):
        node = self.pipeline()
        # A shallow ray enters two cells in one column. Raster Bresenham
        # picks one, leaving a previously occupied cell unobserved forever.
        ray = node.measured_ray_cells(.55, .55, .95, .65)
        self.assertIn((7, 6), ray)
        self.assertNotIn((7, 6), node.bresenham_cells(5, 5, 9, 6))
        self.assertNotIn((7, 7), ray)
        self.assertEqual(list(reversed(ray)),
                         node.measured_ray_cells(.95, .65, .55, .55))
        self.assertEqual(node.measured_ray_cells(.55, .55, .55, .55), [(5, 5)])

    def test_clear_evidence_survives_ror_and_detection_range_limit(self):
        fixture = filter_tests.FilterEvidenceTests()
        node = fixture.filter_node()
        evidence = []
        node.evidence_pub = NS(publish=evidence.append)
        # Distant background exceeds detection max_range=8, but the sensor
        # really measured it within range_max=12. Invalid returns stay invalid.
        msg = fixture.scan(9.)
        msg.ranges = [9., float('inf'), float('nan'), 13., .05] + [9.] * 6
        node.scan_callback(msg)
        self.assertTrue(all(math.isinf(v) for v in fixture.output[-1].ranges))
        self.assertEqual(evidence[-1].ranges[0], 9.)
        self.assertTrue(all(math.isinf(v) for v in evidence[-1].ranges[1:5]))
        # An isolated finite return fails ROR but must still stop a FREE ray.
        msg.ranges = [float('inf')] * 5 + [1.2] + [float('inf')] * 5
        node.scan_callback(msg)
        self.assertTrue(math.isinf(fixture.output[-1].ranges[5]))
        self.assertAlmostEqual(evidence[-1].ranges[5], 1.2)

    def test_filter_publishes_real_hits_when_temporal_rejects_occupied(self):
        fixture = filter_tests.FilterEvidenceTests()
        node = fixture.filter_node()
        node.enable_temporal = True
        node.temporal_keep = lambda msg, x, y, keep: np.zeros(len(keep), dtype=bool)
        evidence = []
        node.evidence_pub = NS(publish=evidence.append)
        node.scan_callback(fixture.scan(3.))
        self.assertTrue(all(math.isinf(v) for v in fixture.output[-1].ranges))
        self.assertTrue(all(abs(v-3.) < 1e-6 for v in evidence[-1].ranges))
        self.assertTrue(ObstaclePipeline.matching_scan_geometry(fixture.output[-1], evidence[-1]))
        other = copy.deepcopy(evidence[-1])
        other.header.stamp.sec += 1
        self.assertFalse(ObstaclePipeline.matching_scan_geometry(fixture.output[-1], other))

    def pipeline(self):
        node = object.__new__(ObstaclePipeline)
        node.map_frame, node.robot_namespace = 'map', 'robot1'
        node.output_frame = 'map'
        node.map_resolution = .1
        node.map_origin_x = node.map_origin_y = 0.
        node.map_width, node.map_height = 30, 20
        node.base_free_mask = np.ones((20, 30), dtype=bool)
        node.static_mask = np.zeros((20, 30), dtype=bool)
        node.free_safety_margin = .1
        node.cluster_distance, node.min_cluster_points, node.max_beam_gap = .2, 1, 2
        node.diagnose_shared_objects = False
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        tf.transform.translation.x = tf.transform.translation.y = .55
        node.tf_buffer = NS(lookup_transform=lambda *a, **kw: tf)
        node.get_logger = lambda: NS(info=lambda *a, **kw: None, warn=lambda *a, **kw: None)
        self.snapshots = []
        def capture(occupied, free, stamp):
            self.snapshots.append((occupied, free))
            return True
        node.publish_regions_if_due = capture
        return node

    def scan(self, distance):
        msg = LaserScan()
        msg.header.frame_id = 'rplidar_link'
        msg.header.stamp.sec = 10
        msg.range_min, msg.range_max = .1, 8.
        msg.angle_min = msg.angle_max = 0.
        msg.angle_increment = .01
        msg.ranges = [distance]
        return msg

    def test_removed_obstacle_is_free_but_hidden_obstacle_is_not(self):
        node = self.pipeline()
        old_cell = (9, 5)
        occupied = self.scan(.4)
        node.scan_callback(occupied, occupied)
        self.assertIn(old_cell, self.snapshots[-1][0])
        self.assertNotIn(old_cell, self.snapshots[-1][1])
        # Wall exposed after lifting the object: not yet temporally stable,
        # but its real finite measurement proves FREE through the old cell.
        stable = self.scan(float('inf'))
        node.scan_callback(stable, self.scan(1.2))
        self.assertFalse(self.snapshots[-1][0])
        self.assertIn(old_cell, self.snapshots[-1][1])
        # A moving person in front is temporal-rejected, but still occludes.
        node.scan_callback(stable, self.scan(.2))
        self.assertNotIn(old_cell, self.snapshots[-1][1])


if __name__ == '__main__':
    unittest.main()
