import unittest
from collections import deque
from unittest.mock import patch
from types import SimpleNamespace as NS
import numpy as np
from sensor_msgs.msg import LaserScan
from lidar_filter_real import LidarFilterReal
from temporal_lidar_gate import TemporalLidarGate


class TemporalGateTests(unittest.TestCase):
    def test_tf_delayed_scans_are_processed_in_order_without_blocking(self):
        node = object.__new__(LidarFilterReal)
        node.enable_temporal = True
        node.received_scans = node.temporal_tf_dropped = 0
        node.pending_scans = deque()
        node.temporal_max_pending = 2
        node.temporal_tf_wait = 2.
        node.temporal_fixed_frame = 'odom'
        ready, processed, warnings = set(), [], []
        node.tf_buffer = NS(can_transform=lambda target, source, stamp: stamp.nanoseconds in ready)
        node.scan_callback = lambda msg: processed.append(msg.header.stamp.sec)
        node.get_logger = lambda: NS(warn=lambda *args, **kwargs: warnings.append(args[0]))
        first, second = LaserScan(), LaserScan()
        first.header.frame_id = second.header.frame_id = 'rplidar_link'
        first.header.stamp.sec, second.header.stamp.sec = 1, 2
        with patch('lidar_filter_real.time.monotonic', return_value=0.):
            node.receive_scan(first)
            node.receive_scan(second)
            ready.add(2_000_000_000)
            node.process_pending_scans()
            self.assertEqual(processed, [])
            ready.add(1_000_000_000)
            node.process_pending_scans()
            node.process_pending_scans()
        self.assertEqual(processed, [1, 2])
        self.assertEqual(node.received_scans, 2)
        ready.clear()
        with patch('lidar_filter_real.time.monotonic', return_value=3.):
            node.receive_scan(first)
        with patch('lidar_filter_real.time.monotonic', return_value=5.1):
            node.process_pending_scans()
        self.assertEqual(node.temporal_tf_dropped, 1)
        self.assertEqual(processed, [1, 2])

    def test_stats_distinguish_received_but_waiting_for_tf(self):
        node = object.__new__(LidarFilterReal)
        node.scans = 0
        node.received_scans = 8
        node.temporal_tf_dropped = 0
        node.pending_scans = deque([None])
        warnings = []
        node.get_logger = lambda: NS(warn=warnings.append)
        node.print_stats()
        self.assertIn('Received 8 scans, published 0; pending TF=1', warnings[0])
        self.assertEqual(node.received_scans, 0)

    def test_stationary_surface_requires_time_and_distinct_scans(self):
        gate = TemporalLidarGate(stable_sec=1., min_observations=3, max_gap_sec=.6)
        self.assertEqual(gate.update([(1., 0.)] * 20, 0.), [False] * 20)
        self.assertEqual(gate.update([(1., 0.)], 0.), [False])
        self.assertEqual(gate.update([(1., 0.)], .5), [False])
        self.assertEqual(gate.update([(1., 0.)], 1.), [True])

    def test_moving_points_do_not_inherit_old_stationary_cells(self):
        gate = TemporalLidarGate(stable_sec=1., min_observations=3, max_gap_sec=.6)
        for i in range(12):
            self.assertEqual(gate.update([(i * .2, 0.)], i * .25), [False])
        self.assertEqual(gate.update([], 4.), [])
        self.assertFalse(gate.history)

    def test_gap_and_backwards_clock_reset_confirmation(self):
        gate = TemporalLidarGate(stable_sec=1., min_observations=2, max_gap_sec=2.)
        gate.update([(1., 1.)], 10.)
        self.assertEqual(gate.update([(1., 1.)], 11.), [True])
        self.assertEqual(gate.update([(1., 1.)], 15.), [False])
        self.assertEqual(gate.update([(1., 1.)], 1.), [False])

    def test_robot_motion_uses_fixed_frame_but_does_not_modify_scan(self):
        node = object.__new__(LidarFilterReal)
        node.temporal_gate = TemporalLidarGate(stable_sec=.5, min_observations=2, max_gap_sec=2.)
        node.temporal_fixed_frame = 'odom'
        t = NS(x=0., y=0.)
        transform = NS(transform=NS(rotation=NS(x=0., y=0., z=0., w=1.), translation=t))
        node.tf_buffer = NS(lookup_transform=lambda *args: transform)
        msg = LaserScan()
        msg.header.frame_id = 'rplidar_link'
        msg.header.stamp.sec = 1
        keep = np.array([True])
        self.assertFalse(node.temporal_keep(msg, np.array([2.05]), np.array([0.]), keep)[0])
        msg.header.stamp.sec = 2
        t.x = .2
        self.assertTrue(node.temporal_keep(msg, np.array([1.85]), np.array([0.]), keep)[0])
        self.assertEqual(msg.header.frame_id, 'rplidar_link')


if __name__ == '__main__':
    unittest.main()

class TransientPeopleTests(unittest.TestCase):
    def test_stationary_box_passes_but_passing_cluster_does_not(self):
        gate = TemporalLidarGate(.10, 3.0, 10, .5)
        for i in range(41):
            # A stable box and a passing object moving 15 cm per scan.
            points=[(2.025,.025),(2.035,.035),(4.+.15*i,1.)]
            keep=gate.update(points,i*.1)
            self.assertFalse(keep[2])
            if i<30:self.assertFalse(keep[0])
        self.assertTrue(keep[0])
        self.assertTrue(keep[1])

    def test_transient_return_after_gap_must_wait_again(self):
        gate = TemporalLidarGate(.10, 3.0, 10, .5)
        for i in range(31):keep=gate.update([(1.02,1.02)],i*.1)
        self.assertTrue(keep[0])
        gate.update([],4.)
        self.assertFalse(gate.update([(1.02,1.02)],4.1)[0])
