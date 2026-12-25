#!/usr/bin/env python3
"""ROS 2 LaserScan filter: range/FOV -> optional median -> ROR -> temporal gate.

The range gate is inspired by the configurable laser range limits used in
SLAM workflows; median and ROR are separate, optional preprocessing choices.
"""
import math
import time
import copy
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from temporal_lidar_gate import TemporalLidarGate


class LidarFilterReal(Node):
    def __init__(self):
        super().__init__('lidar_filter_real', cli_args=[
            '--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        defaults = {
            'min_angle_deg': -180.0,
            'max_angle_deg': 0.0,
            'min_range': 0.10,
            'max_range': 5.0,
            'ror_radius': 0.12,
            'ror_min_neighbors': 2,
            'ror_search_window': 5,
            'enable_median': False,
            'median_window': 3,
            'median_max_deviation': 0.08,
            'log_stats': True,
            'stats_period_sec': 5.0,
            'enable_temporal': True,
            'temporal_fixed_frame': 'odom',
            'temporal_cell_size': 0.10,
            'temporal_stable_sec': 3.0,
            'temporal_min_observations': 10,
            'temporal_max_gap_sec': 0.5,
            'temporal_tf_wait_sec': 2.0,
            'temporal_max_pending_scans': 50,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        p = lambda name: self.get_parameter(name).value
        self.min_angle_deg = float(p('min_angle_deg'))
        self.max_angle_deg = float(p('max_angle_deg'))
        self.min_range = float(p('min_range'))
        self.max_range = float(p('max_range'))
        self.ror_radius = float(p('ror_radius'))
        self.ror_min_neighbors = int(p('ror_min_neighbors'))
        self.ror_search_window = int(p('ror_search_window'))
        self.enable_median = bool(p('enable_median'))
        self.median_window = int(p('median_window'))
        self.median_max_deviation = float(p('median_max_deviation'))
        self.log_stats = bool(p('log_stats'))
        self.stats_period_sec = float(p('stats_period_sec'))
        self.enable_temporal = bool(p('enable_temporal'))
        self.temporal_fixed_frame = str(p('temporal_fixed_frame'))
        self.temporal_tf_dropped = 0
        self.total_temporal_rejected = 0
        self.received_scans = 0
        self.pending_scans = deque()
        self.temporal_tf_wait = float(p('temporal_tf_wait_sec'))
        self.temporal_max_pending = int(p('temporal_max_pending_scans'))
        if not math.isfinite(self.temporal_tf_wait) or self.temporal_tf_wait <= 0 or self.temporal_max_pending < 1:
            raise ValueError('temporal_tf_wait_sec > 0 and temporal_max_pending_scans >= 1 required')
        if self.enable_temporal:
            import tf2_ros
            if not self.temporal_fixed_frame:
                raise ValueError('temporal_fixed_frame must be nonempty')
            self.temporal_gate = TemporalLidarGate(
                float(p('temporal_cell_size')), float(p('temporal_stable_sec')),
                int(p('temporal_min_observations')), float(p('temporal_max_gap_sec')))
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if not (-360 <= self.min_angle_deg <= self.max_angle_deg <= 360):
            raise ValueError('Invalid FOV angle limits')
        if not (0 <= self.min_range < self.max_range):
            raise ValueError('min_range must be >= 0 and less than max_range')
        if self.ror_radius <= 0 or self.ror_min_neighbors < 0 or self.ror_search_window < 0:
            raise ValueError('Invalid ROR parameters')
        if self.median_window < 3 or self.median_window % 2 != 1:
            raise ValueError('median_window must be odd and >= 3')
        if self.median_max_deviation < 0 or self.stats_period_sec <= 0:
            raise ValueError('Invalid median/statistics parameters')
        self.min_angle_rad = math.radians(self.min_angle_deg)
        self.max_angle_rad = math.radians(self.max_angle_deg)
        self.sub = self.create_subscription(LaserScan, 'scan', self.receive_scan,
                                            qos_profile_sensor_data)
        if self.enable_temporal:
            self.tf_retry_timer = self.create_timer(.05, self.process_pending_scans)
        self.pub = self.create_publisher(LaserScan, 'scan_filter', qos_profile_sensor_data)
        self.evidence_pub = self.create_publisher(LaserScan, 'scan_filter_clear', qos_profile_sensor_data)
        self.scans = 0
        self.total_input = 0
        self.total_valid = 0
        self.total_output = 0
        self.total_median_rejected = 0
        if self.log_stats:
            self.timer = self.create_timer(self.stats_period_sec, self.print_stats)
        self.get_logger().info(
            f'Input=scan Output=scan_filter FOV=[{self.min_angle_deg},{self.max_angle_deg}] deg '
            f'range=[{self.min_range},{self.max_range}]m ROR=({self.ror_radius}m, '
            f'{self.ror_min_neighbors} neighbors, window {self.ror_search_window}) '
            f'median={self.enable_median} (window={self.median_window}, '
            f'max_deviation={self.median_max_deviation}m) '
            f'temporal={self.enable_temporal} fixed_frame={self.temporal_fixed_frame} '
            f'stable_sec={p("temporal_stable_sec")} observations={p("temporal_min_observations")}')

    def receive_scan(self, msg):
        self.received_scans += 1
        if not self.enable_temporal:
            self.scan_callback(msg)
            return
        if len(self.pending_scans) >= self.temporal_max_pending:
            self.pending_scans.popleft()
            self.temporal_tf_dropped += 1
            self.get_logger().warn('Temporal TF queue full; dropped oldest scan', throttle_duration_sec=5.)
        self.pending_scans.append((time.monotonic(), msg))

    def process_pending_scans(self):
        # Do not wait inside the scan callback: the executor must keep receiving TF.
        while self.pending_scans:
            arrival, msg = self.pending_scans[0]
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            if self.tf_buffer.can_transform(self.temporal_fixed_frame, msg.header.frame_id, stamp):
                self.pending_scans.popleft()
                self.scan_callback(msg)
                return
            if time.monotonic() - arrival < self.temporal_tf_wait:
                return
            self.pending_scans.popleft()
            self.temporal_tf_dropped += 1
            self.get_logger().warn(
                f'Dropped scan after {self.temporal_tf_wait:.1f}s waiting for '
                f'TF {msg.header.frame_id} -> {self.temporal_fixed_frame} at scan time',
                throttle_duration_sec=5.)

    def temporal_keep(self, msg, x, y, keep):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.temporal_fixed_frame, msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp))
        except Exception as exc:
            self.temporal_tf_dropped += 1
            self.get_logger().warn(
                f'Temporal filter waiting for TF {msg.header.frame_id} -> '
                f'{self.temporal_fixed_frame} at scan time: {exc}', throttle_duration_sec=5.)
            return None
        q, t = transform.transform.rotation, transform.transform.translation
        indices = np.flatnonzero(keep)
        # Project measured endpoints into the fixed frame. Output measurements
        # themselves stay unchanged in the original scan frame and timestamp.
        px = (1 - 2*(q.y*q.y + q.z*q.z))*x[indices] + 2*(q.x*q.y-q.z*q.w)*y[indices] + t.x
        py = 2*(q.x*q.y+q.z*q.w)*x[indices] + (1-2*(q.x*q.x+q.z*q.z))*y[indices] + t.y
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        stable = self.temporal_gate.update(list(zip(px, py)), stamp)
        result = np.zeros(len(keep), dtype=bool)
        result[indices] = stable
        return result

    def spatial_median_gate(self, ranges, valid):
        """Reject isolated spikes; never synthesize ranges or bridge invalid beams."""
        keep = valid.copy()
        half = self.median_window // 2
        for i in np.flatnonzero(valid):
            lo = max(0, i - half)
            hi = min(len(ranges), i + half + 1)
            # Need at least 3 valid nearby beams to make a meaningful decision.
            neighborhood = ranges[lo:hi][valid[lo:hi]]
            if neighborhood.size < 3:
                continue
            median = float(np.median(neighborhood))
            if abs(float(ranges[i]) - median) > self.median_max_deviation:
                keep[i] = False
        return keep

    def scan_callback(self, msg):
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        n = ranges.size
        if n == 0:
            return
        angles = msg.angle_min + np.arange(n) * msg.angle_increment
        # Clearing needs actual returns even when a distant wall is too sparse
        # for ROR or lies beyond the occupied-detection range (max_range).
        # Never turn invalid/no-return beams into measurements of free space.
        evidence_keep = (np.isfinite(ranges) &
                         (ranges >= max(msg.range_min, self.min_range)) &
                         (ranges <= msg.range_max) &
                         (angles >= self.min_angle_rad) &
                         (angles <= self.max_angle_rad))
        valid = (np.isfinite(ranges) &
                 (ranges >= max(msg.range_min, self.min_range)) &
                 (ranges <= min(msg.range_max, self.max_range)) &
                 (angles >= self.min_angle_rad) &
                 (angles <= self.max_angle_rad))
        valid_count = int(np.count_nonzero(valid))
        median_rejected = 0
        if self.enable_median:
            median_valid = self.spatial_median_gate(ranges, valid)
            median_rejected = int(np.count_nonzero(valid & ~median_valid))
            valid = median_valid
        # Invalid beams never participate in neighbor tests.
        finite_ranges = np.where(np.isfinite(ranges), ranges, 0.)
        x = finite_ranges * np.cos(angles)
        y = finite_ranges * np.sin(angles)
        keep = np.zeros(n, dtype=bool)
        radius2 = self.ror_radius ** 2
        for i in np.flatnonzero(valid):
            count = 0
            start = max(0, i - self.ror_search_window)
            stop = min(n, i + self.ror_search_window + 1)
            for j in range(start, stop):
                if i == j or not valid[j]:
                    continue
                dx, dy = x[j] - x[i], y[j] - y[i]
                if dx * dx + dy * dy <= radius2:
                    count += 1
                    if count >= self.ror_min_neighbors:
                        break
            keep[i] = count >= self.ror_min_neighbors
        temporal_rejected = 0
        if self.enable_temporal:
            stable = self.temporal_keep(msg, x, y, keep)
            if stable is None:
                return  # Unknown TF must not be treated as clear space.
            temporal_rejected = int(np.count_nonzero(keep & ~stable))
            keep = stable
        filtered = np.full(n, np.inf, dtype=np.float64)
        filtered[keep] = ranges[keep]
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = filtered.tolist()
        out.intensities = []
        evidence = copy.deepcopy(out)
        spatial_ranges = np.full(n, np.inf, dtype=np.float64)
        spatial_ranges[evidence_keep] = ranges[evidence_keep]
        evidence.ranges = spatial_ranges.tolist()
        # Unmodified finite measurements for FREE/occlusion reasoning, before
        # median/ROR/temporal. Even rejected near hits still block clearing.
        self.evidence_pub.publish(evidence)
        self.pub.publish(out)
        self.scans += 1
        self.total_input += n
        self.total_valid += valid_count
        self.total_output += int(np.count_nonzero(keep))
        self.total_median_rejected += median_rejected
        self.total_temporal_rejected += temporal_rejected

    def print_stats(self):
        if not self.scans:
            if self.received_scans:
                self.get_logger().warn(
                    f'Received {self.received_scans} scans, published 0; '
                    f'pending TF={len(self.pending_scans)}, TF dropped={self.temporal_tf_dropped}')
            else:
                self.get_logger().warn(
                    f'No new LaserScan received during statistics period; pending TF={len(self.pending_scans)}')
            self.received_scans = self.temporal_tf_dropped = 0
            return
        self.get_logger().info(
            f'Received {self.received_scans}, published {self.scans} scans; pending TF={len(self.pending_scans)}; '
            f'input beams={self.total_input}, '
            f'valid after range/FOV={self.total_valid}, '
            f'median rejected={self.total_median_rejected}, '
            f'final output={self.total_output}, '
            f'temporal rejected={self.total_temporal_rejected}, '
            f'temporal TF dropped={self.temporal_tf_dropped}')
        self.scans = self.total_input = self.total_valid = 0
        self.total_output = self.total_median_rejected = 0
        self.total_temporal_rejected = self.temporal_tf_dropped = 0
        self.received_scans = 0


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LidarFilterReal()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
