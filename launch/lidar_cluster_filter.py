#!/usr/bin/env python3
import sys
import argparse
import re
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import numpy as np
from scipy.spatial import KDTree
from sklearn.cluster import DBSCAN


class LidarClusterFilter(Node):
    def __init__(self, robot_id=None):
        super().__init__('lidar_cluster_filter')
        
        self.declare_parameter('robot_id', 1)
        self.declare_parameter('robot_prefix', 'robot')
        self.declare_parameter('input_scan_topic', '')
        self.declare_parameter('output_scan_topic', '')
        
        # Giới hạn tầm quét tối đa đồng bộ với SLAM và AMCL (5.0m)
        self.declare_parameter('min_scan_range', 0.18)    # Lọc phản xạ vỏ chính robot (m)
        self.declare_parameter('max_scan_range', 5.00)    # Đồng bộ 5.00m để tránh mù giữa phòng rộng

        # Radius Outlier Removal (ROR) settings
        self.declare_parameter('ror_radius', 0.12)        # Bán kính tìm kiếm cơ sở (m)
        self.declare_parameter('ror_min_neighbors', 2)    # Giữ tường bìa ở góc quét xiên
        
        # Size-filter settings based on DBSCAN clustering
        self.declare_parameter('dbscan_eps', 0.18)        # Khoảng cách ghép cụm DBSCAN cơ sở (m)
        self.declare_parameter('dbscan_min_samples', 2)
        self.declare_parameter('min_cluster_width', 0.15) # Giữ được các góc thùng bìa nhỏ dùng làm mốc AMCL
        
        self.robot_id = int(robot_id if robot_id is not None else self.get_parameter('robot_id').value)
        self.robot_prefix = str(self.get_parameter('robot_prefix').value).strip('/')
        
        self.min_scan_range = float(self.get_parameter('min_scan_range').value)
        self.max_scan_range = float(self.get_parameter('max_scan_range').value)
        self.ror_radius = float(self.get_parameter('ror_radius').value)
        self.ror_min_neighbors = int(self.get_parameter('ror_min_neighbors').value)
        self.dbscan_eps = float(self.get_parameter('dbscan_eps').value)
        self.dbscan_min_samples = int(self.get_parameter('dbscan_min_samples').value)
        self.min_cluster_width = float(self.get_parameter('min_cluster_width').value)
        
        input_topic = str(self.get_parameter('input_scan_topic').value).strip()
        if not input_topic:
            input_topic = f'/{self.robot_prefix}{self.robot_id}/scan'
            
        output_topic = str(self.get_parameter('output_scan_topic').value).strip()
        if not output_topic:
            output_topic = f'/{self.robot_prefix}{self.robot_id}/scan_filtered'
            
        self.scan_sub = self.create_subscription(
            LaserScan,
            input_topic,
            self.scan_callback,
            rclpy.qos.qos_profile_sensor_data
        )
        self.scan_pub = self.create_publisher(
            LaserScan,
            output_topic,
            rclpy.qos.qos_profile_sensor_data
        )
            
        self.get_logger().info(
            f"LiDAR cluster filter node started for {self.robot_prefix}{self.robot_id} "
            f"(range=[{self.min_scan_range:.2f}, {self.max_scan_range:.2f}]m): "
            f"'{input_topic}' -> '{output_topic}'."
        )

    def scan_callback(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        
        eff_min = max(float(msg.range_min), self.min_scan_range)
        eff_max = min(float(msg.range_max), self.max_scan_range)

        # 1. Cắt bỏ hoàn toàn các tia ngoài vùng [eff_min, eff_max]
        valid_mask = np.isfinite(ranges) & (ranges >= eff_min) & (ranges <= eff_max)
        valid_indices = np.where(valid_mask)[0]
        
        if len(valid_indices) == 0:
            out_ranges = np.full(len(ranges), float('inf'))
            self.scan_pub.publish(self._make_filtered_msg(msg, out_ranges, valid_indices, eff_min, eff_max))
            return

        valid_ranges = ranges[valid_indices]
        scan_angles = msg.angle_min + valid_indices * msg.angle_increment
        
        xs = valid_ranges * np.cos(scan_angles)
        ys = valid_ranges * np.sin(scan_angles)
        points = np.column_stack((xs, ys))
        
        # ==========================================
        # STAGE 1: ROR thích ứng theo khoảng cách đo
        # ==========================================
        tree = KDTree(points)
        adaptive_radii = np.maximum(self.ror_radius, 0.06 * valid_ranges)
        nbrs_list = tree.query_ball_point(points, r=adaptive_radii)
        min_required = self.ror_min_neighbors + 1
        inner_keep = np.fromiter(
            (len(nbrs) >= min_required for nbrs in nbrs_list),
            dtype=bool,
            count=len(points)
        )
        
        # ==========================================
        # STAGE 2: SIZE-BASED FILTER (DBSCAN thích ứng khoảng cách)
        # ==========================================
        valid_for_cluster = points[inner_keep]
        ranges_for_cluster = valid_ranges[inner_keep]
        
        if len(valid_for_cluster) > 0:
            # Chuẩn hóa nhẹ tọa độ ở xa (> 2.5m) để DBSCAN không cắt vụn tường ở cự ly 3.0 - 5.0m
            scale_factors = np.maximum(1.0, (0.06 * ranges_for_cluster) / self.ror_radius)
            scaled_points = valid_for_cluster / scale_factors[:, None]

            clustering = DBSCAN(
                eps=self.dbscan_eps, min_samples=self.dbscan_min_samples
            ).fit(scaled_points)
            labels = clustering.labels_
            
            cluster_keep_mask = np.zeros(len(valid_for_cluster), dtype=bool)
            unique_labels = np.unique(labels)
            
            for label in unique_labels:
                if label == -1:
                    continue
                mask = (labels == label)
                cluster_points = valid_for_cluster[mask]
                if len(cluster_points) > 1:
                    ptp = np.ptp(cluster_points, axis=0)
                    width = float(np.hypot(ptp[0], ptp[1]))
                    # Giảm nhẹ ngưỡng bề rộng ở cự ly > 3.5m khi mật độ tia thưa
                    mean_r = float(np.mean(ranges_for_cluster[mask]))
                    eff_min_width = self.min_cluster_width * (0.8 if mean_r > 3.5 else 1.0)
                    if width >= eff_min_width:
                        cluster_keep_mask[mask] = True
                    
            inner_keep[inner_keep] = cluster_keep_mask

        indices_to_keep = valid_indices[inner_keep]

        out_ranges = np.full(len(ranges), float('inf'))
        out_ranges[indices_to_keep] = ranges[indices_to_keep]
        
        filtered_msg = self._make_filtered_msg(msg, out_ranges, indices_to_keep, eff_min, eff_max)
        self.scan_pub.publish(filtered_msg)

    def _make_filtered_msg(self, msg, out_ranges, indices_to_keep, eff_min, eff_max):
        filtered_msg = LaserScan()
        filtered_msg.header = msg.header
        filtered_msg.angle_min = msg.angle_min
        filtered_msg.angle_max = msg.angle_max
        filtered_msg.angle_increment = msg.angle_increment
        filtered_msg.time_increment = msg.time_increment
        filtered_msg.scan_time = msg.scan_time
        filtered_msg.range_min = float(eff_min)
        filtered_msg.range_max = float(eff_max)

        if len(msg.intensities) > 0:
            out_intensities = np.zeros(len(msg.intensities))
            if len(indices_to_keep) > 0:
                out_intensities[indices_to_keep] = np.asarray(msg.intensities)[indices_to_keep]
            filtered_msg.intensities = out_intensities.tolist()

        filtered_msg.ranges = out_ranges.tolist()
        return filtered_msg


def _parse_robot_cli(args=None):
    parser = argparse.ArgumentParser(
        description='Run the LiDAR cluster filter node for one robot')
    parser.add_argument(
        '--robot', required=False, default=None,
        help='Robot name or ID in the form robot1, robot2, ... or 1, 2, ...')
    cli_args = sys.argv[1:] if args is None else list(args)
    parsed, ros_args = parser.parse_known_args(cli_args)
    robot_id = None
    if parsed.robot:
        m = re.fullmatch(r'(?:robot)?([1-9][0-9]*)', parsed.robot)
        if m is None:
            parser.error('--robot must use the form robot1, robot2, ... or 1, 2, ...')
        robot_id = int(m.group(1))
    return robot_id, ros_args


def main(args=None):
    robot_id, ros_args = _parse_robot_cli(args)
    if robot_id is not None:
        ros_args.extend([
            '--ros-args', '-r', f'__node:=lidar_cluster_filter_{robot_id}',
        ])
    rclpy.init(args=ros_args)
    node = LidarClusterFilter(robot_id=robot_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()