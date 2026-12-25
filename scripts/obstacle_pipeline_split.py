#!/usr/bin/env python3

import math
import os
import time
import json
from collections import deque
import yaml
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PointStamped, Point, Pose, PoseArray
from visualization_msgs.msg import Marker, MarkerArray

from PIL import Image

import tf2_ros
from tf2_geometry_msgs import do_transform_point


class ObstaclePipeline(Node):
    """
    Pipeline dùng chung cho robot1 / robot2 / robot3.

    Input:
        /<namespace>/scan_filter

    Output:
        /<namespace>/occupied_region
        /<namespace>/free_region
        /<namespace>/obstacle_pipeline_markers

    Luật cập nhật:
        - occupied mới            -> ADD
        - occupied đã tồn tại     -> KEEP
        - không được quét tới     -> KEEP
        - cell cũ được ray đi qua -> DELETE

    Không dùng last_seen và không dùng TTL.
    """

    def __init__(self):
        super().__init__('obstacle_pipeline')

        # ============================================================
        # 1. PARAMETERS
        # ============================================================

        # KHÔNG hard-code robot1.
        # Khi chạy:
        #   -p namespace:=robot1
        # hoặc:
        #   -p namespace:=robot2
        self.declare_parameter('namespace', '')
        # Fail explicitly on old CLI commands rather than silently using the
        # wrong map coordinates after removing the mother/child affine adapter.
        self.declare_parameter('affine_config', '')
        self.declare_parameter('output_frame', '')
        config = str(self.get_parameter('affine_config').value)
        if config:
            raise ValueError('affine_config is obsolete. This pipeline emits observations in its own map; '
                             'multi-map shared integration must use verified SE(2) relations.')
        self.output_frame = str(self.get_parameter('output_frame').value)

        self.declare_parameter(
            'map_yaml',
            ''  # Empty selects maps/map_<namespace>.yaml, matching localization.
        )

        self.declare_parameter(
            'map_frame',
            'map'
        )

        self.declare_parameter(
            'static_margin',
            0.15
        )

        self.declare_parameter(
            'cluster_distance',
            0.20
        )

        self.declare_parameter(
            'min_cluster_points',
            8
        )

        # Clustering: so tia toi da duoc bo qua giua hai diem lien tiep.
        self.declare_parameter('max_beam_gap', 2)

        # Khong phat FREE gan diem hit (met).
        self.declare_parameter('free_safety_margin', 0.10)
        self.declare_parameter('tf_wait_timeout_sec', 5.0)
        self.declare_parameter('max_pending_scans', 100)
        self.declare_parameter('publish_period_sec', 5.0)
        self.declare_parameter('diagnose_shared_objects', False)
        self.declare_parameter('use_clear_scan', True)

        # ============================================================
        # 2. READ PARAMETERS
        # ============================================================

        self.robot_namespace = str(
            self.get_parameter('namespace').value
        ).strip('/')

        map_yaml = str(self.get_parameter('map_yaml').value)
        if not map_yaml:
            if not self.robot_namespace or '/' in self.robot_namespace:
                raise ValueError('Set namespace:=robotN for its own map, or provide map_yaml explicitly')
            map_yaml = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                    'maps', f'map_{self.robot_namespace}.yaml')
        self.map_yaml_path = os.path.expanduser(map_yaml)

        self.map_frame = str(
            self.get_parameter('map_frame').value
        )

        self.output_frame = self.output_frame or self.map_frame
        self.validate_output_frame(self.map_frame, self.output_frame)

        self.static_margin = float(
            self.get_parameter('static_margin').value
        )

        self.cluster_distance = float(
            self.get_parameter('cluster_distance').value
        )

        self.min_cluster_points = int(
            self.get_parameter('min_cluster_points').value
        )

        self.max_beam_gap = int(self.get_parameter('max_beam_gap').value)
        self.free_safety_margin = float(self.get_parameter('free_safety_margin').value)
        self.tf_wait_timeout = float(self.get_parameter('tf_wait_timeout_sec').value)
        self.max_pending_scans = int(self.get_parameter('max_pending_scans').value)
        if not math.isfinite(self.tf_wait_timeout) or self.tf_wait_timeout <= 0 or self.max_pending_scans < 1:
            raise ValueError('tf_wait_timeout_sec > 0 and max_pending_scans >= 1 required')
        self.pending_scans = deque()
        self.use_clear_scan = bool(self.get_parameter('use_clear_scan').value)
        self.clear_scans = {}
        self.publish_period = float(self.get_parameter('publish_period_sec').value)
        if not math.isfinite(self.publish_period) or self.publish_period <= 0:
            raise ValueError('publish_period_sec must be finite and positive')
        self.last_region_publication = time.monotonic()
        if self.max_beam_gap < 1 or self.free_safety_margin < 0:
            raise ValueError('max_beam_gap >= 1 and free_safety_margin >= 0 required')

        # ============================================================
        # 3. TOPICS
        # ============================================================

        self.scan_topic = self.make_topic('scan_filter')
        self.occupied_region_topic = self.make_topic('occupied_region')
        self.free_region_topic = self.make_topic('free_region')
        self.marker_topic = self.make_topic('obstacle_pipeline_markers')

        # ============================================================
        # 4. MAP
        # ============================================================

        self.load_map()

        # ============================================================
        # 5. TF
        # ============================================================

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )

        # ============================================================
        # 6. ROS
        # ============================================================

        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.enqueue_scan,
            qos_profile_sensor_data
        )
        if self.use_clear_scan:
            self.clear_scan_sub = self.create_subscription(
                LaserScan, self.make_topic('scan_filter_clear'), self.receive_clear_scan,
                qos_profile_sensor_data)
        self.tf_retry_timer = self.create_timer(0.05, self.process_pending_scans)

        self.occupied_pub = self.create_publisher(
            PoseArray,
            self.occupied_region_topic,
            3
        )

        self.free_pub = self.create_publisher(
            PoseArray,
            self.free_region_topic,
            3
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            self.marker_topic,
            10
        )
        self.shared_object_cells = {}
        self.shared_snapshot_received_at = None
        self.diagnose_shared_objects = bool(self.get_parameter('diagnose_shared_objects').value)
        if self.diagnose_shared_objects:
            self.shared_objects_sub = self.create_subscription(
                String, '/shared_obstacle_objects', self.receive_shared_objects,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL), raw=True)

        # ============================================================
        # INFO
        # ============================================================

        self.get_logger().info(
            f'Region publication period: {self.publish_period:.1f}s; '
            'one latest-scan occupied/FREE pair, original scan timestamp')
        self.get_logger().info(
            f'FREE evidence: {self.make_topic("scan_filter_clear") if self.use_clear_scan else self.scan_topic}; '
            f'exact scan pairing={self.use_clear_scan}')
        self.get_logger().info(
            '===================================================='
        )
        self.get_logger().info(
            '        OBSTACLE PIPELINE - GENERIC NAMESPACE'
        )
        self.get_logger().info(
            '===================================================='
        )
        self.get_logger().info(
            f'Namespace          : "{self.robot_namespace}"'
        )
        self.get_logger().info(
            f'Input              : {self.scan_topic}'
        )
        self.get_logger().info(
            f'Occupied region    : {self.occupied_region_topic}'
        )
        self.get_logger().info(
            f'Free region        : {self.free_region_topic}'
        )
        self.get_logger().info(
            f'Debug markers      : {self.marker_topic}'
        )
        self.get_logger().info(
            f'Map                : {self.map_yaml_path}'
        )
        self.get_logger().info(
            f'Map frame          : {self.map_frame}'
        )
        self.get_logger().info(
            f'Map size           : {self.map_width} x {self.map_height}'
        )
        self.get_logger().info(
            f'Resolution         : {self.map_resolution:.3f} m/cell'
        )
        self.get_logger().info(
            f'Origin             : ({self.map_origin_x:.3f}, '
            f'{self.map_origin_y:.3f})'
        )
        self.get_logger().info(
            f'Static margin      : {self.static_margin:.3f} m'
        )
        self.get_logger().info(
            f'Cluster distance   : {self.cluster_distance:.3f} m'
        )
        self.get_logger().info(
            f'Min cluster points : {self.min_cluster_points}'
        )
        self.get_logger().info(
            f'Max beam gap       : {self.max_beam_gap}'
        )
        self.get_logger().info(
            f'FREE safety margin : {self.free_safety_margin:.3f} m'
        )
        self.get_logger().info(
            'CYAN   = free cells confirmed by finite LiDAR rays'
        )
        self.get_logger().info(
            'PURPLE = occupied cells in CURRENT scan'
        )
        self.get_logger().info(
            '===================================================='
        )

    # ================================================================
    # NAMESPACE
    # ================================================================

    def make_topic(self, name):
        if self.robot_namespace:
            return f'/{self.robot_namespace}/{name}'
        return f'/{name}'

    @staticmethod
    def validate_output_frame(map_frame, output_frame):
        if output_frame != map_frame:
            raise ValueError('Changing output_frame does not transform coordinates. '
                             'Use the same map_frame until the SE(2) shared adapter is connected.')

    # ================================================================
    # LOAD MAP
    # ================================================================

    def load_map(self):

        if not os.path.isfile(self.map_yaml_path):
            raise RuntimeError(
                f'Cannot find map YAML: {self.map_yaml_path}'
            )

        with open(
            self.map_yaml_path,
            'r',
            encoding='utf-8'
        ) as f:
            info = yaml.safe_load(f)

        self.map_resolution = float(info['resolution'])
        if not math.isfinite(self.map_resolution) or self.map_resolution <= 0:
            raise ValueError('Map resolution must be finite and positive')
        if str(info.get('mode', 'trinary')).lower() != 'trinary':
            raise ValueError('Only trinary map mode is supported')

        origin = info['origin']
        self.map_origin_x = float(origin[0])
        self.map_origin_y = float(origin[1])
        self.map_origin_yaw = float(origin[2])
        if not all(math.isfinite(v) for v in
                   (self.map_origin_x, self.map_origin_y, self.map_origin_yaw)):
            raise ValueError('Map origin must be finite')

        # Code hiện tại giống pipeline đã test của bạn:
        # map origin yaw phải bằng 0.
        if abs(self.map_origin_yaw) > 1e-6:
            raise RuntimeError(
                'Current obstacle_pipeline.py assumes map origin yaw = 0.'
            )

        self.negate = int(info.get('negate', 0))
        self.occupied_thresh = float(
            info.get('occupied_thresh', 0.65)
        )
        self.free_thresh = float(
            info.get('free_thresh', 0.196)
        )

        image_path = str(info['image'])

        if not os.path.isabs(image_path):
            image_path = os.path.join(
                os.path.dirname(self.map_yaml_path),
                image_path
            )

        image_path = os.path.expanduser(image_path)

        if not os.path.isfile(image_path):
            raise RuntimeError(
                f'Cannot find map image: {image_path}'
            )

        image = Image.open(image_path).convert('L')

        self.map_image = np.asarray(
            image,
            dtype=np.uint8
        )

        self.map_height, self.map_width = self.map_image.shape

        normalized = (
            self.map_image.astype(np.float32) / 255.0
        )

        if self.negate == 0:
            occupancy_probability = 1.0 - normalized
        else:
            occupancy_probability = normalized

        # Base-map classifications.
        self.base_static_occupied = (
            occupancy_probability > self.occupied_thresh
        )

        # PGM/image free mask.
        self.base_free_mask = (
            occupancy_probability < self.free_thresh
        )

        # Expand static obstacles using the same logic as safe_region.py.
        margin_cells = int(
            math.ceil(
                self.static_margin / self.map_resolution
            )
        )

        expanded = self.base_static_occupied.copy()

        if margin_cells > 0:
            occupied_y, occupied_x = np.where(
                self.base_static_occupied
            )

            for dy in range(
                -margin_cells,
                margin_cells + 1
            ):
                for dx in range(
                    -margin_cells,
                    margin_cells + 1
                ):
                    if (
                        dx * dx + dy * dy
                        > margin_cells * margin_cells
                    ):
                        continue

                    nx = occupied_x + dx
                    ny = occupied_y + dy

                    valid = (
                        (nx >= 0)
                        & (nx < self.map_width)
                        & (ny >= 0)
                        & (ny < self.map_height)
                    )

                    expanded[
                        ny[valid],
                        nx[valid]
                    ] = True

        self.static_mask = expanded

    # ================================================================
    # MAP CONVERSION
    # ================================================================

    def world_to_grid(self, x, y):

        mx = int(math.floor(
            (x - self.map_origin_x)
            / self.map_resolution
        ))

        my = int(math.floor(
            (y - self.map_origin_y)
            / self.map_resolution
        ))

        if not self.grid_inside(mx, my):
            return None

        return mx, my

    def grid_inside(self, mx, my):
        return (
            0 <= mx < self.map_width
            and
            0 <= my < self.map_height
        )

    def grid_to_image(self, mx, my):
        image_y = self.map_height - 1 - my
        return mx, image_y

    def cell_center(self, mx, my):
        x = (
            self.map_origin_x
            + (mx + 0.5) * self.map_resolution
        )

        y = (
            self.map_origin_y
            + (my + 0.5) * self.map_resolution
        )

        return x, y

    def is_static_mask_cell(self, mx, my):

        if not self.grid_inside(mx, my):
            return False

        ix, iy = self.grid_to_image(mx, my)
        return bool(self.static_mask[iy, ix])

    def is_known_free_base_cell(self, mx, my):

        if not self.grid_inside(mx, my):
            return False

        ix, iy = self.grid_to_image(mx, my)
        return bool(self.base_free_mask[iy, ix])

    # ================================================================
    # BRESENHAM GRID TRAVERSAL
    # ================================================================

    @staticmethod
    def bresenham_cells(x0, y0, x1, y1):
        """
        Trả về tất cả grid cells từ start tới end, bao gồm cả 2 đầu.
        """

        cells = []

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)

        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        err = dx - dy

        x = x0
        y = y0

        while True:

            cells.append((x, y))

            if x == x1 and y == y1:
                break

            e2 = 2 * err

            if e2 > -dy:
                err -= dy
                x += sx

            if e2 < dx:
                err += dx
                y += sy

        return cells

    # ================================================================
    # CLUSTERING
    # ================================================================

    def measured_ray_cells(self, x0, y0, x1, y1):
        """Traverse every cell entered by the actual measured segment.

        Bresenham chooses raster pixels approximating a line between cell
        indices; it can miss cells crossed by the real sub-cell sensor ray.
        Grid traversal preserves the measured origin/endpoint, without
        widening rays or filling gaps between separate measurements.
        """
        u0 = (x0 - self.map_origin_x) / self.map_resolution
        v0 = (y0 - self.map_origin_y) / self.map_resolution
        u1 = (x1 - self.map_origin_x) / self.map_resolution
        v1 = (y1 - self.map_origin_y) / self.map_resolution
        cx, cy = math.floor(u0), math.floor(v0)
        ex, ey = math.floor(u1), math.floor(v1)
        du, dv = u1 - u0, v1 - v0
        sx, sy = (1 if du > 0 else -1), (1 if dv > 0 else -1)
        tx = ((cx + 1 - u0) / du if du > 0 else
              (cx - u0) / du if du < 0 else math.inf)
        ty = ((cy + 1 - v0) / dv if dv > 0 else
              (cy - v0) / dv if dv < 0 else math.inf)
        dx = 1 / abs(du) if du else math.inf
        dy = 1 / abs(dv) if dv else math.inf
        cells = [(cx, cy)]
        for _ in range(abs(ex - cx) + abs(ey - cy)):
            if (cx, cy) == (ex, ey):
                break
            if tx < ty:
                cx += sx
                tx += dx
            elif ty < tx:
                cy += sy
                ty += dy
            else:
                cx += sx
                cy += sy
                tx += dx
                ty += dy
            cells.append((cx, cy))
        return cells

    def cluster_points(self, points):

        if len(points) == 0:
            return []

        clusters = []
        current_cluster = [points[0]]

        threshold_sq = self.cluster_distance ** 2

        for i in range(1, len(points)):

            previous = points[i - 1]
            current = points[i]

            dx = current[1] - previous[1]
            dy = current[2] - previous[2]

            distance_sq = dx * dx + dy * dy

            beam_gap = current[0] - previous[0]

            if 0 < beam_gap <= self.max_beam_gap and distance_sq <= threshold_sq:
                current_cluster.append(current)
            else:
                if (
                    len(current_cluster)
                    >= self.min_cluster_points
                ):
                    clusters.append(current_cluster)

                current_cluster = [current]

        if (
            len(current_cluster)
            >= self.min_cluster_points
        ):
            clusters.append(current_cluster)

        return clusters

    # ================================================================
    # POSE ARRAY
    # ================================================================

    def publish_regions_if_due(self, occupied_cells, free_cells, stamp):
        now = time.monotonic()
        if now - self.last_region_publication < self.publish_period:
            return False
        # Never union old occupied with newer FREE under a fabricated timestamp.
        # Both messages always describe one and the same processed scan.
        self.occupied_pub.publish(self.cells_to_pose_array(occupied_cells, stamp))
        self.free_pub.publish(self.cells_to_pose_array(free_cells, stamp))
        self.publish_markers(free_cells, occupied_cells, stamp)
        self.last_region_publication = now
        return True

    def receive_shared_objects(self, data):
        try:
            payload = json.loads(deserialize_message(data, String).data)
            if (payload['frame_id'] != self.output_frame or
                abs(float(payload['resolution']) - self.map_resolution) > 1e-9 or
                abs(float(payload['origin']['x']) - self.map_origin_x) > 1e-9 or
                abs(float(payload['origin']['y']) - self.map_origin_y) > 1e-9 or
                payload['map_width'] != self.map_width or payload['map_height'] != self.map_height):
                raise ValueError('Shared snapshot uses a different map/frame')
            objects = {}
            for obj in payload['objects']:
                cells = {tuple(c) for c in obj['occupied_cells']}
                if any(len(c) != 2 or not all(isinstance(v, int) for v in c) or
                       not self.grid_inside(*c) for c in cells):
                    raise ValueError('Invalid shared cell')
                objects[int(obj['id'])] = cells
            self.shared_object_cells = objects
            self.shared_snapshot_received_at = time.monotonic()
        except Exception as exc:
            self.get_logger().warn(f'Cannot inspect shared objects: {exc}', throttle_duration_sec=5.)

    def log_clearance_evidence(self, occupied, free, protected):
        if self.shared_snapshot_received_at is None:
            self.get_logger().info('CLEAR_CHECK waiting for shared object snapshot')
            return
        age = max(0., time.monotonic() - self.shared_snapshot_received_at)
        for object_id, cells in sorted(self.shared_object_cells.items()):
            static = {c for c in cells if self.is_static_mask_cell(*c)}
            unknown = {c for c in cells if not self.is_known_free_base_cell(*c)}
            covered = free | occupied | protected | static | unknown
            self.get_logger().info(
                f'CLEAR_CHECK robot={self.robot_namespace} ID={object_id} cells={len(cells)} '
                f'free={len(cells & free)} occupied={len(cells & occupied)} '
                f'near_measured_hit={len(cells & protected)} '
                f'static_margin={len(static)} nonfree_base={len(unknown)} '
                f'not_observed={len(cells - covered)} shared_snapshot_age_sec={age:.1f}')

    def cells_to_pose_array(self, cells, stamp):

        msg = PoseArray()
        msg.header.frame_id = self.output_frame
        msg.header.stamp = stamp

        for mx, my in sorted(cells):

            x, y = self.cell_center(mx, my)

            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = 0.0
            pose.orientation.w = 1.0

            msg.poses.append(pose)

        return msg

    # ================================================================
    # MARKERS
    # ================================================================

    def make_cube_list(
        self,
        cells,
        marker_id,
        namespace,
        z,
        red,
        green,
        blue,
        alpha,
        stamp
    ):

        marker = Marker()
        marker.header.frame_id = self.output_frame
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        marker.scale.x = self.map_resolution
        marker.scale.y = self.map_resolution
        marker.scale.z = 0.025

        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        marker.color.a = alpha

        for mx, my in sorted(cells):

            x, y = self.cell_center(mx, my)

            p = Point()
            p.x = x
            p.y = y
            p.z = z

            marker.points.append(p)

        return marker

    def publish_markers(
        self,
        free_cells,
        occupied_cells,
        stamp
    ):

        array = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)

        if free_cells:
            array.markers.append(
                self.make_cube_list(
                    free_cells,
                    0,
                    'free_cells',
                    0.025,
                    0.0,
                    1.0,
                    1.0,
                    0.18,
                    stamp
                )
            )

        if occupied_cells:
            array.markers.append(
                self.make_cube_list(
                    occupied_cells,
                    1,
                    'occupied_cells',
                    0.055,
                    0.7,
                    0.0,
                    1.0,
                    0.95,
                    stamp
                )
            )

        self.marker_pub.publish(array)

    # ================================================================
    # LASER CALLBACK
    # ================================================================

    @staticmethod
    def scan_key(msg):
        return (msg.header.stamp.sec, msg.header.stamp.nanosec, msg.header.frame_id)

    @staticmethod
    def matching_scan_geometry(scan, evidence):
        return (ObstaclePipeline.scan_key(scan) == ObstaclePipeline.scan_key(evidence) and
                len(scan.ranges) == len(evidence.ranges) and
                all(getattr(scan, name) == getattr(evidence, name) for name in
                    ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
                     'scan_time', 'range_min', 'range_max')))

    def receive_clear_scan(self, msg):
        self.clear_scans[self.scan_key(msg)] = msg
        while len(self.clear_scans) > self.max_pending_scans:
            self.clear_scans.pop(next(iter(self.clear_scans)))

    def enqueue_scan(self, msg: LaserScan):
        if len(self.pending_scans) >= self.max_pending_scans:
            _, dropped = self.pending_scans.popleft()
            self.clear_scans.pop(self.scan_key(dropped), None)
            self.get_logger().warn('Pending scan queue full; dropping oldest scan',
                                   throttle_duration_sec=2.0)
        self.pending_scans.append((time.monotonic(), msg))

    def process_pending_scans(self):
        # Never block the executor: TF callbacks must run while scans wait.
        # Process in arrival order so the manager receives ordered evidence.
        while self.pending_scans:
            arrival, msg = self.pending_scans[0]
            key = self.scan_key(msg)
            evidence = self.clear_scans.get(key) if self.use_clear_scan else msg
            if evidence is not None and not self.matching_scan_geometry(msg, evidence):
                self.pending_scans.popleft()
                self.clear_scans.pop(key, None)
                self.get_logger().warn('Rejected mismatched scan_filter/scan_filter_clear geometry',
                                       throttle_duration_sec=2.)
                continue
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            if evidence is not None and self.tf_buffer.can_transform(self.map_frame, msg.header.frame_id, stamp):
                self.pending_scans.popleft()
                self.clear_scans.pop(key, None)
                self.scan_callback(msg, evidence)
                return
            if time.monotonic() - arrival < self.tf_wait_timeout:
                return
            self.pending_scans.popleft()
            self.clear_scans.pop(key, None)
            self.get_logger().warn(
                f'Dropping scan after {self.tf_wait_timeout:.1f}s waiting for '
                f'TF {msg.header.frame_id} -> {self.map_frame} or matching scan_filter_clear '
                'at scan timestamp; '
                'check localization, odometry TF and clock synchronization',
                throttle_duration_sec=2.0)

    def scan_callback(self, msg: LaserScan, clear_scan=None):

        # ------------------------------------------------------------
        # TF: lidar frame -> map
        #
        # Su dung TF tai timestamp LaserScan; khong fallback latest.
        # ------------------------------------------------------------

        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.0)
            )

        except Exception as e:

            self.get_logger().warn(
                f'TF {msg.header.frame_id} -> '
                f'{self.map_frame} failed: {e}',
                throttle_duration_sec=2.0
            )

            return

        # ------------------------------------------------------------
        # Sensor origin -> map
        # ------------------------------------------------------------

        origin_local = PointStamped()
        origin_local.header = msg.header
        origin_local.point.x = 0.0
        origin_local.point.y = 0.0
        origin_local.point.z = 0.0

        try:
            origin_global = do_transform_point(
                origin_local,
                transform
            )
        except Exception:
            return

        origin_x = float(origin_global.point.x)
        origin_y = float(origin_global.point.y)

        origin_cell = self.world_to_grid(
            origin_x,
            origin_y
        )

        if origin_cell is None:
            self.get_logger().warn(
                'LiDAR origin is outside base map.',
                throttle_duration_sec=2.0
            )
            return

        # ------------------------------------------------------------
        # Storage for this SAME scan callback.
        # This is important: free and occupied are synchronized.
        # ------------------------------------------------------------

        new_points = []  # (beam_index, x, y)
        hit_cells = set()  # moi finite endpoint, ke ca static va cum nho

        # Candidate free cells generated from ray traversal.
        ray_free_candidates = set()

        valid_beams = 0
        endpoint_inside = 0
        endpoint_outside = 0
        static_rejected = 0

        # ------------------------------------------------------------
        # Process only FINITE /scan_filter beams.
        #
        # lidar_filter_real.py sets rejected/out-of-FOV beams to inf,
        # therefore inf MUST NOT be interpreted as free evidence.
        # ------------------------------------------------------------

        evidence = clear_scan if clear_scan is not None else msg
        for i, distance in enumerate(evidence.ranges):

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min:
                continue

            if distance > msg.range_max:
                continue

            valid_beams += 1

            angle = (
                msg.angle_min
                + i * msg.angle_increment
            )

            local_point = PointStamped()
            local_point.header = msg.header

            local_point.point.x = (
                distance * math.cos(angle)
            )

            local_point.point.y = (
                distance * math.sin(angle)
            )

            local_point.point.z = 0.0

            try:
                global_point = do_transform_point(
                    local_point,
                    transform
                )
            except Exception:
                continue

            x = float(global_point.point.x)
            y = float(global_point.point.y)

            endpoint_cell = self.world_to_grid(x, y)

            if endpoint_cell is None:
                endpoint_outside += 1
                # Conservative:
                # endpoint ngoài map -> không dùng ray này để clear.
                continue

            endpoint_inside += 1

            hit_cells.add(endpoint_cell)

            # --------------------------------------------------------
            # RAY -> FREE CANDIDATES
            #
            # Exclude:
            #   [0] sensor-origin cell
            #   [-1] endpoint cell
            #
            # Endpoint là nơi LiDAR hit nên không được coi là free.
            # --------------------------------------------------------

            ray_cells = self.measured_ray_cells(origin_x, origin_y, x, y)

            if len(ray_cells) > 2:
                for cell in ray_cells[1:-1]:

                    mx, my = cell

                    if not self.grid_inside(mx, my):
                        break

                    # Khong xac nhan FREE phia sau vat can tinh tren base map.
                    if self.is_static_mask_cell(mx, my):
                        break

                    # Chỉ dùng vùng base map đã biết là free.
                    # Unknown không được dùng làm bằng chứng DELETE.
                    if not self.is_known_free_base_cell(mx, my):
                        continue

                    # Không clear trong vùng margin của static obstacle.
                    if self.is_static_mask_cell(mx, my):
                        continue

                    ray_free_candidates.add(cell)

            # --------------------------------------------------------
            # Endpoint -> NEW OBSTACLE DETECTION
            # --------------------------------------------------------

            mx, my = endpoint_cell

            if self.is_static_mask_cell(mx, my):
                static_rejected += 1
                continue

            # Temporal-rejected endpoints still protect measured occlusion and
            # generate FREE up to the hit, but are not new occupied candidates.
            if math.isfinite(msg.ranges[i]):
                new_points.append((i, x, y))

        # ============================================================
        # CLUSTER -> OCCUPIED CELLS
        # ============================================================

        clusters = self.cluster_points(new_points)

        occupied_cells = set()

        for cluster in clusters:

            for _, x, y in cluster:

                cell = self.world_to_grid(x, y)

                if cell is not None:
                    occupied_cells.add(cell)

        # ============================================================
        # FREE CELLS
        #
        # occupied wins over free in the SAME scan.
        # This protects against grid/ray overlap around obstacle edges.
        # ============================================================

        # Bao ve vung gan moi endpoint do duoc, bao gom diem bi loai
        # do clustering. Tranh free ray khac xoa sat mep vat can.
        margin_cells = int(math.ceil(self.free_safety_margin / self.map_resolution))
        protected_cells = set(hit_cells)
        if margin_cells > 0:
            offsets = [
                (dx, dy)
                for dx in range(-margin_cells, margin_cells + 1)
                for dy in range(-margin_cells, margin_cells + 1)
                if (dx * dx + dy * dy) * self.map_resolution ** 2
                <= self.free_safety_margin ** 2 + 1e-12
            ]
            for mx, my in hit_cells:
                for dx, dy in offsets:
                    if self.grid_inside(mx + dx, my + dy):
                        protected_cells.add((mx + dx, my + dy))

        free_cells = ray_free_candidates - occupied_cells - protected_cells

        # ============================================================
        # PUBLISH
        # ============================================================

        stamp = msg.header.stamp

        sent = self.publish_regions_if_due(occupied_cells, free_cells, stamp)
        if not sent:
            return
        if self.diagnose_shared_objects:
            self.log_clearance_evidence(occupied_cells, free_cells, protected_cells)

        # ============================================================
        # LOG
        # ============================================================

        self.get_logger().info(
            f'valid_beams={valid_beams} | '
            f'endpoint_inside={endpoint_inside} | '
            f'endpoint_outside={endpoint_outside} | '
            f'static_rejected={static_rejected} | '
            f'new_points={len(new_points)} | '
            f'clusters={len(clusters)} | '
            f'occupied={len(occupied_cells)} | '
            f'free={len(free_cells)} | published=True'
        )


# ====================================================================
# MAIN
# ====================================================================

def main(args=None):

    rclpy.init(args=args)

    node = ObstaclePipeline()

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
