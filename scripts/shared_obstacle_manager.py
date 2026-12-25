#!/usr/bin/env python3
"""Multi-robot occupied/free fusion for obstacle_pipeline_split.py.

Pairs both PoseArray topics by identical LaserScan header stamp per robot.
No obstacle TTL: only confirmed newer FREE evidence removes occupied cells.
FREE is historical evidence, not a guarantee that an unobserved area stays clear.
The safe-region grid is for a configured circular footprint, not Nav2 integration.
"""
import math
import time
import json
import uuid
from pathlib import Path
import yaml
import numpy as np
from PIL import Image

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Pose, PoseArray, Point
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from obstacle_tracks import CellTracker

class SharedObstacleManager(Node):
    def __init__(self):
        super().__init__('shared_obstacle_manager')
        # The SE(2) shared launch overrides this with its selected reference map.
        self.declare_parameter('map_yaml', str((Path(__file__).resolve().parent.parent / 'maps' / 'map_robot1.yaml')))
        map_path = Path(self.get_parameter('map_yaml').value).expanduser().resolve()
        with map_path.open(encoding='utf-8') as stream:
            map_info = yaml.safe_load(stream)
        resolution = float(map_info['resolution'])
        ox, oy, yaw = map(float, map_info['origin'])
        if not all(math.isfinite(v) for v in (resolution, ox, oy, yaw)) or resolution <= 0:
            raise ValueError('Invalid map resolution/origin')
        if abs(yaw) > 1e-6:
            raise ValueError('Shared manager and pipeline require map origin yaw = 0')
        self.declare_parameter('robot_namespaces', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('observation_prefix', '')
        self.declare_parameter('resolution', resolution)
        self.declare_parameter('origin_x', ox)
        self.declare_parameter('origin_y', oy)
        self.declare_parameter('free_confirmations', 2)
        self.declare_parameter('pair_timeout_sec', 1.5)
        self.declare_parameter('free_confirmation_max_gap_sec', 30.0)
        self.declare_parameter('publish_period_sec', 5.0)
        self.declare_parameter('region_queue_depth', 3)
        self.declare_parameter('max_pending_pairs', 100)
        self.declare_parameter('robot_radius', 0.20)
        self.declare_parameter('safety_margin', 0.05)
        self.declare_parameter('object_link_distance', 0.20)
        self.declare_parameter('object_match_distance', 0.75)
        self.declare_parameter('object_reidentify_distance', 0.30)
        self.declare_parameter('reuse_deleted_ids', True)
        self.declare_parameter('report_period_sec', 5.0)
        self.declare_parameter('report_directory', '')
        self.declare_parameter('diagnostics', False)

        self.robots = [str(r).strip('/') for r in self.get_parameter('robot_namespaces').value]
        if not self.robots or any(not r for r in self.robots) or len(set(self.robots)) != len(self.robots):
            raise ValueError('Set unique nonempty robot_namespaces, e.g. -p robot_namespaces:="[robot1,robot2]"')
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.res = float(self.get_parameter('resolution').value)
        self.ox = float(self.get_parameter('origin_x').value)
        self.oy = float(self.get_parameter('origin_y').value)
        if any(abs(a - b) > 1e-9 for a, b in
               ((self.res, resolution), (self.ox, ox), (self.oy, oy))):
            raise ValueError('resolution/origin overrides must match map_yaml; use the same map as the pipeline')
        self.free_confirmations = int(self.get_parameter('free_confirmations').value)
        self.pair_timeout = float(self.get_parameter('pair_timeout_sec').value)
        self.max_free_gap_ns = int(float(self.get_parameter('free_confirmation_max_gap_sec').value) * 1e9)
        self.max_pending = int(self.get_parameter('max_pending_pairs').value)
        region_depth = int(self.get_parameter('region_queue_depth').value)
        if region_depth < 1:
            raise ValueError('region_queue_depth must be positive')
        period = float(self.get_parameter('publish_period_sec').value)
        self.clearance = float(self.get_parameter('robot_radius').value) + float(
            self.get_parameter('safety_margin').value)
        for name in ('robot_radius', 'safety_margin'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        if (not math.isfinite(self.res) or self.res <= 0 or
            not all(math.isfinite(v) for v in (self.ox, self.oy)) or
            self.free_confirmations < 1 or self.pair_timeout <= 0 or
            self.max_free_gap_ns <= 0 or self.max_pending < 2 or period <= 0):
            raise ValueError('Invalid manager parameters')

        if map_info.get('mode', 'trinary') != 'trinary':
            raise ValueError('Only trinary maps are supported')
        image_path = Path(map_info['image']).expanduser()
        if not image_path.is_absolute():
            image_path = map_path.parent / image_path
        with Image.open(image_path) as image:
            pixels = np.flipud(np.asarray(image.convert('L'), dtype=np.float64) / 255.0)
        probability = pixels if int(map_info.get('negate', 0)) else 1.0 - pixels
        self.base_occupied = probability > float(map_info.get('occupied_thresh', 0.65))
        self.base_free = probability < float(map_info.get('free_thresh', 0.196))
        self.height, self.width = self.base_free.shape

        self.shared = set()
        self.shared_free = set()
        link = float(self.get_parameter('object_link_distance').value)
        match = float(self.get_parameter('object_match_distance').value)
        reidentify = float(self.get_parameter('object_reidentify_distance').value)
        if not math.isfinite(reidentify) or reidentify < 0:
            raise ValueError('object_reidentify_distance must be finite and nonnegative')
        if not math.isfinite(link) or link < self.res or not math.isfinite(match) or match <= 0:
            raise ValueError('object_link_distance >= resolution and object_match_distance > 0 required')
        self.tracker = CellTracker(self.res, (self.ox, self.oy), link, match, reidentify,
                                   reuse_deleted_ids=bool(self.get_parameter('reuse_deleted_ids').value))
        self.session_id = uuid.uuid4().hex
        self.report_period = float(self.get_parameter('report_period_sec').value)
        if not math.isfinite(self.report_period) or self.report_period <= 0:
            raise ValueError('report_period_sec must be finite and positive')
        self.last_report_time = -math.inf
        self.report_deleted_ids = set()
        self.report_added_cells = 0
        self.report_deleted_cells = 0
        self.report_changes_by_robot = {}
        self.diagnostics = bool(self.get_parameter('diagnostics').value)
        self.input_diagnostics = {}
        if self.get_parameter('report_directory').value:
            self.get_logger().warn(
                'report_directory has moved to obstacle_details_exporter.py; '
                'manager now prints compact summaries only')
        # Most recent OCCUPIED observation per cell, in ROS timestamp nanoseconds.
        self.last_occupied_ns = {}
        self.occupied_sources = {}
        # Last accepted evidence per cell. Reject late OCCUPIED from an older scan.
        self.last_evidence_ns = {}
        # Per-robot FREE streak: cell -> (count, last_free_timestamp_ns).
        self.free_streak = {r: {} for r in self.robots}
        # stamp_ns -> {'occupied': cells, 'free': cells, 'arrival': monotonic}
        self.pending = {r: {} for r in self.robots}
        self.last_processed_ns = {r: -1 for r in self.robots}

        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PoseArray, '/shared_obstacles', state_qos)
        self.marker_pub = self.create_publisher(MarkerArray, '/shared_obstacle_markers', state_qos)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/shared_region_map', state_qos)
        self.safe_pub = self.create_publisher(OccupancyGrid, '/shared_safe_region', state_qos)
        self.objects_pub = self.create_publisher(String, '/shared_obstacle_objects', state_qos)
        self.objects_marker_pub = self.create_publisher(MarkerArray, '/shared_obstacle_object_markers', state_qos)
        self.subs = []
        observation_prefix = str(self.get_parameter('observation_prefix').value).strip('/')
        observation_prefix = '/' + observation_prefix if observation_prefix else ''
        for robot in self.robots:
            self.subs.append(self.create_subscription(
                PoseArray, f'{observation_prefix}/{robot}/occupied_region',
                lambda data, r=robot: self.on_serialized_region(r, 'occupied', data),
                region_depth, raw=True))
            self.subs.append(self.create_subscription(
                PoseArray, f'{observation_prefix}/{robot}/free_region',
                lambda data, r=robot: self.on_serialized_region(r, 'free', data),
                region_depth, raw=True))
        self.create_timer(0.25, self.cleanup_pending)
        self.create_timer(period, self.publish)
        self.publish()
        self.get_logger().info(
            f'Map={map_path}; resolution={self.res}; origin=({self.ox}, {self.oy}); '
            f'Manager ready: {self.robots}; FREE confirmations={self.free_confirmations}; '
            f'circular clearance={self.clearance:.3f}m; '
            f'max FREE gap={self.max_free_gap_ns / 1e9:.2f}s; '
            'no obstacle TTL; input pairs matched by scan timestamp')

    @staticmethod
    def stamp_ns(msg):
        s = msg.header.stamp
        if s.nanosec >= 1_000_000_000 or s.nanosec < 0 or s.sec < 0:
            return None
        return int(s.sec) * 1_000_000_000 + int(s.nanosec)

    def to_cells(self, msg):
        if msg.header.frame_id != self.map_frame:
            self.get_logger().warn(
                f'Ignoring frame {msg.header.frame_id!r}; expected {self.map_frame!r}',
                throttle_duration_sec=2.0)
            return None
        cells = set()
        for pose in msg.poses:
            x, y = pose.position.x, pose.position.y
            if math.isfinite(x) and math.isfinite(y):
                mx = math.floor((x - self.ox) / self.res + 1e-8)
                my = math.floor((y - self.oy) / self.res + 1e-8)
                if 0 <= mx < self.width and 0 <= my < self.height:
                    cells.add((mx, my))
        return cells

    def on_region(self, robot, kind, msg):
        stamp = self.stamp_ns(msg)
        if stamp is None:
            return
        cells = self.to_cells(msg)
        if cells is None or stamp <= self.last_processed_ns[robot]:
            return
        buffer = self.pending[robot]
        item = buffer.setdefault(stamp, {'occupied': None, 'free': None,
                                          'arrival': time.monotonic()})
        if item[kind] is not None:
            return  # duplicate topic message for same scan
        item[kind] = cells
        self.process_ready(robot)
        self.trim_pending(robot)

    def on_serialized_region(self, robot, kind, data):
        # Keep middleware take_message on its bytes path; decode within a
        # guarded callback instead of implicit C-to-Python message conversion.
        try:
            msg = deserialize_message(data, PoseArray)
        except Exception as exc:
            self.get_logger().error(
                f'[{robot}] Cannot decode {kind} PoseArray: {exc}; '
                'discarding this message, keeping existing state',
                throttle_duration_sec=5.0)
            return
        self.on_region(robot, kind, msg)

    def process_ready(self, robot):
        buffer = self.pending[robot]
        # Do not process later complete scans ahead of an earlier partial scan.
        while buffer:
            stamp = min(buffer)
            if stamp <= self.last_processed_ns[robot]:
                del buffer[stamp]
                continue
            item = buffer[stamp]
            if item['occupied'] is None or item['free'] is None:
                break
            del buffer[stamp]
            self.last_processed_ns[robot] = stamp
            self.process_observation(robot, stamp, item['occupied'], item['free'])

    def cleanup_pending(self):
        now = time.monotonic()
        for robot in self.robots:
            buffer = self.pending[robot]
            expired = [stamp for stamp, item in buffer.items()
                       if now - item['arrival'] > self.pair_timeout and
                       (item['occupied'] is None or item['free'] is None)]
            for stamp in expired:
                del buffer[stamp]
                self.get_logger().warn(
                    f'[{robot}] Incomplete occupied/free pair dropped at stamp={stamp}',
                    throttle_duration_sec=2.0)
            self.process_ready(robot)
            self.trim_pending(robot)

    def trim_pending(self, robot):
        buffer = self.pending[robot]
        while len(buffer) > self.max_pending:
            oldest = min(buffer)
            del buffer[oldest]
            self.get_logger().warn(f'[{robot}] Pending scan buffer overflow; dropped {oldest}',
                                   throttle_duration_sec=2.0)
        self.process_ready(robot)

    def process_observation(self, robot, stamp, occupied, free):
        # A cell cannot be both occupied and free in a single scan.
        free = free - occupied
        previous_shared = set(self.shared) if self.diagnostics else set()
        added = set()
        deleted = set()
        occupied = {c for c in occupied if 0 <= c[0] < self.width and 0 <= c[1] < self.height}
        free = {c for c in free if 0 <= c[0] < self.width and 0 <= c[1] < self.height
                and self.base_free[c[1], c[0]]}
        shared_free_hits = free & previous_shared
        stale_free = 0
        for cell in occupied:
            # Across robots, never allow an old delayed OCCUPIED to override newer evidence.
            if stamp < self.last_evidence_ns.get(cell, -1):
                continue
            self.last_evidence_ns[cell] = stamp
            self.last_occupied_ns[cell] = stamp
            self.occupied_sources.setdefault(cell, set()).add(robot)
            if cell not in self.shared:
                added.add(cell)
            self.shared.add(cell)
            self.shared_free.discard(cell)
            # Any fresh OCCUPIED resets all robot FREE streaks.
            for streak in self.free_streak.values():
                streak.pop(cell, None)

        streak = self.free_streak[robot]
        for cell in free:
            # Equal timestamps from different robots: OCCUPIED wins.
            if stamp <= self.last_occupied_ns.get(cell, -1):
                if cell in previous_shared:
                    stale_free += 1
                continue
            if stamp < self.last_evidence_ns.get(cell, -1):
                if cell in previous_shared:
                    stale_free += 1
                continue
            count, last_free_stamp = streak.get(cell, (0, -1))
            if stamp <= last_free_stamp:
                continue
            if last_free_stamp < 0 or stamp - last_free_stamp > self.max_free_gap_ns:
                count = 0
            count = min(count + 1, self.free_confirmations)
            streak[cell] = (count, stamp)
            self.last_evidence_ns[cell] = stamp
            if count >= self.free_confirmations:
                self.shared_free.add(cell)
                if cell in self.shared:
                    deleted.add(cell)

        for cell in deleted:
            self.shared.discard(cell)
            self.occupied_sources.pop(cell, None)
            for s in self.free_streak.values():
                s.pop(cell, None)
        # UNKNOWN means no evidence: no change, no streak increment or reset.
        self.report_added_cells += len(added)
        self.report_deleted_cells += len(deleted)
        if self.diagnostics:
            previous = self.input_diagnostics.get(robot, {})
            self.input_diagnostics[robot] = dict(
                pairs=previous.get('pairs', 0) + 1, arrival=time.monotonic(),
                occupied=len(occupied), free=len(free), shared_free_hits=len(shared_free_hits),
                stale_free=stale_free,
                awaiting_confirmation=sum(1 for c in shared_free_hits if c in self.shared
                                          and c in streak and 0 < streak[c][0] < self.free_confirmations),
                deleted=len(deleted), stamp=stamp)
        if added or deleted:
            counts = self.report_changes_by_robot.setdefault(robot, {'add': 0, 'delete': 0})
            counts['add'] += len(added)
            counts['delete'] += len(deleted)
        # Publish periodically rather than rebuilding large maps for every scan.

    def region_arrays(self):
        """Historical observed FREE, plus current occupied; UNKNOWN is never FREE.

        Safe centers require the entire circular footprint and margin to fit
        inside confirmed FREE. Cell discretization is rounded conservatively.
        """
        grid = np.full((self.height, self.width), -1, dtype=np.int8)
        for x, y in self.shared_free:
            grid[y, x] = 0
        grid[self.base_occupied] = 100
        for x, y in self.shared:
            grid[y, x] = 100
        free_mask = grid == 0
        safe = free_mask.copy()
        if self.clearance > 0:
            distance = self.clearance + math.sqrt(2.0) * self.res
            radius = int(math.ceil(distance / self.res))
            padded = np.pad(free_mask, radius, constant_values=False)
            for dy in range(-radius, radius + 1):
                for dx in range(-radius, radius + 1):
                    if math.hypot(dx, dy) * self.res <= distance:
                        safe &= padded[radius + dy:radius + dy + self.height,
                                       radius + dx:radius + dx + self.width]
        safe_grid = grid.copy()
        safe_grid[free_mask & ~safe] = 100
        return grid, safe_grid

    def publish_grids(self, header):
        for publisher, cells in zip((self.grid_pub, self.safe_pub), self.region_arrays()):
            msg = OccupancyGrid()
            msg.header = header
            msg.info.resolution = self.res
            msg.info.width, msg.info.height = self.width, self.height
            msg.info.origin.position.x, msg.info.origin.position.y = self.ox, self.oy
            msg.info.origin.orientation.w = 1.0
            msg.data = cells.ravel().tolist()
            publisher.publish(msg)

    def center(self, cell):
        mx, my = cell
        return (self.ox + (mx + 0.5) * self.res,
                self.oy + (my + 0.5) * self.res)

    def publish(self):
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for cell in sorted(self.shared):
            x, y = self.center(cell)
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.pub.publish(msg)

        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        if self.shared:
            marker = Marker()
            marker.header = msg.header
            marker.ns = 'shared_obstacles'
            marker.id = 0
            marker.type = Marker.CUBE_LIST
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = self.res
            marker.scale.y = self.res
            marker.scale.z = 0.04
            marker.color.r = 1.0
            marker.color.a = 0.9
            for cell in sorted(self.shared):
                x, y = self.center(cell)
                pt = Point()
                pt.x, pt.y, pt.z = x, y, 0.08
                marker.points.append(pt)
            arr.markers.append(marker)
        self.marker_pub.publish(arr)
        self.publish_grids(msg.header)
        self.publish_objects(msg.header)

    def publish_objects(self, header):
        deleted = self.tracker.update(self.shared)
        records = self.tracker.records()
        for record in records:
            cells = [tuple(c) for c in record['occupied_cells']]
            record['cell_ids'] = [y * self.width + x for x, y in cells]
            record['source_robots'] = sorted(set().union(
                *(self.occupied_sources.get(c, set()) for c in cells)))
            record['last_occupied_stamp_ns'] = max(
                (self.last_occupied_ns.get(c, 0) for c in cells), default=0)
        payload = dict(schema_version=1, session_id=self.session_id,
                       frame_id=self.map_frame,
                       stamp=dict(sec=header.stamp.sec, nanosec=header.stamp.nanosec),
                       resolution=self.res, origin=dict(x=self.ox, y=self.oy),
                       map_width=self.width, map_height=self.height,
                       clearance_m=self.clearance,
                       centroid_type='mean_of_observed_occupied_cell_centers',
                       objects=records, deleted_ids=deleted)
        self.objects_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for record in records:
            marker = Marker()
            marker.header = header
            marker.ns = 'shared_object_labels'
            marker.id = record['id']
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.x = record['centroid']['x']
            marker.pose.position.y = record['centroid']['y']
            marker.pose.position.z = 0.4
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.15
            marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
            marker.text = f"ID {record['id']} ({record['centroid']['x']:.2f}, {record['centroid']['y']:.2f})"
            markers.markers.append(marker)
        self.objects_marker_pub.publish(markers)
        self.report_objects(payload)

    def report_objects(self, payload):
        self.report_deleted_ids.update(payload['deleted_ids'])
        now = time.monotonic()
        if now - self.last_report_time < self.report_period:
            return
        self.last_report_time = now
        logger = self.get_logger()
        logger.info(
            f'ADD={self.report_added_cells} DELETE={self.report_deleted_cells} '
            f'SHARED_CELLS={len(self.shared)}')
        for robot, counts in sorted(self.report_changes_by_robot.items()):
            logger.info(f"[{robot}] ADD={counts['add']} DELETE={counts['delete']}")
        if self.diagnostics:
            for robot in self.robots:
                info = self.input_diagnostics.get(robot)
                if info is None:
                    logger.info(f'DIAG [{robot}] no complete occupied/FREE pair received')
                    continue
                logger.info(
                    f"DIAG [{robot}] pairs={info['pairs']} "
                    f"last_pair_age_sec={max(0., now-info['arrival']):.1f} "
                    f"occupied={info['occupied']} free={info['free']} "
                    f"free_hits_on_shared={info['shared_free_hits']} "
                    f"stale_free={info['stale_free']} "
                    f"awaiting_confirmation={info['awaiting_confirmation']} "
                    f"deleted_last_pair={info['deleted']}")
            blocked = sum(not self.base_free[y, x] for x, y in self.shared)
            logger.info(f'DIAG shared_cells_outside_base_free={blocked}')
        for obj in payload['objects']:
            logger.info(
                f"ID={obj['id']} centroid=({obj['centroid']['x']:.3f}, "
                f"{obj['centroid']['y']:.3f}) m")
        if self.report_deleted_ids:
            logger.info(f'DELETED_IDS={sorted(self.report_deleted_ids)}')
        self.report_added_cells = self.report_deleted_cells = 0
        self.report_changes_by_robot.clear()
        self.report_deleted_ids.clear()


def main(args=None):
    rclpy.init(args=args)
    node = SharedObstacleManager()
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
