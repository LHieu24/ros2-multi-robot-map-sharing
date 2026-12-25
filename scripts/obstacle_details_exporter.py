#!/usr/bin/env python3
"""Terminal-only viewer of shared object details; never writes report files."""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String


def describe_snapshot(payload):
    """Observed occupied area and conservative exclusion cells for each ID.

    Exclusion is NOT traversable/safe space and is not the object's true area.
    Padding is conservative for source-cell discretization.
    """
    if payload.get('schema_version') != 1 or not payload.get('session_id'):
        raise ValueError('Unsupported or missing snapshot schema/session')
    res = float(payload['resolution'])
    clearance = float(payload['clearance_m'])
    width, height = int(payload['map_width']), int(payload['map_height'])
    if not math.isfinite(res) or res <= 0 or not math.isfinite(clearance) or clearance < 0:
        raise ValueError('Invalid resolution/clearance')
    if width <= 0 or height <= 0:
        raise ValueError('Invalid map size')
    ox, oy = float(payload['origin']['x']), float(payload['origin']['y'])
    if not all(math.isfinite(v) for v in (ox, oy)):
        raise ValueError('Invalid origin')
    distance = clearance + math.sqrt(2) * res if clearance else 0.
    radius = math.ceil(distance / res)
    offsets = [(dx, dy) for dx in range(-radius, radius + 1)
               for dy in range(-radius, radius + 1)
               if math.hypot(dx, dy) * res <= distance + 1e-12]
    result = dict(payload)
    records = []
    for obj in payload['objects']:
        cells = {tuple(c) for c in obj['occupied_cells']}
        if any(len(c) != 2 or any(not isinstance(v, int) for v in c) or
               not (0 <= c[0] < width and 0 <= c[1] < height) for c in cells):
            raise ValueError('Invalid occupied cells')
        exclusion = {(x + dx, y + dy) for x, y in cells for dx, dy in offsets
                     if 0 <= x + dx < width and 0 <= y + dy < height}
        record = dict(obj)
        record.update(occupied_cell_count=len(cells), occupied_area_m2=len(cells) * res ** 2,
                      exclusion_cell_count=len(exclusion),
                      exclusion_area_m2=len(exclusion) * res ** 2,
                      exclusion_cells=[list(c) for c in sorted(exclusion)])
        if exclusion:
            record['exclusion_bounds_m'] = dict(
                min_x=ox + min(x for x, _ in exclusion) * res,
                min_y=oy + min(y for _, y in exclusion) * res,
                max_x=ox + (max(x for x, _ in exclusion) + 1) * res,
                max_y=oy + (max(y for _, y in exclusion) + 1) * res)
        records.append(record)
    result['objects'] = records
    result['region_definition'] = 'observed occupied cells and circular-clearance exclusion; not true object surface area'
    return result


def terminal_lines(report, show_exclusion_cells=False):
    lines = [f"SESSION={report['session_id']} frame={report['frame_id']} "
             f"objects={len(report['objects'])}"]
    deleted = report.get('deleted_ids_since_previous_export', [])
    if deleted:
        lines.append(f'DELETED_IDS={deleted}')
    res = float(report['resolution'])
    ox, oy = float(report['origin']['x']), float(report['origin']['y'])
    for obj in report['objects']:
        lines.append(
            f"ID={obj['id']} centroid=({obj['centroid']['x']:.3f}, "
            f"{obj['centroid']['y']:.3f}) m | cells={obj['occupied_cell_count']} "
            f"occupied_area={obj['occupied_area_m2']:.4f} m2 | "
            f"exclusion_cells={obj['exclusion_cell_count']} "
            f"exclusion_area={obj['exclusion_area_m2']:.4f} m2")
        groups = [('OCCUPIED', obj['occupied_cells'])]
        if show_exclusion_cells:
            groups.append(('EXCLUSION', obj['exclusion_cells']))
        for label, cells in groups:
            entries = [f"[{mx},{my}]=({ox+(mx+.5)*res:.3f},{oy+(my+.5)*res:.3f})m"
                       for mx, my in cells]
            for i in range(0, len(entries), 4):
                lines.append(f"  ID={obj['id']} {label}: " + '  '.join(entries[i:i+4]))
    if not report['objects']:
        lines.append('No shared occupied objects.')
    return lines


class ObstacleDetailsExporter(Node):
    def __init__(self):
        super().__init__('obstacle_details_exporter')
        self.declare_parameter('show_exclusion_cells', False)
        self.declare_parameter('export_period_sec', 5.0)
        self.declare_parameter('input_topic', '/shared_obstacle_objects')
        period = float(self.get_parameter('export_period_sec').value)
        if not math.isfinite(period) or period <= 0:
            raise ValueError('export_period_sec must be positive')
        self.show_exclusion_cells = bool(self.get_parameter('show_exclusion_cells').value)
        self.latest = None
        self.last_key = None
        self.previous_ids = set()
        self.previous_session = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub = self.create_subscription(String, self.get_parameter('input_topic').value,
                                             self.receive, qos, raw=True)
        self.pub = self.create_publisher(String, '/shared_obstacle_details', qos)
        self.timer = self.create_timer(period, self.export)
        self.get_logger().info('Terminal details only; no files written. Waiting for shared manager')

    def receive(self, data):
        try:
            payload = json.loads(deserialize_message(data, String).data)
            # Reject invalid/older messages without replacing a good pending snapshot.
            key = (payload['session_id'], payload['stamp']['sec'], payload['stamp']['nanosec'])
            if self.latest and key[0] == self.latest['session_id']:
                old = self.latest['stamp']
                if key[1:] <= (old['sec'], old['nanosec']):
                    return
            describe_snapshot(payload)
            self.latest = payload
        except Exception as exc:
            self.get_logger().error(f'Invalid object snapshot: {exc}', throttle_duration_sec=5.0)

    def export(self):
        if self.latest is None:
            return
        payload = self.latest
        key = (payload['session_id'], payload['stamp']['sec'], payload['stamp']['nanosec'])
        if key == self.last_key:
            return
        try:
            report = describe_snapshot(payload)
            ids = {obj['id'] for obj in report['objects']}
            report['deleted_ids_since_previous_export'] = sorted(
                self.previous_ids - ids) if self.previous_session == key[0] else []
            self.pub.publish(String(data=json.dumps(report, allow_nan=False)))
        except Exception as exc:
            self.get_logger().error(f'Cannot display object details: {exc}', throttle_duration_sec=5.0)
            return
        self.last_key, self.previous_session, self.previous_ids = key, key[0], ids
        print('\n'.join(terminal_lines(report, self.show_exclusion_cells)), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetailsExporter()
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
