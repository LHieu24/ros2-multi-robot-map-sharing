#!/usr/bin/env python3
"""Own-map evidence -> common manager grid; common snapshot -> each own-map Nav2.

No feedback subscription to projected snapshots. Accepted graph/map versions are
pinned once forwarding starts: changed calibration requires restarting the whole
shared session (manager included), never silently mixing coordinate versions.
"""
import copy
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import String
from map_relations import load_config, RelationGraph
from shared_map_geometry import Grid, project_pair, rasterize

ROOT = Path(__file__).resolve().parents[1]


class SharedMapBridge(Node):
    def __init__(self):
        super().__init__('shared_map_bridge')
        self.declare_parameter('config', str(ROOT/'config/map_relations_multi.yaml'))
        self.declare_parameter('reference_robot', 'robot1')
        self.declare_parameter('pair_timeout_sec', 2.)
        self.cfg, self.specs = load_config(self.get_parameter('config').value)
        self.reference = self.get_parameter('reference_robot').value
        if self.reference not in self.specs:
            raise ValueError('Unknown reference_robot')
        self.timeout = float(self.get_parameter('pair_timeout_sec').value)
        if not 0 < self.timeout < 60:
            raise ValueError('pair_timeout_sec must be between zero and 60')
        self.grids = {r: Grid.load(s.yaml_path) for r,s in self.specs.items()}
        self.grid_versions = {r: s.fingerprint() for r,s in self.specs.items()}
        self.pending = {r:{} for r in self.specs}; self.last = {r:-1 for r in self.specs}
        self.forwarded_pairs = {r: 0 for r in self.specs}
        self.last_snapshot_ns = -1
        self.snapshot_pending = False
        self.snapshots_forwarded = 0
        self.graph = None; self.pinned = None; self.blocked = False; self.snapshot = None
        state = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/shared_map_bridge/status', state)
        self.inputs = {}; self.outputs = {}; self.subs = []
        for robot in self.specs:
            for kind in ('occupied','free'):
                self.inputs[robot,kind] = self.create_publisher(PoseArray,
                    f'/shared_input/{robot}/{kind}_region', 3)
                self.subs.append(self.create_subscription(PoseArray,
                    f'/{robot}/{kind}_region', lambda msg,r=robot,k=kind:self.receive(r,k,msg),3))
            self.outputs[robot] = self.create_publisher(PoseArray, f'/{robot}/shared_obstacles',state)
        self.subs.append(self.create_subscription(PoseArray,'/shared_obstacles',self.receive_snapshot,state))
        self.create_timer(1.,self.tick)
        self.tick()

    def report(self, text):
        self.status.publish(String(data=text))

    def refresh(self):
        if self.blocked:
            return False
        try:
            graph = RelationGraph.load(self.cfg['registry_path'],self.specs)
            if graph.versions != self.grid_versions:
                self.blocked = True
                raise ValueError('Map changed after grid geometry was loaded')
            signature = json.dumps(graph.payload(),sort_keys=True)
            if self.pinned is not None and signature != self.pinned:
                raise ValueError('Relation registry changed during shared session')
            self.graph = graph
            missing = []
            for robot in self.specs:
                try:
                    graph.lookup(robot, self.reference)
                except ValueError:
                    missing.append(robot)
            if missing:
                self.report(f'WAITING: no relation to {self.reference} for {missing}; initialize all configured robots first')
                return False
            return True
        except Exception as exc:
            self.graph = None
            if self.pinned is not None:
                self.blocked = True
            self.report(f'BLOCKED: {exc}; restart manager and bridge after fixing configuration')
            return False

    def pin(self):
        if self.pinned is None:
            self.pinned = json.dumps(self.graph.payload(),sort_keys=True)

    def message(self, cells, robot, stamp):
        out = PoseArray(); out.header.frame_id = self.specs[robot].frame
        out.header.stamp = copy.deepcopy(stamp)
        for cell in sorted(cells):
            pose = Pose(); pose.position.x,pose.position.y = self.grids[robot].center(cell)
            pose.orientation.w = 1.; out.poses.append(pose)
        return out

    def receive(self, robot, kind, msg):
        if msg.header.frame_id != self.specs[robot].frame:
            self.report(f'REJECTED {robot}: wrong input frame'); return
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000:
            return
        ns = stamp.sec*1000000000+stamp.nanosec
        if ns <= self.last[robot]:
            return
        pending = self.pending[robot]
        entry = pending.setdefault(ns,{'arrival':time.monotonic()})
        if time.monotonic()-entry['arrival'] > self.timeout:
            del pending[ns]
            return
        if kind in entry:
            return  # First message wins; a duplicate must not rewrite evidence.
        entry[kind] = msg
        if len(pending) > 10:
            del pending[min(pending)]
        self.process_ready(robot)

    def process_ready(self, robot):
        """Preserve scan order while an earlier pair is awaiting its other half."""
        pending = self.pending[robot]
        while pending:
            ns = min(pending)
            entry = pending[ns]
            if ns <= self.last[robot]:
                del pending[ns]
                continue
            if 'occupied' not in entry or 'free' not in entry:
                return
            del pending[ns]
            self.forward_pair(robot, ns, entry)

    def forward_pair(self, robot, ns, entry):
        if not self.refresh():
            return
        try:
            matrix,_ = self.graph.lookup(robot,self.reference)
            source = self.grids[robot]; target = self.grids[self.reference]
            cells = lambda m: source.cells((p.position.x,p.position.y) for p in m.poses)
            occupied,free = project_pair(cells(entry['occupied']),cells(entry['free']),source,target,matrix)
        except ValueError as exc:
            self.report(f'WAITING {robot}: {exc}'); return
        self.pin(); self.last[robot] = ns
        self.forwarded_pairs[robot] += 1
        stamp = entry['occupied'].header.stamp
        for k,c in (('occupied',occupied),('free',free)):
            self.inputs[robot,k].publish(self.message(c,self.reference,stamp))

    def receive_snapshot(self, msg):
        if msg.header.frame_id != self.specs[self.reference].frame:
            self.report('REJECTED shared snapshot: wrong reference frame'); return
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1000000000:
            self.report('REJECTED shared snapshot: invalid timestamp'); return
        ns = stamp.sec*1000000000+stamp.nanosec
        if ns <= self.last_snapshot_ns:
            return
        try:
            source = self.grids[self.reference]
            source.cells((p.position.x,p.position.y) for p in msg.poses)
        except ValueError as exc:
            self.report(f'REJECTED snapshot: {exc}'); return
        self.snapshot = msg
        self.last_snapshot_ns = ns
        self.snapshot_pending = True
        self.publish_snapshot()

    def publish_snapshot(self):
        if self.snapshot is None or not self.refresh():
            return
        source = self.grids[self.reference]
        try:
            cells = source.cells((p.position.x,p.position.y) for p in self.snapshot.poses)
        except ValueError as exc:
            self.report(f'REJECTED snapshot: {exc}'); return
        for robot,pub in self.outputs.items():
            try:
                matrix,_ = self.graph.lookup(self.reference,robot)
                projected = rasterize(cells,source,self.grids[robot],matrix)
            except ValueError:
                continue  # Missing relation is not an empty/FREE snapshot.
            self.pin()
            pub.publish(self.message(projected,robot,self.snapshot.header.stamp))
        self.snapshot_pending = False
        self.snapshots_forwarded += 1

    def tick(self):
        for robot, pending in self.pending.items():
            for stamp in list(pending):
                entry = pending[stamp]
                if (time.monotonic()-entry['arrival'] > self.timeout and
                        ('occupied' not in entry or 'free' not in entry)):
                    del pending[stamp]
            self.process_ready(robot)
        if self.refresh():
            if self.snapshot_pending:
                self.publish_snapshot()
            linked = []; waiting = []
            for robot in self.specs:
                try:
                    self.graph.lookup(robot,self.reference); linked.append(robot)
                except ValueError:
                    waiting.append(robot)
            self.report(f'READY reference={self.reference}; connected={linked}; waiting={waiting}; '
                        f'forwarded_pairs={self.forwarded_pairs}; snapshots={self.snapshots_forwarded}')


def main():
    rclpy.init(); node = None
    try:
        node = SharedMapBridge(); rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
