#!/usr/bin/env python3
"""Triggered stationary LiDAR encounter: estimate a rigid relation between maps.

No robot recognition, map editing, goals, velocities or global /tf publishing.
The operator selects a pair; geometry checks supply evidence of common structure.
"""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import fcntl
import json
import math
import time
import uuid

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, Point
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from std_srvs.srv import Trigger, Empty
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from map_relations import (load_config, se2, inverse, transform_points, pose_values,
                           transform_difference, relation_from_encounter,
                           register_scans, validate_alignment, RelationGraph)

ROOT = Path(__file__).resolve().parents[1]


class ScanTimeError(ValueError):
    """A scan outside the time gate cannot be rescued by waiting for TF."""


def transform_to_se2(transform):
    q, t = transform.rotation, transform.translation
    values = [q.x, q.y, q.z, q.w, t.x, t.y, t.z]
    if not np.isfinite(values).all() or abs(np.linalg.norm(values[:4])-1.) > .01:
        raise ValueError('Invalid TF quaternion/translation')
    # These routines support planar robots, not tilted 3D scan registration.
    roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
    pitch = math.asin(float(np.clip(2*(q.w*q.y-q.z*q.x), -1., 1.)))
    if max(abs(roll), abs(pitch)) > .12:
        raise ValueError('Nonplanar TF; check sensor mounting/calibration')
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return se2(t.x, t.y, yaw)


def scan_points(msg, min_range=.18, max_range=5.):
    ranges = np.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
    good = (np.isfinite(ranges) & (ranges >= max(min_range, msg.range_min)) &
            (ranges <= min(max_range, msg.range_max)))
    p = np.column_stack((ranges[good]*np.cos(angles[good]), ranges[good]*np.sin(angles[good])))
    if len(p) < 60:
        raise ValueError('Need 60 finite LiDAR points within 0.18–5m')
    return p


def save_fit_input(path, pairs, anchors, source, target, settings, versions):
    """Archive exact anchored fit/holdout inputs without accepting a relation.

    Flat arrays plus offsets retain each entire scan pair. No pickle/object
    arrays are used; the archive can be read with np.load(..., allow_pickle=False).
    """
    path = Path(path)
    metadata = dict(schema_version=1, source=source, target=target,
                    coordinates='own_body_anchor_m', recorded_unix_sec=time.time(),
                    settings=dict(settings), map_fingerprints=versions,
                    limits='Diagnostic measurements only; not an accepted map relation.')
    arrays = dict(metadata_json=np.array(json.dumps(metadata, allow_nan=False)),
                  scan_stamps_ns=np.asarray([[p[2], p[3]] for p in pairs], dtype=np.int64),
                  holdout_mask=np.asarray([i % 3 == 0 for i in range(len(pairs))]))
    for key, index, robot in (('source', 0, source), ('target', 1, target)):
        clouds = [np.asarray(pair[index], dtype=float) for pair in pairs]
        arrays[key+'_points'] = np.concatenate(clouds)
        arrays[key+'_offsets'] = np.r_[0, np.cumsum([len(p) for p in clouds])]
        arrays[key+'_map_base'] = np.asarray(anchors[robot]['map_base'], dtype=float)
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with path.open('xb') as stream:
            np.savez_compressed(stream, **arrays)
    except FileExistsError:
        raise
    except Exception:
        path.unlink(missing_ok=True)
        raise


def solve_encounter(pairs, anchors, source, target, settings):
    """Fit training scans, then check each held-out whole scan pair separately."""
    train = [pair for i, pair in enumerate(pairs) if i % 3 != 0]
    holdout = [pair for i, pair in enumerate(pairs) if i % 3 == 0]
    s = np.concatenate([p[0] for p in train])
    t = np.concatenate([p[1] for p in train])
    try:
        relative, report = register_scans(
            s, t, settings['max_separation_m'], settings['angular_starts'],
            settings['min_overlap'], settings['inlier_distance_m'],
            settings['max_inlier_rmse_m'], settings['ambiguity_ratio'])
    except ValueError as exc:
        raise ValueError(f'Training registration: {exc}') from exc
    validation = []
    for index, (src, dst, _, _) in enumerate(holdout):
        try:
            validation.append(validate_alignment(src, dst, relative, settings['min_overlap'],
                                                settings['inlier_distance_m'], settings['max_inlier_rmse_m']))
        except ValueError as exc:
            raise ValueError(f'Holdout validation pair {index+1}/{len(holdout)}: {exc}') from exc
    matrix = relation_from_encounter(anchors[source]['map_base'],
                                     anchors[target]['map_base'], relative)
    report.update(training_pairs=len(train), validation_pairs=len(holdout),
                  validation=validation, relative_base_matrix=relative.tolist(),
                  source_map_base=anchors[source]['map_base'].tolist(),
                  target_map_base=anchors[target]['map_base'].tolist(),
                  scan_stamps_ns=[[int(p[2]), int(p[3])] for p in pairs],
                  limits='Assisted pair selection; stationary 2D scan matching. Geometric gates '
                         'do not certify robot identity, map accuracy or localization ground truth. '
                         'Stationary holdout scans are correlated repeated measurements.')
    return matrix, relative, report, s, t


class EncounterInitializer(Node):
    def __init__(self, **node_options):
        super().__init__('map_relation_initializer', **node_options)
        self.declare_parameter('config', str(ROOT/'config/map_relations_multi.yaml'))
        self.declare_parameter('source_robot', 'robot1')
        self.declare_parameter('target_robot', 'robot2')
        self.declare_parameter('refresh_amcl_on_start', True)
        self.cfg, self.specs = load_config(self.get_parameter('config').value)
        self.source = str(self.get_parameter('source_robot').value)
        self.target = str(self.get_parameter('target_robot').value)
        if self.source == self.target or any(r not in self.specs for r in (self.source, self.target)):
            raise ValueError('Select two distinct configured robots')
        self.robots = (self.source, self.target)
        self.refresh_amcl_on_start = bool(self.get_parameter('refresh_amcl_on_start').value)
        self.pose_refresh = {}
        self.refresh_clients = {r: self.create_client(Empty,f'/{r}/request_nomotion_update')
                                for r in self.robots} if self.refresh_amcl_on_start else {}
        self.settings = dict(self.cfg['matching'])
        # A launch-time trial tolerance must be applied to both training and
        # every holdout, and retained in the capture/accepted report settings.
        # Keep the YAML default unchanged when no override is supplied.
        self.declare_parameter('max_inlier_rmse_m', float(self.settings['max_inlier_rmse_m']))
        rmse = float(self.get_parameter('max_inlier_rmse_m').value)
        if not math.isfinite(rmse) or not 0 < rmse < self.settings['inlier_distance_m']:
            raise ValueError('max_inlier_rmse_m must be finite, positive and below inlier_distance_m')
        self.settings['max_inlier_rmse_m'] = rmse
        if int(self.settings['min_pairs']) < 6:
            raise ValueError('At least 6 scan pairs required for train/validation split')
        self.buffers = {r: tf2_ros.Buffer() for r in self.robots}
        self.poses = {}
        self.latest_scans = {}
        self.scan_arrival_ages = {}
        self.input_errors = {r: '' for r in self.robots}
        self.input_counts = {r: dict(scans=0, poses=0, dropped_time=0, dropped_wait=0)
                             for r in self.robots}
        self.raw = {r: deque(maxlen=80) for r in self.robots}
        self.ready = {r: deque(maxlen=80) for r in self.robots}
        self.anchors = {}
        self.pairs = []
        self.fit_input_path = ''
        self.last_stamp = {r: -1 for r in self.robots}
        self.state, self.reason = 'IDLE', 'Stop both robots and call start'
        self.future = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.subscriptions_owned = []
        dynamic = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # AMCL Jazzy retains its latest pose. Request durability explicitly so
        # an initializer started after 2D Pose Estimate receives that sample.
        pose_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot in self.robots:
            spec = self.specs[robot]
            self.subscriptions_owned.extend([
                self.create_subscription(TFMessage, spec.tf_topic,
                    lambda msg,r=robot:self.tf_callback(r,msg,False), dynamic),
                self.create_subscription(TFMessage, spec.tf_static_topic,
                    lambda msg,r=robot:self.tf_callback(r,msg,True), static),
                self.create_subscription(LaserScan, spec.scan_topic,
                    lambda msg,r=robot:self.receive_scan(r,msg), qos_profile_sensor_data),
                self.create_subscription(PoseWithCovarianceStamped, spec.pose_topic,
                    lambda msg,r=robot:self.receive_pose(r,msg), pose_qos)])
        self.declare_parameter('topic_prefix', '/map_relations')
        topic_prefix = str(self.get_parameter('topic_prefix').value).rstrip('/')
        if not topic_prefix.startswith('/'):
            raise ValueError('topic_prefix must be an absolute ROS namespace')
        self.prefix = f'{topic_prefix}/{self.source}_to_{self.target}'
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, self.prefix+'/status', state_qos)
        self.markers = self.create_publisher(MarkerArray, self.prefix+'/overlay', state_qos)
        self.create_service(Trigger, self.prefix+'/start', self.start)
        self.create_service(Trigger, self.prefix+'/cancel', self.cancel)
        self.create_timer(.05, self.tick)
        self.create_timer(1., self.publish_status)
        self.publish_status()

    def tf_callback(self, robot, msg, is_static):
        for tr in msg.transforms:
            try:
                if is_static:
                    self.buffers[robot].set_transform_static(tr, robot)
                else:
                    self.buffers[robot].set_transform(tr, robot)
            except Exception as exc:
                self.get_logger().warn(f'Invalid TF from {robot}: {exc}', throttle_duration_sec=5.)

    def publish_status(self):
        payload = dict(state=self.state, reason=self.reason, source=self.source, target=self.target,
                       pairs=len(self.pairs), required_pairs=int(self.settings['min_pairs']),
                       registry=str(self.cfg['registry_path']), inputs=self.input_diagnostics(),
                       fit_input_path=self.fit_input_path,
                       acceptance={key:self.settings[key] for key in
                                   ('min_overlap','inlier_distance_m','max_inlier_rmse_m')})
        self.pub.publish(String(data=json.dumps(payload,allow_nan=False)))

    def input_diagnostics(self):
        now = self.get_clock().now().nanoseconds/1e9
        def age(msg):
            return now-(msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
        finite = lambda v: float(v) if v is not None and math.isfinite(v) else None
        result = {}
        for robot in self.robots:
            pose = self.poses.get(robot); scan = self.latest_scans.get(robot)
            result[robot] = dict(
                **self.input_counts[robot], scan_topic=self.specs[robot].scan_topic,
                pose_topic=self.specs[robot].pose_topic,
                scan_age_sec=finite(age(scan)) if scan is not None else None,
                scan_age_on_arrival_sec=finite(self.scan_arrival_ages.get(robot)),
                pose_age_sec=finite(age(pose)) if pose is not None else None,
                pose_frame=pose.header.frame_id if pose is not None else None,
                expected_frame=self.specs[robot].frame,
                pose_variances=[finite(pose.pose.covariance[i]) for i in (0,7,35)]
                               if pose is not None else None,
                refresh_requests=self.pose_refresh.get(robot,{}).get('requests',0),
                pending_scans=len(self.raw[robot]), error=self.input_errors[robot])
        return result

    def receive_pose(self, robot, msg):
        self.poses[robot] = msg
        self.input_counts[robot]['poses'] += 1

    def start(self, request, response):
        if self.future is not None or self.state in ('PREPARING','COLLECTING'):
            response.success=False; response.message='Already preparing/collecting/fitting'; return response
        try:
            self.versions = {r: s.fingerprint() for r,s in self.specs.items()}
            RelationGraph.load(self.cfg['registry_path'], self.specs)
        except Exception as exc:
            response.success=False;response.message=str(exc);return response
        self.anchors = {}; self.pairs = []
        self.fit_input_path = ''
        self.raw = {r: deque(maxlen=80) for r in self.robots}
        self.ready = {r: deque(maxlen=80) for r in self.robots}
        self.last_stamp = {r: -1 for r in self.robots}
        self.input_errors = {r: '' for r in self.robots}
        self.started = time.monotonic()
        if self.refresh_amcl_on_start:
            self.refresh_started_ns = self.get_clock().now().nanoseconds
            self.pose_refresh = {r: dict(
                initial_pose_count=self.input_counts[r]['poses'],
                initial_stamp=self.pose_stamp_ns(self.poses.get(r)),
                requests=0, pending=None, sent_at=0., next_send=self.started)
                for r in self.robots}
            self.state, self.reason = 'PREPARING', 'Refreshing AMCL; waiting for newly published valid poses'
        else:
            self.pose_refresh = {}
            self.state, self.reason = 'COLLECTING', 'Waiting for timestamped scans and localization TF'
        response.success=True; response.message=self.reason+'; keep both robots stationary'
        self.publish_status()
        return response

    @staticmethod
    def pose_stamp_ns(msg):
        return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec if msg is not None else -1

    def clear_refresh_requests(self):
        for robot, entry in self.pose_refresh.items():
            future = entry['pending']
            if future is not None:
                if not future.done():
                    self.refresh_clients[robot].remove_pending_request(future)
                    future.cancel()
                entry['pending'] = None

    def prepare_localization(self):
        """Bounded async no-motion updates before any scan anchor is recorded.

        A service response only acknowledges the request. A new, timestamped
        AMCL pose with acceptable covariance is the readiness condition.
        """
        now = time.monotonic()
        if now-self.started > 15.:
            self.clear_refresh_requests()
            self.state, self.reason = 'REJECTED', 'AMCL refresh timeout; inspect inputs for each robot'
            self.publish_status(); return
        ready = []
        for robot, entry in self.pose_refresh.items():
            client = self.refresh_clients[robot]
            future = entry['pending']
            if future is not None:
                if future.done():
                    try:
                        future.result()
                    except Exception as exc:
                        self.input_errors[robot] = f'No-motion service failed: {exc}'
                    entry['pending'] = None
                elif now-entry['sent_at'] >= 2.:
                    client.remove_pending_request(future);future.cancel()
                    entry['pending'] = None
            try:
                self.validate_pose(robot)
                if (self.input_counts[robot]['poses'] <= entry['initial_pose_count'] or
                        self.pose_stamp_ns(self.poses.get(robot)) <= entry['initial_stamp'] or
                        self.pose_stamp_ns(self.poses.get(robot)) <
                        self.refresh_started_ns-int(self.settings['max_scan_age_sec']*1e9)):
                    raise ValueError('Waiting for a newly published AMCL pose after refresh')
                ready.append(robot)
                self.input_errors[robot] = ''
                continue
            except ValueError as exc:
                self.input_errors[robot] = str(exc)
            if entry['pending'] is None and now >= entry['next_send'] and entry['requests'] < 8:
                if not client.service_is_ready():
                    self.input_errors[robot] += f'; waiting for /{robot}/request_nomotion_update'
                    continue
                try:
                    entry['pending'] = client.call_async(Empty.Request())
                    entry['requests'] += 1;entry['sent_at'] = now;entry['next_send'] = now+1.
                except Exception as exc:
                    entry['next_send'] = now+1.
                    self.input_errors[robot] += f'; no-motion call failed: {exc}'
        self.reason = f'Refreshing AMCL; fresh valid poses={ready}; keep both robots stationary'
        if len(ready) == len(self.robots):
            self.clear_refresh_requests()
            # No queued scans/anchors from before localization settled.
            self.raw = {r: deque(maxlen=80) for r in self.robots}
            self.ready = {r: deque(maxlen=80) for r in self.robots}
            self.last_stamp = {r: -1 for r in self.robots}
            self.anchors = {};self.pairs = [];self.started = now
            self.state, self.reason = 'COLLECTING', 'Fresh AMCL poses received; collecting timestamped scans'
            self.publish_status()

    def cancel(self, request, response):
        if self.future is not None:
            response.success=False; response.message='Fitting in progress; wait for completion'; return response
        self.clear_refresh_requests()
        self.state, self.reason = 'IDLE', 'Cancelled; previous registry unchanged'
        response.success=True; response.message=self.reason; self.publish_status(); return response

    def receive_scan(self, robot, msg):
        self.latest_scans[robot] = msg
        self.input_counts[robot]['scans'] += 1
        self.scan_arrival_ages[robot] = (
            self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
        if self.state == 'COLLECTING':
            ns = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            if ns > self.last_stamp[robot]:
                self.last_stamp[robot] = ns
                self.raw[robot].append((time.monotonic(), msg))

    def convert(self, robot, msg):
        spec, buffer = self.specs[robot], self.buffers[robot]
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now()-stamp).nanoseconds/1e9
        if abs(age) > float(self.settings['max_scan_age_sec']):
            raise ScanTimeError(f'Scan age={age:.3f}s outside +/-{self.settings["max_scan_age_sec"]:.3f}s; '
                                'check queue latency and robot clock synchronization')
        self.validate_pose(robot)
        def lookup(target, source):
            try:
                return transform_to_se2(buffer.lookup_transform(target,source,stamp).transform)
            except tf2_ros.TransformException as exc:
                raise tf2_ros.TransformException(
                    f'TF {target} <- {source} at scan {stamp.nanoseconds/1e9:.6f}s: {exc}') from exc
        odom_base = lookup(spec.odom_frame, spec.base_frame)
        odom_laser = lookup(spec.odom_frame, msg.header.frame_id)
        map_base = lookup(spec.frame, spec.base_frame)
        if robot not in self.anchors:
            self.anchors[robot] = dict(odom_base=odom_base, map_base=map_base)
        anchor = self.anchors[robot]
        dt, da = transform_difference(anchor['odom_base'], odom_base)
        if dt > self.settings['max_stationary_translation_m'] or da > self.settings['max_stationary_yaw_rad']:
            raise RuntimeError('Robot moved during encounter; stop and start a fresh collection')
        dt, da = transform_difference(anchor['map_base'], map_base)
        if dt > self.settings['max_localization_translation_m'] or da > self.settings['max_localization_yaw_rad']:
            raise RuntimeError('Localization jumped during collection; verify pose and retry')
        points = transform_points(inverse(anchor['odom_base']) @ odom_laser, scan_points(msg))
        return points, stamp.nanoseconds

    def validate_pose(self, robot):
        spec = self.specs[robot]
        pose = self.poses.get(robot)
        if pose is None:
            raise ValueError(f'No AMCL pose received on {spec.pose_topic}; refresh localization')
        if pose.header.frame_id != spec.frame:
            raise ValueError(f'AMCL frame={pose.header.frame_id!r}, expected {spec.frame!r}')
        pose_age = (self.get_clock().now()-Time.from_msg(pose.header.stamp)).nanoseconds/1e9
        if abs(pose_age) > self.settings['pose_max_age_sec']:
            raise ValueError(f'AMCL pose age={pose_age:.3f}s outside +/-{self.settings["pose_max_age_sec"]:.3f}s; '
                             'refresh pose and check clock synchronization')
        cov = np.asarray(pose.pose.covariance)
        if (not np.isfinite(cov).all() or min(cov[0],cov[7],cov[35]) < 0 or
                max(cov[0],cov[7]) > self.settings['max_pose_xy_variance'] or
                cov[35] > self.settings['max_pose_yaw_variance']):
            raise ValueError(f'AMCL covariance unsuitable: var_x={cov[0]:.5f}, var_y={cov[7]:.5f}, '
                             f'var_yaw={cov[35]:.5f}; verify localization')

    def tick(self):
        if self.future is not None and self.future.done():
            future, self.future = self.future, None
            try:
                self.commit(future.result())
            except Exception as exc:
                self.state, self.reason = 'REJECTED', str(exc)
                self.get_logger().error(self.reason)
                if self.fit_input_path:
                    self.get_logger().info(f'Fit inputs retained: {self.fit_input_path}')
            self.publish_status()
        if self.state == 'PREPARING':
            self.prepare_localization()
            return
        if self.state != 'COLLECTING':
            return
        if time.monotonic()-self.started > self.settings['collection_timeout_sec']:
            self.state, self.reason = 'REJECTED', 'Collection timeout: '+self.reason
            self.publish_status(); return
        for robot in self.robots:
            while self.raw[robot]:
                arrival, msg = self.raw[robot][0]
                try:
                    item = self.convert(robot, msg)
                except ScanTimeError as exc:
                    self.input_errors[robot] = str(exc)
                    self.reason = f'{robot}: {exc}'
                    self.input_counts[robot]['dropped_time'] += 1
                    self.raw[robot].popleft()
                    continue  # Drain unusable scans now, not one every TF timeout.
                except RuntimeError as exc:
                    self.state, self.reason = 'REJECTED', f'{robot}: {exc}'
                    self.input_errors[robot] = str(exc)
                    self.publish_status(); return
                except Exception as exc:
                    self.reason = f'{robot}: {exc}'
                    self.input_errors[robot] = str(exc)
                    if time.monotonic()-arrival >= self.settings['tf_wait_sec']:
                        self.input_counts[robot]['dropped_wait'] += 1
                        self.raw[robot].popleft()
                        continue
                    break  # Keep the exact scan timestamp while TF is arriving.
                self.raw[robot].popleft()
                self.ready[robot].append(item)
                self.input_errors[robot] = ''
                break  # Bound work: one valid conversion per robot per timer tick.
        a, b = self.ready[self.source], self.ready[self.target]
        while a and b:
            pa, ta = a[0]; pb, tb = b[0]
            if abs(ta-tb)/1e9 > self.settings['max_stamp_skew_sec']:
                (a if ta < tb else b).popleft()
                self.reason = 'Waiting for synchronized scan pair'
                continue
            a.popleft(); b.popleft()
            self.pairs.append((pa,pb,ta,tb))
        if self.pairs:
            duration = (self.pairs[-1][2]-self.pairs[0][2])/1e9
            self.reason = f'Collecting stationary pairs; time span={duration:.2f}s'
            if len(self.pairs) >= self.settings['min_pairs'] and duration >= self.settings['min_duration_sec']:
                self.state, self.reason = 'FITTING', 'Rigid multi-start fit and held-out scan checks'
                path = self.cfg['registry_path'].parent/'diagnostics'/f'fit_input_{uuid.uuid4().hex}.npz'
                try:
                    save_fit_input(path, self.pairs, self.anchors, self.source, self.target,
                                   self.settings, self.versions)
                    self.fit_input_path = str(path)
                    self.get_logger().info(f'Fit inputs captured: {path}')
                except Exception as exc:
                    self.get_logger().warn(f'Could not capture fit inputs: {exc}')
                self.future = self.worker.submit(solve_encounter, list(self.pairs), self.anchors,
                                                  self.source, self.target, self.settings)
                self.publish_status()

    def commit(self, result):
        matrix, relative, report, source_points, target_points = result
        if {r:s.fingerprint() for r,s in self.specs.items()} != self.versions:
            raise ValueError('Map changed during encounter; nothing committed')
        path = self.cfg['registry_path']; path.parent.mkdir(parents=True,exist_ok=True)
        encounter_id = uuid.uuid4().hex
        report.update(encounter_id=encounter_id, recorded_unix_sec=time.time(),
                      operator_selected_pair=True, settings=dict(self.settings))
        # Serialize read/merge/write across pair-initializer processes.
        with path.with_suffix('.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            graph = RelationGraph.load(path,self.specs)
            graph.add(self.source,self.target,matrix,report,
                      self.settings['cycle_translation_gate_m'],self.settings['cycle_yaw_gate_rad'])
            report_path = path.parent/f'encounter_{encounter_id}.json'
            report_path.write_text(json.dumps(dict(source=self.source,target=self.target,
                                                   matrix=matrix.tolist(),report=report),indent=2))
            graph.save(path)
        try:
            self.publish_overlay(relative,source_points,target_points)
        except Exception as exc:
            self.get_logger().warn(f'Relation saved, but overlay publication failed: {exc}')
        self.state, self.reason = 'ACCEPTED', f'Relation saved; independently verify at another location. Report: {report_path}'
        self.get_logger().info(self.reason)

    def publish_overlay(self, relative, source_points, target_points):
        array = MarkerArray()
        for index, points in enumerate((transform_points(relative,source_points),target_points)):
            world = transform_points(self.anchors[self.target]['map_base'],points)
            marker = Marker();marker.header.frame_id=self.specs[self.target].frame
            marker.header.stamp=self.get_clock().now().to_msg();marker.ns='relation_overlay';marker.id=index
            marker.type=Marker.POINTS;marker.action=Marker.ADD;marker.pose.orientation.w=1.
            marker.scale.x=marker.scale.y=.035;marker.color.a=1.
            marker.color.r=1. if index==0 else 0.;marker.color.g=0. if index==0 else 1.
            marker.points=[Point(x=float(x),y=float(y),z=.15) for x,y in world]
            array.markers.append(marker)
        self.markers.publish(array)

    def destroy_node(self):
        self.clear_refresh_requests()
        self.worker.shutdown(wait=False,cancel_futures=True)
        return super().destroy_node()


def main():
    rclpy.init();node=None
    try:
        node=EncounterInitializer();rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
