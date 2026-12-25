"""Encounter input regressions: late AMCL join, delayed TF and stale queues."""
from collections import deque
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
import json
import time
import unittest
from unittest.mock import patch

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
import tf2_ros

from map_relations import load_config
from map_relation_initializer import EncounterInitializer, ScanTimeError
from map_relation_registry import MapRelationRegistry

ROOT=Path(__file__).resolve().parents[1]


def scan(seconds=100):
    msg=LaserScan();msg.header.stamp.sec=seconds;msg.header.frame_id='rplidar_link'
    msg.range_min=.1;msg.range_max=6.;msg.angle_min=-1.;msg.angle_increment=.02
    msg.ranges=[2.]*80
    return msg


def pose(seconds=100):
    msg=PoseWithCovarianceStamped();msg.header.stamp.sec=seconds;msg.header.frame_id='map'
    msg.pose.pose.orientation.w=1.
    msg.pose.covariance[0]=msg.pose.covariance[7]=msg.pose.covariance[35]=.01
    return msg


class EncounterInputTests(unittest.TestCase):
    def input_node(self):
        cfg,specs=load_config(ROOT/'config/map_relations.yaml')
        node=object.__new__(EncounterInitializer)
        node.settings=cfg['matching'];node.specs=specs;node.robots=('robot1','robot2')
        node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.2,clock_type=ClockType.ROS_TIME))
        node.poses={'robot1':pose()};node.anchors={};node.pose_refresh={}
        node.latest_scans={};node.scan_arrival_ages={}
        node.input_errors={r:'' for r in node.robots}
        node.input_counts={r:dict(scans=0,poses=0,dropped_time=0,dropped_wait=0) for r in node.robots}
        node.buffers={'robot1':SimpleNamespace(lookup_transform=self.identity_tf)}
        return node

    @staticmethod
    def identity_tf(*args):
        tr=TransformStamped();tr.transform.rotation.w=1.
        return tr

    def queue_node(self):
        node=self.input_node();node.source='robot1';node.target='robot2'
        node.state='COLLECTING';node.future=None;node.started=time.monotonic()
        node.raw={r:deque() for r in node.robots};node.ready={r:deque() for r in node.robots}
        node.pairs=[];node.publish_status=lambda:None
        return node

    def test_both_nodes_request_cached_amcl_pose_with_transient_local_qos(self):
        for cls in (EncounterInitializer,MapRelationRegistry):
            subscriptions=[]
            params=dict(config=str(ROOT/'config/map_relations.yaml'),source_robot='robot1',target_robot='robot2',
                        refresh_amcl_on_start=False, max_inlier_rmse_m=.10, topic_prefix='/map_relations')
            def subscribe(kind,topic,callback,qos):
                subscriptions.append((kind,topic,callback,qos));return object()
            with ExitStack() as stack:
                stack.enter_context(patch.object(Node,'__init__',return_value=None))
                stack.enter_context(patch.object(cls,'declare_parameter',return_value=None))
                stack.enter_context(patch.object(cls,'get_parameter',side_effect=lambda key:SimpleNamespace(value=params[key])))
                stack.enter_context(patch.object(cls,'create_subscription',side_effect=subscribe))
                stack.enter_context(patch.object(cls,'create_publisher',return_value=SimpleNamespace(publish=lambda msg:None)))
                stack.enter_context(patch.object(cls,'create_timer',return_value=None))
                stack.enter_context(patch.object(cls,'create_service',return_value=None))
                stack.enter_context(patch.object(cls,'get_clock',return_value=SimpleNamespace(now=lambda:Time(seconds=100))))
                node=cls()
                try:
                    if cls is EncounterInitializer:
                        self.assertEqual(node.prefix, '/map_relations/robot1_to_robot2')
                        self.assertEqual(node.settings['max_inlier_rmse_m'], .10)
                        self.assertEqual(node.cfg['matching']['max_inlier_rmse_m'], .09)
                        self.assertEqual(node.settings['min_overlap'], .60)
                    selected=[item for item in subscriptions if item[0] is PoseWithCovarianceStamped]
                    self.assertEqual(len(selected),2)
                    for _,topic,callback,qos in selected:
                        self.assertEqual(qos.durability,DurabilityPolicy.TRANSIENT_LOCAL)
                        self.assertEqual(qos.reliability,ReliabilityPolicy.RELIABLE)
                        self.assertEqual(qos.depth,1)
                        cached=pose();callback(cached)
                        self.assertIs(node.poses[topic.split('/')[1]],cached)
                finally:
                    if cls is EncounterInitializer:node.worker.shutdown(wait=True)

    def test_stale_queue_is_drained_before_trying_fresh_scan(self):
        node=self.queue_node();old=[scan(80),scan(90),scan(95)];fresh=scan(100)
        for msg in old+[fresh]:node.raw['robot1'].append((time.monotonic(),msg))
        # Actual convert() checks timestamps; no fake 'latest TF' fallback.
        node.tick()
        self.assertEqual(node.input_counts['robot1']['dropped_time'],3)
        self.assertFalse(node.raw['robot1'])
        self.assertEqual(node.ready['robot1'][0][1],100*10**9)
        self.assertFalse(node.input_errors['robot1'])

    def test_delayed_tf_keeps_original_scan_and_retries_exact_timestamp(self):
        node=self.queue_node();msg=scan();node.raw['robot1'].append((time.monotonic(),msg))
        requested=[];available=False
        def lookup(target,source,stamp):
            requested.append(stamp.nanoseconds)
            if not available:raise tf2_ros.ExtrapolationException('latest odom is 99.95s')
            return self.identity_tf()
        node.buffers['robot1']=SimpleNamespace(lookup_transform=lookup)
        node.tick()
        self.assertEqual(len(node.raw['robot1']),1)
        self.assertIn('odom <- base_link',node.input_errors['robot1'])
        self.assertIn('100.000000s',node.input_errors['robot1'])
        available=True;node.tick()
        self.assertFalse(node.raw['robot1'])
        self.assertTrue(node.ready['robot1'])
        self.assertTrue(all(ns==100*10**9 for ns in requested))

    def test_expired_missing_input_does_not_hold_newer_ready_scan(self):
        node=self.queue_node();expired=scan(99);fresh=scan(100)
        node.raw['robot1'].append((time.monotonic()-3,expired))
        node.raw['robot1'].append((time.monotonic(),fresh))
        original=node.convert
        def convert(robot,msg):
            if msg is expired:raise ValueError('Input never became available')
            return original(robot,msg)
        node.convert=convert;node.tick()
        self.assertEqual(node.input_counts['robot1']['dropped_wait'],1)
        self.assertFalse(node.raw['robot1'])
        self.assertEqual(node.ready['robot1'][0][1],100*10**9)

    def test_pose_age_frame_and_covariance_have_distinct_reasons(self):
        node=self.input_node()
        for value,pattern in ((None,'No AMCL pose received'),(pose(60),'pose age=40.200s')):
            node.poses['robot1']=value
            with self.assertRaisesRegex(ValueError,pattern):node.convert('robot1',scan())
        node.poses['robot1']=pose();node.poses['robot1'].header.frame_id='wrong_map'
        with self.assertRaisesRegex(ValueError,"AMCL frame='wrong_map'"):node.convert('robot1',scan())
        node.poses['robot1']=pose();node.poses['robot1'].pose.covariance[0]=.2
        with self.assertRaisesRegex(ValueError,'var_x=0.20000'):node.convert('robot1',scan())

    def test_arrival_age_is_separate_from_waiting_in_queue(self):
        node=self.queue_node();node.last_stamp={r:-1 for r in node.robots}
        msg=scan();node.receive_scan('robot1',msg)
        self.assertAlmostEqual(node.scan_arrival_ages['robot1'],.2)
        node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=104.2,clock_type=ClockType.ROS_TIME))
        diag=node.input_diagnostics()['robot1']
        self.assertAlmostEqual(diag['scan_age_sec'],4.2)
        self.assertAlmostEqual(diag['scan_age_on_arrival_sec'],.2)
        self.assertEqual(diag['pending_scans'],1)
        self.assertIsNone(node.input_diagnostics()['robot2']['pose_frame'])
        node.poses['robot1'].pose.covariance[0]=float('nan')
        json.dumps(node.input_diagnostics(),allow_nan=False)

    def test_robot_motion_still_rejects_collection(self):
        node=self.queue_node();node.raw['robot1'].append((time.monotonic(),scan()))
        node.convert=lambda *args:(_ for _ in ()).throw(RuntimeError('Robot moved'))
        node.tick();self.assertEqual(node.state,'REJECTED')
        self.assertIn('Robot moved',node.reason)

    def test_future_scan_is_rejected_without_weakening_time_gate(self):
        node=self.input_node()
        with self.assertRaisesRegex(ScanTimeError,'age=-9.800s'):
            node.convert('robot1',scan(110))
        self.assertFalse(node.anchors)


if __name__=='__main__':unittest.main()
