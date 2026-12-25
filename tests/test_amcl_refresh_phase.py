"""AMCL refresh must wait for new pose messages, not Empty service replies."""
from collections import deque
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import json
import tempfile
import time
import unittest
from unittest.mock import patch

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time
from rclpy.clock import ClockType
from std_srvs.srv import Trigger
from map_relations import load_config
from map_relation_initializer import EncounterInitializer

ROOT=Path(__file__).resolve().parents[1]


class FakeClient:
    def __init__(self,ready=True):self.ready=ready;self.calls=[];self.removed=[]
    def service_is_ready(self):return self.ready
    def call_async(self,request):
        f=Future();self.calls.append(f);return f
    def remove_pending_request(self,future):self.removed.append(future)


def pose(seconds):
    msg=PoseWithCovarianceStamped();msg.header.stamp.sec=seconds;msg.header.frame_id='map'
    msg.pose.pose.orientation.w=1.
    msg.pose.covariance[0]=msg.pose.covariance[7]=msg.pose.covariance[35]=.003
    return msg


class RefreshPhaseTests(unittest.TestCase):
    def node(self):
        cfg,specs=load_config(ROOT/'config/map_relations.yaml')
        # Tests must not depend on yesterday's real registry after a map rescan.
        temporary = tempfile.TemporaryDirectory(prefix='amcl_refresh_test_')
        self.addCleanup(temporary.cleanup)
        cfg['registry_path'] = Path(temporary.name)/'relations.json'
        node=object.__new__(EncounterInitializer);node.cfg=cfg;node.specs=specs
        node.settings=cfg['matching'];node.robots=('robot1','robot2');node.source='robot1';node.target='robot2'
        node.state='IDLE';node.future=None;node.refresh_amcl_on_start=True;node.pose_refresh={}
        node.refresh_clients={r:FakeClient() for r in node.robots}
        node.poses={r:pose(60) for r in node.robots}
        node.input_counts={r:dict(scans=0,poses=2,dropped_time=0,dropped_wait=0) for r in node.robots}
        node.input_errors={r:'' for r in node.robots};node.publish_status=lambda:None
        node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.2,clock_type=ClockType.ROS_TIME))
        return node

    def begin(self,node,monotonic=0):
        with patch('map_relation_initializer.time.monotonic',return_value=monotonic):
            response=node.start(Trigger.Request(),Trigger.Response())
        self.assertTrue(response.success,response.message);self.assertEqual(node.state,'PREPARING')

    def test_service_responses_alone_never_authorize_collection(self):
        node=self.node();self.begin(node)
        with patch('map_relation_initializer.time.monotonic',return_value=.1):node.tick()
        for client in node.refresh_clients.values():client.calls[-1].set_result(object())
        with patch('map_relation_initializer.time.monotonic',return_value=.2):node.tick()
        self.assertEqual(node.state,'PREPARING');self.assertFalse(node.anchors)
        for r in node.robots:self.assertEqual(len(node.refresh_clients[r].calls),1)

    def test_waits_for_both_new_valid_poses_then_records_only_new_scans(self):
        node=self.node();self.begin(node)
        with patch('map_relation_initializer.time.monotonic',return_value=.1):node.tick()
        node.receive_pose('robot1',pose(100))
        with patch('map_relation_initializer.time.monotonic',return_value=.3):node.tick()
        self.assertEqual(node.state,'PREPARING')
        node.receive_pose('robot2',pose(100))
        # Even if the service future has not been delivered yet, a new valid
        # pose is stronger evidence. Remove local outstanding futures on exit.
        with patch('map_relation_initializer.time.monotonic',return_value=.4):node.tick()
        self.assertEqual(node.state,'COLLECTING');self.assertEqual(node.started,.4)
        self.assertFalse(node.anchors);self.assertFalse(node.pairs)
        self.assertTrue(all(not q for q in node.raw.values()))
        self.assertTrue(all(client.removed for client in node.refresh_clients.values()))

    def test_republished_old_pose_and_bad_covariance_are_not_refreshes(self):
        node=self.node();self.begin(node)
        for r in node.robots:node.receive_pose(r,pose(60))
        with patch('map_relation_initializer.time.monotonic',return_value=.1):node.tick()
        self.assertEqual(node.state,'PREPARING')
        for r in node.robots:
            msg=pose(100);msg.pose.covariance[0]=.2;node.receive_pose(r,msg)
        with patch('map_relation_initializer.time.monotonic',return_value=.2):node.tick()
        self.assertEqual(node.state,'PREPARING')
        self.assertIn('covariance',node.input_errors['robot1'])

    def test_missing_service_times_out_without_writing_relation(self):
        node=self.node();self.begin(node)
        for client in node.refresh_clients.values():client.ready=False
        with patch('map_relation_initializer.time.monotonic',return_value=.1):node.tick()
        self.assertIn('request_nomotion_update',node.input_errors['robot1'])
        with patch('map_relation_initializer.time.monotonic',return_value=15.1):node.tick()
        self.assertEqual(node.state,'REJECTED');self.assertIn('refresh timeout',node.reason)
        self.assertTrue(all(not client.calls for client in node.refresh_clients.values()))

    def test_requests_are_spaced_and_bounded_while_no_pose_arrives(self):
        node=self.node();self.begin(node)
        for i in range(120):
            with patch('map_relation_initializer.time.monotonic',return_value=i*.1):node.tick()
            for client in node.refresh_clients.values():
                if client.calls and not client.calls[-1].done():client.calls[-1].set_result(object())
        self.assertEqual(node.state,'PREPARING')
        self.assertTrue(all(len(client.calls)==8 for client in node.refresh_clients.values()))

    def test_stuck_future_is_removed_and_cancel_stops_refresh(self):
        node=self.node();self.begin(node)
        with patch('map_relation_initializer.time.monotonic',return_value=.1):node.tick()
        with patch('map_relation_initializer.time.monotonic',return_value=2.2):node.tick()
        self.assertTrue(all(client.removed for client in node.refresh_clients.values()))
        response=node.cancel(Trigger.Request(),Trigger.Response())
        self.assertTrue(response.success);self.assertEqual(node.state,'IDLE')
        counts=[len(c.calls) for c in node.refresh_clients.values()]
        with patch('map_relation_initializer.time.monotonic',return_value=3.):node.tick()
        self.assertEqual(counts,[len(c.calls) for c in node.refresh_clients.values()])

    def test_manual_refresh_mode_keeps_the_previous_collection_entry_point(self):
        node=self.node();node.refresh_amcl_on_start=False
        response=node.start(Trigger.Request(),Trigger.Response())
        self.assertTrue(response.success);self.assertEqual(node.state,'COLLECTING')
        self.assertFalse(node.pose_refresh)

    def test_start_is_refused_while_preparing(self):
        node=self.node();self.begin(node)
        response=node.start(Trigger.Request(),Trigger.Response())
        self.assertFalse(response.success);self.assertEqual(node.state,'PREPARING')

    def test_stale_map_version_is_still_refused_before_refresh(self):
        node=self.node()
        stale=dict(schema_version=1,convention='T_target_source',edges=[],
                   maps={r:dict(yaml='old_yaml',image='old_image') for r in node.robots})
        node.cfg['registry_path'].write_text(json.dumps(stale))
        response=node.start(Trigger.Request(),Trigger.Response())
        self.assertFalse(response.success)
        self.assertIn('fingerprint',response.message)
        self.assertEqual(node.state,'IDLE')
        self.assertTrue(all(not client.calls for client in node.refresh_clients.values()))


if __name__=='__main__':unittest.main()
