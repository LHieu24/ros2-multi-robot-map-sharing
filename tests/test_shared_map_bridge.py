"""ROS messages with in-process callbacks: no DDS/hardware claims."""
import copy
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from geometry_msgs.msg import PoseArray, Pose
from map_relations import RelationGraph, se2
from shared_map_geometry import Grid
from shared_map_bridge import SharedMapBridge
from test_shared_obstacle_manager import manager


class Recorder:
    def __init__(self): self.messages=[]
    def publish(self,msg): self.messages.append(copy.deepcopy(msg))


def bridge():
    node=object.__new__(SharedMapBridge)
    node.reference='robot1';node.timeout=2.
    node.specs={r:SimpleNamespace(frame='map') for r in ('robot1','robot2','robot3')}
    node.grids={r:Grid(1.,0.,0.,15,15) for r in node.specs}
    node.grid_versions={r:{} for r in node.specs}
    node.graph=RelationGraph(node.grid_versions)
    node.graph.add('robot2','robot1',se2(8.,0.,1.5707963267948966),{})
    # 3 knows only 2: the registry must supply the chained relation to 1.
    from map_relations import inverse
    node.graph.add('robot3','robot2',inverse(se2(8.,0.,1.5707963267948966))@se2(1.,0.),{})
    node.refresh=lambda:True
    node.pinned=None;node.blocked=False;node.snapshot=None
    node.forwarded_pairs={r:0 for r in node.specs}
    node.last_snapshot_ns=-1;node.snapshot_pending=False;node.snapshots_forwarded=0
    node.pending={r:{} for r in node.specs};node.last={r:-1 for r in node.specs}
    node.inputs={(r,k):Recorder() for r in node.specs for k in ('occupied','free')}
    node.outputs={r:Recorder() for r in node.specs};node.status=Recorder()
    return node


def region(node,robot,cells,stamp):
    msg=PoseArray();msg.header.frame_id='map';msg.header.stamp.sec=stamp
    for c in cells:
        p=Pose();p.position.x,p.position.y=node.grids[robot].center(c);p.orientation.w=1.
        msg.poses.append(p)
    return msg


class BridgeTests(unittest.TestCase):
    def test_earlier_occupied_pair_cannot_be_overtaken_by_later_free(self):
        node=bridge()
        for stamp,occ,free in [(10,{(2,3)},set()),(11,set(),{(2,3)})]:
            node.receive('robot2','occupied',region(node,'robot2',occ,stamp))
            node.receive('robot2','free',region(node,'robot2',free,stamp))
        node.receive('robot2','occupied',region(node,'robot2',{(2,3)},12))
        node.receive('robot2','occupied',region(node,'robot2',set(),13))
        node.receive('robot2','free',region(node,'robot2',{(2,3)},13))
        self.assertEqual(node.forwarded_pairs['robot2'],2)
        node.receive('robot2','free',region(node,'robot2',set(),12))
        stamps=[m.header.stamp.sec for m in node.inputs['robot2','occupied'].messages]
        self.assertEqual(stamps,[10,11,12,13])
        fusion=manager();fusion.res=1.
        for om,fm in zip(node.inputs['robot2','occupied'].messages,node.inputs['robot2','free'].messages):
            fusion.process_observation('robot2',om.header.stamp.sec,fusion.to_cells(om),fusion.to_cells(fm))
        self.assertEqual(fusion.shared,{(4,2)})

    def test_duplicate_half_does_not_replace_occupied_evidence(self):
        node=bridge()
        node.receive('robot2','occupied',region(node,'robot2',{(2,3)},10))
        node.receive('robot2','occupied',region(node,'robot2',set(),10))
        node.receive('robot2','free',region(node,'robot2',set(),10))
        self.assertTrue(node.inputs['robot2','occupied'].messages[-1].poses)

    def test_expired_partial_unblocks_newer_complete_pair(self):
        node=bridge()
        node.receive('robot2','occupied',region(node,'robot2',{(2,3)},10))
        node.pending['robot2'][10000000000]['arrival']-=3.
        node.receive('robot2','occupied',region(node,'robot2',set(),11))
        node.receive('robot2','free',region(node,'robot2',{(2,3)},11))
        node.tick()
        self.assertEqual(node.last['robot2'],11000000000)

    def test_older_snapshot_cannot_resurrect_a_deleted_obstacle(self):
        node=bridge()
        node.receive_snapshot(region(node,'robot1',{(4,2)},10))
        node.receive_snapshot(region(node,'robot1',set(),11))
        node.receive_snapshot(region(node,'robot1',{(4,2)},10))
        self.assertTrue(all(not p.messages[-1].poses for p in node.outputs.values()))
        self.assertEqual(node.snapshots_forwarded,2)

    def test_invalid_snapshot_does_not_replace_a_good_pending_snapshot(self):
        node=bridge();node.refresh=lambda:False
        good=region(node,'robot1',{(4,2)},10)
        node.receive_snapshot(good)
        bad=region(node,'robot1',{(4,2)},11);bad.poses[0].position.x=float('nan')
        node.receive_snapshot(bad)
        self.assertEqual(node.snapshot.header.stamp.sec,10)
        node.refresh=lambda:True
        node.tick()
        self.assertTrue(node.outputs['robot2'].messages[-1].poses)
        self.assertFalse(node.snapshot_pending)

    def test_three_robots_add_delete_both_ways_and_full_empty_replacement(self):
        node=bridge();fusion=manager();fusion.res=1.;fusion.free_streak['robot3']={}
        def send(robot,occ,free,stamp):
            node.receive(robot,'free',region(node,robot,free,stamp))
            node.receive(robot,'occupied',region(node,robot,occ,stamp))
            om=node.inputs[robot,'occupied'].messages[-1]
            fm=node.inputs[robot,'free'].messages[-1]
            self.assertEqual(om.header.stamp,fm.header.stamp)
            self.assertEqual(om.header.stamp.sec,stamp)
            fusion.process_observation(robot,stamp,fusion.to_cells(om),fusion.to_cells(fm))
            node.receive_snapshot(region(node,'robot1',fusion.shared,stamp))
        send('robot2',{(2,3)},set(),10)
        self.assertEqual(fusion.shared,{(4,2)})
        self.assertEqual(node.grids['robot3'].cells((p.position.x,p.position.y) for p in node.outputs['robot3'].messages[-1].poses),{(3,2)})
        send('robot3',set(),{(3,2)},11)
        self.assertTrue(fusion.shared)
        send('robot3',set(),{(3,2)},12)
        self.assertFalse(fusion.shared)
        self.assertTrue(all(not p.messages[-1].poses for p in node.outputs.values()))
        send('robot1',{(4,2)},set(),13)
        self.assertTrue(node.outputs['robot2'].messages[-1].poses)
        send('robot2',set(),{(2,3)},14)
        send('robot2',set(),{(2,3)},15)
        self.assertFalse(fusion.shared)

    def test_pairing_duplicates_bad_frame_and_snapshot_cannot_feed_evidence(self):
        node=bridge();m=region(node,'robot2',{(2,3)},10)
        node.receive('robot2','occupied',m)
        self.assertFalse(node.inputs['robot2','occupied'].messages)
        node.receive('robot2','free',region(node,'robot2',set(),11))
        self.assertFalse(node.inputs['robot2','free'].messages)
        node.receive('robot2','free',region(node,'robot2',set(),10))
        self.assertEqual(len(node.inputs['robot2','occupied'].messages),1)
        node.receive('robot2','occupied',m);node.receive('robot2','free',m)
        self.assertEqual(len(node.inputs['robot2','occupied'].messages),1)
        m.header.frame_id='wrong';m.header.stamp.sec=12
        node.receive('robot2','occupied',m)
        self.assertNotIn(12000000000,node.pending['robot2'])
        before=sum(len(pub.messages) for pub in node.inputs.values())
        node.receive_snapshot(region(node,'robot1',{(4,2)},15))
        self.assertEqual(before,sum(len(pub.messages) for pub in node.inputs.values()))

    def test_missing_route_does_not_publish_fake_empty_state(self):
        node=bridge();node.graph=RelationGraph(node.grid_versions)
        node.receive('robot2','occupied',region(node,'robot2',{(2,3)},10))
        node.receive('robot2','free',region(node,'robot2',set(),10))
        self.assertFalse(node.inputs['robot2','occupied'].messages)
        node.receive_snapshot(region(node,'robot1',set(),11))
        self.assertFalse(node.outputs['robot2'].messages)

    def test_version_change_blocks_instead_of_removing_existing_marks(self):
        node=bridge();original=node.graph;node.pin();node.cfg={'registry_path':'unused'}
        node.refresh=lambda:SharedMapBridge.refresh(node)
        changed=RelationGraph(node.grid_versions)
        with patch('shared_map_bridge.RelationGraph.load',return_value=changed):
            self.assertFalse(node.refresh())
        self.assertTrue(node.blocked)
        self.assertFalse(any(pub.messages for pub in node.outputs.values()))
        node.blocked=False;node.pinned=None
        changed=RelationGraph({r:{'yaml':'changed'} for r in node.specs})
        with patch('shared_map_bridge.RelationGraph.load',return_value=changed):
            self.assertFalse(node.refresh())
        self.assertTrue(node.blocked)

    def test_launch_selects_same_reference_geometry_and_isolated_input_topics(self):
        root=Path(__file__).resolve().parents[1]
        spec=importlib.util.spec_from_file_location('shared_launch',root/'launch/se2_shared_obstacles.launch.py')
        launch=importlib.util.module_from_spec(spec);spec.loader.exec_module(launch)
        specs,args=launch.session_arguments(root/'config/map_relations.yaml','robot2')
        self.assertIn('map_yaml:='+str(specs['robot2'].yaml_path),args)
        self.assertIn('observation_prefix:=/shared_input',args)
        self.assertIn('free_confirmations:=2',args)
        self.assertGreater(len(launch.generate_launch_description().entities),0)


if __name__=='__main__':unittest.main()
