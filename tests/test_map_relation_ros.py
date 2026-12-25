import importlib.util
from pathlib import Path
from types import SimpleNamespace
from collections import deque
import unittest
from unittest.mock import patch

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from map_relations import RelationGraph,se2,transform_points
from map_relation_registry import answer_query,project_pose
from map_relation_initializer import scan_points,solve_encounter,EncounterInitializer


class QueryAndPoseTests(unittest.TestCase):
    def test_query_routes_any_pair_and_transforms_pose(self):
        g=RelationGraph({'r2':{},'r3':{},'r4':{}})
        g.add('r2','r3',se2(1.,0.,np.pi/2),{})
        g.add('r3','r4',se2(0.,2.,0.),{})
        out=answer_query(g,dict(request_id='abc',source='r2',target='r4',points=[[1.,0.]],pose=[1.,0.,0.]))
        self.assertTrue(out['success']);self.assertEqual(out['request_id'],'abc')
        np.testing.assert_allclose(out['points'],[[1.,3.]],atol=1e-12)
        self.assertAlmostEqual(out['pose'][2],np.pi/2)
        self.assertFalse(answer_query(g,dict(source='r2',target='unknown'))['success'])

    def test_project_pose_rotates_xy_covariance_and_preserves_stamp(self):
        msg=PoseWithCovarianceStamped();msg.header.frame_id='map';msg.header.stamp.sec=17
        msg.pose.pose.position.x=1.;msg.pose.pose.orientation.w=1.
        msg.pose.covariance[0]=.01;msg.pose.covariance[7]=.04;msg.pose.covariance[35]=.02
        out=project_pose(msg,se2(1.,2.,np.pi/2),'map')
        self.assertEqual(out.header.stamp.sec,17)
        np.testing.assert_allclose([out.pose.pose.position.x,out.pose.pose.position.y],[1.,3.])
        self.assertAlmostEqual(out.pose.covariance[0],.04)
        self.assertAlmostEqual(out.pose.covariance[7],.01)
        self.assertAlmostEqual(out.pose.covariance[35],.02)

    def test_scan_ignores_invalid_and_out_of_range_returns(self):
        msg=LaserScan();msg.range_min=.1;msg.range_max=10.;msg.angle_min=-1.;msg.angle_increment=.02
        msg.ranges=[2.]*70+[float('inf'),float('nan'),.01,8.]
        p=scan_points(msg)
        self.assertEqual(p.shape,(70,2))
        np.testing.assert_allclose(np.linalg.norm(p,axis=1),2.)

    def test_entire_scans_are_held_out_and_anchor_chain_used(self):
        rng=np.random.default_rng(8);cloud=rng.uniform(-2,2,(120,2))
        relative=se2(.7,.3,.2);pairs=[]
        for i in range(12):pairs.append((cloud+i*.0001,transform_points(relative,cloud+i*.0001),i*100,i*100+1))
        anchors={'robot2':{'map_base':se2(4.,5.,.7)},'robot3':{'map_base':se2(-2.,6.,-.3)}}
        settings=dict(max_separation_m=4.,angular_starts=12,min_overlap=.6,inlier_distance_m=.15,
                      max_inlier_rmse_m=.09,ambiguity_ratio=.08)
        with patch('map_relation_initializer.register_scans',return_value=(relative,{})) as fit:
            matrix,_,report,train_s,_=solve_encounter(pairs,anchors,'robot2','robot3',settings)
        self.assertEqual(report['training_pairs'],8);self.assertEqual(report['validation_pairs'],4)
        self.assertEqual(len(train_s),8*len(cloud))
        from map_relations import inverse
        np.testing.assert_allclose(matrix,anchors['robot3']['map_base']@relative@inverse(anchors['robot2']['map_base']))

    def test_localization_launch_owns_map_without_fit_process(self):
        root=Path(__file__).resolve().parents[1]
        spec=importlib.util.spec_from_file_location('own_map_launch',root/'launch/robot_localization.launch.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        nodes=module.localization_components('robot2',root/'maps/map_robot2.yaml',root/'config/turtlebot4_amcl.yaml')
        self.assertEqual(len(nodes),3)
        # Construction only: no robot process, goals or velocities are started.
        self.assertGreater(len(module.generate_launch_description().entities),0)

    def test_robot_wrappers_declare_their_own_default_namespace(self):
        from launch.actions import DeclareLaunchArgument
        from launch import LaunchContext
        root=Path(__file__).resolve().parents[1]
        for robot in ('robot1','robot2','robot3'):
            spec=importlib.util.spec_from_file_location('wrapper_'+robot,root/'launch'/f'real_{robot}_localization.launch.py')
            module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            declaration=next(e for e in module.generate_launch_description().entities
                             if isinstance(e,DeclareLaunchArgument) and e.name=='namespace')
            ctx=LaunchContext();declaration.execute(ctx)
            self.assertEqual(ctx.launch_configurations['namespace'],robot)

    def test_scan_timestamp_is_not_counted_twice(self):
        node=object.__new__(EncounterInitializer)
        node.state='COLLECTING';node.last_stamp={'robot2':-1};node.raw={'robot2':deque()}
        node.latest_scans={};node.scan_arrival_ages={}
        node.input_counts={'robot2':dict(scans=0)}
        from rclpy.time import Time
        from rclpy.clock import ClockType
        node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=10.1,clock_type=ClockType.ROS_TIME))
        msg=LaserScan();msg.header.stamp.sec=10
        node.receive_scan('robot2',msg);node.receive_scan('robot2',msg)
        self.assertEqual(len(node.raw['robot2']),1)
        old=LaserScan();old.header.stamp.sec=9;node.receive_scan('robot2',old)
        self.assertEqual(len(node.raw['robot2']),1)

    def test_holdout_mismatch_is_rejected_before_graph_commit(self):
        rng=np.random.default_rng(2);p=rng.uniform(-1,1,(100,2))
        pairs=[(p,p+([2.,0.] if i%3==0 else [0.,0.]),i,i) for i in range(12)]
        settings=dict(max_separation_m=4.,angular_starts=12,min_overlap=.6,
                      inlier_distance_m=.15,max_inlier_rmse_m=.09,ambiguity_ratio=.08)
        anchors={r:{'map_base':se2()} for r in ('r2','r3')}
        with patch('map_relation_initializer.register_scans',return_value=(se2(),{})):
            with self.assertRaises(ValueError):solve_encounter(pairs,anchors,'r2','r3',settings)

    def test_tf_is_looked_up_at_scan_time_and_motion_rejected(self):
        from rclpy.time import Time
        from rclpy.clock import ClockType
        from map_relations import MapSpec,load_config
        from geometry_msgs.msg import TransformStamped
        root=Path(__file__).resolve().parents[1]
        cfg,_=load_config(root/'config/map_relations.yaml')
        node=object.__new__(EncounterInitializer);node.settings=cfg['matching']
        node.specs={'r2':MapSpec('r2',root/'maps/map_robot2.yaml')}
        msg=LaserScan();msg.header.frame_id='rplidar_link';msg.header.stamp.sec=100
        msg.range_min=.1;msg.range_max=6.;msg.angle_min=-1.;msg.angle_increment=.02;msg.ranges=[2.]*80
        pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.header.stamp.sec=100
        pose.pose.pose.orientation.w=1.;pose.pose.covariance[0]=pose.pose.covariance[7]=.01
        pose.pose.covariance[35]=.01;node.poses={'r2':pose}
        node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=100.2,clock_type=ClockType.ROS_TIME))
        node.anchors={};calls=[]
        def lookup(target,source,stamp):
            calls.append(stamp.nanoseconds)
            tr=TransformStamped();tr.transform.rotation.w=1.
            return tr
        node.buffers={'r2':SimpleNamespace(lookup_transform=lookup)}
        points,stamp=node.convert('r2',msg)
        self.assertEqual(stamp,100*10**9);self.assertEqual(calls,[stamp]*3)
        self.assertEqual(len(points),80)
        node.anchors['r2']['odom_base']=se2(.2,0.,0.)
        with self.assertRaisesRegex(RuntimeError,'moved'):node.convert('r2',msg)

    def test_stale_scan_is_not_converted_with_latest_tf(self):
        from rclpy.time import Time
        from rclpy.clock import ClockType
        from map_relations import MapSpec
        node=object.__new__(EncounterInitializer)
        node.settings={'max_scan_age_sec':2.};node.specs={'r':MapSpec('r',Path('unused'))}
        node.buffers={'r':None};node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=30.,clock_type=ClockType.ROS_TIME))
        msg=LaserScan();msg.header.stamp.sec=1
        with self.assertRaisesRegex(ValueError,'clock'):node.convert('r',msg)


if __name__=='__main__':unittest.main()
