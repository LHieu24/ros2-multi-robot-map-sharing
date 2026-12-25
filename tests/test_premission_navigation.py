"""Coordinate/session guardrails for own-map multi-robot navigation."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import yaml

from navigation_session import load_navigation_session, validate_navigation_robot
from map_relations import RelationGraph, load_config, se2
from test_robot3_preparation import fixture

ROOT=Path(__file__).resolve().parents[1]
path=ROOT/'nav2_minimal_ws/src/multi_robot_nav2_minimal/scripts/navigation_group.py'
spec=importlib.util.spec_from_file_location('navigation_group_test',path)
group=importlib.util.module_from_spec(spec);spec.loader.exec_module(group)


class PremissionNavigationTests(unittest.TestCase):
    def session(self,root):
        config,old,cfg,specs=fixture(root)
        graph=RelationGraph.load(cfg['registry_path'],specs)
        graph.add('robot1','robot2',se2(.2,.1,.3),{})
        graph.add('robot2','robot3',se2(-.2,.4,-.1),{})
        graph.save(cfg['registry_path'])
        return config,cfg,specs

    def test_connected_session_selects_each_own_map_and_topic(self):
        with tempfile.TemporaryDirectory() as tmp:
            config,cfg,specs=self.session(Path(tmp))
            before=cfg['registry_path'].read_bytes()
            for robot,spec in specs.items():
                ready=validate_navigation_robot(config,robot,spec.yaml_path,f'/{robot}/shared_obstacles')
                self.assertFalse(ready['missing_relations'])
                command=group.robot_command(ROOT,config,'robot1',robot,spec,True,False,30.,'info')
                self.assertIn('map_yaml:='+str(spec.yaml_path),command)
                self.assertIn('namespace:='+robot,command)
                self.assertIn('shared_topic:=/'+robot+'/shared_obstacles',command)
                self.assertIn('enable_waypoints:=true',command)
            self.assertEqual(cfg['registry_path'].read_bytes(),before)

    def test_missing_relation_or_wrong_map_or_reference_snapshot_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            config,cfg,specs=self.session(Path(tmp))
            with self.assertRaisesRegex(ValueError,'own map'):
                validate_navigation_robot(config,'robot2',specs['robot1'].yaml_path,'/robot2/shared_obstacles')
            with self.assertRaisesRegex(ValueError,'shared topic'):
                validate_navigation_robot(config,'robot3',specs['robot3'].yaml_path,'/shared_obstacles')
            graph=RelationGraph.load(cfg['registry_path'],specs);graph.edges=graph.edges[:1];graph.save(cfg['registry_path'])
            with self.assertRaisesRegex(ValueError,'No accepted relation'):
                load_navigation_session(config)

    def test_changed_map_cannot_be_used_with_a_previous_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            config,cfg,specs=self.session(Path(tmp))
            path=specs['robot3'].yaml_path;data=yaml.safe_load(path.read_text());data['origin'][0]+=.5
            path.write_text(yaml.safe_dump(data))
            with self.assertRaisesRegex(ValueError,'fingerprint'):
                load_navigation_session(config)

    def test_five_robot_configuration_routes_through_all_intermediate_maps(self):
        from PIL import Image
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            data=yaml.safe_load((ROOT/'config/map_relations_multi.yaml').read_text())
            robots=[f'robot{i}' for i in range(1,6)]
            data.update(project_root='.',registry='relations_multi.json',robots={})
            for robot in robots:
                Image.new('L',(40,40),254).save(root/(robot+'.pgm'))
                (root/(robot+'.yaml')).write_text(yaml.safe_dump(dict(image=robot+'.pgm',mode='trinary',
                    resolution=.05,origin=[0.,0.,0.],negate=0,free_thresh=.196,occupied_thresh=.65)))
                data['robots'][robot]=dict(map_yaml=robot+'.yaml')
            config=root/'config.yaml';config.write_text(yaml.safe_dump(data,sort_keys=False))
            cfg,specs=load_config(config);graph=RelationGraph.load(cfg['registry_path'],specs)
            for source,target in zip(robots,robots[1:]):graph.add(source,target,se2(.1,.2,.05),{})
            graph.save(cfg['registry_path'])
            _,loaded,ready,_=load_navigation_session(config)
            self.assertEqual(list(loaded),robots)
            self.assertEqual(ready['paths_to_reference']['robot5'],list(reversed(robots)))
            for robot in robots:
                validate_navigation_robot(config,robot,specs[robot].yaml_path,f'/{robot}/shared_obstacles')

    def test_bridge_ready_allows_connected_subset_but_requires_reference(self):
        message="READY reference=robot1; connected=['robot1', 'robot2', 'robot3']; waiting=[]; snapshots=1"
        self.assertTrue(group.bridge_ready(message,['robot3','robot2','robot1'],'robot1'))
        self.assertTrue(group.bridge_ready(message,['robot1','robot2'],'robot1'))
        self.assertFalse(group.bridge_ready(message,['robot1','robot2','robot3'],'robot2'))
        self.assertFalse(group.bridge_ready('BLOCKED: changed registry',['robot1'],'robot1'))

    def inputs(self):
        grid=OccupancyGrid();grid.header.frame_id='map'
        grid.info.width=80;grid.info.height=80;grid.info.resolution=.05
        grid.info.origin.position.x=-2.;grid.info.origin.position.y=-2.
        pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.pose.pose.orientation.w=1.
        pose.pose.covariance[0]=pose.pose.covariance[7]=pose.pose.covariance[35]=.002
        snapshot=PoseArray();snapshot.header.frame_id='map'
        return grid,pose,snapshot,dict(width=80,height=80,resolution=.05,origin=[-2.,-2.,0.])

    def test_empty_snapshot_is_ready_but_missing_snapshot_and_wrong_live_map_are_not(self):
        grid,pose,snapshot,expected=self.inputs()
        group.validate_input_metadata(grid,pose,snapshot,expected,'map')
        with self.assertRaisesRegex(ValueError,'Waiting'):
            group.validate_input_metadata(grid,pose,None,expected,'map')
        grid.info.origin.position.x=0.
        with self.assertRaisesRegex(ValueError,'Live map geometry'):
            group.validate_input_metadata(grid,pose,snapshot,expected,'map')

    def test_invalid_pose_and_frame_cannot_start_navigation(self):
        grid,pose,snapshot,expected=self.inputs()
        pose.pose.covariance[0]=float('nan')
        with self.assertRaisesRegex(ValueError,'AMCL'):
            group.validate_input_metadata(grid,pose,snapshot,expected,'map')
        pose.pose.covariance[0]=.002;snapshot.header.frame_id='odom'
        with self.assertRaisesRegex(ValueError,'frame'):
            group.validate_input_metadata(grid,pose,snapshot,expected,'map')

    def test_shared_launch_can_own_all_three_observation_pipelines(self):
        from launch import LaunchContext
        from launch.actions import ExecuteProcess, RegisterEventHandler
        spec=importlib.util.spec_from_file_location('premission_shared_test',ROOT/'launch/se2_shared_obstacles.launch.py')
        launch=importlib.util.module_from_spec(spec);spec.loader.exec_module(launch)
        ctx=LaunchContext();ctx.launch_configurations.update(
            config=str(ROOT/'config/map_relations_3robots.yaml'),reference_robot='robot1',
            use_sim_time='false',start_observation_pipelines='true')
        actions=launch.setup(ctx)
        self.assertEqual(sum(isinstance(a,ExecuteProcess) for a in actions),8)
        self.assertEqual(sum(isinstance(a,RegisterEventHandler) for a in actions),8)

    def test_separate_pipeline_workflow_opens_only_bridge_and_manager(self):
        from launch import LaunchContext
        from launch.actions import ExecuteProcess
        spec=importlib.util.spec_from_file_location('separate_shared_test',ROOT/'launch/se2_shared_obstacles.launch.py')
        launch=importlib.util.module_from_spec(spec);spec.loader.exec_module(launch)
        ctx=LaunchContext();ctx.launch_configurations.update(
            config=str(ROOT/'config/map_relations_multi.yaml'),reference_robot='robot1',use_sim_time='false')
        self.assertEqual(sum(isinstance(a,ExecuteProcess) for a in launch.setup(ctx)),2)


if __name__=='__main__':
    unittest.main()
