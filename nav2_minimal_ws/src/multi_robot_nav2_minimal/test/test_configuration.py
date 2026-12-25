from pathlib import Path
import importlib.util
import xml.etree.ElementTree as ET
import yaml
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
spec=importlib.util.spec_from_file_location('minimal_launch',ROOT/'launch/navigation.launch.py')
launch=importlib.util.module_from_spec(spec);spec.loader.exec_module(launch)


def test_topics_frames_controller_and_shared_deletion_contract():
    base=yaml.safe_load((ROOT/'config/nav2_minimal.yaml').read_text())
    for ns,topic in [('robot1','/robot1/shared_obstacles'),('robot2','/robot2/shared_obstacles'),('robot3','/robot3/shared_obstacles')]:
        data=launch.prepare_parameters(base,ns,.05,ROOT/'behavior_trees/navigate_replanning.xml',
                                       enable_shared=True,shared_topic=topic)
        global_p=data['global_costmap']['global_costmap']['ros__parameters']
        assert global_p['plugins']==['static_layer','obstacle_layer','shared_layer','inflation_layer']
        assert global_p['shared_layer']['topic']==topic
        assert global_p['static_layer']['map_topic']==f'/{ns}/map'
        assert global_p['obstacle_layer']['scan']['topic']==f'/{ns}/scan'
        local_p=data['local_costmap']['local_costmap']['ros__parameters']
        assert local_p['plugins']==['obstacle_layer','inflation_layer']
        assert 'static_layer' not in local_p
        assert local_p['update_frequency']==5.0
        assert local_p['publish_frequency']==1.0
        assert local_p['always_send_full_costmap'] is False
        assert data['controller_server']['ros__parameters']['FollowPath']['use_collision_detection']
        assert data['collision_monitor']['ros__parameters']['cmd_vel_out_topic']=='cmd_vel'
        assert data['controller_server']['ros__parameters']['FollowPath']['plugin'].endswith('RegulatedPurePursuitController')
        assert global_p['inflation_layer']['inflation_radius']==.30
        assert data['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']['inflation_radius']==.30
        assert 'default_nav_to_pose_bt_xml' not in base['bt_navigator']['ros__parameters']


def test_bt_has_no_actions_requiring_omitted_servers():
    tree=ET.parse(ROOT/'behavior_trees/navigate_replanning.xml')
    tags={e.tag for e in tree.iter()}
    assert not tags & {'Spin','BackUp','Wait','SmoothPath','FollowWaypoints'}
    assert {'ComputePathToPose','FollowPath','RateController','ClearEntireCostmap'}<=tags
    assert tree.find('.//RateController').attrib['hz']=='1.0'
    nodes={name for _,name in launch.SERVERS}
    assert nodes=={'planner_server','controller_server','bt_navigator','velocity_smoother','collision_monitor'}
    assert len(launch.generate_launch_description().entities)>0


def test_setup_constructs_servers_without_starting_them(tmp_path, monkeypatch):
    from launch import LaunchContext
    import os
    from launch.utilities import perform_substitutions
    monkeypatch.setenv('ROS_SUPER_CLIENT','TRUE')
    (tmp_path/'maps').mkdir()
    mother=tmp_path/'maps/map_robot1.yaml';mother.write_text('resolution: 0.05\n')
    for robot in ('robot2','robot3'):
        (tmp_path/'maps'/f'map_{robot}.yaml').write_text('resolution: 0.05\n')
    monkeypatch.setattr(launch,'get_package_share_directory',lambda _:str(ROOT))
    for ns in ('robot1','robot2','robot3'):
        ctx=LaunchContext();ctx.launch_configurations.update(namespace=ns,project_root=str(tmp_path),
            map_yaml='',params_file='',use_sim_time='false',autostart='true',log_level='info',enable_waypoints='true',
            enable_shared='false',shared_topic='',bond_timeout='30.0')
        actions=launch.setup(ctx)
        assert len(actions)>3
        from launch_ros.utilities import evaluate_parameters
        from launch_ros.actions import Node
        nodes=[item for item in actions[-1].get_sub_entities() if isinstance(item,Node)]
        for node in nodes:
            env={perform_substitutions(ctx,k):perform_substitutions(ctx,v)
                 for k,v in node.additional_env}
            assert env['ROS_SUPER_CLIENT']=='FALSE'
        assert os.environ['ROS_SUPER_CLIENT']=='TRUE'
        manager=nodes[-2]
        params=evaluate_parameters(ctx,manager._Node__parameters)[0]
        assert params['bond_timeout']==30.0
        assert params['lifecycle_service_timeout_sec']==20.0
        assert params['autostart'] is False
        assert params['node_names'][0]=='planner_server'
        guard_params=evaluate_parameters(ctx,nodes[-1]._Node__parameters)[0]
        assert guard_params['autostart'] is True
        assert guard_params['input_timeout_sec']==180.0


def test_bond_monitoring_cannot_be_disabled_by_invalid_timeout(tmp_path,monkeypatch):
    import pytest
    from launch import LaunchContext
    (tmp_path/'maps').mkdir()
    (tmp_path/'maps/map_robot1.yaml').write_text('resolution: 0.05\n')
    monkeypatch.setattr(launch,'get_package_share_directory',lambda _:str(ROOT))
    for value in ('0','-1','nan','inf'):
        ctx=LaunchContext();ctx.launch_configurations.update(namespace='robot1',project_root=str(tmp_path),
            map_yaml='',params_file='',use_sim_time='false',autostart='true',log_level='info',enable_waypoints='true',
            enable_shared='false',shared_topic='',bond_timeout=value)
        with pytest.raises(ValueError,match='bond_timeout'):
            launch.setup(ctx)


def test_waypoint_modes_are_optional_and_use_no_behavior_server():
    base=yaml.safe_load((ROOT/'config/nav2_minimal.yaml').read_text())
    tree=ROOT/'behavior_trees/navigate_replanning.xml'
    for enabled in (True,False):
        data=launch.prepare_parameters(base,'robot2',.05,tree,enable_waypoints=enabled)
        names={name for _,name in launch.navigation_servers(enabled)}
        assert ('waypoint_follower' in names)==enabled
        assert ('waypoint_follower' in data)==enabled
        nav=data['bt_navigator']['ros__parameters']
        assert nav['bt_loop_duration']==20
        assert ('navigate_through_poses' in nav['navigators'])==enabled
        if enabled:
            assert Path(nav['default_nav_through_poses_bt_xml']).exists()
            assert data['waypoint_follower']['ros__parameters']['stop_on_failure']
            assert not data['waypoint_follower']['ros__parameters']['wait_at_waypoint']['enabled']
    tags={e.tag for e in ET.parse(ROOT/'behavior_trees/navigate_through_replanning.xml').iter()}
    assert not tags & {'Spin','BackUp','Wait','SmoothPath'}
    assert {'RemovePassedGoals','ComputePathThroughPoses','FollowPath'}<=tags


def test_own_map_mode_has_no_legacy_shared_or_affine_requirement():
    base=yaml.safe_load((ROOT/'config/nav2_minimal.yaml').read_text())
    data=launch.prepare_parameters(base,'robot42',.05,ROOT/'behavior_trees/navigate_replanning.xml')
    p=data['global_costmap']['global_costmap']['ros__parameters']
    assert p['static_layer']['map_topic']=='/robot42/map'
    assert p['plugins']==['static_layer','obstacle_layer','inflation_layer']
    assert 'shared_layer' not in p


def test_shared_reference_snapshot_cannot_be_fed_directly_to_peer_nav2():
    import pytest
    base=yaml.safe_load((ROOT/'config/nav2_minimal.yaml').read_text())
    with pytest.raises(ValueError,match='already projected'):
        launch.prepare_parameters(base,'robot4',.05,ROOT/'behavior_trees/navigate_replanning.xml',
                                  enable_shared=True,shared_topic='/shared_obstacles')


