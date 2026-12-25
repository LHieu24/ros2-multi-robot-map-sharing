#!/usr/bin/env python3
"""Minimal navigation only; preserve externally running localization/shared system."""
from copy import deepcopy
import math
import os
import re
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, RegisterEventHandler, LogInfo, EmitEvent
from launch.event_handlers import OnShutdown, OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from mr_nav.session import navigation_contract

# Excludes AMCL, map_server, behaviors, route, docking and smoother servers.
# Waypoint follower is optional; the remaining core servers stay unchanged.
SERVERS=(('nav2_planner','planner_server'),('nav2_controller','controller_server'),
         ('nav2_velocity_smoother','velocity_smoother'),
         ('nav2_collision_monitor','collision_monitor'),('nav2_bt_navigator','bt_navigator'))


def navigation_servers(enable_waypoints=True):
    return SERVERS+((('nav2_waypoint_follower','waypoint_follower'),) if enable_waypoints else ())


def prepare_parameters(base, namespace, resolution, bt_xml, use_sim_time=False, enable_waypoints=True,
                       enable_shared=False, shared_topic='', global_frame='map', base_frame='base_link', odom_frame='odom'):
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*',namespace):raise ValueError('Invalid robot namespace')
    if not math.isfinite(resolution) or resolution<=0:raise ValueError('Invalid source-cell resolution')
    data=deepcopy(base)
    topic=shared_topic or f'/{namespace}/shared_obstacles'
    if enable_shared and topic != f'/{namespace}/shared_obstacles':
        raise ValueError('Shared topic must be the snapshot already projected into this robot map')
    for scope in ('global_costmap','local_costmap'):
        p=data[scope][scope]['ros__parameters']
        p['use_sim_time']=bool(use_sim_time)
        p['global_frame']=global_frame if scope=='global_costmap' else odom_frame
        p['robot_base_frame']=base_frame
        p['resolution']=float(resolution)
        if 'static_layer' in p['plugins']:
            p['static_layer']['map_topic']=f'/{namespace}/map'
        p['obstacle_layer']['scan']['topic']=f'/{namespace}/scan'
        if scope=='global_costmap':
            p['plugins']=[name for name in p['plugins'] if name!='shared_layer']
            p.pop('shared_layer',None)
            if enable_shared:
                p['plugins'].insert(p['plugins'].index('inflation_layer'),'shared_layer')
                p['shared_layer']={'plugin':'minimal_shared_obstacle_layer::SharedObstacleLayer',
                                   'enabled':True,'topic':topic,'source_resolution':float(resolution)}
    for _,name in navigation_servers(enable_waypoints):data[name]['ros__parameters']['use_sim_time']=bool(use_sim_time)
    bt=data['bt_navigator']['ros__parameters']
    bt['global_frame']=global_frame
    bt['robot_base_frame']=base_frame
    bt['default_nav_to_pose_bt_xml']=str(bt_xml)
    bt['navigators']=['navigate_to_pose']
    if enable_waypoints:
        bt['navigators'].append('navigate_through_poses')
        bt['navigate_through_poses']={'plugin':'nav2_bt_navigator::NavigateThroughPosesNavigator'}
        bt['default_nav_through_poses_bt_xml']=str(Path(bt_xml).with_name('navigate_through_replanning.xml'))
    else:
        bt.pop('navigate_through_poses',None)
        bt.pop('default_nav_through_poses_bt_xml',None)
        data.pop('waypoint_follower',None)
    bt['odom_topic']=f'/{namespace}/odom'
    data['velocity_smoother']['ros__parameters']['odom_topic']=f'/{namespace}/odom'
    cm=data['collision_monitor']['ros__parameters']
    cm['base_frame_id']=base_frame
    cm['odom_frame_id']=odom_frame
    cm['scan']['topic']=f'/{namespace}/scan'
    cm['FootprintApproach']['footprint_topic']=f'/{namespace}/local_costmap/published_footprint'
    return data


def setup(context):
    value=lambda key:LaunchConfiguration(key).perform(context)
    ns=value('namespace').strip('/')
    root=Path(value('project_root')).expanduser().resolve()
    share=Path(get_package_share_directory('multi_robot_nav2_minimal'))
    get_package_share_directory('minimal_shared_obstacle_layer')
    map_path=Path(value('map_yaml')).expanduser().resolve() if value('map_yaml') else root/'maps'/f'map_{ns}.yaml'
    geometry=yaml.safe_load(map_path.read_text())
    config=Path(value('params_file')) if value('params_file') else share/'config/nav2_minimal.yaml'
    bt=share/'behavior_trees/navigate_replanning.xml'
    enable_waypoints=value('enable_waypoints').lower()=='true'
    servers=navigation_servers(enable_waypoints)
    bond_timeout=float(value('bond_timeout'))
    if not math.isfinite(bond_timeout) or bond_timeout<=0:
        raise ValueError('bond_timeout must be finite and positive; bond monitoring stays enabled')
    state_timeout=float(context.launch_configurations.get('lifecycle_service_timeout_sec','20.0'))
    if not math.isfinite(state_timeout) or not 0<state_timeout<=300:
        raise ValueError('lifecycle_service_timeout_sec must be in (0, 300]')
    enable_shared=value('enable_shared').lower()=='true'
    relation_config=context.launch_configurations.get('relation_config','')
    frames=dict(global_frame='map',base_frame='base_link',odom_frame='odom')
    if relation_config:
        if not enable_shared:
            raise ValueError('relation_config requires enable_shared:=true')
        contract=navigation_contract(relation_config,ns,map_path,
                                     value('shared_topic') or f'/{ns}/shared_obstacles',
                                     context.launch_configurations.get('reference_robot','robot1'))
        frames=dict(global_frame=contract['spec'].frame,base_frame=contract['spec'].base_frame,
                    odom_frame=contract['spec'].odom_frame)
    data=prepare_parameters(yaml.safe_load(config.read_text()),ns,float(geometry['resolution']),bt,
                            value('use_sim_time').lower()=='true',enable_waypoints,
                            enable_shared,value('shared_topic'),**frames)
    temp=tempfile.NamedTemporaryFile(mode='w',prefix=f'minimal_nav_{ns}_',suffix='.yaml',delete=False)
    with temp:yaml.safe_dump(data,temp,sort_keys=False)
    configured=ParameterFile(RewrittenYaml(source_file=temp.name,root_key=ns,param_rewrites={},convert_types=True),allow_substs=True)
    def cleanup(event,context):
        Path(temp.name).unlink(missing_ok=True)
        return []
    nodes=[]
    # Navigation needs discovery of matching endpoints, not the entire fleet's
    # graph. Leave introspection tools/RViz in their own inherited environment.
    nav2_env={'ROS_SUPER_CLIENT':context.launch_configurations.get('nav2_super_client','false').upper()}
    for package,name in servers:
        remaps=[('/tf',f'/{ns}/tf'),('/tf_static',f'/{ns}/tf_static')]
        if name in ('controller_server','velocity_smoother'):remaps.append(('cmd_vel','cmd_vel_nav'))
        nodes.append(Node(package=package,executable=name,name=name,output='screen',parameters=[configured],
                          remappings=remaps,additional_env=nav2_env,
                          arguments=['--ros-args','--log-level',value('log_level')]))
    wait_inputs=context.launch_configurations.get('wait_for_inputs','true')=='true'
    nodes.append(Node(package='multi_robot_nav2_minimal',executable='navigation_lifecycle_manager',name='lifecycle_manager_navigation',output='screen',additional_env=nav2_env,parameters=[{
        'use_sim_time':value('use_sim_time').lower()=='true','autostart':not wait_inputs and value('autostart').lower()=='true',
        'bond_timeout':bond_timeout,
        'lifecycle_service_timeout_sec':state_timeout,
        'node_names':[name for _,name in servers]}]))
    if wait_inputs:
        nodes.append(Node(package='multi_robot_nav2_minimal',executable='navigation_ready.py',
            name='navigation_ready',output='screen',additional_env=nav2_env,parameters=[dict(
                map_yaml=str(map_path),relation_config=relation_config,
                reference_robot=context.launch_configurations.get('reference_robot','robot1'),
                shared_topic=value('shared_topic') or f'/{ns}/shared_obstacles',enable_shared=enable_shared,
                autostart=value('autostart')=='true',enable_waypoints=enable_waypoints,
                use_sim_time=value('use_sim_time')=='true',**frames,
                input_timeout_sec=float(context.launch_configurations.get('input_timeout_sec','180.0')),
                startup_timeout_sec=float(context.launch_configurations.get('startup_timeout_sec','90.0')))]))
    def stop(event,ctx):
        if ctx.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason=f'{ns}: navigation process exited ({event.returncode}); stopping this robot Nav2'))]
    discovery={k:os.environ.get(k,'<unset>') for k in
               ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_DISCOVERY_SERVER','ROS_SUPER_CLIENT','ROS_LOCALHOST_ONLY')}
    return [LogInfo(msg=f'MINIMAL NAV: {ns}; own map={map_path}; RPP; shared enabled={enable_shared}. Existing localization is reused.'),
            LogInfo(msg='ROS NETWORK: '+str(discovery)+'; Nav2 child overrides='+str(nav2_env)),
            RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
            *[RegisterEventHandler(OnProcessExit(target_action=n,on_exit=stop)) for n in nodes],
            GroupAction([PushRosNamespace(ns),*nodes])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace',default_value='robot1'),
        DeclareLaunchArgument('project_root',default_value='/home/lh24/Do_An'),
        DeclareLaunchArgument('map_yaml',default_value='',description='Geometry validation only; map topic comes from existing localization'),
        DeclareLaunchArgument('enable_shared',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('shared_topic',default_value='',description='Explicit own-map obstacle snapshot topic when shared is enabled'),
        DeclareLaunchArgument('relation_config',default_value='',description='Optional strict own-map/accepted-relation validation before startup'),
        DeclareLaunchArgument('reference_robot',default_value='robot1'),
        DeclareLaunchArgument('params_file',default_value=''),
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('enable_waypoints',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('autostart',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('wait_for_inputs',default_value='true',choices=['true','false'],
                             description='Gate lifecycle startup on external own-map TF/scan/map/shared inputs'),
        DeclareLaunchArgument('input_timeout_sec',default_value='180.0'),
        DeclareLaunchArgument('startup_timeout_sec',default_value='90.0'),
        DeclareLaunchArgument('nav2_super_client',default_value='false',choices=['true','false'],
                             description='Normal clients by default; true is for discovery diagnostics'),
        DeclareLaunchArgument('bond_timeout',default_value='30.0',description='Positive lifecycle bond timeout in seconds'),
        DeclareLaunchArgument('lifecycle_service_timeout_sec',default_value='20.0',
                             description='Retry budget for read-only lifecycle status queries; transitions are not replayed'),
        DeclareLaunchArgument('log_level',default_value='info'),OpaqueFunction(function=setup)])
