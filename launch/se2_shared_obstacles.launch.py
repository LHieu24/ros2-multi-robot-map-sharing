"""Shared session: derive manager reference map/robot list from one relation config."""
from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            LogInfo, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]


def session_arguments(config_path, reference):
    # Load the same module as the two processes; no ROS graph or robot commands.
    if str(ROOT/'scripts') not in sys.path:
        sys.path.insert(0, str(ROOT/'scripts'))
    from map_relations import load_config
    cfg, specs = load_config(config_path)
    if reference not in specs:
        raise ValueError('reference_robot must be in relation config')
    return specs, [
        '-p', 'robot_namespaces:='+str(list(specs)),
        '-p', 'map_yaml:='+str(specs[reference].yaml_path),
        '-p', 'map_frame:='+specs[reference].frame,
        '-p', 'observation_prefix:=/shared_input',
        '-p', 'free_confirmations:=2',
        '-p', 'diagnostics:=false',
    ]


def setup(context):
    config = str(Path(LaunchConfiguration('config').perform(context)).expanduser().resolve())
    reference = LaunchConfiguration('reference_robot').perform(context)
    sim = LaunchConfiguration('use_sim_time').perform(context)
    specs, manager_args = session_arguments(config, reference)
    bridge = ExecuteProcess(cmd=['python3',str(ROOT/'scripts/shared_map_bridge.py'),'--ros-args',
        '-p','config:='+config,'-p','reference_robot:='+reference,'-p','use_sim_time:='+sim], output='screen')
    manager = ExecuteProcess(cmd=['python3',str(ROOT/'scripts/shared_obstacle_manager.py'),'--ros-args',
        *manager_args,'-p','use_sim_time:='+sim], output='screen')
    processes=[bridge,manager]
    if context.launch_configurations.get('start_observation_pipelines','false')=='true':
        for robot,spec in specs.items():
            processes.extend([
                ExecuteProcess(cmd=['python3',str(ROOT/'scripts/lidar_filter_real.py'),'--ros-args',
                    '-r','__ns:=/'+robot,'-p','max_range:=5.0','-p','use_sim_time:='+sim],output='screen'),
                ExecuteProcess(cmd=['python3',str(ROOT/'scripts/obstacle_pipeline_split.py'),'--ros-args',
                    '-r','__node:=obstacle_pipeline_'+robot,'-p','namespace:='+robot,
                    '-p','map_yaml:='+str(spec.yaml_path),'-p','map_frame:='+spec.frame,
                    '-p','output_frame:='+spec.frame,'-p','use_sim_time:='+sim,
                    '-r','/tf:='+spec.tf_topic,'-r','/tf_static:='+spec.tf_static_topic],output='screen')])

    def stop_session(event, launch_context):
        if launch_context.is_shutdown:
            return []
        reason = f'Shared process exited with code {event.returncode}; stopping the owned shared session'
        return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]

    return [
        LogInfo(msg=f'SHARED SE2: reference={reference}; robots={list(specs)}; stop legacy managers/bridges before starting.'),
        *[RegisterEventHandler(OnProcessExit(target_action=process,on_exit=stop_session)) for process in processes],
        *processes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config',default_value=str(ROOT/'config/map_relations_multi.yaml')),
        DeclareLaunchArgument('reference_robot',default_value='robot1'),
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('start_observation_pipelines',default_value='false',choices=['true','false'],
                              description='Also own one lidar_filter_real and own-map obstacle pipeline per configured robot'),
        OpaqueFunction(function=setup),
    ])
