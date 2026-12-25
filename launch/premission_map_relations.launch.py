"""One launch for the registry and assisted stationary group initialization."""
from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, EmitEvent, LogInfo)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

ROOT=Path(__file__).resolve().parents[1]


def setup(context):
    value=lambda key:LaunchConfiguration(key).perform(context)
    config=str(Path(value('config')).expanduser().resolve())
    if str(ROOT/'scripts') not in sys.path:
        sys.path.insert(0,str(ROOT/'scripts'))
    from check_system_ready import inspect_maps
    inspect_maps(config,value('reference_robot'),require_relations=False)
    common=['--ros-args','-p','config:='+config,'-p','use_sim_time:='+value('use_sim_time')]
    registry=ExecuteProcess(cmd=['python3',str(ROOT/'scripts/map_relation_registry.py'),*common],output='screen')
    initializer=ExecuteProcess(cmd=['python3',str(ROOT/'scripts/map_relations_multi_initializer.py'),*common,
        '-p','reference_robot:='+value('reference_robot'),
        '-p','max_parallel_pairs:='+value('max_parallel_pairs'),
        '-p','max_inlier_rmse_m:='+value('max_inlier_rmse_m')],output='screen')
    def stop(event,launch_context):
        if launch_context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason=f'Premission process exited: {event.returncode}'))]
    return [LogInfo(msg='PREMISSION: keep all robots stationary; wait for GROUP READY before shared/Nav2.'),
            RegisterEventHandler(OnProcessExit(target_action=registry,on_exit=stop)),
            RegisterEventHandler(OnProcessExit(target_action=initializer,on_exit=stop)),registry,initializer]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config',default_value=str(ROOT/'config/map_relations_multi.yaml')),
        DeclareLaunchArgument('reference_robot',default_value='robot1'),
        DeclareLaunchArgument('max_parallel_pairs',default_value='0',
                             description='0 selects parallel work automatically; positive values cap pair jobs, never robot count'),
        DeclareLaunchArgument('max_inlier_rmse_m',default_value='0.10'),
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        OpaqueFunction(function=setup)])
