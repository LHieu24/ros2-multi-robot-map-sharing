"""AMCL + map_server for any robot on its own unmodified map."""
import re
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

ROOT=Path(__file__).resolve().parents[1]


def localization_components(namespace, map_yaml, params_file, use_sim_time=False):
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*',namespace):
        raise ValueError('Invalid robot namespace')
    if not Path(map_yaml).is_file():raise ValueError(f'Map YAML missing: {map_yaml}')
    return [
        ComposableNode(package='nav2_map_server',plugin='nav2_map_server::MapServer',
            name='map_server',namespace=namespace,
            parameters=[{'use_sim_time':use_sim_time,'yaml_filename':str(map_yaml)}],
            remappings=[('/tf','tf'),('/tf_static','tf_static')]),
        ComposableNode(package='nav2_amcl',plugin='nav2_amcl::AmclNode',
            name='amcl',namespace=namespace,
            parameters=[str(params_file),{'use_sim_time':use_sim_time}],
            remappings=[('/tf','tf'),('/tf_static','tf_static'),('map','map')]),
        ComposableNode(package='nav2_lifecycle_manager',plugin='nav2_lifecycle_manager::LifecycleManager',
            name='lifecycle_manager_localization',namespace=namespace,
            parameters=[{'use_sim_time':use_sim_time,'autostart':True,
                         'bond_timeout':30.,'node_names':['map_server','amcl']}])]


def setup(context):
    get=lambda key:LaunchConfiguration(key).perform(context)
    ns=get('namespace').strip('/')
    map_yaml=Path(get('map')).expanduser().resolve() if get('map') else ROOT/'maps'/f'map_{ns}.yaml'
    return [ComposableNodeContainer(package='rclcpp_components',executable='component_container_isolated',
        name=ns+'_localization_container',namespace='',output='screen',
        composable_node_descriptions=localization_components(ns,map_yaml,get('params_file'),get('use_sim_time')=='true'))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace',default_value='robot1'),
        DeclareLaunchArgument('map',default_value='',description='Empty uses maps/map_<namespace>.yaml'),
        DeclareLaunchArgument('params_file',default_value=str(ROOT/'config/turtlebot4_amcl.yaml')),
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        OpaqueFunction(function=setup)])
