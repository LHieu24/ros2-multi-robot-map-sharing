"""Start configured robots sequentially after premission relations and shared."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root='/home/lh24/Do_An'
    arguments=[
        DeclareLaunchArgument('project_root',default_value=root),
        DeclareLaunchArgument('config',default_value=str(Path(root)/'config/map_relations_multi.yaml')),
        DeclareLaunchArgument('reference_robot',default_value='robot1'),
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('enable_waypoints',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('bond_timeout',default_value='30.0'),
        DeclareLaunchArgument('input_timeout_sec',default_value='180.0'),
        DeclareLaunchArgument('startup_timeout_sec',default_value='180.0'),
        DeclareLaunchArgument('log_level',default_value='info'),
    ]
    keys=['project_root','config','reference_robot','use_sim_time','enable_waypoints',
          'bond_timeout','input_timeout_sec','startup_timeout_sec','log_level']
    return LaunchDescription([*arguments,Node(
        package='multi_robot_nav2_minimal',executable='navigation_group.py',
        name='navigation_group',output='screen',
        additional_env={'ROS_SUPER_CLIENT':'FALSE'},
        sigterm_timeout='20',sigkill_timeout='5',
        parameters=[{key:LaunchConfiguration(key) for key in keys}])])
