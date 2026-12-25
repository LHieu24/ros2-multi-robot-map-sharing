#!/usr/bin/env python3
"""Full minimal Nav2 activation/action availability on synthetic inputs only.

Requires ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 and the built overlay sourced.
Does not send navigation goals or publish velocity commands.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '222' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Use isolated localhost ROS domain 222')
for key in ('ROS_DISCOVERY_SERVER','FASTDDS_ENVIRONMENT_FILE','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
    if os.environ.get(key):
        raise RuntimeError('Unset '+key+' before isolated tests')

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseArray, TransformStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, FollowWaypoints
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

ROOT=Path(__file__).resolve().parents[1]


def main():
    ns='nav2_trim_probe'
    out=ROOT/'reports/nav2_workspace_trim_2026-11-25'
    out.mkdir(parents=True,exist_ok=True)
    result=dict(passed=False,domain=222,localhost_only=True,
                scope='Synthetic TF/map/scan/odom/shared snapshot; actual six Nav2 servers and lifecycle manager. '
                      'No goal, robot command or hardware state change.')
    rclpy.init();node=rclpy.create_node('minimal_navigation_startup_test')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers={kind:node.create_publisher(cls,f'/{ns}/{topic}',q)
                for kind,cls,topic,q in (
                    ('map',OccupancyGrid,'map',qos),('tf',TFMessage,'tf',10),
                    ('static',TFMessage,'tf_static',qos),('scan',LaserScan,'scan',10),
                    ('odom',Odometry,'odom',10),('shared',PoseArray,'shared_obstacles',qos))}
    names=['planner_server','controller_server','velocity_smoother','collision_monitor','bt_navigator','waypoint_follower']
    clients={name:node.create_client(GetState,f'/{ns}/{name}/get_state') for name in names}
    actions={name:ActionClient(node,cls,f'/{ns}/{name}') for name,cls in (
        ('navigate_to_pose',NavigateToPose),('navigate_through_poses',NavigateThroughPoses),('follow_waypoints',FollowWaypoints))}
    def inputs():
        stamp=node.get_clock().now().to_msg()
        grid=OccupancyGrid();grid.header.frame_id='map';grid.header.stamp=stamp
        grid.info.resolution=.05;grid.info.width=grid.info.height=120
        grid.info.origin.position.x=grid.info.origin.position.y=-3.;grid.info.origin.orientation.w=1.
        grid.data=[0]*14400;publishers['map'].publish(grid)
        transforms=[]
        for parent,child in (('map','odom'),('odom','base_link')):
            tr=TransformStamped();tr.header.frame_id=parent;tr.child_frame_id=child
            tr.header.stamp=stamp;tr.transform.rotation.w=1.;transforms.append(tr)
        publishers['tf'].publish(TFMessage(transforms=transforms))
        tr=TransformStamped();tr.header.frame_id='base_link';tr.child_frame_id='rplidar_link'
        tr.header.stamp=stamp;tr.transform.rotation.w=1.;tr.transform.translation.z=.193
        publishers['static'].publish(TFMessage(transforms=[tr]))
        scan=LaserScan();scan.header.frame_id='rplidar_link';scan.header.stamp=stamp
        scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=math.pi/180
        scan.range_min=.15;scan.range_max=12.;scan.ranges=[float('inf')]*361
        publishers['scan'].publish(scan)
        odom=Odometry();odom.header.frame_id='odom';odom.header.stamp=stamp
        odom.child_frame_id='base_link';odom.pose.pose.orientation.w=1.;publishers['odom'].publish(odom)
        shared=PoseArray();shared.header.frame_id='map';shared.header.stamp=stamp
        publishers['shared'].publish(shared)
    timer=node.create_timer(.05,inputs)
    proc=None
    try:
        with tempfile.TemporaryDirectory(prefix='minimal_nav2_trim_') as tmp, open(out/'full_navigation.log','w') as log:
            map_yaml=Path(tmp)/'map.yaml';map_yaml.write_text('resolution: 0.05\n')
            proc=subprocess.Popen(['ros2','launch','multi_robot_nav2_minimal','navigation.launch.py',
                f'namespace:={ns}',f'map_yaml:={map_yaml}','enable_shared:=true','enable_waypoints:=true',
                'use_sim_time:=false','log_level:=warn'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            active=set();futures={};start=time.monotonic()
            while time.monotonic()-start<45:
                rclpy.spin_once(node,timeout_sec=.05)
                if proc.poll() is not None:raise RuntimeError('Navigation launch exited')
                for name,client in clients.items():
                    if name in active:continue
                    future=futures.get(name)
                    if future is not None and future.done():
                        if future.result().current_state.id==3:active.add(name)
                        futures.pop(name)
                    if name not in active and name not in futures and client.service_is_ready():
                        futures[name]=client.call_async(GetState.Request())
                if len(active)==len(names) and all(client.server_is_ready() for client in actions.values()):break
            result.update(active_servers=sorted(active),actions_ready={n:c.server_is_ready() for n,c in actions.items()},
                          elapsed_sec=time.monotonic()-start)
            if len(active)!=len(names) or not all(result['actions_ready'].values()):
                raise RuntimeError('Not all required lifecycle/action servers became available')
            client=node.create_client(GetParameters,f'/{ns}/local_costmap/local_costmap/get_parameters')
            request=GetParameters.Request();request.names=['plugins','update_frequency','publish_frequency','always_send_full_costmap']
            end=time.monotonic()+8
            while not client.service_is_ready() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
            if not client.service_is_ready():raise RuntimeError('Local costmap parameter service unavailable')
            future=client.call_async(request)
            while not future.done() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
            if not future.done():raise RuntimeError('Local costmap parameter query timed out')
            values=future.result().values
            result['local_costmap']=dict(plugins=list(values[0].string_array_value),update_frequency=values[1].double_value,
                                        publish_frequency=values[2].double_value,always_send_full_costmap=values[3].bool_value)
            assert result['local_costmap']==dict(plugins=['obstacle_layer','inflation_layer'],update_frequency=5.,
                                                publish_frequency=1.,always_send_full_costmap=False)
            result['passed']=True
    except Exception as exc:
        result['error']=str(exc)
        raise
    finally:
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        for action in actions.values():action.destroy()
        node.destroy_node();rclpy.shutdown()
        (out/'full_navigation.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result),flush=True)


if __name__=='__main__':main()
