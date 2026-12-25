#!/usr/bin/env python3
"""Actual group coordinator/pair fits on synthetic ROS inputs, isolated domain.

No hardware, motion, real map changes or real relation registry writes.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '223' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Requires isolated ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=1')

import numpy as np
from PIL import Image
import yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from map_relations import se2, inverse, pose_values, RelationGraph, load_config, transform_difference


def ranges_for(pose):
    polygon = np.array([[-2.,-1.5],[2.5,-1.5],[2.5,1.5],[.7,1.5],[.7,2.4],[-2.,2.4]])
    x, y, yaw = pose_values(pose)
    origin = np.array([x,y])
    values = []
    def cross(a, b):
        return a[0]*b[1]-a[1]*b[0]
    for angle in np.arange(720)*math.pi/360-math.pi:
        direction = np.array([math.cos(angle+yaw), math.sin(angle+yaw)])
        distances = []
        for a, b in zip(polygon, np.roll(polygon,-1,axis=0)):
            edge = b-a
            denominator = cross(direction,edge)
            if abs(denominator)<1e-9:
                continue
            distance = cross(a-origin,edge)/denominator
            along = cross(a-origin,direction)/denominator
            if distance>.18 and 0<=along<=1:
                distances.append(distance)
        value = min(distances, default=float('inf'))
        values.append(float(value) if value<=5 else float('inf'))
    return values


def main():
    output = ROOT/'reports/group_map_initializer_2026-11-26'
    output.mkdir(exist_ok=True)
    result = dict(passed=False, domain=223, synthetic_only=True)
    rclpy.init()
    node = rclpy.create_node('synthetic_group_inputs')
    process = None
    robots = ['robot1','robot2','robot3']
    world_base = dict(zip(robots, [se2(0.,-.3,0.), se2(.4,.1,.25), se2(-.3,.25,-.2)]))
    map_world = dict(zip(robots, [se2(1.,-2.,.3), se2(-1.,.6,-.5), se2(2.,1.,.7)]))
    ranges = {r:ranges_for(world_base[r]) for r in robots}
    retained = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {r:{name:node.create_publisher(cls,f'/{r}/{name}',qos)
                     for name,cls,qos in [('tf',TFMessage,10),('tf_static',TFMessage,retained),
                                          ('amcl_pose',PoseWithCovarianceStamped,retained),
                                          ('scan_filtered',LaserScan,10)]} for r in robots}
    refresh = {r:0 for r in robots}
    def reply(robot, request, response):
        refresh[robot] += 1
        return response
    services = [node.create_service(Empty,f'/{r}/request_nomotion_update',
                lambda request,response,robot=r:reply(robot,request,response)) for r in robots]
    states = []
    subscription = node.create_subscription(String,'/map_relations/multi/status',
                                             lambda msg:states.append(json.loads(msg.data)),retained)
    def transform(parent,child,matrix,stamp):
        x,y,yaw = pose_values(matrix)
        tr = TransformStamped();tr.header.frame_id=parent;tr.child_frame_id=child
        tr.header.stamp=stamp;tr.transform.translation.x=x;tr.transform.translation.y=y
        tr.transform.rotation.z=math.sin(yaw/2);tr.transform.rotation.w=math.cos(yaw/2)
        return tr
    def publish():
        now = node.get_clock().now()
        stamp = now.to_msg()
        from rclpy.time import Time
        scan_stamp = Time(nanoseconds=now.nanoseconds-60_000_000).to_msg()
        for robot in robots:
            map_base = map_world[robot]@world_base[robot]
            publishers[robot]['tf'].publish(TFMessage(transforms=[
                transform('map','odom',map_base,stamp),transform('odom','base_link',se2(),stamp)]))
            publishers[robot]['tf_static'].publish(TFMessage(transforms=[
                transform('base_link','rplidar_link',se2(),stamp)]))
            x,y,yaw = pose_values(map_base)
            pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.header.stamp=stamp
            pose.pose.pose.position.x=x;pose.pose.pose.position.y=y
            pose.pose.pose.orientation.z=math.sin(yaw/2);pose.pose.pose.orientation.w=math.cos(yaw/2)
            pose.pose.covariance[0]=pose.pose.covariance[7]=pose.pose.covariance[35]=.002
            publishers[robot]['amcl_pose'].publish(pose)
            scan=LaserScan();scan.header.frame_id='rplidar_link';scan.header.stamp=scan_stamp
            scan.angle_min=-math.pi;scan.angle_increment=math.pi/360
            scan.angle_max=scan.angle_min+719*scan.angle_increment
            scan.range_min=.18;scan.range_max=5.;scan.ranges=ranges[robot]
            publishers[robot]['scan_filtered'].publish(scan)
    timer = node.create_timer(.05,publish)
    try:
        with tempfile.TemporaryDirectory(prefix='group_relation_test_') as tmp:
            root = Path(tmp)
            config = yaml.safe_load((ROOT/'config/map_relations_3robots.yaml').read_text())
            config.update(project_root='.',registry='relations.json',robots={})
            for robot in robots:
                Image.new('L',(80,80),254).save(root/(robot+'.pgm'))
                (root/(robot+'.yaml')).write_text(yaml.safe_dump(dict(image=robot+'.pgm',mode='trinary',
                    resolution=.05,origin=[-2.,-2.,0.],negate=0,free_thresh=.196,occupied_thresh=.65)))
                config['robots'][robot] = dict(map_yaml=robot+'.yaml')
            path = root/'config.yaml';path.write_text(yaml.safe_dump(config,sort_keys=False))
            with (output/'integration.log').open('w') as log:
                process = subprocess.Popen([sys.executable,str(ROOT/'scripts/map_relations_multi_initializer.py'),
                    '--ros-args','-p','config:='+str(path),'-p','max_inlier_rmse_m:=0.10'],
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                start = time.monotonic()
                while time.monotonic()-start<90:
                    rclpy.spin_once(node,timeout_sec=.03)
                    if process.poll() is not None:
                        raise RuntimeError('Group process exited; inspect integration.log')
                    if states and states[-1]['state'] in ('READY','INCOMPLETE','ERROR'):
                        break
                if not states:
                    raise RuntimeError('No aggregate status received')
                result.update(final=states[-1],elapsed_sec=time.monotonic()-start,refresh_requests=refresh,
                              simultaneous_pair_count=max(sum(p['state'] in ('PREPARING','COLLECTING','FITTING')
                                  for p in item['pairs'].values()) for item in states))
                assert result['simultaneous_pair_count']==3,result
                assert states[-1]['state']=='READY',result
                cfg,specs=load_config(path);graph=RelationGraph.load(cfg['registry_path'],specs)
                result['errors']={}
                for source in robots:
                    for target in robots:
                        actual,route=graph.lookup(source,target)
                        dt,da=transform_difference(map_world[target]@inverse(map_world[source]),actual)
                        result['errors'][source+'_to_'+target]=dict(translation_m=dt,yaw_rad=da,path=route)
                        assert dt<.07 and da<.03,result
                result['passed']=True
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait()
        node.destroy_node()
        rclpy.shutdown()
        (output/'integration.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result),flush=True)


if __name__=='__main__':
    main()
