#!/usr/bin/env python3
"""Own-map Nav2 group startup after external localization and shared are ready.

Only starts navigation launches, polls lifecycle and observes input topics/TF.
Never starts AMCL/RViz, publishes robot commands, sends goals or edits relations.
"""
import ast
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import tf2_ros
import yaml
from mr_nav.session import (bridge_ready, validate_input_metadata, load_navigation_session, compatible_contract)


def robot_command(root, config, reference, robot, spec, waypoints, sim, bond, level):
    return ['ros2','launch','multi_robot_nav2_minimal','navigation.launch.py',
            'project_root:='+str(root),'namespace:='+robot,'map_yaml:='+str(spec.yaml_path),
            'enable_shared:=true','shared_topic:=/'+robot+'/shared_obstacles',
            'relation_config:='+str(config),'reference_robot:='+reference,
            'enable_waypoints:='+str(waypoints).lower(),'use_sim_time:='+str(sim).lower(),
            'bond_timeout:='+str(bond),'log_level:='+level]


class NavigationGroup(Node):
    def __init__(self):
        super().__init__('navigation_group')
        self.declare_parameter('project_root','/home/lh24/Do_An')
        self.root=Path(self.get_parameter('project_root').value).expanduser().resolve()
        self.declare_parameter('config',str(self.root/'config/map_relations_multi.yaml'))
        self.config=Path(self.get_parameter('config').value).expanduser().resolve()
        self.declare_parameter('reference_robot','robot1')
        self.reference=str(self.get_parameter('reference_robot').value)
        self.load_session=load_navigation_session
        self.cfg,self.specs,ready,self.signature=self.load_session(self.config,self.reference)
        self.robots=list(self.specs)
        self.expected={r:dict(ready['maps'][r],origin=yaml.safe_load(s.yaml_path.read_text())['origin'])
                       for r,s in self.specs.items()}
        self.declare_parameter('enable_waypoints',True)
        self.waypoints=bool(self.get_parameter('enable_waypoints').value)
        self.declare_parameter('bond_timeout',30.)
        self.declare_parameter('input_timeout_sec',180.)
        self.declare_parameter('startup_timeout_sec',180.)
        self.bond=float(self.get_parameter('bond_timeout').value)
        self.input_timeout=float(self.get_parameter('input_timeout_sec').value)
        self.startup_timeout=float(self.get_parameter('startup_timeout_sec').value)
        if any(not math.isfinite(v) or v<=0 for v in (self.bond,self.input_timeout,self.startup_timeout)):
            raise ValueError('Bond/input/startup timeouts must be finite and positive')
        self.declare_parameter('log_level','info')
        self.level=str(self.get_parameter('log_level').value)
        self.sim=bool(self.get_parameter('use_sim_time').value)
        self.processes={};self.active=set();self.current=None
        self.state='WAITING_INPUTS';self.reason='Waiting for external localization and shared'
        self.started=time.monotonic();self.last_check=0.;self.last_status=None
        self.bridge='';self.bridge_arrival=0.
        self.maps={};self.poses={};self.snapshots={};self.scans={};self.navigation_status={}
        self.buffers={r:tf2_ros.Buffer() for r in self.robots}
        self.subs=[];self.lifecycle_clients={};self.pending={};self.last_query={r:0. for r in self.robots}
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        static=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status=self.create_publisher(String,'/nav2_group/status',retained)
        self.subs.append(self.create_subscription(String,'/shared_map_bridge/status',self.receive_bridge,retained))
        for robot,spec in self.specs.items():
            self.subs.append(self.create_subscription(String,f'/{robot}/navigation_status',
                lambda msg,r=robot:self.navigation_status.__setitem__(r,json.loads(msg.data)),retained))
            for cls,topic,target in [(OccupancyGrid,f'/{robot}/map',self.maps),
                                    (PoseWithCovarianceStamped,spec.pose_topic,self.poses),
                                    (PoseArray,f'/{robot}/shared_obstacles',self.snapshots)]:
                self.subs.append(self.create_subscription(cls,topic,
                    lambda msg,r=robot,store=target:store.__setitem__(r,msg),retained))
            self.subs.append(self.create_subscription(LaserScan,f'/{robot}/scan',
                lambda msg,r=robot:self.scans.__setitem__(r,msg),qos_profile_sensor_data))
            for is_static,topic,qos in [(False,spec.tf_topic,100),(True,spec.tf_static_topic,static)]:
                self.subs.append(self.create_subscription(TFMessage,topic,
                    lambda msg,r=robot,s=is_static:self.receive_tf(r,msg,s),qos))
            self.lifecycle_clients[robot]=self.create_client(Trigger,f'/{robot}/lifecycle_manager_navigation/is_active')
        self.create_timer(.25,self.tick)

    def receive_bridge(self,msg):
        self.bridge=msg.data;self.bridge_arrival=time.monotonic()

    def receive_tf(self,robot,msg,is_static):
        for transform in msg.transforms:
            try:
                setter=self.buffers[robot].set_transform_static if is_static else self.buffers[robot].set_transform
                setter(transform,'own_robot_'+robot)
            except Exception:
                pass

    def check_inputs(self,robot):
        if (time.monotonic()-self.bridge_arrival>3. or
                not bridge_ready(self.bridge,self.robots,self.reference)):
            raise ValueError('Waiting for READY shared bridge with this full robot group')
        spec=self.specs[robot]
        validate_input_metadata(self.maps.get(robot),self.poses.get(robot),self.snapshots.get(robot),
                                self.expected[robot],spec.frame)
        scan=self.scans.get(robot)
        if scan is None:
            raise ValueError('Waiting for /'+robot+'/scan')
        scan_age=(self.get_clock().now()-Time.from_msg(scan.header.stamp)).nanoseconds/1e9
        if abs(scan_age)>2.:
            raise ValueError(f'{robot}: scan timestamp age={scan_age:.3f}s; check sensor/clock')
        tr=self.buffers[robot].lookup_transform(spec.frame,spec.base_frame,Time())
        age=(self.get_clock().now()-Time.from_msg(tr.header.stamp)).nanoseconds/1e9
        if abs(age)>2.:
            raise ValueError(f'{robot}: map-to-base TF age={age:.3f}s; check localization/odometry')
        self.buffers[robot].lookup_transform(spec.base_frame,scan.header.frame_id,Time())

    def fail(self,reason):
        self.state='ERROR';self.reason=reason
        self.get_logger().error(reason)
        # Stop only launches owned by this coordinator, never external localization.
        for process in self.processes.values():
            if process.poll() is None:
                process.send_signal(signal.SIGINT)

    def tick(self):
        now=time.monotonic()
        if self.state!='ERROR':
            try:
                if now-self.last_check>=1.:
                    _,_,_,current=self.load_session(self.config,self.reference)
                    for robot,contract in self.signature.items():
                        if robot not in current:
                            raise ValueError('A running robot was removed from the session')
                        compatible_contract(contract,current[robot])
                    self.last_check=now
                for robot,process in self.processes.items():
                    if process.poll() is not None:
                        raise RuntimeError(f'{robot}: Nav2 launch exited with code {process.returncode}')
                    health=self.navigation_status.get(robot,{})
                    if health.get('state')=='ERROR':
                        raise RuntimeError(robot+': '+health.get('reason','navigation readiness failed'))
                    # The per-robot guard owns STARTUP. Wait for its READY
                    # publication instead of querying a manager whose service
                    # callback group is still occupied by that startup call.
                    if robot not in self.active and health.get('state')!='READY':
                        continue
                    future=self.pending.get(robot)
                    if future is not None and future.done():
                        response=future.result();self.pending.pop(robot,None)
                        if response.success:
                            self.active.add(robot)
                        elif robot in self.active:
                            raise RuntimeError(f'{robot}: navigation lifecycle manager is no longer active')
                    elif future is not None and now-self.last_query[robot]>3.:
                        self.lifecycle_clients[robot].remove_pending_request(future);future.cancel()
                        self.pending.pop(robot,None)
                    if robot not in self.pending and now-self.last_query[robot]>=1. and self.lifecycle_clients[robot].service_is_ready():
                        self.pending[robot]=self.lifecycle_clients[robot].call_async(Trigger.Request())
                        self.last_query[robot]=now
                if self.current is not None and self.current not in self.active:
                    if now-self.started>self.startup_timeout:
                        raise RuntimeError(f'{self.current}: activation timed out; inspect its Nav2 log')
                else:
                    waiting=[r for r in self.robots if r not in self.processes]
                    if not waiting:
                        self.current=None
                        self.state='READY';self.reason='All configured navigation lifecycle managers active; waypoint support='+str(self.waypoints)
                    else:
                        if self.current is not None:
                            self.current=None;self.started=now
                        robot=waiting[0]
                        try:
                            self.check_inputs(robot)
                        except Exception as exc:
                            self.state='WAITING_INPUTS';self.reason=robot+': '+str(exc)
                            if now-self.started>self.input_timeout:
                                raise RuntimeError('Input readiness timeout: '+self.reason) from exc
                        else:
                            if self.lifecycle_clients[robot].service_is_ready():
                                raise RuntimeError(f'{robot}: navigation manager already exists; stop the old Nav2 launch before group startup')
                            command=robot_command(self.root,self.config,self.reference,robot,self.specs[robot],
                                                  self.waypoints,self.sim,self.bond,self.level)
                            self.processes[robot]=subprocess.Popen(command)
                            self.current=robot;self.started=now
                            self.state='STARTING';self.reason=f'Activating {robot}; next robot waits for its lifecycle manager'
            except Exception as exc:
                self.fail(str(exc))
        payload=dict(state=self.state,reason=self.reason,robots=self.robots,
                     active=[r for r in self.robots if r in self.active],
                     starting=self.current,config=str(self.config))
        self.status.publish(String(data=json.dumps(payload)))
        key=(self.state,self.reason)
        if key!=self.last_status:
            self.last_status=key;self.get_logger().info(self.state+': '+self.reason)

    def stop_owned_launches(self):
        for process in self.processes.values():
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        deadline=time.monotonic()+10.
        for process in self.processes.values():
            try:
                process.wait(timeout=max(.01,deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    process.kill();process.wait()


def main():
    rclpy.init();node=None
    try:
        node=NavigationGroup();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        # A terminal and launch can both relay Ctrl+C. Finish cleaning owned
        # children instead of interrupting process.wait() a second time.
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        if node is not None:
            node.stop_owned_launches();node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
