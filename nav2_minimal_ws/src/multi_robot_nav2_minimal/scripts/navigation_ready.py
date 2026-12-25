#!/usr/bin/env python3
"""Gate one robot's official Nav2 lifecycle startup on its external inputs.

Publishes status and calls the lifecycle manager only. No navigation goals,
velocity commands, map edits or robot-to-robot TF broadcasts.
"""
import json
import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import ManageLifecycleNodes
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import tf2_ros

from mr_nav.session import (map_geometry, navigation_contract, compatible_contract,
                            bridge_ready, validate_input_metadata)


class NavigationReady(Node):
    def __init__(self):
        super().__init__('navigation_ready')
        defaults = dict(map_yaml='', relation_config='', reference_robot='robot1',
                        shared_topic='', enable_shared=True, autostart=True,
                        enable_waypoints=True, input_timeout_sec=180., startup_timeout_sec=90.,
                        global_frame='map', base_frame='base_link', odom_frame='odom')
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        p = lambda name:self.get_parameter(name).value
        self.robot = self.get_namespace().strip('/')
        self.config, self.reference = str(p('relation_config')), str(p('reference_robot'))
        self.map_yaml, self.topic = str(p('map_yaml')), str(p('shared_topic'))
        self.shared, self.autostart = bool(p('enable_shared')), bool(p('autostart'))
        self.frame, self.base = str(p('global_frame')), str(p('base_frame'))
        self.odom = str(p('odom_frame'))
        self.contract = self.read_contract() if self.config else None
        self.expected = self.contract['expected'] if self.contract else map_geometry(self.map_yaml)
        self.require_pose = self.contract is not None
        self.input_timeout, self.startup_timeout = float(p('input_timeout_sec')), float(p('startup_timeout_sec'))
        if any(not math.isfinite(v) or v <= 0 for v in (self.input_timeout,self.startup_timeout)):
            raise ValueError('Input/startup timeouts must be finite and positive')
        self.map = self.pose = self.snapshot = self.scan = None
        self.tf_pairs=set();self.received_tf=0
        self.bridge = ''; self.bridge_arrival = 0.
        self.buffer = tf2_ros.Buffer()
        retained = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        static = QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [self.create_subscription(OccupancyGrid,'map',lambda m:setattr(self,'map',m),retained),
                     self.create_subscription(PoseWithCovarianceStamped,'amcl_pose',lambda m:setattr(self,'pose',m),retained),
                     self.create_subscription(LaserScan,'scan',lambda m:setattr(self,'scan',m),qos_profile_sensor_data)]
        if self.shared:
            self.subs += [self.create_subscription(PoseArray,self.topic,lambda m:setattr(self,'snapshot',m),retained)]
        if self.config:
            self.subs += [self.create_subscription(String,'/shared_map_bridge/status',self.receive_bridge,retained)]
        for topic,is_static,qos in [('tf',False,100),('tf_static',True,static)]:
            self.subs.append(self.create_subscription(TFMessage,topic,
                lambda m,s=is_static:self.receive_tf(m,s),qos))
        self.names = ['planner_server','controller_server','velocity_smoother','collision_monitor','bt_navigator']
        if p('enable_waypoints'):
            self.names.append('waypoint_follower')
        self.lifecycle_clients = {n:self.create_client(GetState,n+'/get_state') for n in self.names}
        self.states, self.pending, self.queried = {}, {}, {n:0. for n in self.names}
        self.poll_index = 0
        self.manager = self.create_client(ManageLifecycleNodes,'lifecycle_manager_navigation/manage_nodes')
        self.active_client = self.create_client(Trigger,'lifecycle_manager_navigation/is_active')
        self.active_future = None; self.active_queried = 0.; self.manager_active = False
        self.active_answered = 0.
        self.start_future = None; self.failure = None
        self.state, self.reason = 'WAITING_INPUTS','Waiting for external own-map localization and shared'
        self.created = self.phase_started = time.monotonic()
        self.last_contract_check = 0.; self.last_log = None
        self.status = self.create_publisher(String,'navigation_status',retained)
        self.create_timer(.25,self.tick)

    def read_contract(self):
        return navigation_contract(self.config,self.robot,self.map_yaml,self.topic,self.reference)

    def receive_bridge(self,msg):
        self.bridge=msg.data; self.bridge_arrival=time.monotonic()

    def receive_tf(self,msg,static):
        self.received_tf+=1
        setter = self.buffer.set_transform_static if static else self.buffer.set_transform
        for tr in msg.transforms:
            try:
                setter(tr,'own_robot_'+self.robot)
                self.tf_pairs.add(tr.header.frame_id+' -> '+tr.child_frame_id)
            except Exception:
                pass

    def check_inputs(self):
        validate_input_metadata(self.map,self.pose,self.snapshot,self.expected,self.frame,
                                require_pose=self.require_pose,shared=self.shared)
        if self.config and (time.monotonic()-self.bridge_arrival > 3. or
                not bridge_ready(self.bridge,[self.robot,self.reference],self.reference)):
            raise ValueError('Waiting for READY shared bridge containing this robot and reference')
        if self.scan is None:
            raise ValueError('Waiting for own raw scan')
        now = self.get_clock().now()
        age = (now-Time.from_msg(self.scan.header.stamp)).nanoseconds/1e9
        if abs(age)>2.:
            raise ValueError(f'Scan age={age:.3f}s; check clocks and sensor')
        tr = self.buffer.lookup_transform(self.frame,self.base,Time())
        age = (now-Time.from_msg(tr.header.stamp)).nanoseconds/1e9
        if abs(age)>2.:
            raise ValueError(f'Map/base TF age={age:.3f}s; check localization and odometry')
        self.buffer.lookup_transform(self.base,self.scan.header.frame_id,Time())

    def poll(self,now):
        # The official manager owns lifecycle service calls during STARTUP.
        # Its callbacks can be busy configuring BT plugins; concurrent health
        # queries only add requests and may queue behind those transitions.
        if self.state == 'STARTING' and (self.start_future is None or
                not self.start_future.done() or not self.start_future.result().success):
            return
        for name,client in self.lifecycle_clients.items():
            pending = self.pending.get(name)
            if pending is not None and pending.done():
                self.states[name] = pending.result().current_state.id
                self.pending.pop(name)
            elif pending is not None and now-self.queried[name]>3.:
                client.remove_pending_request(pending); pending.cancel(); self.pending.pop(name,None)
        # Bound observation to one outstanding GetState across all servers.
        # A round-robin pass still checks each server, without six-call bursts.
        preflight_complete = (self.state == 'WAITING_INPUTS' and
            len(self.states) == len(self.names) and all(s == 1 for s in self.states.values()))
        if not self.pending and not preflight_complete:
            for offset in range(len(self.names)):
                index = (self.poll_index + offset) % len(self.names)
                name = self.names[index]; client = self.lifecycle_clients[name]
                if now-self.queried[name]>.75 and client.service_is_ready():
                    self.pending[name] = client.call_async(GetState.Request())
                    self.queried[name]=now; self.poll_index=(index+1)%len(self.names)
                    break
        if self.active_future is not None and self.active_future.done():
            self.manager_active = self.active_future.result().success
            self.active_answered=now
            self.active_future = None
        elif self.active_future is not None and now-self.active_queried>3.:
            self.active_client.remove_pending_request(self.active_future)
            self.active_future.cancel(); self.active_future=None
        if self.active_future is None and now-self.active_queried>1. and self.active_client.service_is_ready():
            self.active_future=self.active_client.call_async(Trigger.Request());self.active_queried=now

    def begin_startup(self,now):
        # Retire observation requests before handing ownership to the manager.
        # Never retry STARTUP blindly after failure: some nodes may already be
        # configured, and recovery then needs an explicit clean launch.
        for name,pending in self.pending.items():
            self.lifecycle_clients[name].remove_pending_request(pending)
            pending.cancel()
        self.pending.clear(); self.states.clear()
        if self.active_future is not None:
            self.active_client.remove_pending_request(self.active_future)
            self.active_future.cancel(); self.active_future=None
        self.manager_active=False
        request=ManageLifecycleNodes.Request();request.command=request.STARTUP
        self.start_future=self.manager.call_async(request)
        self.state='STARTING';self.phase_started=now
        self.reason='Inputs/services ready; requesting official lifecycle startup'

    def tick(self):
        now=time.monotonic()
        try:
            if self.contract and now-self.last_contract_check>2.:
                compatible_contract(self.contract,self.read_contract());self.last_contract_check=now
            self.check_inputs()
            # Do not issue GetState requests until data paths work. Repeated
            # requests during incomplete discovery can lose their responses.
            self.poll(now)
            if self.state=='WAITING_INPUTS':
                fresh = len(self.states)==len(self.names) and all(s==1 for s in self.states.values())
                if self.manager_active:
                    raise ValueError('Existing active navigation manager; do not start duplicate Nav2')
                if not fresh or not self.manager.service_is_ready():
                    self.reason='Inputs valid; waiting for all lifecycle services in unconfigured state'
                elif not self.autostart:
                    self.state='PREPARED';self.reason='Inputs/services ready; manual lifecycle startup is available'
                else:
                    self.begin_startup(now)
                if self.state=='WAITING_INPUTS' and now-self.created>self.input_timeout:
                    raise RuntimeError('Input/service readiness timed out: '+self.reason)
            elif self.state in ('STARTING','PREPARED'):
                if self.start_future is not None and self.start_future.done() and not self.start_future.result().success:
                    raise RuntimeError('Lifecycle manager rejected startup; inspect server logs')
                if self.manager_active and all(self.states.get(n)==3 for n in self.names):
                    self.state='READY';self.reason='Nav2 active; single goals, through-poses and waypoints available'
                elif self.state=='STARTING' and now-self.phase_started>self.startup_timeout:
                    raise RuntimeError('Lifecycle startup timed out; inspect DDS/TF and server transition logs')
            elif self.state=='READY':
                if now-self.active_answered>5.:
                    raise RuntimeError('Navigation lifecycle manager stopped responding')
                if not self.manager_active or any(self.states.get(n)!=3 for n in self.names):
                    raise RuntimeError('Navigation lifecycle is no longer active')
        except RuntimeError as exc:
            self.failure=str(exc);self.state='ERROR';self.reason=self.failure
        except Exception as exc:
            if self.state=='WAITING_INPUTS' and now-self.created<=self.input_timeout:
                self.reason=str(exc)
            else:
                prefix='Input readiness timed out: ' if self.state=='WAITING_INPUTS' else ''
                self.failure=prefix+str(exc);self.state='ERROR';self.reason=self.failure
        payload=dict(state=self.state,reason=self.reason,robot=self.robot,
                     path_to_reference=self.contract['path'] if self.contract else [],servers=self.states,
                     inputs=dict(map_received=self.map is not None,amcl_pose_received=self.pose is not None,
                                 shared_received=self.snapshot is not None,scan_received=self.scan is not None,
                                 tf_messages=self.received_tf,tf_pairs=sorted(self.tf_pairs),
                                 bridge_status=self.bridge,
                                 publishers={s.topic_name:self.count_publishers(s.topic_name) for s in self.subs}))
        self.status.publish(String(data=json.dumps(payload)))
        key=(self.state,self.reason)
        if key!=self.last_log:
            self.last_log=key
            if self.failure:
                self.get_logger().error(self.state+': '+self.reason)
                self.get_logger().error('INPUT DIAGNOSTICS: '+json.dumps(payload['inputs']))
            else:
                self.get_logger().info(self.state+': '+self.reason)


def main():
    rclpy.init();node=None;failed=False
    try:
        node=NavigationReady()
        while rclpy.ok() and node.failure is None:
            rclpy.spin_once(node,timeout_sec=.25)
        failed=node.failure is not None
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if failed else 0


if __name__=='__main__':
    raise SystemExit(main())
