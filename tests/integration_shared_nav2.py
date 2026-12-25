#!/usr/bin/env python3
"""Bounded DDS test of SE2 bridge -> manager -> two/three Nav2 global costmaps.

Run after sourcing Jazzy and nav2_minimal_ws/install/setup.bash, with
ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1. Uses temporary synthetic maps/registry,
no hardware domain, AMCL changes, controller, navigation goal or velocity output.
"""
import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '221' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Use isolated localhost domain 221; never run on the hardware domain')
local_server=os.environ.get('NAV2_TEST_LOCAL_DISCOVERY','')
discovery=os.environ.get('ROS_DISCOVERY_SERVER','')
if discovery and (discovery!=local_server or not re.fullmatch(r'127\.0\.0\.1:[0-9]{1,5}',local_server)):
    raise RuntimeError('External discovery forbidden; only an explicitly owned loopback test server is allowed')
for key in ('FASTDDS_ENVIRONMENT_FILE','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
    if os.environ.get(key):
        raise RuntimeError('Unset '+key+' before isolated tests; external discovery must not be inherited')

import numpy as np
from PIL import Image
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseArray, Pose, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, FollowWaypoints
from nav2_msgs.msg import Costmap
from lifecycle_msgs.srv import GetState
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from map_relations import RelationGraph, load_config, se2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robots', type=int, choices=(2, 3), default=2)
    parser.add_argument('--full-navigation', action='store_true', help='Use sequential group launch, all six servers and waypoint actions')
    parser.add_argument('--report-dir', default='reports/shared_nav2_audit_2026-11-25')
    args = parser.parse_args()
    out = (ROOT / args.report_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    pkg = ROOT / 'nav2_minimal_ws/src/multi_robot_nav2_minimal'
    spec = importlib.util.spec_from_file_location('minimal_launch_integration', pkg / 'launch/navigation.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    processes, handles, stages = [], [], []
    result = dict(passed=False, domain=221, localhost_only=True, stages=stages,
                  discovery_server=local_server or None,
                  scope='Synthetic own-map observations, actual bridge/manager/plugin/Nav2 and DDS. '
                        'No navigation goals sent; no hardware-domain, live-map or real-registry mutation.')
    rclpy.init()
    node = rclpy.create_node('shared_nav2_integration_probe')
    state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest, snapshots, status = {}, {}, []
    subs, clients, publishers = [], {}, {}
    robots = ('robot1', 'robot2', 'robot3')[:args.robots]
    result['robots'] = list(robots)
    result['full_navigation'] = args.full_navigation
    group_status=[]
    subs.append(node.create_subscription(String,'/nav2_group/status',
                lambda msg:group_status.append(json.loads(msg.data)),state_qos))
    action_clients={}
    pairs_sent = {r: 0 for r in robots}
    a_cells = dict(robot1=(44, 70), robot2=(75, 65), robot3=(70, 60))
    b_cells = dict(robot1=(25, 30), robot2=(35, 84), robot3=(30, 79))
    adding_robot = robots[-1]
    for robot in robots:
        for kind in ('occupied', 'free'):
            publishers[robot, kind] = node.create_publisher(PoseArray, f'/{robot}/{kind}_region', 3)
        publishers[robot, 'map'] = node.create_publisher(OccupancyGrid, f'/{robot}/map', state_qos)
        publishers[robot, 'tf'] = node.create_publisher(TFMessage, f'/{robot}/tf', 10)
        publishers[robot, 'tf_static'] = node.create_publisher(TFMessage, f'/{robot}/tf_static', state_qos)
        publishers[robot, 'scan'] = node.create_publisher(LaserScan, f'/{robot}/scan', 10)
        publishers[robot, 'amcl_pose'] = node.create_publisher(PoseWithCovarianceStamped, f'/{robot}/amcl_pose', state_qos)
        publishers[robot, 'odom'] = node.create_publisher(Odometry, f'/{robot}/odom', 10)
        if args.full_navigation:
            action_clients[robot]={name:ActionClient(node,cls,f'/{robot}/{name}') for name,cls in (
                ('navigate_to_pose',NavigateToPose),('navigate_through_poses',NavigateThroughPoses),('follow_waypoints',FollowWaypoints))}
        subs.append(node.create_subscription(Costmap, f'/{robot}/global_costmap/costmap_raw',
                    lambda msg, r=robot: latest.__setitem__(r, msg), state_qos))
        subs.append(node.create_subscription(PoseArray, f'/{robot}/shared_obstacles',
                    lambda msg, r=robot: snapshots.__setitem__(r, msg), state_qos))
        clients[robot] = node.create_client(GetState, f'/{robot}/planner_server/get_state')
    subs.append(node.create_subscription(String, '/shared_map_bridge/status',
                lambda msg: status.append(msg.data), state_qos))

    def spawn(label, command):
        handle = open(out / (label + '.log'), 'w')
        handles.append(handle)
        processes.append(subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT,
                                          start_new_session=True))

    def spin_until(predicate, label, limit=18.):
        start = time.monotonic()
        while time.monotonic() - start < limit:
            rclpy.spin_once(node, timeout_sec=.05)
            if any(proc.poll() is not None for proc in processes):
                raise RuntimeError('Child process exited during ' + label)
            if predicate():
                stages.append(dict(stage=label, elapsed_sec=time.monotonic() - start))
                print('PASS ' + label, flush=True)
                return
        raise RuntimeError('Timed out: ' + label + '; bridge=' + str(status[-1:]))

    def region(robot, occupied=(), free=()):
        pairs_sent[robot] += 1
        stamp = node.get_clock().now().to_msg()
        for kind, cells in (('occupied', occupied), ('free', free)):
            msg = PoseArray()
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp
            for x, y in cells:
                pose = Pose()
                pose.position.x, pose.position.y = -2.5 + (x + .5) * .05, -2.5 + (y + .5) * .05
                pose.orientation.w = 1.
                msg.poses.append(pose)
            publishers[robot, kind].publish(msg)

    def forwarded(robot):
        return any(f"'{robot}': {pairs_sent[robot]}" in message for message in status)

    def snapshot_cells(robot):
        return {(round((p.position.x + 2.5) / .05 - .5),
                 round((p.position.y + 2.5) / .05 - .5))
                for p in snapshots[robot].poses} if robot in snapshots else None

    def cost(robot, cell):
        if robot not in latest:
            return None
        msg = latest[robot]
        x = -2.5 + (cell[0] + .5) * .05
        y = -2.5 + (cell[1] + .5) * .05
        mx = math.floor((x - msg.metadata.origin.position.x) / msg.metadata.resolution + 1e-8)
        my = math.floor((y - msg.metadata.origin.position.y) / msg.metadata.resolution + 1e-8)
        if not (0 <= mx < msg.metadata.size_x and 0 <= my < msg.metadata.size_y):
            return None
        return msg.data[my * msg.metadata.size_x + mx]

    def inputs():
        stamp = node.get_clock().now().to_msg()
        for robot in robots:
            grid = OccupancyGrid()
            grid.header.frame_id, grid.header.stamp = 'map', stamp
            grid.info.resolution, grid.info.width, grid.info.height = .05, 100, 100
            grid.info.origin.position.x = grid.info.origin.position.y = -2.5
            grid.info.origin.orientation.w = 1.
            grid.data = [0] * 10000
            publishers[robot, 'map'].publish(grid)
            transforms = []
            for parent, child in (('map', 'odom'), ('odom', 'base_link')):
                tf = TransformStamped()
                tf.header.frame_id, tf.header.stamp, tf.child_frame_id = parent, stamp, child
                tf.transform.rotation.w = 1.
                transforms.append(tf)
            publishers[robot, 'tf'].publish(TFMessage(transforms=transforms))
            static = TransformStamped()
            static.header.frame_id, static.child_frame_id = 'base_link', 'rplidar_link'
            static.header.stamp, static.transform.rotation.w = stamp, 1.
            static.transform.translation.z = .193
            publishers[robot, 'tf_static'].publish(TFMessage(transforms=[static]))
            scan = LaserScan()
            scan.header.frame_id, scan.header.stamp = 'rplidar_link', stamp
            scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi / 180.
            scan.range_min, scan.range_max = .15, 12.
            scan.ranges = [float('inf')] * 361  # Neither robot directly sees these synthetic shared obstacles.
            publishers[robot, 'scan'].publish(scan)
            pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.header.stamp=stamp
            pose.pose.pose.orientation.w=1.
            pose.pose.covariance[0]=pose.pose.covariance[7]=pose.pose.covariance[35]=.002
            publishers[robot, 'amcl_pose'].publish(pose)
            odom=Odometry();odom.header.frame_id='odom';odom.header.stamp=stamp
            odom.child_frame_id='base_link';odom.pose.pose.orientation.w=1.
            publishers[robot, 'odom'].publish(odom)

    timer = node.create_timer(.1, inputs)
    try:
        with tempfile.TemporaryDirectory(prefix='shared_nav2_audit_') as tmp:
            tmp = Path(tmp)
            for robot in robots:
                Image.fromarray(np.full((100, 100), 254, dtype=np.uint8)).save(tmp / f'{robot}.pgm')
                (tmp / f'{robot}.yaml').write_text(yaml.safe_dump(dict(
                    image=f'{robot}.pgm', resolution=.05, origin=[-2.5, -2.5, 0],
                    negate=0, occupied_thresh=.65, free_thresh=.196)))
            config = tmp / 'config.yaml'
            config.write_text(yaml.safe_dump(dict(project_root=str(tmp), registry='relations.json',
                robots={r: dict(map_yaml=f'{r}.yaml') for r in robots},
                matching=yaml.safe_load((ROOT/'config/map_relations_3robots.yaml').read_text())['matching'])))
            cfg, specs = load_config(config)
            graph = RelationGraph.load(cfg['registry_path'], specs)
            matrix = se2(.5, -.25, math.pi / 2.)
            graph.add('robot2', 'robot1', matrix, dict(synthetic_test=True))
            if args.robots == 3:
                # Only 1-2 and 2-3 are measured; 3-1 must be composed by the graph.
                graph.add('robot3', 'robot2', se2(.25, .25, 0), dict(synthetic_test=True))
            graph.save(cfg['registry_path'])
            result['synthetic_T_robot1_robot2'] = matrix.tolist()
            result['paths_to_reference'] = {r: graph.lookup(r, 'robot1')[1] for r in robots}
            spawn('bridge', [sys.executable, str(ROOT / 'scripts/shared_map_bridge.py'), '--ros-args',
                            '-p', f'config:={config}', '-p', 'reference_robot:=robot1'])
            spawn('manager', [sys.executable, str(ROOT / 'scripts/shared_obstacle_manager.py'), '--ros-args',
                '-p', f'map_yaml:={tmp / "robot1.yaml"}', '-p', 'robot_namespaces:=' + str(list(robots)),
                '-p', 'observation_prefix:=/shared_input', '-p', 'free_confirmations:=2',
                '-p', 'publish_period_sec:=0.25', '-p', 'diagnostics:=false'])
            spin_until(lambda: all(r in snapshots for r in robots) and all(
                publishers[r, 'occupied'].get_subscription_count() > 0 for r in robots), 'bridge/manager DDS ready')
            # Deliberately publish before starting Nav2 to test latched snapshots.
            region(adding_robot, occupied={a_cells[adding_robot]})
            spin_until(lambda: all(snapshot_cells(r) == {a_cells[r]} for r in robots),
                       f'{adding_robot} -> map1 -> all own-map snapshots')
            active = set()
            if args.full_navigation:
                spawn('navigation_group',['ros2','launch','multi_robot_nav2_minimal','navigation_group.launch.py',
                      'config:='+str(config),'project_root:='+str(ROOT),'enable_waypoints:=true',
                      'input_timeout_sec:=30.0','startup_timeout_sec:=60.0','use_sim_time:=false','log_level:=warn'])
                spin_until(lambda:bool(group_status) and group_status[-1]['state']=='READY' and
                           all(client.server_is_ready() for actions in action_clients.values() for client in actions.values()),
                           'full group navigation and all waypoint actions ready',limit=100.)
                active.update(group_status[-1]['active'])
                result['group_status']=group_status[-1]
                result['actions_ready']={r:{name:client.server_is_ready() for name,client in actions.items()}
                                         for r,actions in action_clients.items()}
            for robot in (() if args.full_navigation else robots):
                params = launch.prepare_parameters(yaml.safe_load((pkg / 'config/nav2_minimal.yaml').read_text()),
                    robot, .05, pkg / 'behavior_trees/navigate_replanning.xml',
                    enable_waypoints=False, enable_shared=True)
                params['lifecycle_manager_navigation'] = dict(ros__parameters=dict(
                    autostart=True, node_names=['planner_server'], bond_timeout=30.))
                path = tmp / f'nav2_{robot}.yaml'
                path.write_text(yaml.safe_dump({robot: params}))
                for package, executable, name in (
                    ('nav2_planner', 'planner_server', 'planner_server'),
                    ('nav2_lifecycle_manager', 'lifecycle_manager', 'lifecycle_manager_navigation')):
                    spawn(robot + '_' + name, ['ros2', 'run', package, executable, '--ros-args',
                        '-r', f'__ns:=/{robot}', '-r', f'__node:={name}',
                        '-r', f'/tf:=/{robot}/tf', '-r', f'/tf_static:=/{robot}/tf_static',
                        '--params-file', str(path)])
                # Match the hardware procedure: activate each robot before starting
                # the next. Bound read-only lifecycle polling to 4 Hz.
                pending = [None]; last_query = [0.]
                def planner_ready():
                    future = pending[0]
                    if future is not None and future.done():
                        if future.result().current_state.id == 3:
                            active.add(robot)
                        pending[0] = None
                    if robot in active:
                        return 'Managed nodes are active' in (out / (robot + '_lifecycle_manager_navigation.log')).read_text()
                    if pending[0] is None and clients[robot].service_is_ready() and time.monotonic()-last_query[0] >= .25:
                        pending[0] = clients[robot].call_async(GetState.Request())
                        last_query[0] = time.monotonic()
                    return False
                spin_until(planner_ready, robot + ' planner and lifecycle bond active', limit=30.)
            spin_until(lambda: len(active) == len(robots), 'all planners active with separate TF namespaces')
            spin_until(lambda: all(cost(r, a_cells[r]) == 254 for r in robots),
                       'late-start Nav2 plugins mark transformed shared cells')
            region('robot1', free={(44, 70)})
            # Wait for exact evidence consumption, rather than a fixed delay.
            spin_until(lambda: forwarded('robot1'), 'first robot1 FREE forwarded')
            if snapshot_cells('robot1') != {(44, 70)}:
                raise AssertionError('First FREE incorrectly deleted the obstacle')
            region('robot1', free={(44, 70)})
            spin_until(lambda: all(snapshot_cells(r) == set() for r in robots),
                       f'second robot1 FREE deletes {adding_robot} obstacle in all snapshots')
            spin_until(lambda: all(cost(r, a_cells[r]) == 0 for r in robots),
                       'all Nav2 costmaps clear removed shared cells')
            region('robot1', occupied={(25, 30)})
            spin_until(lambda: all(cost(r, b_cells[r]) == 254 for r in robots),
                       f'reverse sharing robot1 -> {adding_robot} costmap uses inverse SE2')
            region(adding_robot, free={b_cells[adding_robot]})
            spin_until(lambda: forwarded(adding_robot), f'first {adding_robot} FREE forwarded')
            if snapshot_cells(adding_robot) != {b_cells[adding_robot]}:
                raise AssertionError('First FREE incorrectly deleted the reverse obstacle')
            region(adding_robot, free={b_cells[adding_robot]})
            spin_until(lambda: all(cost(r, b_cells[r]) == 0 and snapshot_cells(r) == set() for r in robots),
                       f'second {adding_robot} FREE clears all Nav2 costmaps')
            result['passed'] = True
            result['bridge_status'] = status[-1:]
    except Exception as exc:
        result['error'] = str(exc)
        raise
    finally:
        for proc in processes:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        for handle in handles:
            handle.close()
        for actions in action_clients.values():
            for client in actions.values():
                client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        (out / 'integration.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
