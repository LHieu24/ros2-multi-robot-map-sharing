#!/usr/bin/env python3
"""Verify lifecycle recovery on isolated localhost domain 221; no goals or activation."""
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

assert os.environ.get('ROS_DOMAIN_ID') == '221'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
assert not os.environ.get('ROS_DISCOVERY_SERVER')

import rclpy
from rclpy.executors import SingleThreadedExecutor
from lifecycle_msgs.srv import GetState, ChangeState
from nav2_msgs.srv import ManageLifecycleNodes

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'reports/nav2_lifecycle_fix_2026-12-08'
OUT.mkdir(exist_ok=True)
FIXED = str(ROOT / 'nav2_minimal_ws/install/multi_robot_nav2_minimal/lib/multi_robot_nav2_minimal/navigation_lifecycle_manager')
STOCK = '/opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager'
rclpy.init()
results = []


def run_case(label, executable, delay, reject=False):
    node = rclpy.create_node('probe_' + label)
    state = dict(id=1, queries=0, transitions=0, delayed=False)

    def change(req, resp):
        state['transitions'] += 1
        resp.success = not reject
        if resp.success:
            state['id'] = 2
        return resp

    def get(req, resp):
        state['queries'] += 1
        if state['id'] == 2 and not state['delayed']:
            state['delayed'] = True
            time.sleep(delay)
        resp.current_state.id = state['id']
        resp.current_state.label = 'inactive' if state['id'] == 2 else 'unconfigured'
        return resp

    services = [node.create_service(GetState, f'/{label}/server/get_state', get),
                node.create_service(ChangeState, f'/{label}/server/change_state', change)]
    client = node.create_client(ManageLifecycleNodes, f'/{label}/lifecycle_manager_navigation/manage_nodes')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    args = [executable, '--ros-args', '-r', f'__ns:=/{label}',
            '-r', '__node:=lifecycle_manager_navigation', '-p', "node_names:=['server']",
            '-p', 'autostart:=false', '-p', 'bond_timeout:=30.0']
    if executable == FIXED:
        args += ['-p', 'lifecycle_service_timeout_sec:=8.0']
    proc = None
    try:
        with (OUT / (label + '.log')).open('w') as log:
            proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            assert client.wait_for_service(timeout_sec=12.0), 'Manager unavailable'
            req = ManageLifecycleNodes.Request()
            req.command = req.CONFIGURE  # No activation, goal or velocity commands.
            started = time.monotonic()
            future = client.call_async(req)
            while not future.done() and time.monotonic() - started < 20.0:
                time.sleep(0.05)
            assert future.done(), 'Manager did not return'
            row = dict(case=label, success=future.result().success, elapsed_sec=time.monotonic()-started,
                       get_state_queries=state['queries'], configure_requests=state['transitions'])
            assert row['configure_requests'] == 1, row
            if label == 'stock_delayed':
                assert not row['success'], row
            elif label == 'fixed_delayed':
                assert row['success'] and row['get_state_queries'] >= 2, row
            else:
                # Upstream checks the observed state even when ChangeState's
                # response carries success=false. It must remain unconfigured.
                assert not row['success'] and state['id'] == 1, row
            results.append(row)
            print(json.dumps(row), flush=True)
    finally:
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        executor.shutdown(timeout_sec=4)
        thread.join(timeout=4)
        node.destroy_node()


try:
    run_case('stock_delayed', STOCK, 3.0)
    run_case('fixed_delayed', FIXED, 3.0)
    run_case('fixed_rejected', FIXED, 0.0, reject=True)
finally:
    rclpy.shutdown()
    (OUT / 'delayed_service_probe.json').write_text(json.dumps(dict(
        domain=221, localhost_only=True, hardware_contact=False, cases=results,
        passed=len(results)==3), indent=2))
