#!/usr/bin/env python3
"""No-input startup must time out before attempting any lifecycle activation."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '223' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Use isolated localhost ROS domain 223')
for key in ('ROS_DISCOVERY_SERVER','FASTDDS_ENVIRONMENT_FILE','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
    if os.environ.get(key):
        raise RuntimeError('Unset '+key+' before isolated tests')

import rclpy
from ament_index_python.packages import get_package_prefix


def main():
    root=Path(__file__).resolve().parents[1]
    path=Path(get_package_prefix('multi_robot_nav2_minimal'))/'lib/multi_robot_nav2_minimal/navigation_ready.py'
    spec=importlib.util.spec_from_file_location('installed_navigation_ready',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    with tempfile.TemporaryDirectory(prefix='nav2_readiness_') as tmp:
        yaml=Path(tmp)/'map.yaml';yaml.write_text('resolution: 0.05\norigin: [0.0, 0.0, 0.0]\n')
        rclpy.init(args=['--ros-args','-r','__ns:=/isolated_nav2_readiness',
            '-p','map_yaml:='+str(yaml),'-p','enable_shared:=false','-p','input_timeout_sec:=1.0'])
        node=module.NavigationReady();start=time.monotonic()
        try:
            while node.failure is None and time.monotonic()-start<4.:
                rclpy.spin_once(node,timeout_sec=.1)
            assert node.state=='ERROR',node.state
            assert node.start_future is None,'Startup was attempted without inputs'
            assert all(t==0. for t in node.queried.values()),'Lifecycle polling started before inputs existed'
            result=dict(passed=True,state=node.state,reason=node.failure,elapsed_sec=time.monotonic()-start,
                        lifecycle_startup_attempted=False,scope='Isolated node with no robot inputs or Nav2 servers')
            out=root/'reports/nav2_rebuild_2026-11-26/readiness_timeout.json'
            out.write_text(json.dumps(result,indent=2)+'\n')
            print(json.dumps(result))
        finally:
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
