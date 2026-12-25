#!/usr/bin/env python3
"""Read-only checks of own-map configuration, packages and persisted relations.

No ROS nodes are started, no goals are sent, and no registry/map is written.
This checks local files/packages only, not live TF, DDS, clocks or robot pose.
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import re

from map_relations import load_config, RelationGraph
from shared_map_geometry import Grid
import yaml

ROOT = Path(__file__).resolve().parents[1]


def inspect_maps(config, reference='robot1', require_relations=False):
    cfg, specs = load_config(config)
    if reference not in specs:
        raise ValueError('Reference robot is not configured: '+reference)
    maps = {}
    for robot, spec in specs.items():
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', robot):
            raise ValueError('Invalid ROS robot namespace: '+robot)
        grid = Grid.load(spec.yaml_path)
        data = yaml.safe_load(spec.yaml_path.read_text())
        if data.get('mode','trinary') != 'trinary':
            raise ValueError(f'{robot}: shared pipeline requires trinary map mode')
        free = float(data.get('free_thresh',.196)); occupied = float(data.get('occupied_thresh',.65))
        if not (0 <= free < occupied <= 1) or data.get('negate',0) not in (0,1):
            raise ValueError(f'{robot}: invalid occupancy thresholds/negate')
        if not all((spec.frame,spec.base_frame,spec.odom_frame)):
            raise ValueError(f'{robot}: empty frame name')
        maps[robot] = dict(yaml=str(spec.yaml_path), width=grid.width,height=grid.height,
                           resolution=grid.resolution, version=spec.fingerprint())
    settings=cfg.get('matching',{})
    positive=('min_duration_sec','max_stamp_skew_sec','max_scan_age_sec','tf_wait_sec',
              'collection_timeout_sec','pose_max_age_sec','max_pose_xy_variance',
              'max_pose_yaw_variance','max_stationary_translation_m','max_stationary_yaw_rad',
              'max_localization_translation_m','max_localization_yaw_rad',
              'max_separation_m','inlier_distance_m','max_inlier_rmse_m',
              'cycle_translation_gate_m','cycle_yaw_gate_rad')
    for name in positive:
        value=float(settings[name])
        if not math.isfinite(value) or value <= 0:
            raise ValueError('matching.'+name+' must be finite and positive')
    for name,minimum in (('min_pairs',6),('angular_starts',4)):
        value=settings[name]
        if isinstance(value,bool) or int(value)!=value or value<minimum:
            raise ValueError(f'matching.{name} must be an integer >= {minimum}')
    if not 0 < float(settings['min_overlap']) <= 1:
        raise ValueError('matching.min_overlap must be in (0,1]')
    ratio=float(settings['ambiguity_ratio'])
    if not math.isfinite(ratio) or ratio<0:
        raise ValueError('matching.ambiguity_ratio must be finite and nonnegative')
    graph=RelationGraph.load(cfg['registry_path'],specs)
    paths={};missing=[]
    for robot in specs:
        try:
            _,paths[robot]=graph.lookup(robot,reference)
        except ValueError:
            missing.append(robot)
    if require_relations and missing:
        raise ValueError(f'No accepted relation to {reference} for {missing}; initialize and verify before shared/Nav2')
    return dict(maps=maps,reference=reference,registry=str(cfg['registry_path']),
                registry_exists=cfg['registry_path'].is_file(),paths_to_reference=paths,
                missing_relations=missing)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(ROOT/'config/map_relations_multi.yaml'))
    parser.add_argument('--reference',default='robot1')
    parser.add_argument('--phase',choices=['mapping','relations','shared','nav2'],default='shared')
    parser.add_argument('--json',action='store_true')
    args=parser.parse_args();checks=[];details={}
    for module in ('rclpy','tf2_ros','tf2_geometry_msgs','launch_ros','nav2_common','sklearn'):
        try:
            found=importlib.util.find_spec(module) is not None
        except (ImportError,ValueError):
            found=False
        checks.append(dict(check='Python '+module,passed=found))
    try:
        details=inspect_maps(args.config,args.reference,args.phase in ('shared','nav2'))
        checks.append(dict(check='Maps/configuration/registry',passed=True))
    except Exception as exc:
        checks.append(dict(check='Maps/configuration/registry',passed=False,error=str(exc)))
    packages=['nav2_amcl','nav2_map_server','nav2_lifecycle_manager','turtlebot4_viz']
    if args.phase=='mapping':packages.append('slam_toolbox')
    if args.phase=='nav2':
        packages.extend(['multi_robot_nav2_minimal','minimal_shared_obstacle_layer','nav2_planner',
                         'nav2_controller','nav2_bt_navigator','nav2_velocity_smoother',
                         'nav2_collision_monitor','nav2_waypoint_follower',
                         'nav2_regulated_pure_pursuit_controller','nav2_navfn_planner'])
    try:
        from ament_index_python.packages import get_package_share_directory
        for package in packages:
            try:
                path=get_package_share_directory(package)
                checks.append(dict(check='ROS '+package,passed=True,path=path))
            except Exception as exc:
                checks.append(dict(check='ROS '+package,passed=False,error=str(exc)))
    except ImportError:
        checks.append(dict(check='ROS environment',passed=False,error='Source /opt/ros/jazzy/setup.bash'))
    passed=all(c['passed'] for c in checks)
    report=dict(offline_checks_passed=passed,phase=args.phase,checks=checks,**details,
                scope='Local files/packages only; verify live localization/TF/clock and DDS separately')
    if args.json:
        print(json.dumps(report,indent=2,allow_nan=False))
    else:
        print('OFFLINE CHECK — local files/packages; no robot or ROS graph is controlled.')
        for check in checks:
            print(('PASS ' if check['passed'] else 'FAIL ')+check['check']+
                  (': '+check['error'] if 'error' in check else ''))
        for robot,path in details.get('paths_to_reference',{}).items():
            print('PATH '+robot+': '+' -> '.join(path))
        if details.get('missing_relations'):
            print('WAIT relations not established: '+', '.join(details['missing_relations']))
        print('PASS offline checks' if passed else 'FAIL fix items above before this phase')
    return 0 if passed else 1


if __name__=='__main__':raise SystemExit(main())
