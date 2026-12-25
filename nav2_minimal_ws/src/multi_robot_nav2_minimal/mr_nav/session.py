"""Read-only own-map contracts; a connected path is enough, not all pairs."""
import ast
import math
from pathlib import Path
import re

import numpy as np
from PIL import Image
import yaml

from .relations import load_config, RelationGraph


def map_geometry(path):
    path = Path(path).expanduser().resolve()
    data = yaml.safe_load(path.read_text())
    resolution = float(data['resolution'])
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Map resolution must be finite and positive')
    out = dict(yaml=str(path), resolution=resolution, origin=data.get('origin', [0., 0., 0.]))
    if 'image' in data:
        image = Path(data['image']).expanduser()
        image = image if image.is_absolute() else path.parent / image
        with Image.open(image) as im:
            out.update(width=im.width, height=im.height)
    return out


def navigation_contract(config, robot, map_yaml, shared_topic, reference='robot1'):
    cfg, specs = load_config(config)
    if robot not in specs or reference not in specs:
        raise ValueError('Robot and reference must be configured')
    spec = specs[robot]
    if Path(map_yaml).expanduser().resolve() != spec.yaml_path:
        raise ValueError(f'{robot}: map_yaml must be its own map')
    if shared_topic != f'/{robot}/shared_obstacles':
        raise ValueError(f'{robot}: shared_topic must be /{robot}/shared_obstacles')
    graph = RelationGraph.load(cfg['registry_path'], specs)
    matrix, path = graph.lookup(robot, reference)
    return dict(robot=robot, reference=reference, spec=spec, specs=specs, matrix=matrix,
                path=path, versions={r: graph.versions[r] for r in path},
                expected=map_geometry(spec.yaml_path), registry=str(cfg['registry_path']))


def compatible_contract(old, new):
    """Allow added robots/edges while the running robot keeps its coordinates."""
    for name in ('robot', 'reference'):
        if old[name] != new[name]:
            raise ValueError('Navigation robot/reference changed; restart its session')
    for name in ('frame', 'base_frame', 'odom_frame', 'tf_topic', 'tf_static_topic', 'pose_topic'):
        if getattr(old['spec'], name) != getattr(new['spec'], name):
            raise ValueError('Own robot frames/topics changed; restart navigation')
    for robot, version in old['versions'].items():
        spec = new['specs'].get(robot)
        if spec is None or spec.fingerprint() != version:
            raise ValueError('A map used by this navigation relation changed')
    if not np.allclose(old['matrix'], new['matrix'], atol=1e-9, rtol=0.):
        raise ValueError('Own-map to reference transform changed; restart shared/Nav2')


def bridge_ready(message, robots, reference):
    if not message.startswith('READY ') or f'reference={reference};' not in message:
        return False
    match = re.search(r'connected=(\[[^\]]*\])', message)
    if not match:
        return False
    try:
        connected = set(ast.literal_eval(match.group(1)))
        return set(robots) <= connected
    except (ValueError, SyntaxError, TypeError):
        return False


def validate_input_metadata(grid, pose, snapshot, expected, frame, require_pose=True, shared=True):
    missing=[]
    if grid is None:
        missing.append('map')
    if require_pose and pose is None:
        missing.append('amcl_pose')
    if shared and snapshot is None:
        missing.append('shared_obstacles')
    if missing:
        raise ValueError('Waiting for own-map inputs: '+', '.join(missing))
    messages = [grid] + ([pose] if pose is not None else []) + ([snapshot] if shared else [])
    if any(msg.header.frame_id != frame for msg in messages):
        raise ValueError('Map/AMCL/shared frame differs from own map frame')
    info = grid.info
    if (abs(info.resolution - expected['resolution']) > 1e-6 or
            ('width' in expected and (info.width != expected['width'] or info.height != expected['height'])) or
            abs(info.origin.position.x - expected['origin'][0]) > 1e-6 or
            abs(info.origin.position.y - expected['origin'][1]) > 1e-6):
        raise ValueError('Live map geometry differs from configured own map')
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    delta = yaw - float(expected['origin'][2])
    if abs(math.atan2(math.sin(delta), math.cos(delta))) > 1e-6:
        raise ValueError('Live map origin orientation differs from configured map')
    if pose is not None:
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        c = np.asarray(pose.pose.covariance)
        if (not np.isfinite([p.x,p.y,q.x,q.y,q.z,q.w]).all() or
                abs(np.linalg.norm([q.x,q.y,q.z,q.w])-1.) > .01 or
                not np.isfinite(c).all() or min(c[0],c[7],c[35]) < 0 or
                max(c[0],c[7],c[35]) > .10):
            raise ValueError('AMCL pose/covariance unsuitable; verify localization')
    if shared and any(not math.isfinite(p.position.x) or not math.isfinite(p.position.y)
                      for p in snapshot.poses):
        raise ValueError('Nonfinite shared snapshot')


def load_navigation_session(config, reference='robot1'):
    """Group startup requires a connected group, direct or through intermediates."""
    cfg, specs = load_config(config)
    contracts = {r: navigation_contract(config,r,s.yaml_path,f'/{r}/shared_obstacles',reference)
                 for r,s in specs.items()}
    ready = dict(maps={r:c['expected'] for r,c in contracts.items()}, missing_relations=[],
                 paths_to_reference={r:c['path'] for r,c in contracts.items()})
    return cfg, specs, ready, contracts
