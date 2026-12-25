"""Read-only agreement between a relation session and own-map navigation."""
import json
from pathlib import Path

from check_system_ready import inspect_maps
from map_relations import load_config, RelationGraph


def load_navigation_session(config, reference='robot1'):
    ready = inspect_maps(config, reference, require_relations=True)
    cfg, specs = load_config(config)
    graph = RelationGraph.load(cfg['registry_path'], specs)
    signature = json.dumps(graph.payload(), sort_keys=True)
    return cfg, specs, ready, signature


def validate_navigation_robot(config, namespace, map_yaml, shared_topic, reference='robot1'):
    cfg, specs, ready, signature = load_navigation_session(config, reference)
    if namespace not in specs:
        raise ValueError(f'{namespace}: robot is absent from relation_config')
    if Path(map_yaml).expanduser().resolve() != specs[namespace].yaml_path:
        raise ValueError(f'{namespace}: map_yaml differs from its own map in relation_config')
    if shared_topic != f'/{namespace}/shared_obstacles':
        raise ValueError(f'{namespace}: shared topic must be /{namespace}/shared_obstacles for this session')
    return ready
