#!/usr/bin/env python3
"""Bootstrap a separate multi-robot registry from accepted existing relations.

Validates all configured maps first. Never edits source maps or import registry,
never invents missing relations, and leaves an existing valid target untouched.
Run before starting pair initialization or a shared session for the new config.
"""
import argparse
import fcntl
import json
from pathlib import Path

from check_system_ready import inspect_maps
from map_relations import load_config, RelationGraph


def prepare_registry(config, import_registry=None, reference='robot1'):
    # Missing map3 must fail before creating any output or lock file.
    inspect_maps(config, reference=reference, require_relations=False)
    cfg, specs = load_config(config)
    destination = cfg['registry_path']
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.with_suffix('.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        created = not destination.exists()
        if not created:
            graph = RelationGraph.load(destination, specs)
        elif import_registry is not None:
            source = Path(import_registry).expanduser().resolve()
            if source == destination:
                raise ValueError('Import and destination registry must be different files')
            if not source.is_file():
                raise FileNotFoundError(f'Import registry does not exist: {source}')
            graph = RelationGraph.load(source, specs)
        else:
            graph = RelationGraph.load(destination, specs)
        if created:
            graph.save(destination)
    paths = {}; missing = []
    for robot in specs:
        try:
            _, paths[robot] = graph.lookup(robot, reference)
        except ValueError:
            missing.append(robot)
    return dict(created=created, registry=str(destination), robots=list(specs),
                accepted_edges=len(graph.edges), paths_to_reference=paths,
                missing_relations=missing,
                note='Missing relations still need a successful LiDAR encounter before shared.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--import-registry')
    parser.add_argument('--reference', default='robot1')
    args = parser.parse_args()
    try:
        result = prepare_registry(args.config, args.import_registry, args.reference)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(2, f'Registry preparation failed: {exc}\n')
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
