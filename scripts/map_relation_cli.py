#!/usr/bin/env python3
"""Read-only relation query from the on-disk registry; no ROS required."""
import argparse
import json
from pathlib import Path
from map_relations import load_config, RelationGraph, transform_points, se2, pose_values


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(Path(__file__).resolve().parents[1]/'config/map_relations_multi.yaml'))
    parser.add_argument('--source',required=True)
    parser.add_argument('--target',required=True)
    parser.add_argument('--point',nargs=2,type=float,metavar=('X','Y'))
    parser.add_argument('--pose',nargs=3,type=float,metavar=('X','Y','YAW_RAD'))
    args=parser.parse_args()
    try:
        cfg,specs=load_config(args.config)
        graph=RelationGraph.load(cfg['registry_path'],specs)
        matrix,path=graph.lookup(args.source,args.target)
        out=dict(source=args.source,target=args.target,path=path,
                 convention='T_target_source',matrix=matrix.tolist(),
                 source_map_version=graph.versions[args.source],target_map_version=graph.versions[args.target])
        if args.point is not None:out['point']=transform_points(matrix,args.point).tolist()
        if args.pose is not None:out['pose']=pose_values(matrix@se2(*args.pose))
        print(json.dumps(out,indent=2,allow_nan=False))
    except (ValueError,OSError,KeyError) as exc:
        parser.exit(2,f'Relation unavailable: {exc}\n')


if __name__=='__main__':main()
