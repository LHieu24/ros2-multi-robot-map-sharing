#!/usr/bin/env python3
"""One-command stationary group encounter using the existing pair estimator.

Try every unordered pair from the configured robot group, with bounded parallel
fits. Accept only the existing geometry/holdout/cycle gates. READY means the
persisted graph connects the group; it is not a ground-truth accuracy claim.
"""
from itertools import combinations
import json
import math
import os
from pathlib import Path
import uuid

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from check_system_ready import inspect_maps
from map_relations import load_config, RelationGraph
from map_relation_initializer import EncounterInitializer

ROOT = Path(__file__).resolve().parents[1]
TERMINAL = {'ACCEPTED', 'REJECTED'}


def parallel_pair_limit(robot_count, requested=0, cpu_count=None):
    """Zero selects a CPU-bounded budget; it never limits group membership."""
    if isinstance(requested,bool) or not isinstance(requested,int) or requested<0:
        raise ValueError('max_parallel_pairs must be an integer >= 0 (0 selects automatically)')
    pairs=robot_count*(robot_count-1)//2
    if pairs<1:
        raise ValueError('At least two robots are required')
    budget=requested or max(1,cpu_count if cpu_count is not None else (os.cpu_count() or 1))
    return min(pairs,budget)


class BatchScheduler:
    """Starts several independent pair jobs without waiting for earlier fits."""
    def __init__(self, workers, parallel):
        if isinstance(parallel, bool) or int(parallel) != parallel or parallel < 1:
            raise ValueError('max_parallel_pairs must be a positive integer')
        self.workers = workers
        self.parallel = int(parallel)
        self.started = set()
        self.errors = {}

    def finished(self, key):
        return key in self.errors or (key in self.started and self.workers[key].state in TERMINAL)

    @property
    def done(self):
        return all(self.finished(key) for key in self.workers)

    def advance(self):
        active = sum(key in self.started and not self.finished(key) for key in self.workers)
        for key, worker in self.workers.items():
            if active >= self.parallel:
                break
            if key in self.started:
                continue
            self.started.add(key)
            try:
                response = worker.start(Trigger.Request(), Trigger.Response())
                if not response.success:
                    self.errors[key] = response.message
                else:
                    active += 1
            except Exception as exc:
                self.errors[key] = str(exc)

    def snapshot(self):
        return {key: dict(source=worker.source, target=worker.target,
                         state=('REJECTED' if key in self.errors else
                                worker.state if key in self.started else 'QUEUED'),
                         reason=self.errors.get(key, worker.reason if key in self.started else
                                                'Waiting for a parallel slot'),
                         pairs=len(worker.pairs), status_topic=worker.prefix+'/status')
                for key, worker in self.workers.items()}


def connection_summary(graph, robots, reference):
    paths = {}
    missing = []
    for robot in robots:
        try:
            _, paths[robot] = graph.lookup(robot, reference)
        except ValueError:
            missing.append(robot)
    return dict(paths_to_reference=paths, missing_relations=missing)


class GroupInitializer(Node):
    def __init__(self):
        super().__init__('map_relations_multi_initializer')
        self.declare_parameter('config', str(ROOT/'config/map_relations_multi.yaml'))
        self.config = str(Path(self.get_parameter('config').value).expanduser().resolve())
        self.cfg, self.specs = load_config(self.config)
        self.robots = list(self.specs)
        self.declare_parameter('reference_robot', self.robots[0])
        self.reference = str(self.get_parameter('reference_robot').value)
        # Read-only validation, before any worker or file creation. In particular,
        # never work around missing map3 or import an old map-version registry.
        inspect_maps(self.config, self.reference, require_relations=False)
        if len(self.robots) < 2:
            raise ValueError('Group initialization requires at least two configured robots')
        self.declare_parameter('max_parallel_pairs', 0)
        self.parallel = parallel_pair_limit(len(self.robots),self.get_parameter('max_parallel_pairs').value)
        self.declare_parameter('max_inlier_rmse_m', float(self.cfg['matching']['max_inlier_rmse_m']))
        self.rmse = float(self.get_parameter('max_inlier_rmse_m').value)
        if not math.isfinite(self.rmse) or not 0 < self.rmse < self.cfg['matching']['inlier_distance_m']:
            raise ValueError('max_inlier_rmse_m must be positive and below inlier_distance_m')
        self.declare_parameter('autostart', True)
        self.autostart = bool(self.get_parameter('autostart').value)
        self.session_id = uuid.uuid4().hex[:12]
        self.workers = {}
        self.scheduler = BatchScheduler(self.workers, self.parallel)
        self.running = False
        self.last_state = None
        self.last_pair_states = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/map_relations/multi/status', qos)
        self.create_service(Trigger, '/map_relations/multi/start', self.start)
        self.create_timer(.2, self.tick)
        self.get_logger().info(
            f'GROUP: robots={self.robots}; all unordered pairs; max_parallel_pairs={self.parallel}. '
            'Keep all participating robots stationary until READY/INCOMPLETE.')

    def create_workers(self, executor):
        sim = bool(self.get_parameter('use_sim_time').value)
        for source, target in combinations(self.robots, 2):
            key = source+'_to_'+target
            overrides = dict(config=self.config, source_robot=source, target_robot=target,
                             refresh_amcl_on_start=True, max_inlier_rmse_m=self.rmse,
                             topic_prefix='/map_relations/group_'+self.session_id,
                             use_sim_time=sim)
            worker = EncounterInitializer(
                cli_args=['--ros-args', '-r', f'__node:=encounter_{self.session_id}_{key}'],
                use_global_arguments=False,
                parameter_overrides=[Parameter(name, value=value) for name, value in overrides.items()])
            self.workers[key] = worker
            executor.add_node(worker)

    def start(self, request, response):
        if self.running:
            response.success = False
            response.message = 'Group collection/fit already running'
            return response
        try:
            inspect_maps(self.config, self.reference, require_relations=False)
            if not self.workers:
                raise ValueError('Pair workers are not ready')
            if any(w.future is not None or w.state in ('PREPARING', 'COLLECTING', 'FITTING')
                   for w in self.workers.values()):
                raise ValueError('A pair worker is still busy')
        except (OSError, ValueError, KeyError) as exc:
            response.success = False
            response.message = str(exc)
            return response
        self.scheduler = BatchScheduler(self.workers, self.parallel)
        self.running = True
        self.autostart = False
        self.last_pair_states = {}
        response.success = True
        response.message = 'Group started; keep every participating robot stationary'
        self.get_logger().info(response.message)
        return response

    def tick(self):
        if self.autostart and self.workers:
            self.autostart = False
            response = self.start(Trigger.Request(), Trigger.Response())
            if not response.success:
                self.get_logger().error('Autostart failed: '+response.message)
        if self.running:
            self.scheduler.advance()
            if self.scheduler.done:
                self.running = False
        pairs = self.scheduler.snapshot()
        for key, item in pairs.items():
            if self.last_pair_states.get(key) != item['state']:
                self.last_pair_states[key] = item['state']
                self.get_logger().info(f'{key}: {item["state"]}: {item["reason"]}')
        payload = dict(robots=self.robots, registry=str(self.cfg['registry_path']),
                       session_id=self.session_id, max_parallel_pairs=self.parallel, pairs=pairs)
        try:
            graph = RelationGraph.load(self.cfg['registry_path'], self.specs)
            payload.update(connection_summary(graph, self.robots, self.reference))
            complete = bool(self.scheduler.started) and self.scheduler.done
            state = ('RUNNING' if self.running else
                     'READY' if complete and not payload['missing_relations'] else
                     'INCOMPLETE' if complete else 'IDLE')
            payload.update(state=state, accepted_edges=len(graph.edges),
                           accepted_this_run=sum(p['state']=='ACCEPTED' for p in pairs.values()),
                           rejected_this_run=sum(p['state']=='REJECTED' for p in pairs.values()),
                           reason=('All robots connected; independently verify the relations before navigation'
                                   if state=='READY' else 'Keep robots stationary while running; inspect pair reasons'))
        except (OSError, ValueError, KeyError) as exc:
            payload.update(state='ERROR', reason=str(exc), missing_relations=self.robots)
        self.status.publish(String(data=json.dumps(payload, allow_nan=False)))
        if self.last_state != payload['state']:
            self.last_state = payload['state']
            self.get_logger().info(f'GROUP {payload["state"]}: {payload["reason"]}')


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = GroupInitializer()
        executor.add_node(node)
        node.create_workers(executor)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            for worker in node.workers.values():
                worker.destroy_node()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
