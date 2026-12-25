"""Group scheduling and connectivity decisions; no hardware or ROS nodes."""
from types import SimpleNamespace
import unittest

from map_relations import RelationGraph, se2
from map_relations_multi_initializer import BatchScheduler, connection_summary, parallel_pair_limit


class Worker:
    def __init__(self, source, target, success=True):
        self.source, self.target = source, target
        self.state = 'IDLE'
        self.reason = 'waiting'
        self.prefix = '/isolated/'+source+'_to_'+target
        self.pairs = []
        self.calls = 0
        self.success = success

    def start(self, request, response):
        self.calls += 1
        if self.success:
            self.state = 'PREPARING'
        return SimpleNamespace(success=self.success, message='started' if self.success else 'invalid map')


def workers():
    return {a+'_'+b: Worker(a, b) for a, b in
            [('robot1', 'robot2'), ('robot1', 'robot3'), ('robot2', 'robot3')]}


class GroupInitializerTests(unittest.TestCase):
    def test_five_robots_start_ten_pairs_without_a_three_robot_cap(self):
        from itertools import combinations
        robots=[f'robot{i}' for i in range(1,6)]
        pool={a+'_'+b:Worker(a,b) for a,b in combinations(robots,2)}
        scheduler=BatchScheduler(pool,parallel_pair_limit(len(robots),cpu_count=16))
        scheduler.advance()
        self.assertEqual(len(pool),10)
        self.assertTrue(all(w.calls==1 for w in pool.values()))

    def test_automatic_budget_limits_work_but_not_robot_membership(self):
        self.assertEqual(parallel_pair_limit(5,cpu_count=2),2)
        self.assertEqual(parallel_pair_limit(5,3,cpu_count=16),3)
        self.assertEqual(parallel_pair_limit(3,cpu_count=16),3)
        for value in (-1,1.5,True):
            with self.assertRaises(ValueError):parallel_pair_limit(5,value)

    def test_group_starts_all_three_without_waiting_for_acceptance(self):
        pool = workers()
        scheduler = BatchScheduler(pool, 3)
        scheduler.advance()
        self.assertEqual([w.calls for w in pool.values()], [1, 1, 1])
        self.assertEqual({w.state for w in pool.values()}, {'PREPARING'})
        self.assertFalse(scheduler.done)
        scheduler.advance()
        self.assertEqual([w.calls for w in pool.values()], [1, 1, 1])

    def test_parallel_limit_and_rejected_job_release_a_slot(self):
        pool = workers()
        scheduler = BatchScheduler(pool, 2)
        scheduler.advance()
        self.assertEqual([w.calls for w in pool.values()], [1, 1, 0])
        self.assertEqual(scheduler.snapshot()['robot2_robot3']['state'], 'QUEUED')
        pool['robot1_robot2'].state = 'REJECTED'
        scheduler.advance()
        self.assertEqual([w.calls for w in pool.values()], [1, 1, 1])
        pool['robot1_robot3'].state = 'ACCEPTED'
        pool['robot2_robot3'].state = 'REJECTED'
        self.assertTrue(scheduler.done)

    def test_start_failure_is_reported_and_does_not_block_other_pairs(self):
        pool = workers()
        pool['robot1_robot2'].success = False
        scheduler = BatchScheduler(pool, 1)
        scheduler.advance()
        self.assertEqual([w.calls for w in pool.values()], [1, 1, 0])
        failed = scheduler.snapshot()['robot1_robot2']
        self.assertEqual(failed['state'], 'REJECTED')
        self.assertEqual(failed['reason'], 'invalid map')

    def test_indirect_connection_is_sufficient_without_all_pairs(self):
        robots = ['robot1', 'robot2', 'robot3']
        graph = RelationGraph({r: {} for r in robots})
        graph.add('robot1', 'robot2', se2(.2, .1, .3), {})
        graph.add('robot2', 'robot3', se2(-.1, .4, -.2), {})
        report = connection_summary(graph, robots, 'robot1')
        self.assertEqual(report['missing_relations'], [])
        self.assertEqual(report['paths_to_reference']['robot3'], ['robot3', 'robot2', 'robot1'])
        self.assertEqual(len(graph.edges), 2)

    def test_disconnected_robot_is_reported_without_inventing_a_link(self):
        robots = ['robot1', 'robot2', 'robot3', 'robot4']
        graph = RelationGraph({r: {} for r in robots})
        graph.add('robot1', 'robot2', se2(), {})
        graph.add('robot3', 'robot4', se2(), {})
        before = graph.payload()
        report = connection_summary(graph, robots, 'robot1')
        self.assertEqual(report['missing_relations'], ['robot3', 'robot4'])
        self.assertEqual(graph.payload(), before)

    def test_invalid_parallel_limit_is_rejected(self):
        for value in (0, -1, 1.5, True):
            with self.assertRaises(ValueError):
                BatchScheduler(workers(), value)


if __name__ == '__main__':
    unittest.main()
