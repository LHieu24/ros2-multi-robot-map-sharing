import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
from map_relations import (se2,inverse,transform_points,validate_se2,relation_from_encounter,
                           RelationGraph,MapSpec,register_scans,validate_alignment,pose_values)


def environment():
    # Asymmetric structure spanning both axes; no map/pose prior used to fit.
    x=np.linspace(-2.,2.,110)
    y=np.linspace(-1.5,2.,100)
    return np.vstack((np.column_stack((x,.12*x*x+1.3)),
                      np.column_stack((np.full_like(y,-1.8),y)),
                      np.column_stack((x[:65],np.full(65,-1.1))),
                      np.column_stack((np.linspace(.3,.8,45),np.linspace(-.8,.7,45)))))


def raycast_room(pose):
    """Independent viewpoint simulation: finite 5m first returns, with occlusion."""
    polygon=np.array([[-3.,-2.],[4.,-2.],[4.,2.],[1.,2.],[1.,3.],[-3.,3.]])
    origin=pose[:2,2];yaw=math.atan2(pose[1,0],pose[0,0]);points=[]
    def cross(a,b):return a[0]*b[1]-a[1]*b[0]
    for angle in np.linspace(-math.pi,math.pi,360,endpoint=False):
        direction=np.array([math.cos(angle+yaw),math.sin(angle+yaw)])
        distances=[]
        for a,b in zip(polygon,np.roll(polygon,-1,axis=0)):
            edge=b-a;den=cross(direction,edge)
            if abs(den)<1e-9:continue
            distance=cross(a-origin,edge)/den;fraction=cross(a-origin,direction)/den
            if distance>.18 and 0<=fraction<=1:distances.append(distance)
        if distances and min(distances)<=5.:
            points.append([min(distances)*math.cos(angle),min(distances)*math.sin(angle)])
    return np.asarray(points)


class GeometryTests(unittest.TestCase):
    def test_inverse_composition_and_pose_heading(self):
        m=se2(2.,-1.,.7);p=np.array([[.3,.8],[-1.,5.]])
        np.testing.assert_allclose(transform_points(inverse(m),transform_points(m,p)),p,atol=1e-12)
        np.testing.assert_allclose(m@inverse(m),np.eye(3),atol=1e-12)
        self.assertAlmostEqual(pose_values(m@se2(yaw=.2))[2],.9)

    def test_affine_and_reflection_are_not_accepted(self):
        for a in (np.diag([1.02,1,1]),np.diag([-1,1,1]),np.zeros((3,3))):
            with self.assertRaises(ValueError):validate_se2(a)

    def test_encounter_chain_direction(self):
        mt_ms=se2(8.,-3.,1.2)
        ms_bs=se2(1.,2.,-.3);mt_bt=se2(-2.,4.,.9)
        bt_bs=inverse(mt_bt)@mt_ms@ms_bs
        actual=relation_from_encounter(ms_bs,mt_bt,bt_bs)
        np.testing.assert_allclose(actual,mt_ms,atol=1e-12)

    def test_rigid_fit_known_transform_with_measurement_noise(self):
        rng=np.random.default_rng(17);source=environment();expected=se2(.8,-.35,.65)
        target=transform_points(expected,source)+rng.normal(0,.004,source.shape)
        matrix,report=register_scans(source,target,angular_starts=18)
        np.testing.assert_allclose(matrix,expected,atol=.025)
        self.assertGreater(report['source_overlap'],.95)

    def test_single_wall_is_rejected(self):
        wall=np.column_stack((np.linspace(-3.,3.,100),np.zeros(100)))
        with self.assertRaisesRegex(ValueError,'geometry'):
            register_scans(wall,wall)

    def test_symmetric_alignment_is_rejected(self):
        x=np.linspace(-2.,2.,80)
        square=np.vstack((np.column_stack((x,np.full_like(x,2.))),
                          np.column_stack((x,np.full_like(x,-2.))),
                          np.column_stack((np.full_like(x,2.),x)),
                          np.column_stack((np.full_like(x,-2.),x))))
        with self.assertRaisesRegex(ValueError,'Ambiguous'):
            register_scans(square,square,angular_starts=12)

    def test_wrong_transform_fails_holdout(self):
        p=environment()
        with self.assertRaises(ValueError):validate_alignment(p,p,se2(2.,2.,1.))

    def test_different_viewpoints_with_partial_visibility(self):
        world_source=se2(0.,-.8,.2);world_target=se2(.9,-.1,1.05)
        source=raycast_room(world_source);target=raycast_room(world_target)
        expected=inverse(world_target)@world_source
        actual,report=register_scans(source,target,angular_starts=18)
        np.testing.assert_allclose(actual,expected,atol=.07)
        self.assertGreater(min(report['source_overlap'],report['target_overlap']),.7)


class GraphTests(unittest.TestCase):
    def graph(self):
        return RelationGraph({r:dict(yaml=r,image=r) for r in ('robot1','robot2','robot3','robot4')})

    def test_all_pair_composition_without_map1(self):
        g=self.graph();m32=se2(2.,3.,.4);m43=se2(-1.,2.,-.8)
        g.add('robot2','robot3',m32,{})
        g.add('robot3','robot4',m43,{})
        actual,path=g.lookup('robot2','robot4')
        self.assertEqual(path,['robot2','robot3','robot4'])
        np.testing.assert_allclose(actual,m43@m32)
        np.testing.assert_allclose(g.lookup('robot4','robot2')[0],inverse(actual),atol=1e-12)
        with self.assertRaises(ValueError):g.lookup('robot1','robot4')

    def test_consistent_loop_accepted_inconsistent_loop_rejected(self):
        g=self.graph();a=se2(1.,2.,.3);b=se2(-1.,4.,-.8)
        g.add('robot1','robot2',a,{})
        g.add('robot2','robot3',b,{})
        before=len(g.edges)
        with self.assertRaisesRegex(ValueError,'Conflicting'):
            g.add('robot1','robot3',se2(20.,0.,0.),{})
        self.assertEqual(len(g.edges),before)
        g.add('robot1','robot3',b@a,{})
        self.assertEqual(len(g.edges),3)

    def test_self_identity_and_unknown_map(self):
        g=self.graph()
        np.testing.assert_array_equal(g.lookup('robot2','robot2')[0],np.eye(3))
        with self.assertRaises(ValueError):g.lookup('robot2','unknown')
        with self.assertRaises(ValueError):g.add('robot2','robot2',np.eye(3),{})

    def test_repeated_edge_updates_must_stay_consistent_with_indirect_route(self):
        for delta in (se2(.2,0,0),se2(yaw=.08)):
            g=self.graph()
            g.add('robot1','robot2',se2(),{})
            g.add('robot2','robot3',se2(),{})
            g.add('robot1','robot3',se2(),{})
            g.add('robot1','robot3',delta,{})
            before=g.payload()['edges'].copy()
            # Each step agrees with the previous direct edge, but the second
            # step conflicts with the unchanged route robot1 -> robot2 -> robot3.
            with self.assertRaisesRegex(ValueError,'Conflicting.*robot2'):
                g.add('robot1','robot3',delta@delta,{})
            self.assertEqual(g.payload()['edges'],before)

    def test_nonfinite_cycle_gate_cannot_disable_consistency_checks(self):
        g=self.graph()
        for gates in ((float('nan'),.12),(.25,float('inf'))):
            with self.assertRaisesRegex(ValueError,'gates'):
                g.add('robot1','robot2',se2(),{},*gates)
        self.assertFalse(g.edges)

    def test_fingerprints_atomic_save_and_new_robot(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'map.pgm').write_bytes(b'example map bytes')
            (root/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\n')
            specs={r:MapSpec(r,root/'map.yaml') for r in ('robot1','robot2')}
            path=root/'relations.json';g=RelationGraph.load(path,specs)
            g.add('robot1','robot2',se2(1.,0.,.2),{});g.save(path)
            specs['robot3']=MapSpec('robot3',root/'map.yaml')
            loaded=RelationGraph.load(path,specs)
            self.assertIn('robot3',loaded.versions)
            np.testing.assert_allclose(loaded.lookup('robot1','robot2')[0],se2(1.,0.,.2))
            (root/'map.pgm').write_bytes(b'new scan')
            with self.assertRaisesRegex(ValueError,'fingerprint'):RelationGraph.load(path,specs)


if __name__=='__main__':unittest.main()
