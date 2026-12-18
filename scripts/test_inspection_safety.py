#!/usr/bin/env python3
"""Offline regressions for real defects in the commissioning execution boundary."""
import sys
from pathlib import Path
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/inspection_core'))
sys.path.insert(0,str(ROOT/'src/inspection_pkg'))
from inspection_pkg.inspection_safety import NAMES, MARGIN, STEP, ordered, dense_path, probes, validate_speed, scene_content, turning_points, meets_view_standoff

class SafetyTests(unittest.TestCase):
    def test_scene_signature_ignores_live_joint_noise_but_keeps_geometry(self):
        import copy
        a={'robot_state':{'joint_state':{'position':[.1]},'attached_collision_objects':[{'id':'tool'}]},
           'world':{'collision_objects':[{'id':'wall','pose':[1,2,3]}]},
           'header':{'stamp':{'sec':1},'frame_id':'base_link'}}
        b=copy.deepcopy(a);b['robot_state']['joint_state']['position']=[.10001];b['header']['stamp']['sec']=2
        self.assertEqual(scene_content(a),scene_content(b))
        b['world']['collision_objects'][0]['pose'][0]=2
        self.assertNotEqual(scene_content(a),scene_content(b))
    def test_feedback_name_order_and_extra_gripper(self):
        self.assertEqual(ordered(list(reversed(NAMES))+['gripper'],[6,5,4,3,2,1,.2]).tolist(),[1,2,3,4,5,6])
    def test_wrist_tf_noise_is_ignored_only_when_unreferenced(self):
        import copy
        a={'world':{'collision_objects':[]},'fixed_frame_transforms':[
            {'header':{'frame_id':'camera'},'transform':{'x':.1}}]}
        b=copy.deepcopy(a);b['fixed_frame_transforms'][0]['transform']['x']=.10001
        self.assertEqual(scene_content(a),scene_content(b))
        a['world']['collision_objects']=[{'id':'wall','header':{'frame_id':'camera'}}]
        b['world']['collision_objects']=copy.deepcopy(a['world']['collision_objects'])
        self.assertNotEqual(scene_content(a),scene_content(b))
    def test_missing_duplicate_nonfinite_rejected(self):
        for names,positions in [(NAMES[:-1],[0]*5),(NAMES+['joint1'],[0]*7),(NAMES,[0]*5+[float('nan')])]:
            with self.assertRaises((ValueError,KeyError)): ordered(names,positions)
    def test_all_edges_including_actual_start_densified(self):
        start=np.zeros(6);goal=np.array([.4,-.7,.1,0,0,.2]);path=dense_path(start,[goal,-goal])
        self.assertTrue(np.all(np.max(abs(np.diff(path,axis=0)),axis=1)<=STEP+1e-12))
        np.testing.assert_allclose(path[0],start);np.testing.assert_allclose(path[-1],-goal)
    def test_boundary_margin_not_relaxed(self):
        for p in (np.zeros(6),np.ones(6)*(1-MARGIN-1e-6)):
            self.assertEqual(len(list(probes(p,[-1]*6,[1]*6))),25)
        with self.assertRaises(ValueError):list(probes([1-MARGIN/2]*6,[-1]*6,[1]*6))
    def test_collinear_samples_become_one_command(self):
        points=np.linspace(np.zeros(6),np.array([1,-2,3,0,.5,-1]),300)
        result=turning_points(points[0],points)
        self.assertEqual(len(result),2)
        np.testing.assert_allclose(result[-1],points[-1])
    def test_collision_detour_and_reversal_are_preserved(self):
        a=np.zeros(6);b=a.copy();b[0]=1
        c=b.copy();c[1]=1
        path=turning_points(a,[a,b,c,b])
        np.testing.assert_allclose(path,[a,b,c,b])
    def test_speed_cap_is_15_percent_during_inspection(self):
        self.assertEqual(validate_speed(15),15)
        for v in (0,16,100,True,15.0):
            with self.assertRaises(ValueError):validate_speed(v)
    def test_view_distance_does_not_invent_shared_plane(self):
        self.assertFalse(meets_view_standoff(.39,0.,.4))
        self.assertTrue(meets_view_standoff(.4,30.,.4))
        self.assertTrue(meets_view_standoff(.7,60.,.4))
if __name__=='__main__':unittest.main()
