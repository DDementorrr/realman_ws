#!/usr/bin/env python3
"""回归检查观测法向、视点姿态和候选退化顺序。"""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/inspection_core'))
from inspection_core.viewpoints import marker_axes, candidate_tiers
from inspection_core.view_search import (
    ViewSearchBudget, preview_roll_groups, roll_search_order, view_joint_metrics,
)


class ViewSearchTests(unittest.TestCase):
    def test_preview_does_not_spend_budget_or_start_timer(self):
        now = 0.
        budget = ViewSearchBudget(max_views=3, view_budget_s=5., first_stage_max_views=2,
                                  first_stage_budget_s=1., now=lambda: now)
        views = [dict(degradation_stage=stage, tier=stage) for stage in (0, 0, 0, 1, 1, 1)]
        self.assertEqual(preview_roll_groups(views, budget), {0: views[:2], 1: views[3:]})
        now = 12.
        self.assertTrue(budget.admit(0))
        now = 13.
        self.assertTrue(budget.admit(0))
        self.assertFalse(budget.admit(0))
        now = 13.01
        self.assertTrue(budget.expired(0))
        self.assertTrue(budget.admit(1))

    def test_cross_roll_checks_primary_before_fallback_and_next_tier(self):
        views = [dict(tier=tier) for tier in (0, 0, 0, 1)]
        order = roll_search_order(views, {0: 2}, cross_roll_enabled=True, pruned=True)
        self.assertEqual([select for _, _, select in order], [False, False, True, True])

    def test_joint_gate_includes_equality(self):
        # 两个条件刚好取等时允许继续做可见性和路径检查。
        target = np.array([1.5, 0., 0., 0., 0., 0.])
        def outside(gate):
            return view_joint_metrics(target, np.zeros(6), gate, joint_limits=np.full(6, 2.))[2]
        self.assertFalse(outside((1.5, .25)))
        self.assertTrue(outside((1.49, .25)))
        self.assertTrue(outside((1.5, .26)))


class ViewpointTests(unittest.TestCase):
    def setUp(self):
        self.marker=np.array([.1,-.8,.7])
        self.camera=np.array([-.2,.1,.3])
        self.R=np.array([[-1.,0.,0.],[0.,0.,1.],[0.,1.,0.]])

    def test_preferred_view_uses_surface_normal_not_current_ray(self):
        tier=next(candidate_tiers(self.marker,self.camera,self.R))
        T=tier[0]['camera']
        np.testing.assert_allclose(T[:3,3],self.marker+[0.,.55,0.],atol=1e-12)
        np.testing.assert_allclose(T[:3,2],[0.,-1.,0.],atol=1e-12)
        np.testing.assert_allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(T[:3,:3]),1.)

    def test_normal_sign_faces_observer(self):
        flipped=self.R@np.diag([-1.,1.,-1.])
        np.testing.assert_allclose(marker_axes(self.marker,self.camera,flipped)[0],[0.,1.,0.])

    def test_distance_and_tilt_before_off_center(self):
        tiers=list(candidate_tiers(self.marker,self.camera,self.R,tilts=(0.,10.),
            aims=(0.,2.),distance_n=1))
        keys=[(t[0]['aim_deg'],round(t[0]['distance_m'],2),t[0]['tilt_deg']) for t in tiers]
        self.assertEqual(keys[:6],[(0.,.55,0.),(0.,.55,10.),(0.,.5,0.),(0.,.5,10.),(0.,.6,0.),(0.,.6,10.)])
        self.assertEqual(keys[6],(2.,.55,0.))
        for tier in tiers:
            for c in tier:
                T=c['camera'];self.assertAlmostEqual(np.linalg.norm(T[:3,3]-self.marker),c['distance_m'])
                cosine=np.dot(T[:3,2],(self.marker-T[:3,3])/c['distance_m'])
                self.assertAlmostEqual(cosine,np.cos(np.deg2rad(c['aim_deg'])))


if __name__=='__main__': unittest.main()
