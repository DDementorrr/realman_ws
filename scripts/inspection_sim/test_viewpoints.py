#!/usr/bin/env python3
"""Regression checks for observed-normal geometry and lexicographic tiers."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/inspection_pkg'))
from inspection_pkg.viewpoints import marker_axes, candidate_tiers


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
