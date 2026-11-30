#!/usr/bin/env python3
"""Post-score fixed FK witnesses; never called by the online benchmark solver."""
import argparse
import csv
import json
import sys
from pathlib import Path
import fcl
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts/reachability'))
from model import RM65Model
from run import load_config

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results',type=Path,required=True);a=p.parse_args()
    meta=json.loads((a.results/'cases.json').read_text());cases=meta['cases']
    witnesses=json.loads((a.results/'scoring_witnesses.json').read_text())
    model=RM65Model(load_config(ROOT/'scripts/reachability/config/offline.json'))
    box=fcl.CollisionObject(fcl.Box(.14,.30,.40),fcl.Transform(np.eye(3),np.array([.30,0.,.25]))) if meta['obstacle'] else None
    rows=[]
    for case,witness in zip(cases,witnesses):
        assert case['id']==witness['case_id']
        q=np.array(witness['q_rad']);start=np.array(case['start_q_rad']);target=np.array(case['target_matrix'])
        assert model.valid(q)
        actual=model.fk(q)
        assert np.linalg.norm(actual[:3,3]-target[:3,3])<1e-10
        assert Rotation.from_matrix(actual[:3,:3]@target[:3,:3].T).magnitude()<1e-10
        # Dimensionless Jacobian: normalize translation by 0.65 m; report as a
        # conditioning diagnostic, not a manipulability guarantee for all tasks.
        jac=np.zeros((6,6));step=1e-6
        for j in range(6):
            increment=np.zeros(6);increment[j]=step
            plus=model.fk(q+increment);minus=model.fk(q-increment)
            jac[:3,j]=(plus[:3,3]-minus[:3,3])/(2*step*.65)
            jac[3:,j]=Rotation.from_matrix(plus[:3,:3]@minus[:3,:3].T).as_rotvec()/(2*step)
        singular=np.linalg.svd(jac,compute_uv=False)
        self_collision=False;environment_collision=False
        count=max(1,int(np.ceil(np.max(np.abs(q-start))/.02)))
        for t in np.linspace(0.,1.,count+1):
            sample=start+t*(q-start)
            self_collision |= bool(model.collision_mask(sample))
            if box is not None:
                environment_collision |= any(fcl.collide(o,box,model.request,fcl.CollisionResult()) for o in model.objects)
            if self_collision and (box is None or environment_collision):break
        rows.append(dict(case_id=case['id'],family=case['source'],
            position_distance_m=witness['position_distance_m'],
            orientation_distance_rad=float(Rotation.from_matrix(model.fk(start)[:3,:3]@target[:3,:3].T).magnitude()),
            q1_limit_margin_rad=float(min(q[0]-model.limits[0,0],model.limits[0,1]-q[0])),
            abs_q5_rad=float(abs(q[4])),normalized_jacobian_min_singular=float(singular[-1]),
            witness_straight_self_collision=self_collision,witness_straight_environment_collision=environment_collision))
    with (a.results/'case_diagnostics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    summary=dict(cases=len(rows),position_distance_p50_m=float(np.median([r['position_distance_m'] for r in rows])),
        position_distance_max_m=max(r['position_distance_m'] for r in rows),
        witness_straight_self_collision=sum(r['witness_straight_self_collision'] for r in rows),
        witness_straight_environment_collision=sum(r['witness_straight_environment_collision'] for r in rows),
        note='Post-scoring only. Collision of start-to-witness joint interpolation does not prove all paths/IK branches blocked. random_wrist_singular is generator label for |q5|<=1e-4; see measured Jacobian conditioning.',
        normalized_jacobian_min_singular_median_by_family={family:float(np.median([r['normalized_jacobian_min_singular'] for r in rows if r['family']==family])) for family in sorted({r['family'] for r in rows})})
    (a.results/'case_diagnostics.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
