#!/usr/bin/env python3
"""Validate the installed offline RealMan multi-solution IK API against the URDF."""
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
import sys
sys.path.insert(0, str(ROOT / 'scripts/reachability'))
from model import RM65Model
from run import load_config

def main():
    cfg = load_config(ROOT / 'scripts/reachability/config/offline.json')
    model = RM65Model(cfg)
    driver = ROOT / 'upstream/realman_ros2/rm_driver'
    lib = driver / 'lib/linux_x86_c++_v1.1.5/libapi_cpp.so'
    source = ROOT / 'scripts/reachability_sdk_all_probe.cpp'
    q_cases = np.array([[0, 0, 0, 0, 0, 0], [0, .5, -1, 0, .5, 0],
        [.4, -.6, 1.1, .3, -.7, 1.2], [-1.2, .7, -.9, 1.4, .6, -2],
        [3.099, .4, -.8, -.6, .7, 6.279]])
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / 'probe'
        subprocess.run(['g++', '-std=c++17', '-O2', '-I'+str(driver/'include/rm_driver'),
            str(source), str(lib), '-Wl,-rpath,'+str(lib.parent), '-o', str(exe)], check=True)
        out = subprocess.run([str(exe)], input='\n'.join(' '.join(map(str, q)) for q in q_cases),
                             text=True, capture_output=True, check=True).stdout
    rows = [json.loads(line) for line in out.splitlines()]
    report = []
    for q, row in zip(q_cases, rows):
        target = model.fk(q)
        branches = []
        for sol in row['q_rad']:
            sol = np.asarray(sol)
            actual = model.fk(sol)
            pe = float(np.linalg.norm(actual[:3, 3]-target[:3, 3]))
            ae = float(Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude())
            branches.append(dict(q_rad=sol.tolist(), position_error_m=pe, angle_error_rad=ae,
                within_limits=bool(np.all(sol >= model.limits[:, 0]) and np.all(sol <= model.limits[:, 1])),
                collision_free=bool(model.collision_mask(sol) == 0)))
        report.append(dict(input_q_rad=q.tolist(), result=int(row['result']), num=int(row['num']),
            returned_branches=len(branches), branches=branches))
    print(json.dumps(dict(api='rm_algo_inverse_kinematics_all', model='RM_MODEL_RM_65_E',
        force_type='RM_MODEL_RM_B_E', workframe='identity', toolframe='identity', units='degree SDK / radian report',
        cases=report), indent=2))

if __name__ == '__main__': main()
