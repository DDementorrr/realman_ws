#!/usr/bin/env python3
"""Compile official-header probe and compare offline SDK FK with untouched URDF."""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from model import ROOT, RM65Model, as_pose, digest, pose_matrix
from run import json_write, load_config


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, default=Path(__file__).parent / 'config/smoke.json')
    p.add_argument('--save', type=Path, required=True)
    args = p.parse_args()
    model = RM65Model(load_config(args.config))
    driver = ROOT / 'upstream/realman_ros2/rm_driver'
    library = driver / 'lib/linux_x86_c++_v1.1.5/libapi_cpp.so'
    source = Path(__file__).parent / 'sdk_probe.cpp'
    qs = [[0, 0, 0, 0, 0, 0], [0, .5, -1, 0, .5, 0], [.4, -.6, 1.1, .3, -.7, 1.2],
          [-1.2, .7, -.9, 1.4, .6, -2], [3.099, .4, -.8, -.6, .7, 6.279]]
    with tempfile.TemporaryDirectory() as temp:
        executable = Path(temp) / 'probe'
        subprocess.run(['g++', '-std=c++17', '-O2', '-I'+str(driver / 'include/rm_driver'),
                        str(source), str(library), '-Wl,-rpath,'+str(library.parent),
                        '-o', str(executable)], check=True)
        trace = Path(temp) / 'network.trace'
        run = subprocess.run(['strace', '-f', '-e', 'trace=network', '-o', str(trace), str(executable)],
                              input='\n'.join(' '.join(str(x) for x in q) for q in qs),
                              capture_output=True, text=True, check=True)
        network_trace = trace.read_text()
        if any(call in network_trace for call in ('socket(', 'connect(', 'sendto(', 'bind(', 'listen(')):
            raise RuntimeError('Unexpected network syscall in offline SDK probe; inspect trace')
    lines = [json.loads(line) for line in run.stdout.splitlines() if line.startswith('{')]
    if len(lines) != len(qs)+1:
        raise RuntimeError('Unexpected SDK output: ' + run.stdout)
    cases = []
    for q, sdk in zip(qs, lines[1:]):
        target = model.fk(q)
        sdk_target = pose_matrix(sdk['pose'])
        pe = float(np.linalg.norm(target[:3, 3]-sdk_target[:3, 3]))
        ae = float(Rotation.from_matrix(target[:3, :3] @ sdk_target[:3, :3].T).magnitude())
        ik_fk = model.fk(sdk['ik_q_rad'])
        cases.append(dict(q_rad=q, urdf_pose=as_pose(target).tolist(), sdk=sdk,
                          position_error_m=pe, angle_error_rad=ae,
                          sdk_ik_urdf_position_error_m=float(np.linalg.norm(ik_fk[:3, 3]-sdk_target[:3, 3])),
                          sdk_ik_urdf_angle_error_rad=float(Rotation.from_matrix(
                              ik_fk[:3, :3] @ sdk_target[:3, :3].T).magnitude())))
    passed = all(c['position_error_m'] < 0.001 and c['angle_error_rad'] < np.deg2rad(.1) for c in cases)
    result = dict(passed=passed, sdk_info=lines[0], cases=cases,
                  source_hashes={str(p.relative_to(ROOT)): digest(p) for p in
                      (source, library, driver / 'include/rm_driver/rm_interface.h',
                       driver / 'include/rm_driver/rm_define.h')},
                  network_syscalls_observed=False, strace=network_trace,
                  note='Offline factory algorithm data, NULL handle, identity work/tool frames, '
                       'no controller connection. Not individual firmware calibration validation.')
    json_write(args.save, result)
    print(json.dumps(result, indent=2))
    if not passed:
        raise RuntimeError('SDK/URDF mismatch: do not infer corrected geometry; inspect report')


if __name__ == '__main__':
    main()
