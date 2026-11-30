#!/usr/bin/env python3
"""Recompute project-owned camera mount from recorded rotation and site RGB Z.
No ROS/device access. --write explicitly replaces the generated profile.
"""
import argparse
import hashlib
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT/'src/realman_rm65/rm_description/config/d455_deployed_calibration.yaml'

def generate():
    raw = ROOT/'reaman-inspection/交付资料/raw/calibration.yaml'
    historical = np.array(yaml.safe_load(raw.read_text())['hand_eye']['T_tool_cam'])
    device = yaml.safe_load((DEST.parent/'d455_device_frames.yaml').read_text())
    internal = np.eye(4)
    for child in ('camera_color_frame', 'camera_color_optical_frame'):
        internal = internal @ np.array(next(t for t in device['transforms'] if t['child']==child)['matrix'])
    desired = historical.copy()
    desired[2, 3] = .030
    mount = desired @ np.linalg.inv(internal)
    def entry(parent, child, T):
        return dict(parent=parent, child=child, xyz=T[:3,3].tolist(),
                    rpy=Rotation.from_matrix(T[:3,:3]).as_euler('xyz').tolist(), matrix=T.tolist())
    assert np.allclose(mount @ internal, desired, atol=1e-12)
    return dict(schema_version=2, transforms=dict(mount=entry('Link6','camera_link',mount),
                color_optical=entry('camera_link','camera_color_optical_frame',internal)),
                source=dict(rotation_and_xy=str(raw.relative_to(ROOT)), sha256=hashlib.sha256(raw.read_bytes()).hexdigest(),
                rgb_z_m=.030, bottom_z_m=.005, bottom_reference='Link6 end face along +Z; separate housing measurement, not added to RGB Z'),
                desired_Link6_rgb=desired.tolist(),
                applicability='Site RGB Z correction only; historical rotation/XY retained at user request. Not a new hand-eye calibration.')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--write',action='store_true');a=p.parse_args()
    doc=generate()
    if a.write: DEST.write_text(yaml.safe_dump(doc,sort_keys=False,allow_unicode=True))
    else:
        actual=yaml.safe_load(DEST.read_text())
        for key in ('mount','color_optical'):
            for field in ('matrix','xyz','rpy'):
                assert np.allclose(actual['transforms'][key][field],doc['transforms'][key][field],atol=1e-12), (key,field)
    print(yaml.safe_dump(doc,sort_keys=False,allow_unicode=True))
if __name__=='__main__':main()
