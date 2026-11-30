#!/usr/bin/env python3
"""Generate internal D455 frames from an archived SDK TF capture, offline only.

Does not change Link6 hand-eye or connect a camera. Hardware internal TF remains
owned by realsense2_camera. Housing dimensions/origins are nominal official CAD.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from import_deployed_camera import ROOT, MODEL, origin

SOURCE = Path('records/commissioning-20261111/camera/stream_summary.json')
OFFICIAL = Path('src/realsense-ros/realsense2_description/urdf/_d455.urdf.xacro')
PROFILE = MODEL.with_name('d455_device_frames.yaml')


def generate():
    recorded = json.loads((ROOT / SOURCE).read_text())['static_transforms']
    frames = []
    # Keep the captured graph, including the rectified IR1 alias, rather than
    # guessing a transform or introducing another device's factory calibration.
    for child, entry in recorded.items():
        if any(part in child for part in ('accel', 'gyro')):
            continue
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat(entry['rotation_xyzw']).as_matrix()
        matrix[:3, 3] = entry['translation']
        frames.append(origin(entry['parent'], child, matrix, str(SOURCE)))
    historical = yaml.safe_load((ROOT / MODEL).read_text())['transforms']
    graph = {f['child']: f for f in frames}

    def from_link(child):
        if child == 'camera_link':
            return np.eye(4)
        f = graph[child]
        return from_link(f['parent']) @ np.array(f['matrix'])

    if not np.allclose(from_link('camera_color_optical_frame'),
                       historical['color_optical']['matrix'], atol=1e-9, rtol=0):
        raise ValueError('Recorded SDK optical TF differs from historical hand-eye composition')
    for child in ('camera_depth_frame', 'camera_infra1_frame'):
        if not np.allclose(from_link(child), np.eye(4), atol=1e-9, rtol=0):
            raise ValueError('Unexpected depth/IR1 reference')
    # These origins follow the official model, not a new mounting calibration.
    # camera_link is the left depth reference, NOT the housing/RGB centre.
    data = dict(schema_version=1,
        source=str(SOURCE),
        source_sha256=hashlib.sha256((ROOT / SOURCE).read_bytes()).hexdigest(),
        housing_source=str(OFFICIAL),
        housing_source_sha256=hashlib.sha256((ROOT / OFFICIAL).read_bytes()).hexdigest(),
        scope='Recorded device-internal TF only. Does not validate present Link6 mounting.',
        transforms=frames,
        housing=dict(dimensions=[.026, .124, .029],
                     center_xyz=[.00455 - .026/2, -.0475, 0.],
                     mesh_xyz=[.00455 + .0001, -.0475, 0.],
                     mesh_rpy=[float(np.pi/2), 0., float(np.pi/2)],
                     mesh='package://realsense2_description/meshes/d455.stl'))
    return yaml.safe_dump(data, sort_keys=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    text = generate()
    target = ROOT / PROFILE
    if args.check:
        if not target.is_file() or target.read_text() != text:
            raise SystemExit(f'FAIL stale device profile: {PROFILE}')
    else:
        target.write_text(text)
    print(f'PASS {PROFILE}')


if __name__ == '__main__':
    main()
