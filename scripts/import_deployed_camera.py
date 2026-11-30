#!/usr/bin/env python3
"""Audit the read-only delivery and generate local D455 reference profiles.

Never starts ROS or writes to the deployment repository. --check compares the
generated files with the delivery, including an offline replay of its solver.
"""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
MODEL = Path('src/realman_rm65/rm_description/config/d455_deployed_calibration.yaml')
CONFIG = Path('src/ros2_adapters/rm65b_deployment_adapter/config')
AUDIT = Path('docs/build-reports/2026-11-03-D455标定参数核验.json')


def rigid(value):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-9, rtol=0)
            or not math.isclose(np.linalg.det(matrix[:3, :3]), 1, abs_tol=1e-9)):
        raise ValueError('Invalid SE(3) transform')
    return matrix


def origin(parent, child, matrix, source):
    matrix = rigid(matrix)
    r = matrix[:3, :3]
    # URDF fixed-axis roll, pitch, yaw (Rz * Ry * Rx).
    pitch = math.atan2(-r[2, 0], math.hypot(r[0, 0], r[1, 0]))
    if abs(math.cos(pitch)) < 1e-8:
        raise ValueError('RPY singularity; use an explicit quaternion representation')
    angles = [math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])]
    return dict(parent=parent, child=child, xyz=matrix[:3, 3].tolist(), rpy=angles,
                matrix=matrix.tolist(), source=source)


def camera_info(data):
    for key, count in [('k', 9), ('r', 9), ('p', 12), ('d', 5)]:
        if len(data[key]) != count or not np.isfinite(data[key]).all():
            raise ValueError(f'Invalid CameraInfo {key}')
    if (data['width'] <= 0 or data['height'] <= 0 or data['k'][0] <= 0
            or data['k'][4] <= 0 or data['distortion_model'] != 'plumb_bob'):
        raise ValueError('Invalid camera geometry')
    # Offline reference only: do not republish a capture timestamp as live data.
    return dict(frame_id=data['header']['frame_id'], **{
        key: data[key] for key in ('width', 'height', 'distortion_model', 'k', 'd', 'r', 'p',
                                   'binning_x', 'binning_y', 'roi')})


def generate(root):
    delivery = root / 'reaman-inspection/交付资料'
    raw = delivery / 'raw'
    def read(name):
        documents = [doc for doc in yaml.safe_load_all((raw / name).read_text()) if doc is not None]
        if len(documents) != 1:
            raise ValueError(f'{name}: expected exactly one nonempty YAML document')
        return documents[0]
    cal = read('calibration.yaml')
    if (cal['tf']['parent'], cal['tf']['child']) != ('Link6', 'camera_link'):
        raise ValueError('Unexpected calibration frames')
    link, optical = rigid(cal['tf']['matrix']), rigid(cal['hand_eye']['T_tool_cam'])
    internal = rigid(np.linalg.inv(link) @ optical)
    samples = read('calib_samples.yaml')
    if samples['count'] != len(samples['samples']):
        raise ValueError('Sample file count mismatch')
    for sample in samples['samples']:
        rigid(sample['T_base_tool'])
        rigid(sample['T_cam_target'])
    solver_path = root / 'reaman-inspection/ros2_ws/src/inspection_pkg/inspection_pkg/calibration.py'
    spec = importlib.util.spec_from_file_location('deployed_calibration_math', solver_path)
    solver = importlib.util.module_from_spec(spec)
    # Compile source directly so no __pycache__ is written into the read-only
    # deployment checkout by importlib's SourceFileLoader.
    exec(compile(solver_path.read_text(), str(solver_path), 'exec'), solver.__dict__)
    board = cal['board']
    replay = solver.resolve_ambiguity(samples['samples'], board['cols'], board['rows'],
                                      board['square_size'], cal['hand_eye']['method'])
    if not np.allclose(replay['T'], optical, rtol=0, atol=1e-10):
        raise ValueError('Offline calibration replay differs from saved result')
    for key in ('samples', 't_max_err_m', 'r_max_err_deg'):
        if not math.isclose(replay['quality'][key], cal['hand_eye'][key], abs_tol=1e-10):
            raise ValueError(f'Calibration quality mismatch: {key}')
    infos = {name: camera_info(read(f'caminfo_{name}.yaml')) for name in ('color', 'depth', 'aligned')}
    if infos['aligned'] != infos['color']:
        raise ValueError('Aligned depth must use the delivered color geometry')
    params = read('camera_params.yaml')['/camera']['ros__parameters']
    # Curated observations only. No serial, firmware, auto-exposure, laser, or
    # read-only driver parameters are replayed into a device.
    selected = {key: params[key] for key in ('enable_color', 'enable_depth', 'enable_infra',
                 'enable_infra1', 'enable_infra2', 'enable_gyro', 'enable_accel',
                 'enable_sync', 'publish_tf', 'tf_publish_rate')}
    for group, keys in {'align_depth': ['enable'], 'rgb_camera': ['color_profile', 'color_format'],
                        'depth_module': ['depth_profile', 'depth_format']}.items():
        for key in keys:
            selected[f'{group}.{key}'] = params[group][key]
    hashes = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(raw.glob('*.yaml'))}
    hashes[str(solver_path.relative_to(root))] = hashlib.sha256(solver_path.read_bytes()).hexdigest()
    transforms = {
        'mount': origin('Link6', 'camera_link', link, 'calibration.yaml:tf.matrix'),
        'color_optical': origin('camera_link', 'camera_color_optical_frame', internal,
                               'inverse(tf.matrix) @ hand_eye.T_tool_cam'),
    }
    static = read('tf_static.yaml')['transforms']
    incomplete = [t['child_frame_id'] for t in static
                  if set(t['transform'].get('rotation', {})) != {'x', 'y', 'z', 'w'}]
    report = dict(schema_version=1, source_sha256=hashes,
        validation_scope='offline replay and frame geometry; no held-out or hardware validation',
        saved_calibration=cal['hand_eye'], board=board, sample_count=len(samples['samples']),
        replay=dict(quality=replay['quality'], inliers_zero_based=replay['inliers'],
                    rejected_zero_based=[i for i in range(len(samples['samples'])) if i not in replay['inliers']],
                    flipped_zero_based=[i for i, flipped in enumerate(replay['flips']) if flipped],
                    max_matrix_difference=float(np.max(np.abs(replay['T'] - optical))),
                    errors=[dict(index_zero_based=int(i), translation_m=dt, rotation_deg=dr,
                                 reprojection_px=rp) for i, dt, dr, rp in replay['errors']]),
        transforms=transforms, camera_info=infos, observed_camera_parameters=selected,
        limitations=['No held-out validation', 'tf_static lacks Link6 and color transforms',
                     'Truncated quaternion for: ' + ', '.join(incomplete),
                     'infra1 CameraInfo is empty', 'ROS depth image encoding and scale not captured',
                     'Camera body/collision/mass and gripper mounting plate not measured'])
    outputs = {MODEL: yaml.safe_dump(dict(schema_version=1, transforms=transforms,
                   calibration_source_sha256=hashes[str((raw/'calibration.yaml').relative_to(root))]), sort_keys=False),
               CONFIG/'d455_camera_info_reference.yaml': yaml.safe_dump(dict(
                   usage='offline measured references only; never publish over simulation images',
                   streams=infos), sort_keys=False),
               CONFIG/'d455_observed_driver.yaml': yaml.safe_dump(
                   {'/camera': {'ros__parameters': selected}}, sort_keys=False),
               CONFIG/'d455_perception_topics.yaml': yaml.safe_dump({'/**': {'ros__parameters': {
                   'camera_frame': 'camera_color_optical_frame',
                   'rgb_image_topic': '/camera/color/image_raw',
                   'camera_info_topic': '/camera/color/camera_info',
                   'depth_image_topic': '/camera/aligned_depth_to_color/image_raw',
                   'depth_info_topic': '/camera/aligned_depth_to_color/camera_info'}}}, sort_keys=False),
               AUDIT: json.dumps(report, ensure_ascii=False, indent=2) + '\n'}
    return outputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Compare without writing')
    args = parser.parse_args()
    outputs = generate(ROOT)
    for path, content in outputs.items():
        target = ROOT / path
        if args.check:
            if not target.is_file() or target.read_text() != content:
                raise SystemExit(f'FAIL generated profile differs: {path}')
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(content)
        print(f'PASS {path}')


if __name__ == '__main__':
    main()
