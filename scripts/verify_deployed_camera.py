#!/usr/bin/env python3
"""Check D455 URDF composition, optionally observe TF in isolated simulation.

No action clients, device connections, or actuator commands.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from import_deployed_camera import ROOT, MODEL, rigid
from sync_d455_device_frames import PROFILE, SOURCE


def rpy_matrix(xyz, angles):
    roll, pitch, yaw = angles
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    result[:3, 3] = xyz
    return result


def assert_close(actual, expected, label, tolerance=1e-9):
    difference = float(np.max(np.abs(actual - expected)))
    if difference > tolerance:
        raise AssertionError(f'{label}: max difference {difference}')
    print(f'PASS {label}: max difference {difference:.3g}')


def expected_matrix():
    profile = yaml.safe_load((ROOT / MODEL).read_text())['transforms']
    return np.array(profile['mount']['matrix']) @ np.array(profile['color_optical']['matrix'])


def static_checks():
    def geometry(element):
        return element.tag, dict(element.attrib), [geometry(e) for e in element]
    device = yaml.safe_load((ROOT / PROFILE).read_text())
    recorded = json.loads((ROOT / SOURCE).read_text())['static_transforms']
    model_hashes = {}
    arm = ET.parse(ROOT / MODEL.parent.parent / 'urdf/rm65b.urdf').getroot()
    for name in ['src/realman_rm65/rm_description/urdf/rm65b_ctag2f120.urdf.xacro',
                 'src/realman_rm65/robot_gazebo/urdf/rm65b_ctag2f120_gz.urdf.xacro']:
        sensor_args = ['wrist_camera_sensor:=true'] if '/robot_gazebo/' in name else []
        robot = ET.fromstring(subprocess.check_output(['xacro', str(ROOT / name), *sensor_args], text=True))
        model_hashes[name] = hashlib.sha256(ET.tostring(robot)).hexdigest()
        joints = {j.attrib['name']: j for j in robot.findall('joint')}
        by_child = {j.find('child').get('link'): j for j in robot.findall('joint')}

        def from_link6(child):
            if child == 'Link6':
                return np.eye(4)
            joint = by_child[child]
            origin = joint.find('origin')
            local = np.eye(4) if origin is None else rpy_matrix(
                [float(v) for v in origin.get('xyz', '0 0 0').split()],
                [float(v) for v in origin.get('rpy', '0 0 0').split()])
            return from_link6(joint.find('parent').get('link')) @ local

        def transform_to(child, parent='Link6'):
            return np.linalg.inv(from_link6(parent)) @ from_link6(child)

        assert_close(transform_to('camera_color_optical_frame'), expected_matrix(), name)
        for tf in device['transforms']:
            assert_close(transform_to(tf['child'], tf['parent']), np.array(tf['matrix']), tf['child'])
        assert_close(transform_to('camera_depth_frame', 'camera_link'), np.eye(4), 'depth = left IR origin')
        # Unit test of frame direction: depth point -> colour coordinates uses
        # inverse(T_depth_color), not the TF child pose translation directly.
        depth_color = transform_to('camera_color_optical_frame', 'camera_depth_optical_frame')
        point_depth = np.array([.02, -.01, .5, 1.])
        assert_close(depth_color @ (np.linalg.inv(depth_color) @ point_depth), point_depth,
                     'depth/color point conversion round trip')
        from scipy.spatial.transform import Rotation
        for child, entry in recorded.items():
            if child not in by_child:
                continue
            expected = np.eye(4)
            expected[:3, :3] = Rotation.from_quat(entry['rotation_xyzw']).as_matrix()
            expected[:3, 3] = entry['translation']
            assert_close(transform_to(child, entry['parent']), expected, 'SDK snapshot ' + child)
        assert_close(transform_to('ctag2f120_base_link'),
                     rpy_matrix([0., 0., 0.], [0., 0., math.pi/2]), 'gripper +90deg about Link6 Z')
        for j in arm.findall('joint'):
            if j.get('name') in {f'joint{i}' for i in range(1, 7)}:
                assert geometry(j) == geometry(joints[j.get('name')]), 'Arm FK/limits changed'
        print('PASS six-axis arm geometry and limits unchanged')
        visual = robot.find("link[@name='camera_link']/visual")
        mesh_uri = visual.find('geometry/mesh').get('filename')
        assert mesh_uri.endswith('/d455.stl'), mesh_uri
        assert np.allclose([float(v) for v in visual.find('origin').get('xyz').split()],
                           [.00465, -.0475, 0.], atol=1e-12)
        sensor = robot.find("gazebo[@reference='camera_link']/sensor")
        if sensor is not None:
            sensor_pose = [float(v) for v in sensor.find('pose').text.split()]
            optical_from_gazebo = rpy_matrix([0., 0., 0.], [-math.pi/2, 0., -math.pi/2])
            assert_close(rpy_matrix(sensor_pose[:3], sensor_pose[3:]) @ optical_from_gazebo,
                         transform_to('camera_color_optical_frame', 'camera_link'), 'Gazebo sensor optical pose')
        children = [j.find('child').attrib['link'] for j in robot.findall('joint')]
        assert len(children) == len(set(children)), 'Multiple TF parents'
        # 固定组合模型负责全部相机静态 TF；实机 RealSense 配置必须关闭驱动 TF，避免重复父子变换。
        deployed_camera_config = yaml.safe_load((ROOT / 'config/profiles/hardware/d455_deployed.yaml').read_text())
        camera_node = deployed_camera_config.get('/camera', deployed_camera_config.get('camera', {}))
        assert camera_node['ros__parameters']['publish_tf'] is False
        model_children = {j.find('child').get('link') for j in arm.findall('joint')}
        assert {'camera_link', 'camera_depth_frame', 'camera_color_frame',
                'camera_infra1_frame', 'camera_infra2_frame'} <= model_children
        assert all(tf['child'] in model_children for tf in device['transforms']), '固定模型缺少D455内部TF'
    # Malformed rotations must not enter generated profiles.
    for bad in [np.diag([-1., 1., 1., 1.]), np.diag([2., 1., 1., 1.]), np.full((4, 4), float('nan'))]:
        try:
            rigid(bad)
        except ValueError:
            continue
        raise AssertionError('Invalid rigid transform was accepted')
    print('PASS 固定模型拥有D455内部TF，实机驱动关闭重复TF发布，非法SE(3)被拒绝')
    optical = expected_matrix()
    return dict(scope='Offline model/frame regression; no present hardware mounting verification',
        model_sha256=model_hashes,
        device_source=device['source'], device_source_sha256=device['source_sha256'],
        gripper_mount_rpy_rad=[0., 0., math.pi/2],
        Link6_T_RGB_optical=optical.tolist(),
        Link6_T_camera_link=transform_to('camera_link').tolist(),
        Link6_T_nominal_housing_center=transform_to('d455_housing_center').tolist(),
        depth_optical_T_color_optical=depth_color.tolist(),
        SDK_depth_to_color_point_transform=np.linalg.inv(depth_color).tolist(),
        rgb_transverse_radius_m=float(np.linalg.norm(optical[:2, 3])),
        rgb_axial_offset_m=float(optical[2, 3]),
        rgb_optical_Z_to_Link6_Z_deg=float(np.degrees(np.arccos(optical[2, 2]))),
        present_mount_confirmed=False,
        unresolved='RGB Z=30mm按现场测量修正；历史XY和旋转保留，尚未重新完成手眼标定')


def runtime_checks():
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('verify_deployed_camera', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + 15
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if (node.get_clock().now().nanoseconds > 0
                    and buffer.can_transform('base_link', 'camera_color_optical_frame', Time())):
                break
        else:
            raise AssertionError('Live camera TF or simulation clock unavailable')
        tf = buffer.lookup_transform('Link6', 'camera_color_optical_frame', Time()).transform
        x, y, z, w = tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w
        matrix = np.eye(4)
        matrix[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
        matrix[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
        assert_close(matrix, expected_matrix(), 'live Link6 -> camera_color_optical_frame')
        print('PASS camera TF connected to measured arm chain; simulation clock active')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', action='store_true')
    parser.add_argument('--report', type=Path, help='Write offline frame audit JSON')
    args = parser.parse_args()
    report = static_checks()
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + '\n')
    if args.runtime:
        runtime_checks()
