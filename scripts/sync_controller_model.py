#!/usr/bin/env python3
"""只校验固定模型清单，不在启动或构建时生成模型副本。"""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / 'src/realman_rm65/rm_description'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='校验固定模型散列和关键参数')
    parser.parse_args()
    manifest_path = MODEL / 'config/model_manifest.json'
    manifest = json.loads(manifest_path.read_text())
    if manifest.get('runtime_model_generation') is not False:
        raise ValueError('清单仍允许运行时生成模型')
    if abs(manifest['controller_d6_m'] - 0.1668000072) > 1e-9:
        raise ValueError('控制器末轴长度与固定基准版本不符')
    for relative, expected in manifest['asset_sha256'].items():
        path = MODEL / relative
        actual = hashlib.sha256(path.read_bytes()).hexdigest()
        if actual != expected:
            raise ValueError(f'固定模型文件已变化: {relative}')
    urdf = ET.parse(MODEL / manifest['calibrated_urdf']).getroot()
    links = {node.get('name') for node in urdf.findall('link')}
    if not {'Link6', 'camera_link', 'ctag2f120_base_link'} <= links:
        raise ValueError('校准URDF缺少手腕相机或标准F120几何')
    joints = {node.get('name'): node for node in urdf.findall('joint')}
    if abs(float(joints['joint6'].find('origin').get('xyz').split()[1]) + 0.1668000072) > 1e-8:
        raise ValueError('URDF末轴d6与控制器快照不一致')
    if abs(float(joints['ctag2f120_mount_joint'].find('origin').get('rpy').split()[2]) - 1.57079632679) > 1e-8:
        raise ValueError('F120安装旋转不为绕Link6 Z轴正90度')
    limits = json.loads(json.dumps(__import__('yaml').safe_load(
        (MODEL / 'config/rm65b_joint_limits.yaml').read_text())))
    if set(limits['joint_limits']) != {f'joint{i}' for i in range(1, 7)}:
        raise ValueError('规划限位必须只定义RM65六个运动关节')
    print(f"PASS 固定模型 {manifest['version']}；散列、DH、相机/F120和六轴限位一致")


if __name__ == '__main__':
    main()
