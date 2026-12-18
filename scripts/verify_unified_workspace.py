#!/usr/bin/env python3
"""Offline migration checks. Never starts ROS nodes or opens hardware."""
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    subprocess.run(['python3', str(ROOT/'scripts/sync_controller_model.py'), '--check'], check=True)
    subprocess.run(['python3', str(ROOT/'scripts/check_frozen_driver_packages.py')], check=True)
    listing = subprocess.check_output(['colcon', 'list', '--base-paths', 'src'], cwd=ROOT, text=True)
    packages = [row.split('\t')[0] for row in listing.splitlines()]
    assert len(packages) == len(set(packages)), 'duplicate ROS package names'
    required = {'rm_description', 'rm_ros_interfaces', 'rm_driver', 'rm_control', 'rm_65_config',
                'inspection_core', 'inspection_pkg', 'realsense2_camera', 'realsense2_camera_msgs', 'realsense2_description'}
    assert required <= set(packages), required-set(packages)
    print(f'PASS {len(packages)} unique ROS packages; hardware and simulation interfaces present')
    from verify_migration_manifest import check_core_imports
    check_core_imports()
    for base in ('tools', 'config', 'src', 'scripts'):
        for path in (ROOT/base).rglob('*'):
            if path.is_symlink():
                assert path.exists(), f'broken link: {path}'
                assert 'realman_hardware_ws' not in str(path.readlink()), f'old symlink: {path}'
            elif path.is_file() and path.suffix in {'.py', '.sh', '.yaml', '.json', '.xacro', '.xml', '.rviz'}:
                if '__pycache__' in path.parts or path == Path(__file__).resolve():
                    continue
                assert '/home/ww/realman_hardware_ws' not in path.read_text(errors='replace'), f'old active path: {path}'
    print('PASS no active code/config or symlink points at the retired workspace')
    for path in (ROOT/'records').rglob('*'):
        # 记录副本可能包含安装目录的字节码链接；字节码可再生成，不是模型资产。
        if '__pycache__' in path.parts or path.suffix == '.pyc':
            continue
        if path.is_symlink():
            assert path.exists(), f'broken recorded model link: {path}'
    print('PASS recorded model mesh links resolve in the unified workspace')
    import yaml
    camera = yaml.safe_load((ROOT/'src/realman_rm65/rm_description/config/d455_deployed_calibration.yaml').read_text())
    applicability = camera.get('applicability', '').lower()
    assert any(word in applicability for word in ('historical', 'unvalidated', 'revalidated', 'site'))
    print('PASS hand-eye applicability and site correction remain explicit')


if __name__ == '__main__':
    main()
