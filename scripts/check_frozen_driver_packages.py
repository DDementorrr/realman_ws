#!/usr/bin/env python3
"""离线核对三套驱动包的冻结基线；可选地与厂商归档比对。"""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def hashes(directory):
    return {str(p.relative_to(directory)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in directory.rglob('*') if p.is_file() and '__pycache__' not in p.parts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--official-root', type=Path, help='归档内 upstream/realman_ros2 的位置')
    args = parser.parse_args()
    baseline = json.loads((ROOT/'config/frozen_driver_packages.json').read_text())
    for name, spec in baseline['packages'].items():
        current = hashes(ROOT/spec['source'])
        if current != spec['baseline_sha256']:
            raise RuntimeError(f'{name} 已偏离冻结基线')
        if args.official_root:
            official_dir = args.official_root / name
            if not official_dir.is_dir():
                raise RuntimeError(f'找不到厂商包：{official_dir}')
            official = hashes(official_dir)
            differences = sorted(k for k in current.keys() | official.keys()
                                 if current.get(k) != official.get(k))
            if differences != spec['official_differences']:
                raise RuntimeError(f'{name} 与原档的差异清单发生变化: {differences}')
        print(f'PASS {name}: {len(current)} 个文件符合冻结基线；{spec["classification"]}')


if __name__ == '__main__':
    main()
