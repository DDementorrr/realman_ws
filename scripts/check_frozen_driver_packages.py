#!/usr/bin/env python3
"""离线核对三套驱动包的冻结基线；可选地与厂商归档比对。"""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def hashes(directory):
    """按包内相对路径散列文件，验证目录结构和文件内容都未漂移。"""
    return {str(p.relative_to(directory)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in directory.rglob('*') if p.is_file() and '__pycache__' not in p.parts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--official-root', type=Path, help='归档内 upstream/realman_ros2 的位置')
    args = parser.parse_args()
    # JSON 严格格式不含注释，基线字段含义和官方差异说明见 config/README.md。
    baseline = json.loads((ROOT/'config/baseline/frozen_driver_packages.json').read_text())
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
