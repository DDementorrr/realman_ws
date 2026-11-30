#!/usr/bin/env python3
"""将记录中的URDF/SRDF按原始字节去重，保留历史路径和散列索引。"""
import argparse
from collections import Counter
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true', help='将文件替换为相对符号链接，默认只预览')
    args = parser.parse_args()
    records, store = ROOT/'records', ROOT/'records/model-store'
    rows = []
    for path in sorted(records.rglob('*')):
        if store in path.parents or path.suffix not in {'.urdf', '.srdf', '.xacro'}:
            continue
        if not path.is_file():
            continue
        data = path.read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        dest = store/(digest+path.suffix)
        # 不将不同版本合并；即使只有一个副本，也保存原字节以便历史复现。
        if args.apply:
            store.mkdir(exist_ok=True)
            if dest.exists():
                if dest.read_bytes() != data:
                    raise RuntimeError(f'内容寻址档案不一致: {dest}')
            else:
                dest.write_bytes(data)
            if path.resolve() != dest.resolve():
                link = path.with_name(path.name+'.dedup-link')
                if link.exists() or link.is_symlink():
                    raise RuntimeError(f'存在上轮未完成的临时链接: {link}')
                link.symlink_to(os.path.relpath(dest, path.parent))
                os.replace(link, path)
            if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                raise RuntimeError(f'替换后散列不一致: {path}')
        rows.append(dict(path=str(path.relative_to(records)), sha256=digest,
                         store=str(dest.relative_to(records)), bytes=len(data)))
    report = dict(schema=1, policy='原字节去重；历史路径保留相对链接；不指向当前基准模型',
                  references=rows, reference_count=len(rows),
                  unique_models=len({r['store'] for r in rows}),
                  counts=dict(Counter(r['store'] for r in rows)))
    if args.apply:
        (store/'index.json').write_text(json.dumps(report, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'references'}, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
