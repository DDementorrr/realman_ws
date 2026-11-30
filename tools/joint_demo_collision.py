#!/usr/bin/env python3
"""离线检查单轴关节段；使用带D455和标准F120的固定基准几何。"""
import argparse
import json
import sys
from pathlib import Path
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('request',type=Path);a=p.parse_args()
    request=json.loads(a.request.read_text())
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/reachability'))
    from model import RM65Model
    cfg=json.loads((Path(__file__).resolve().parents[1]/'config/reachability_rm65_controller_1p5m.json').read_text())
    cfg['urdf']=request['urdf'];model=RM65Model(cfg)
    start=np.asarray(request['start_deg'],float);goal=np.asarray(request['goal_deg'],float)
    if start.shape!=(6,) or goal.shape!=(6,) or not np.isfinite([start,goal]).all():
        raise ValueError('finite six-axis start/goal required')
    if np.max(abs(goal-start))>5.01:raise ValueError('segment exceeds five degrees')
    count=max(2,int(np.ceil(np.max(abs(goal-start))/.01))+1)
    bad=None
    for i,q in enumerate(np.linspace(start,goal,count)):
        if not model.valid(np.deg2rad(q)):
            bad=dict(sample=i,q_deg=q.tolist());break
    print(json.dumps(dict(pass_all=bad is None,samples=count,failure=bad,
        limitation='离散检查含相机/F120的自碰撞；未引入现场环境点云。')))
    return 0 if bad is None else 1


if __name__=='__main__':raise SystemExit(main())
