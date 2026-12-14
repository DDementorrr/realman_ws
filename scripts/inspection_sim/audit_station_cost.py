#!/usr/bin/env python3
"""用历史规划路径预测到站执行时间，按场景留出，不运行仿真。"""
import argparse
import json
import math
from pathlib import Path
from statistics import median


def base_reference_duration(path):
    # 对齐 drive 的时间参数化，不重复计算同一条路径中的升降。
    total = .25
    for before, after in zip(path, path[1:]):
        dx, dy, yaw, height = [b-a for a,b in zip(before,after)]
        total += max(.40, math.hypot(dx,dy)/.28, abs(yaw)/.45, abs(height)/.08)
    return total


def read_run(folder, case):
    plan=json.loads((folder/'multistation_plan.json').read_text())
    execution=json.loads((folder/'multistation_execution.json').read_text())
    report=json.loads((folder/'summary.json').read_text())
    events=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    assert report['success'] and len(plan['stations'])==len(execution)
    rows=[]
    for p,e in zip(plan['stations'],execution):
        index=p['index']
        assert index==e['index'] and e['stage']=='complete'
        prefix=f'station{index}:'
        measured_arm= [v for v in events if v.get('phase')=='multistation_arm_execution'
                      and v['label'].startswith(prefix)]
        arm=sum(v['wall_s'] for v in measured_arm)
        retreat=sum(v['wall_s'] for v in measured_arm if v['label'].endswith('->transport'))
        transit=base_reference_duration(p['base_path'])
        planned_arm=sum(v['duration_s'] for v in p['arm_segments'])
        rows.append(dict(index=index,case=case,folder=str(folder),targets=len(p['target_order']),
            predicted_base_motion_s=transit,planned_arm_s=planned_arm,
            planned_transport_retreat_s=p['arm_segments'][-1]['duration_s'],
            actual_wall_s=e['wall_s'],actual_base_wall_s=e['base_leg_wall_s'],actual_arm_wall_s=arm,
            actual_transport_retreat_s=retreat,actual_other_wall_s=e['wall_s']-e['base_leg_wall_s']-arm,
            arrival_frame_wall_s=e['arrival_scan_wall_s'],
            same_station_height_changes=0,
            annotation='retreat counts once at its source station; next base leg includes any elevation'))
    return dict(case=case,folder=str(folder),rows=rows,
                actual_task_s=report['end_to_end_wall_s'],
                already_elapsed_pre_execution_s=report['end_to_end_wall_s']-sum(x['actual_wall_s'] for x in rows))


def model_for(runs, heldout):
    training=[row for run in runs if run['case']!=heldout for row in run['rows']]
    # 规划时已知的两项轨迹时长，未建模部分仅用其它场景的每目标墙钟残差标定。
    overhead=median((r['actual_wall_s']-r['predicted_base_motion_s']-r['planned_arm_s'])/r['targets'] for r in training)
    return max(0.,overhead)


def predict(run, overhead):
    result=[]
    for a in run['rows']:
        value=a['predicted_base_motion_s']+a['planned_arm_s']+overhead*a['targets']
        result.append(dict(**a, predicted_wall_s=value, error_s=value-a['actual_wall_s']))
    task=run['already_elapsed_pre_execution_s']+sum(row['predicted_wall_s'] for row in result)
    return dict(**{k:v for k,v in run.items() if k!='rows'}, rows=result, fitted_overhead_per_target_s=overhead,
                predicted_task_s=task, task_error_s=task-run['actual_task_s'],
                measured_station_order=sorted((r['index'] for r in result),key=lambda i:result[i-1]['actual_wall_s']),
                predicted_station_order=sorted((r['index'] for r in result),key=lambda i:result[i-1]['predicted_wall_s']))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',nargs='+',help='CASE=PATH_TO_RUN')
    parser.add_argument('--pair',action='append',default=[],help='CASE=OLD_RUN=NEW_RUN')
    args=parser.parse_args()
    data=[]
    for spec in args.run:
        case,path=spec.split('=',1)
        data.append(read_run(Path(path),case))
    predictions=[predict(r,model_for(data,r['case'])) for r in data]
    comparison=[]
    for arg in args.pair:
        case,old,new=arg.split('=',2)
        a,b=[predict(read_run(Path(path),case),model_for(data,case)) for path in (old,new)]
        comparison.append(dict(case=case,old=a,new=b,
            observed_faster='old' if a['actual_task_s']<b['actual_task_s'] else 'new',
            predicted_faster='old' if a['predicted_task_s']<b['predicted_task_s'] else 'new',
            note='prediction at plan-ready; elapsed preparation included, not predicted'))
    print(json.dumps(dict(held_out=predictions,matched_route_comparison=comparison,
                          same_station_body_adjustment='not observed in fixed-height records; not estimated'),
                     indent=2))


if __name__=='__main__':
    main()
