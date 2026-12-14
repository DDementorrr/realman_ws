#!/usr/bin/env python3
"""离线比较同一视觉任务的 OMPL 规划器，执行仅允许仿真域86。

输入是同一轮 RGB-D 检出的视点解，不读场景真值。每码 Home 往返，
同一关节目标、时间预算、模型和碰撞场景；有限关节行程不作2π折返。
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import time
import numpy as np
import rclpy
from rosidl_runtime_py.convert import message_to_ordereddict
from recorded_depth import add_depth_recording_argument, finish_depth_recording
from run_inspection import Inspection, ROOT, plain, NAMES

PLANNERS=['RRTkConfigDefault','RRTstarkConfigDefault','RRTConnectkConfigDefault']

def travel(q):
    q=np.asarray(q)
    return float(np.degrees(np.abs(np.diff(q,axis=0))).sum()) if len(q)>1 else 0.

def write_csv(path,rows):
    if not rows:return
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader();w.writerows(rows)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--visual-run',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--repeats',type=int,default=5)
    p.add_argument('--planning-time',type=float,default=1.)
    p.add_argument('--speed-percent',type=int,default=15)
    p.add_argument('--execute',action='store_true',help='仅执行Gazebo仿真')
    add_depth_recording_argument(p)
    args=p.parse_args();args.modes=['legacy_movej'];args.planner_id=PLANNERS[0]
    rclpy.init();app=None
    try:
        app=Inspection(args);app.mode='planner_benchmark'
        app.spin(1.)
        sources=sorted((args.visual_run/'legacy_movej').glob('id*_candidate.json'))
        goals=[]
        for f in sources:
            d=json.loads(f.read_text());q=np.asarray(d['q']);c=d['candidate']
            if not .4-1e-9<=c['distance_m']<=.7+1e-9:raise ValueError('输入视点不在0.4至0.7米')
            mid=int(f.stem.split('_')[0][2:]);goals.append((mid,q,c))
        if not goals:raise RuntimeError('本组无成功选出的视觉目标，不能进行规划器比较')
        segments=[]
        for mid,q,c in goals:segments += [(f'id_{mid}',app.home,q),(f'home_after_id_{mid}',q,app.home)]
        provenance=dict(visual_run=str(args.visual_run.resolve()),model_sha256=hashlib.sha256(__import__('xml.etree.ElementTree',fromlist=['tostring']).tostring(app.robot_xml)).hexdigest(),
            goals=[dict(id=m,q=q,candidate=c) for m,q,c in goals],home=app.home,
            planners=PLANNERS,repeats=args.repeats,planning_time=args.planning_time,speed_percent=args.speed_percent,
            randomization='OMPL进程随机流；每轮轮换算法顺序，保存实际轨迹；不声称固定随机种子',
            scene='仅模型自碰撞；无虚构墙面，无环境点云避障验收',route='每码Home往返')
        (app.out/'benchmark_inputs.json').write_text(json.dumps(provenance,default=plain,indent=2))
        rows=[];trajectories={};execution=[]
        for rep in range(args.repeats):
            for planner in PLANNERS[rep%3:]+PLANNERS[:rep%3]:
                args.planner_id=planner
                for index,(label,start,goal) in enumerate(segments):
                    t=time.monotonic();tr=app.plan(start,app.joints_goal(goal),args.planning_time)
                    row=dict(repeat=rep,planner=planner,segment=label,success=tr is not None,planning_wall_s=time.monotonic()-t)
                    if tr:
                        qs=app.trajectory_q(tr);last=tr.joint_trajectory.points[-1].time_from_start
                        row.update(path_deg=travel(np.vstack([start,qs])),direct_deg=travel([start,goal]),waypoints=len(qs),duration_s=last.sec+last.nanosec*1e-9)
                        trajectories[rep,planner,index]=tr
                        (app.out/f'trajectory_{rep}_{planner}_{index}.json').write_text(json.dumps(message_to_ordereddict(tr)))
                    rows.append(row);write_csv(app.out/'plans.csv',rows)
                print(json.dumps(dict(repeat=rep,planner=planner,segments=sum(r['success'] for r in rows if r['repeat']==rep and r['planner']==planner))),flush=True)
        if args.execute:
            # 每种算法执行首个完整规划路线，不挑选最短单次结果；记录实际关节反馈行程。
            app.transit(app.home)
            for planner in PLANNERS:
                args.planner_id=planner
                complete_reps=[rep for rep in range(args.repeats) if all((rep,planner,index) in trajectories for index in range(len(segments)))]
                if not complete_reps:
                    execution.append(dict(planner=planner,success=False,reason='没有完整规划成功的重复，跳过整程执行'))
                    write_csv(app.out/'execution.csv',execution)
                    continue
                execution_rep=complete_reps[0]
                for index,(label,start,goal) in enumerate(segments):
                    row=dict(planner=planner,repeat=execution_rep,segment=label,success=False)
                    tr=trajectories.get((execution_rep,planner,index))
                    if tr is None:row['reason']='首轮规划未解出';execution.append(row);break
                    app.feedback_log=[];app.record_feedback=True
                    t=time.monotonic();sim_t=app.node.get_clock().now().nanoseconds*1e-9
                    try:
                        app.run_trajectory(tr);row['success']=True
                    except Exception as exc:row['reason']=repr(exc)
                    finally:app.record_feedback=False
                    row.update(execution_wall_s=time.monotonic()-t,execution_sim_s=app.node.get_clock().now().nanoseconds*1e-9-sim_t,
                        actual_path_deg=travel([start,*[q for stamp,q in app.feedback_log]]),feedback_samples=len(app.feedback_log))
                    execution.append(row)
                    (app.out/f'feedback_{planner}_{index}.json').write_text(json.dumps(app.feedback_log,default=plain))
                    if label.startswith('id_') and row['success']:
                        observed,frame=app.observe();app.save_frame(app.out/f'{planner}_{label}_photo',frame,observed.get(int(label[3:])))
                    write_csv(app.out/'execution.csv',execution)
                    print(json.dumps(row),flush=True)
                    if not row['success']:break
                if np.max(np.abs(app.q()-app.home))>.008:app.transit(app.home)
        summaries=[]
        for planner in PLANNERS:
            rs=[r for r in rows if r['planner']==planner];totals=[]
            for rep in range(args.repeats):
                group=[r for r in rs if r['repeat']==rep]
                if all(r['success'] for r in group):totals.append(sum(r['path_deg'] for r in group))
            ex=[r for r in execution if r['planner']==planner]
            summaries.append(dict(planner=planner,successful_segments=sum(r['success'] for r in rs),segments=len(rs),complete_routes=len(totals),
                median_route_deg=float(np.median(totals)) if totals else None,
                median_planning_s=float(np.median([r['planning_wall_s'] for r in rs])),
                p95_planning_s=float(np.percentile([r['planning_wall_s'] for r in rs],95)),
                median_route_duration_s=float(np.median([sum(r['duration_s'] for r in rs if r['repeat']==rep) for rep in range(args.repeats) if len([x for x in rs if x['repeat']==rep])==len(segments) and all(x['success'] for x in rs if x['repeat']==rep)])) if totals else None,
                executed_segments=sum(r['success'] for r in ex),execution_wall_s=sum(r.get('execution_wall_s',0) for r in ex),actual_route_deg=sum(r.get('actual_path_deg',0) for r in ex)))
        write_csv(app.out/'summary.csv',summaries)
        (app.out/'summary.json').write_text(json.dumps(summaries,indent=2))
        if args.execute:
            successful = len(execution) == len(segments)*len(PLANNERS) and all(row['success'] for row in execution)
            finish_depth_recording(app.out, args.depth_recording, successful)
    finally:
        if app:app.node.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':main()
