#!/usr/bin/env python3
"""在一个已有视觉计划上重查现行顺序与按轨迹时长贪心的顺序，不执行。"""
import argparse
import json
import os
from pathlib import Path
import time

def check_order_edge(app, views, start, goal, target):
    """对固定站、固定高度和候选构型重查真正相邻的一段。"""
    import numpy as np
    from inspection_core.view_search import view_joint_metrics
    from run_inspection import LIMITS
    from simulation_profile import VIEW_JOINT_GATES

    tick=time.monotonic()
    result=dict(accepted=False, start=start, goal=goal, target=target)
    if target is not None:
        tier=views[target]['degradation_stage']
        _, _, outside_gate = view_joint_metrics(goal, start, VIEW_JOINT_GATES[tier], joint_limits=LIMITS)
        if outside_gate:
            return dict(result, reason='view_degradation_limit', wall_s=time.monotonic()-tick)
    trajectory=app.plan(start,app.joints_goal(goal),5.)
    qs=None if trajectory is None else app.trajectory_q(trajectory)
    good=qs is not None and np.max(np.abs(qs[0]-start))<=.015 and app.audit(np.vstack([start,qs]))
    if not good:
        return dict(result, reason='planning_or_path_audit', wall_s=time.monotonic()-tick)
    last=trajectory.joint_trajectory.points[-1].time_from_start
    return dict(result, accepted=True, duration_s=last.sec+last.nanosec/1e9, q_path=qs,
                joint_travel_rad=float(np.abs(np.diff(qs,axis=0)).sum()), wall_s=time.monotonic()-tick)


def order_live_plan(app, stations):
    """只改站内目标顺序；在线到站后仍按实测关节和 RGB-D 重选/重查。"""
    import numpy as np
    from inspection_core.station_order import route

    reordered=[]
    evidence=[]
    for station in stations:
        index=station['index']
        app.sync_scene(station['pose'],station['height_hint_m'])
        views={int(mid):view for mid,view in station['arm_views'].items()}
        goals={mid:np.asarray(view['q']) for mid,view in views.items()}
        home=np.asarray(station['transport_q'])

        def edge(start, goal, target):
            result=check_order_edge(app,views,start,goal,target)
            app.event('time_order_arm_edge',station=index,**result)
            return result if result['accepted'] else None

        candidate=route(station['target_order'],home,goals,edge,time_first=True)
        evidence.append(dict(station=index, baseline_order=station['target_order'],
                             nominal_baseline_arm_s=sum(s['duration_s'] for s in station['arm_segments']),
                             retained_height_m=station['height_hint_m'], base_path=station['base_path'],
                             time_first=candidate))
        app.write('time_order_plan_comparison.json',evidence)
        if not candidate['accepted']:
            raise RuntimeError(f'time_order_no_continuous_route:{index}')
        updated_views=dict(views)
        segments=[]
        for segment in candidate['arm_segments']:
            target=segment['to']
            label=f"station{index}:{segment['from']}->{target}"
            segments.append(dict(segment,label=label,start_q=segment['start'],path_phase='planning',
                                 planning_and_audit_wall_s=segment['wall_s']))
            if target != 'transport':
                updated_views[target]=dict(views[target],arm_outbound=segment['q_path'],
                    joint_delta_rad=float(np.max(np.abs(segment['goal']-segment['start']))))
        reordered.append(dict(station,arm_views=updated_views,target_order=candidate['order'],arm_segments=segments))
    return reordered


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('station_plan',type=Path)
    parser.add_argument('collision_map',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    if os.environ.get('REALMAN_ENV_PROFILE')!='simulation' or os.environ.get('ROS_DOMAIN_ID')!='86':
        raise RuntimeError('MoveIt-only simulation domain 86 required')
    import numpy as np
    import rclpy
    from mobile_geometry import CollisionMap
    from run_inspection import Inspection, plain
    from run_mobile_inspection import MobileInspection
    from replay_ordering_decision_requests import Replay
    from simulation_profile import VIEW_SEARCH
    from types import SimpleNamespace
    from audit_station_cost import base_reference_duration

    class OrderReplay(Replay,MobileInspection):
        plan=Inspection.plan
        valid=Inspection.valid
        audit=Inspection.audit

        def call(self,client,request,timeout=10.):
            return Inspection.call(self,self.clients[client] if isinstance(client,str) else client,request,timeout)

    plan = json.loads(args.station_plan.read_text())
    args.output.mkdir(parents=True)
    rclpy.init()
    app=None
    try:
        app=OrderReplay()
        app.base=None
        app.world=CollisionMap(json.loads(args.collision_map.read_text())['boxes'], .15)
        app.args=SimpleNamespace(planner_id=app.planner_id,speed_percent=40)
        app.reset_stats()
        result=[]
        with (args.output/'edges.jsonl').open('x') as events:
            for k, station in enumerate(plan['stations']):
                app.sync_scene(np.array(station['pose']),station['height_hint_m'])
                views={int(mid):view for mid,view in station['arm_views'].items()}
                goals={mid:np.array(view['q']) for mid,view in views.items()}
                home=np.array(station['transport_q'])
                modes=['baseline','time_first'] if k%2==0 else ['time_first','baseline']
                row=dict(station=station['index'],base_path=station['base_path'],
                         predicted_base_s=base_reference_duration(station['base_path']),
                         retained_height_m=station['height_hint_m'])
                for mode in modes:
                    def edge(start, goal, target):
                        checked=check_order_edge(app,views,start,goal,target)
                        events.write(json.dumps(dict(checked,station=station['index'],mode=mode),default=plain)+'\n')
                        events.flush()
                        return checked if checked['accepted'] else None
                    row[mode]=route(station['target_order'],home,goals,edge,time_first=mode=='time_first')
                result.append(row)
                print(f"station {k+1}: {row['baseline']['order']} -> {row['time_first']['order']}",flush=True)
        value=dict(view_search=VIEW_SEARCH, model=app.model_sha256,
                   source=str(args.station_plan),collision_map=str(args.collision_map),
                   stations=result,scope='fixed visual joint targets, continuous paths; no execution',
                   different=any(s['baseline']['order']!=s['time_first']['order'] for s in result),
                   audited=bool(result) and all(s['baseline']['accepted'] and s['time_first']['accepted'] for s in result))
        (args.output/'summary.json').write_text(json.dumps(value,default=plain,indent=2)+'\n')
    finally:
        if app is not None:
            app.node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
