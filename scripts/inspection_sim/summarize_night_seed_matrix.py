#!/usr/bin/env python3
"""汇总夜间固定路径和完整任务；只按预注册条件判断加测名额。"""
import argparse
from collections import Counter, defaultdict
from datetime import datetime
import json
from pathlib import Path

from summarize_multistation_ik import requests, tally


def read(path, default):
    if not path.is_file():
        return default
    content = path.read_text()
    return json.loads(content) if content.strip() else default


def fixed_pairs(path):
    rows = [json.loads(line) for line in (path/'results.jsonl').read_text().splitlines()]
    groups = {}
    matrix = {}
    for row in rows:
        label=f"{row['map']}-{'staged' if row['staged'] else 'baseline'}"
        group=groups.setdefault(label,dict(samples=0,path_pass=0,requests=0,failure_wait_ms=0.,
                                          fallback=0,arm_travel_rad=0.,path_planning_ms=0.))
        stats=tally(row['requests'])
        group['samples']+=1
        group['path_pass']+=row['qualified']
        group['requests']+=stats['requests']
        group['failure_wait_ms']+=stats['failure_wait_ms']
        group['path_planning_ms']+=row['path_wall_ms']
        if row['qualified']:
            group['fallback']+=row['selected'].get('seed_batch')==2
            group['arm_travel_rad']+=sum(abs(b-a) for before,after in zip(row['q_path'],row['q_path'][1:])
                                         for a,b in zip(before,after))
        matrix.setdefault(row['sample'],{})[label]=row['qualified']
    pairs={}
    for a,b in (('old-baseline','old-staged'),('new-baseline','new-staged'),
                ('old-baseline','new-baseline'),('old-staged','new-staged')):
        counts=Counter()
        for sample in matrix.values():
            if a not in sample or b not in sample:
                counts['incomplete']+=1
            elif sample[a] and sample[b]:
                counts['both']+=1
            elif sample[a]:
                counts['only_first']+=1
            elif sample[b]:
                counts['only_second']+=1
            else:
                counts['neither']+=1
        pairs[f'{a}/{b}']=dict(counts)
    return dict(arms=groups, pairs=pairs)


def detail(root):
    terminal=root/'night-terminal.tsv'
    evidence=root/'run'
    score=read(root/'score.json',{}) if terminal.exists() else {}
    summary=read(evidence/'summary.json',{}) if terminal.exists() else {}
    status='pending'
    dates={}
    if terminal.exists():
        status, start,end,exit_code,score_exit_code = terminal.read_text().strip().split('\t')
        dates=dict(start=start,end=end,test_exit=int(exit_code),score_exit=int(score_exit_code),
                   launcher_elapsed_s=(datetime.fromisoformat(end)-datetime.fromisoformat(start)).total_seconds())
    elif root.exists():
        status='incomplete'
    whole=summary.get('end_to_end_wall_s')
    exit_file=root/'exit_code'
    if dates and whole is not None and exit_file.is_file():
        # 脚本写退出码后才执行 ROS/Gazebo 清理；终态文件在评分后写完。
        # 启动是从整组墙钟与 summary 落盘反推，停机是含评分尾部的上界。
        start_unix=datetime.fromisoformat(dates['start']).timestamp()
        finish_unix=(evidence/'summary.json').stat().st_mtime
        dates.update(startup_estimate_s=max(0.,finish_unix-whole-start_unix),
                     cleanup_and_score_upper_s=max(0.,terminal.stat().st_mtime-exit_file.stat().st_mtime))
    rows=requests(evidence) if terminal.exists() else []
    statistics=tally(rows)
    events=[json.loads(line) for line in (evidence/'events.jsonl').read_text().splitlines()] if terminal.exists() and (evidence/'events.jsonl').is_file() else []
    drives=[]
    begin=None
    for e in events:
        if e['phase']=='base_drive_begin':
            begin=e['wall_time_s']
        elif e['phase']=='base_drive_end' and begin is not None:
            drives.append(e['wall_time_s']-begin);begin=None
    selected = [r for r in rows if r.get('selected')]
    staged_requests=defaultdict(list)
    for row in rows:
        if row.get('sent') and 'seed_batch' in row:
            staged_requests[row['view_candidate_id']].append(row)
    repeated_in_real_candidates=sum(len(g)-len({tuple(r['seed']) for r in g}) for g in staged_requests.values())
    rescued = {(r['stage'],r['station'],r['marker_id']) for r in selected if r.get('selected_seed_batch')==2}
    stations=summary.get('stations',[])
    selected_plan=read(evidence/'multistation_plan.json',{}) if terminal.exists() else {}
    committed_recoveries=[(station['index'], int(mid))
                          for station in selected_plan.get('stations', [])
                          for mid, view in station['arm_views'].items() if view.get('seed_batch')==2]
    confirmed_recoveries=[mid for mid in score.get('photos', [])
                          if read(evidence/f'id{mid}_confirmed_view.json',{}).get('seed_batch')==2]
    path_events=[e for e in events if e['phase']=='multistation_arm_path' and e['path_phase']=='execution']
    fresh_search_events=[e for e in path_events if '->confirmed_' in e['label'] or e['label'].endswith('_replanned')]
    topology_only_plan_s=sum(e['planning_and_audit_wall_s'] for e in path_events) - sum(
        e['planning_and_audit_wall_s'] for e in fresh_search_events)
    return dict(folder=str(root),status=status,**dates,
        score=score, requests=statistics['requests'], candidates=statistics['candidates'],
        failure_wait_s=statistics['failure_wait_ms']/1000., error_classes=statistics['response_classes'],
        departure_s=summary.get('task_planning_wall_s'), whole_s=summary.get('end_to_end_wall_s'),
        origin_scan_s=summary.get('origin_scan_metrics',{}).get('scan_wall_s'),
        examined_after_arrival_s=sum(r['wall_s']-r.get('base_leg_wall_s',0.) for r in stations),
        nav_actual_s=sum(drives),
        arm_execution_s=sum(e['wall_s'] for e in events if e['phase']=='multistation_arm_execution'),
        # 以下计入到站后的总段，不与其相加。
        arm_search_and_path_audit_s=sum(e['planning_and_audit_wall_s'] for e in path_events),
        arrival_fresh_view_reselection_with_path_audit_s=sum(e['planning_and_audit_wall_s'] for e in fresh_search_events),
        direct_arm_planning_and_audit_s=max(0.,topology_only_plan_s),
        initial_arrival_rgbd_s=sum(row.get('arrival_scan_wall_s',0.) for row in stations),
        capture_rgbd_window_s=sum(e['wall_s'] for e in events if e['phase']=='station_capture_window'),
        capture_recoveries=sum(e['phase']=='multistation_capture_retry' for e in events),
        fallback_rescued_target_stages=sorted(rescued),
        fallback_links_in_committed_plan=committed_recoveries,
        fallback_targets_with_accepted_photos=confirmed_recoveries,
        repeated_normalized_seed_requests_within_candidate=repeated_in_real_candidates,
        selected_rows_without_audited_path=sum(r.get('path_valid') is not True for r in selected),
        chosen_seed_rank=dict(Counter(r['seed_rank'] for r in selected)),
        selected_outbound_joint_travel_rad=sum(r.get('selected_outbound_joint_travel_rad',0.) for r in selected),
        ros_launch_and_cleanup_overhead_s=dates.get('launcher_elapsed_s',0)-summary.get('end_to_end_wall_s',0)
        if dates and summary.get('end_to_end_wall_s') else None)


def decide(rows):
    ready=all(v['status'] in ('passed','failed') for v in rows.values())
    if not ready:
        return dict(status='pending', selected=None)
    evaluations={}
    for map_name in ('old','new'):
        explanation=[]
        base_total=stage_total=0.
        successful_pairs=0
        for seed in (3103,3104):
            base,stage=(rows[f'dev-{seed}-{map_name}-{p}'] for p in ('base','staged'))
            if base['status']!='passed' or stage['status']!='passed':
                explanation.append(f'{seed}: full task or photo score did not pass for both variants')
                continue
            if stage['score']['actual_stations']>base['score']['actual_stations']:
                explanation.append(f'{seed}: extra station')
            if stage['selected_rows_without_audited_path'] or stage['repeated_normalized_seed_requests_within_candidate']:
                explanation.append(f'{seed}: missing path audit or repeated staged request')
            if not (stage['requests']<base['requests'] or stage['failure_wait_s']<base['failure_wait_s']):
                explanation.append(f'{seed}: neither requests nor failed waiting decreased')
            if stage['whole_s']>1.05*base['whole_s']:
                explanation.append(f'{seed}: overall time worsened beyond 5%')
            successful_pairs+=1
            base_total+=base['whole_s'];stage_total+=stage['whole_s']
        ratio=(base_total-stage_total)/base_total if successful_pairs==2 and base_total else None
        if ratio is None or ratio<.05:
            explanation.append('combined wall time improvement below 5% gate')
        evaluations[map_name]=dict(qualified=not explanation,reasons=explanation,
                                   successful_pairs=successful_pairs,
                                   combined_base_s=base_total if successful_pairs==2 else None,
                                   combined_staged_s=stage_total if successful_pairs==2 else None,improvement=ratio)
    qualified=[map_name for map_name in ('old','new') if evaluations[map_name]['qualified']]
    selected=min(qualified,key=lambda k:evaluations[k]['combined_staged_s']) if qualified else None
    return dict(status='decided',selected=selected,evaluations=evaluations)


def comparisons(rows):
    results = []
    for seed in (3103,3104):
        for variable, fixed, inputs in (
            ('strategy','old',('old-base','old-staged')),
            ('strategy','new',('new-base','new-staged')),
            ('map','base',('old-base','new-base')),
            ('map','staged',('old-staged','new-staged')),
        ):
            a,b=(rows[f'dev-{seed}-{label}'] for label in inputs)
            statuses=[a['status'],b['status']]
            if all(state=='passed' for state in statuses):
                pair_delta=dict(requests=b['requests']-a['requests'],
                                failed_wait_s=b['failure_wait_s']-a['failure_wait_s'],
                                wall_s=b['whole_s']-a['whole_s'],
                                stations=b['score']['actual_stations']-a['score']['actual_stations'])
            else:
                pair_delta=None
            results.append(dict(scenario=seed,changed=variable,held=fixed,compared=inputs,
                                statuses=statuses,second_minus_first=pair_delta))
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment',type=Path)
    args=parser.parse_args()
    rows={f'dev-{seed}-{label}-{pol}':detail(args.experiment/f'dev-{seed}-{label}-{pol}')
          for seed in (3103,3104) for label in ('old','new') for pol in ('base','staged')}
    fixed=args.experiment/'paired-paths-official'
    print(json.dumps(dict(fixed_paths=fixed_pairs(fixed) if (fixed/'summary.json').exists() else None,
                          runs=rows, comparisons=comparisons(rows), gate=decide(rows),
                          confirmation_and_holdouts={p.name:detail(p) for p in
                              sorted(args.experiment.glob('confirm-*')) if p.is_dir()}),indent=2))


if __name__=='__main__':
    main()
