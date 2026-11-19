#!/usr/bin/env python3
"""Summarize paired random-pose simulation runs; no ROS/hardware dependencies."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

MODES = ('native_pose','current_seed_kdl','ordinary_prior_kdl','rm4d_prior_kdl')
LABELS = ('Native pose','Current KDL','Ordinary + KDL','RM4D + KDL')

def save_csv(path, rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def stats(rows,budget_seconds):
    passed=[r for r in rows if r['path_pass']]
    return dict(trials=len(rows),path_pass=len(passed),
        strict_budget_path_pass=sum(r['path_pass'] and r['solve_ms']<=1000*budget_seconds for r in rows),
        late_path_pass=sum(r['path_pass'] and r['solve_ms']>1000*budget_seconds for r in rows),
        p50_ms=float(np.percentile([r['solve_ms'] for r in rows],50)),
        p95_ms=float(np.percentile([r['solve_ms'] for r in rows],95)),
        mean_ik_calls=None if rows[0]['mode']=='native_pose' else float(np.mean([r['ik_calls'] for r in rows])),
        mean_planning_calls=float(np.mean([r['planning_calls'] for r in rows])),
        mean_map_candidates=float(np.mean([r['map_candidates'] for r in rows])),
        planned_duration_p50_s=float(np.median([r['trajectory_duration_s'] for r in passed])) if passed else None,
        joint_path_p50_rad=float(np.median([r['joint_path_length_rad'] for r in passed])) if passed else None,
        overrun_count=sum(r['budget_overrun'] for r in rows))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--empty',type=Path,required=True);p.add_argument('--box',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    aggregate=[];paired=[];unresolved=[];byenv={};case_data={};hashes={}
    for environment,folder in [('empty',a.empty),('box',a.box)]:
        rows=json.loads((folder/'records.json').read_text());byenv[environment]=rows
        cases=json.loads((folder/'cases.json').read_text());case_data[environment]=cases
        summary=json.loads((folder/'summary.json').read_text())
        for mode in MODES:
            selected=[r for r in rows if r['mode']==mode and not r['execution_trial']]
            for family in ['all',*sorted({r['source'] for r in selected})]:
                subset=selected if family=='all' else [r for r in selected if r['source']==family]
                aggregate.append(dict(environment=environment,mode=mode,family=family,**stats(subset,summary['budget_seconds'])))
        current={(r['case_id'],r['repeat']):r for r in rows if r['mode']=='current_seed_kdl'}
        for row in rows:
            if row['mode']=='current_seed_kdl':continue
            baseline=current[row['case_id'],row['repeat']]
            paired.append(dict(environment=environment,case_id=row['case_id'],repeat=row['repeat'],
                family=row['source'],mode=row['mode'],current_pass=baseline['path_pass'],method_pass=row['path_pass'],
                delta_solve_ms=row['solve_ms']-baseline['solve_ms'],
                delta_planned_duration_s=(row.get('trajectory_duration_s',float('nan'))-baseline.get('trajectory_duration_s',float('nan'))),
                delta_ik_calls=None if row['ik_calls'] is None else row['ik_calls']-baseline['ik_calls']))
            if not row['path_pass']:unresolved.append(dict(environment=environment,**row))
        hashes[environment]={}
        for name in ['summary.json','per_trial.csv','cases.json','scoring_witnesses.json']:
            source=folder/name;destination=a.output/environment/name;destination.parent.mkdir(exist_ok=True)
            shutil.copy2(source,destination);hashes[environment][name]=hashlib.sha256(source.read_bytes()).hexdigest()
        hashes[environment]['records.json']=hashlib.sha256((folder/'records.json').read_bytes()).hexdigest()
        hashes[environment]['trajectories.json']=hashlib.sha256((folder/'trajectories.json').read_bytes()).hexdigest()
    save_csv(a.output/'aggregate.csv',aggregate);save_csv(a.output/'paired.csv',paired)
    (a.output/'unresolved.json').write_text(json.dumps(unresolved,indent=2)+'\n')
    (a.output/'hashes.json').write_text(json.dumps(hashes,indent=2)+'\n')
    fig,axes=plt.subplots(1,2,figsize=(12,4.5))
    for ax,environment in zip(axes,byenv):
        group=[r for r in aggregate if r['environment']==environment and r['family']=='all']
        x=np.arange(4)
        ax.bar(x-.16,[r['p50_ms'] for r in group],.32,label='p50')
        ax.bar(x+.16,[r['p95_ms'] for r in group],.32,label='p95')
        ax.set_xticks(x,LABELS,rotation=22,ha='right');ax.set_ylabel('Solve + strict path audit (ms)')
        ax.set_title(f'{environment}: 90 targets x 3 repeats');ax.grid(axis='y',alpha=.2);ax.legend()
    fig.tight_layout();fig.savefig(a.output/'comparison.png',dpi=160);plt.close(fig)
    fig=plt.figure(figsize=(12,5))
    for i,(environment,cases) in enumerate(case_data.items()):
        ax=fig.add_subplot(1,2,i+1,projection='3d')
        xyz=np.array([c['target_pose_xyzw'][:3] for c in cases['cases']])
        for group,label,color in [(0,'Uniform joints','#440154'),(1,'J1 boundary','#21918c'),(2,'J5 near zero','#d7b700')]:
            subset=xyz[np.arange(len(xyz))%3==group]
            ax.scatter(*subset.T,c=color,s=12,label=label)
        ax.legend(fontsize=7,loc='upper left')
        if environment=='box':
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            lo=np.array([.23,-.15,.05]);hi=np.array([.37,.15,.45])
            v=np.array([[x,y,z] for x in [lo[0],hi[0]] for y in [lo[1],hi[1]] for z in [lo[2],hi[2]]])
            faces=[[v[j] for j in ids] for ids in [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]]
            ax.add_collection3d(Poly3DCollection(faces,alpha=.2,facecolor='red'))
        ax.set(xlabel='base x (m)',ylabel='base y (m)',zlabel='base z (m)',title=environment+' target positions (6D tested)')
    fig.tight_layout();fig.savefig(a.output/'targets.png',dpi=160);plt.close(fig)
    print(json.dumps([r for r in aggregate if r['family']=='all'],indent=2))

if __name__=='__main__':main()
