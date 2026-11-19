#!/usr/bin/env python3
"""独立后处理与绘图；照片评分不参与作业流程，真值仅在此用于评分。"""
import argparse
import csv
import json
from pathlib import Path
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--truth',type=Path,required=True)
    a=p.parse_args();run=a.run
    truth=json.loads(a.truth.read_text())
    observed=json.loads((run/'observed_targets.json').read_text())
    events=[json.loads(s) for s in (run/'events.jsonl').read_text().splitlines()]
    rows=list(csv.DictReader((run/'comparison.csv').open()))
    modes=list(dict.fromkeys(r['mode'] for r in rows))
    checks=[];positions=[]
    for t in truth['markers']:
        mid=str(t['id'])
        if mid not in observed:
            positions.append(dict(id=t['id'],detected=False));continue
        o=observed[mid];T=np.array(o['T'])
        positions.append(dict(id=t['id'],detected=True,
            position_error_m=float(np.linalg.norm(T[:3,3]-t['center_base_m'])),
            normal_error_deg=float(np.rad2deg(np.arccos(np.clip(T[:3,2]@t['normal_base'],-1,1))))))
    for mode in modes:
        for mid in observed:
            seq=[e['phase'] for e in events if e['mode']==mode and e['id']==int(mid)]
            row=next((r for r in rows if r['mode']==mode and r['id']==mid),None)
            if row is None:
                checks.append(dict(mode=mode,id=int(mid),passed=False,reason='missing_target_result'));continue
            success=row.get('capture_saved',row.get('photo_pass'))=='True'
            order=['target_selected','candidate_ready','executing','arrived','photo_saved']
            stage_indices=[seq.index(s) if s in seq else -1 for s in order]
            passed=success and all(v>=0 for v in stage_indices) and stage_indices==sorted(stage_indices)
            # 这是本评估器的独立严格评分，不代表实际作业是否完成，也不阻断采集。
            f=run/mode/f'id{mid}_photo.json'
            if passed:
                photo=json.loads(f.read_text());o=photo.get('observation') or {}
                passed=(o.get('id')==int(mid) and o.get('center_error_px',1e9)<=3. and
                    abs(photo['stamp_s']-o['stamp_s'])<.001 and
                    abs(photo['stamp_s']-photo.get('joint_stamp_s',photo['stamp_s']))<=.1 and
                    float(row['actual_position_error_m'])<=.001 and
                    float(row['actual_angle_error_rad'])<=np.deg2rad(.5))
            checks.append(dict(mode=mode,id=int(mid),passed=bool(passed),reason=row['reason']))
    score=dict(truth_used_only_after_run=True,observed_ids=sorted(map(int,observed)),
        truth_ids=sorted(t['id'] for t in truth['markers']),position_scores=positions,
        all_discovered=len(observed)==len(truth['markers']) and all(t['detected'] for t in positions),
        checks=checks,all_task_photos_pass=all(c['passed'] for c in checks))
    (run/'acceptance.json').write_text(json.dumps(score,indent=2)+'\n')
    summaries={}
    for mode in modes:
        rr=[r for r in rows if r['mode']==mode]
        stats={}
        for k in ('total_ms','initial_search_ms','map_ms','ik_ms','planning_ms','execution_ms',
                  'candidate_count','map_queries','map_hits','ik_calls','planning_calls'):
            values=[float(r[k]) for r in rr if r.get(k)]
            if values: stats[k]=dict(p50=float(np.percentile(values,50)),p95=float(np.percentile(values,95)),sum=float(np.sum(values)))
        summaries[mode]=dict(targets=len(rr),captures_saved=sum(r.get('capture_saved',r.get('photo_pass'))=='True' for r in rr),stats=stats)
    (run/'comparison_summary.json').write_text(json.dumps(summaries,indent=2)+'\n')
    fig,axes=plt.subplots(1,3,figsize=(15,4))
    for i,k in enumerate(('initial_search_ms','total_ms','candidate_count')):
        for x,mode in enumerate(modes):
            vals=[float(r[k]) for r in rows if r['mode']==mode and r.get(k)]
            if vals:
                scale=1000 if k.endswith('_ms') else 1
                axes[i].scatter([x]*len(vals),np.array(vals)/scale,alpha=.6)
                axes[i].bar(x,np.median(vals)/scale,alpha=.25)
        axes[i].set_xticks(range(len(modes)),[m.replace('_','\n') for m in modes],fontsize=8)
        axes[i].set_title(k.replace('_ms',' (s)').replace('_',' '));axes[i].grid(axis='y',alpha=.2)
    fig.suptitle('Live RGB-D random-wall inspection: paired simulation smoke test')
    fig.tight_layout();fig.savefig(run/'comparison.png',dpi=160);plt.close(fig)
    images=[run/'home_start_aruco.png']+[run/m/f'id{mid}_photo_aruco.png' for m in modes[:1] for mid in sorted(observed,key=int)]
    # 兼容旧目录中尚未拆分文件类型的标注照片。
    images=[f if f.exists() else f.with_name(f.name.replace('_aruco.png','.png')) for f in images]
    tiles=[]
    for path in images:
        if not path.exists(): continue
        img=cv2.imread(str(path));img=cv2.resize(img,(480,360))
        cv2.rectangle(img,(0,0),(480,28),(245,245,245),-1)
        cv2.putText(img,path.stem,(8,20),cv2.FONT_HERSHEY_SIMPLEX,.5,(20,20,20),1)
        tiles.append(img)
    while len(tiles)%3: tiles.append(np.full((360,480,3),245,np.uint8))
    if tiles: cv2.imwrite(str(run/'photos_montage.png'),np.vstack([np.hstack(tiles[i:i+3]) for i in range(0,len(tiles),3)]))
    print(json.dumps(dict(all_discovered=score['all_discovered'],all_task_photos_pass=score['all_task_photos_pass'],
        modes={m:dict(targets=s['targets'],captures_saved=s['captures_saved']) for m,s in summaries.items()}),indent=2))
    if not score['all_discovered'] or not score['all_task_photos_pass']: raise SystemExit(2)


if __name__=='__main__': main()
