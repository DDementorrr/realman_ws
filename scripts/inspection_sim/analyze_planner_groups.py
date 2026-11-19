#!/usr/bin/env python3
"""整理多组仿真与历史实机点位、规划行程，原始记录只读，不连接ROS或实机。

全部位置在base_link中，单位米；关节行程为六轴绝对变化之和，有限关节不折返。
场景真值只用于绘图对照，不输入选点或规划。历史实机缺高频反馈时不冒充实测积分。
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT=Path(__file__).resolve().parents[2]
PLANNERS={'RRTkConfigDefault':'RRT','RRTstarkConfigDefault':'RRT*','RRTConnectkConfigDefault':'RRTConnect'}

def load(p):return json.loads(p.read_text())
def save_csv(p,rows):
    if not rows:return
    with p.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader();w.writerows(rows)
def travel(q):return float(np.degrees(np.abs(np.diff(np.asarray(q),axis=0))).sum())

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=ROOT/'records/planner-groups-20261114/analysis')
    p.add_argument('--groups-root',type=Path,default=ROOT/'records/planner-groups-20261114')
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    font=Path.home()/'.local/share/fonts/rm65b_operator_panel/msyh.ttc'
    if font.exists():
        font_manager.fontManager.addfont(str(font));plt.rcParams['font.family']=font_manager.FontProperties(fname=str(font)).get_name()
    plt.rcParams['axes.unicode_minus']=False
    groups=[];rows=[];summaries=[]
    for seed,distance in [(20261112,.55),(20261115,.40),(20261116,.65)]:
        group=(ROOT/'records/planner-comparison-20261114' if seed==20261112 else a.groups_root/f'seed-{seed}')
        bench=group/('benchmark-final' if seed==20261112 else 'benchmark')
        inputs=load(bench/'benchmark_inputs.json');visual=Path(inputs['visual_run']);obs=load(visual/'observed_targets.json')
        truth={m['id']:np.array(m['center_base_m']) for m in load(group/'scene/truth_scoring_only.json')['markers']}
        samples=[]
        for g in inputs['goals']:
            c=g['candidate'];mid=g['id'];marker=np.array(obs[str(mid)]['T'])[:3,3];camera=np.array(c['camera'])
            samples.append((mid,marker,camera,truth[mid]))
            rows.append(dict(group=f'sim-{seed}',id=mid,selected_distance_m=c['distance_m'],
                measured_geometry_distance_m=float(np.linalg.norm(camera[:3,3]-marker)),
                **{f'marker_{axis}_m':float(marker[i]) for i,axis in enumerate('xyz')},
                **{f'camera_{axis}_m':float(camera[i,3]) for i,axis in enumerate('xyz')},
                tilt_deg=c['tilt_deg'],roll_deg=c['roll_deg'],joint_rad=json.dumps(g['q'])))
        groups.append((f'仿真 seed {seed}，偏好{distance:.2f}m',samples))
        for s in load(bench/'summary.json'):
            summaries.append(dict(group=f'sim-{seed}',preferred_distance_m=distance,repeats=inputs['repeats'],**s))
    for name in ['190613','202104']:
        folder=ROOT/f'records/hardware-inspection-20261113-{name}';route=load(folder/'route_progress.json')['route']
        # 实机URDF将内部光学TF交给相机驱动；直接采用当轮记录的完整安装TF。
        mount=np.array(load(folder/'target_snapshot.json')['T_Link6_camera']);samples=[]
        for item in route:
            c=item.get('candidate')
            if not c:continue
            marker=np.array(c['marker']);camera=np.array(c['target_Link6_matrix'])@mount
            samples.append((c['id'],marker,camera,None))
            rows.append(dict(group=f'hardware-{name}',id=c['id'],selected_distance_m=c['D'],
                measured_geometry_distance_m=float(np.linalg.norm(camera[:3,3]-marker)),
                **{f'marker_{axis}_m':float(marker[i]) for i,axis in enumerate('xyz')},
                **{f'camera_{axis}_m':float(camera[i,3]) for i,axis in enumerate('xyz')},
                tilt_deg=c['tilt_deg'],roll_deg=c['roll_deg'],joint_rad=json.dumps(item['goal_rad'])))
        groups.append((f'实机历史 {name}，已选拍摄目标',samples))
    save_csv(a.output/'target_camera_positions.csv',rows);save_csv(a.output/'planner_summary.csv',summaries)
    fig=plt.figure(figsize=(15,4.6*len(groups)))
    for index,(title,samples) in enumerate(groups):
        ax=fig.add_subplot(len(groups),2,index*2+1,projection='3d');front=fig.add_subplot(len(groups),2,index*2+2)
        for mid,m,c,truth in samples:
            v=c[:3,3];axis=c[:3,2]
            ax.scatter(*m,color='tab:red',marker='s');ax.text(*m,str(mid))
            ax.scatter(*v,color='tab:blue',marker='^');ax.text(*v,'C'+str(mid))
            ax.plot(*np.array([v,m]).T,color='gray',alpha=.5)
            ax.quiver(*v,*axis,length=.10,color='tab:blue')
            front.scatter(m[0],m[2],color='tab:red',marker='s');front.text(m[0],m[2],str(mid))
            front.scatter(v[0],v[2],color='tab:blue',marker='^');front.text(v[0],v[2],'C'+str(mid))
            front.plot([v[0],m[0]],[v[2],m[2]],color='gray',alpha=.5)
            if truth is not None:front.scatter(truth[0],truth[2],marker='+',color='black')
        ax.scatter(0,0,0,color='black');ax.set(xlabel='X / m',ylabel='Y / m',zlabel='Z / m',title=title)
        ax.set_xlim(-.5,.4);ax.set_ylim(-.9,.15);ax.set_zlim(0,1.05);ax.view_init(25,40)
        front.set(xlabel='X / m',ylabel='Z / m',title='正视投影：红方块=码心，蓝三角=相机，黑+=仿真真值')
        front.set_xlim(-.5,.4);front.set_ylim(.15,1.05);front.set_aspect('equal');front.grid(alpha=.3)
    fig.tight_layout();fig.savefig(a.output/'targets_and_views.png',dpi=145);plt.close(fig)
    folder=ROOT/'records/hardware-inspection-20261113-202104'
    events=[json.loads(l) for l in (folder/'events.jsonl').read_text().splitlines()]
    route=load(folder/'route_progress.json')['route'];breakdown=[]
    for item in route:
        q=np.asarray(item['path_rad']);label=item['label'];path=travel(q);direct=travel(q[[0,-1]])
        pi=next(i for i,e in enumerate(events) if e['event']=='segment_planned' and e['label']==label)
        end=next((i for i in range(pi+1,len(events)) if events[i]['event']=='segment_planned'),len(events));segment=events[pi:end]
        sent=[e for e in segment if e['event']=='movej_sent'];arrived=[e for e in segment if e['event']=='arrived']
        complete=len(sent)==len(arrived) and bool(sent)
        breakdown.append(dict(label=label,category='退让中间点' if 'standoff' in label or 'retreat' in label else '返回Home' if label.startswith('home') else '拍摄点',
            planned_path_deg=path,endpoint_lower_deg=direct,excess_deg=max(0,path-direct),movej_sent=len(sent),arrived_events=len(arrived),segment_completed=complete,
            execution_wall_s=arrived[-1]['wall_time']-sent[0]['wall_time'] if complete else None))
    save_csv(a.output/'hardware_202104_segments.csv',breakdown)
    fig,ax=plt.subplots(figsize=(13,5));x=np.arange(len(breakdown))
    ax.bar(x,[r['endpoint_lower_deg'] for r in breakdown],label='起终点关节差下界')
    ax.bar(x,[r['excess_deg'] for r in breakdown],bottom=[r['endpoint_lower_deg'] for r in breakdown],label='规划路径额外绕行')
    ax.set_xticks(x,[r['label'].replace('_approach_standoff','\n接近退让').replace('_retreat','\n离开退让') for r in breakdown],rotation=40,ha='right')
    ax.set(ylabel='六轴累计角度 / °',title='20:21 轮各段完整计划行程（含ID15未执行完的计划；不是实测积分）');ax.legend();fig.tight_layout();fig.savefig(a.output/'hardware_path_breakdown.png',dpi=150);plt.close(fig)
    lines=['# 多组视觉巡检点位与规划器对比','',
        '仿真点不是历史实机点表：借用历史墙的大致方位，在base_link的 y=-0.80 m、x∈[-0.30,0.30] m、z∈[0.35,0.95] m 的0.6×0.6 m区域随机放5个50 mm码，码间距>0.10 m。实际渲染RGB-D识别，再选视点；真值只作下图黑色加号对照。原组偏好0.55 m，新增两组分别0.40/0.65 m，均在当前0.4–0.7 m范围内。',
        '', '19:06旧配置偏好0.30 m，实际选距0.45/0.30/0.30/0.45 m；20:21改为0.40 m起步，已选拍摄点距离0.45/0.40/0.40 m，ID15在接近退让段超时。两轮都只有4个目标ID0/2/8/15，不能把此前5码随机场景称为原实机复现。历史位置使用当轮选点记录及target_snapshot.json中完整相机安装TF绘制，存在标定/识别误差。',
        '', '![点位与相机](targets_and_views.png)', '',
        '三组各自共用同一模型、Home、冻结的视觉视点关节解、碰撞场景、1 s预算和15%仿真时间参数化。每码Home往返10段；第一组5重复，新增组各3重复，按组呈现。OMPL随机流未固定，每重复轮换算法顺序并保存轨迹。仅模型自碰撞，墙只参与Gazebo渲染，未向MoveIt导入墙/现场点云；这些不是带墙约束的历史失败段重放。', '',
        '| 场景seed / 偏好 | 算法 | 完整路线 | 成功段 | 规划p50 / p95(s) | 完整路线计划角度(°) | 仿真实际角度(°) | 仿真实际执行(s) |',
        '|---|---|---:|---:|---:|---:|---:|---:|']
    for s in summaries:
        f=lambda v:'—' if v is None else f'{v:.2f}'
        lines.append(f"|{s['group'][4:]} / {s['preferred_distance_m']:.2f}m|{PLANNERS[s['planner']]}|{s['complete_routes']}/{s['repeats']}|{s['successful_segments']}/{s['segments']}|{s['median_planning_s']:.3f} / {s['p95_planning_s']:.3f}|{f(s['median_route_deg'])}|{f(s['actual_route_deg']) if s['executed_segments'] else '未执行'}|{f(s['execution_wall_s']) if s['executed_segments'] else '未执行'}|")
    standoff=[r for r in breakdown if r['category']=='退让中间点'];total=sum(r['planned_path_deg'] for r in breakdown)
    lines+=['', '各算法执行首个完整规划成功重复，不挑最短单次。20261116的RRT*没有完整路线，未执行，不能将部分成功段当完整路线。新增两组视觉任务各5/5选点、运动、采集完成；三组15个目标均纳入，未以删失败目标提高成绩。',
        '', '在成功的Home往返路线中，算法之间计划行程差<0.01°，实际反馈行程差<0.02°，不足以解释现场大回环。RRTConnect保持默认，依据是三组中规划耗时更低且完整路线稳定；没有证据支持其比另两种算法显著缩短当前固定端点路线。', '',
        '## 20:21 大行程与退出原因', '', '![路径拆分](hardware_path_breakdown.png)', '',
        f"完整计划共{total:.2f}°，其中接近/离开退让中间点合计{sum(r['planned_path_deg'] for r in standoff):.2f}°（{100*sum(r['planned_path_deg'] for r in standoff)/total:.1f}%），这些段的端点差下界{sum(r['endpoint_lower_deg'] for r in standoff):.2f}°、额外绕行{sum(r['excess_deg'] for r in standoff):.2f}°。ID15计划未执行完，上述占比只描述计划结构，不是实际完成行程占比。", '',
        'ID8到拍摄点约746.56°，等于该段起终点关节差，未发生规划器额外绕行。附近笛卡尔目标可以落入差异很大的IK关节分支，退让点单独求解又引入额外端点，因此此段更换路径规划算法不能消除开销。', '',
        'ID15接近退让段1587.28°，而端点差333.74°，额外绕行1253.54°，约为端点差4.76倍。这是实质路径绕行；当时启用了墙面半空间限制，尚无同一历史段有/无约束重放，不能进一步定量拆成“RRTConnect本身”与“墙约束”各占多少，也不能断言规则几何上必然冲突。', '',
        '实际退出发生在ID15接近退让段最后一条MoveJ：前一目标到该指令J1约307.8°、J4约237.5°；ACK存在，但90 s内未读回到位，随后异常回Home成功。ID0/2/8已经拍照，ID15未拍照。日志不能确认超时是控制器折返、现场干涉或反馈异常，不称其IK不可达。', '',
        '综合证据，主要应先减少退让规则引入的中间关节解与分支大切换；同时确有一个受旧约束影响的绕行段需要处理。现代码已删除假定平面限制/退让叠加，保留0.4–0.7 m拍摄视点，目标间明确经Home，不宣称Home路线全局最短。后续若减少Home往返，需在保持碰撞有效的前提下比较关节分支与总行程。', '',
        '## 重复运行', '', '```bash', 'source scripts/source_sim_env.sh', 'bash scripts/inspection_sim/run_planner_groups.sh records/planner-groups-rerun',
        '# 本报告分析已有记录，不启动仿真或实机；输出目录须新建', '.venv-reachability/bin/python scripts/inspection_sim/analyze_planner_groups.py --groups-root records/planner-groups-rerun --output records/planner-groups-analysis-rerun', '```', '',
        '原始证据：每组benchmark下的benchmark_inputs.json、plans.csv、execution.csv、feedback_*.json、trajectory_*.json；视觉选点失败/成功信息在visual/comparison.csv与summary.json。本目录CSV保留点位、相机位置、算法统计及实机逐段计划分解。']
    (a.output/'README.md').write_text('\n'.join(lines)+'\n')
    print(a.output)

if __name__=='__main__':main()
