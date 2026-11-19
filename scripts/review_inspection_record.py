#!/usr/bin/env python3
"""离线补图与作业报告，输入历史RGB/原始深度/内参/日志，原件只读。

不输出照片合规结论；标注为离线重识别，不补写当时不存在的实时观测。
关节行程按有限关节计算，不作2π折返；精确规划RPC耗时缺失时标为区间上界。
"""
import argparse,csv,hashlib,json,sys
from pathlib import Path
from datetime import datetime
from zoneinfo import ZoneInfo
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/inspection_pkg'))
from inspection_pkg.capture_artifacts import save_capture_images


def dump(path,data):path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
def degrees_path(q):return float(np.degrees(np.abs(np.diff(np.asarray(q),axis=0))).sum())
def write_csv(path,rows):
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader();w.writerows(rows)

def draw_gallery(output,captures):
    """只重绘派生总览，字体从工程已有的中文字体文件加载。"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font_path=Path.home()/'.local/share/fonts/rm65b_operator_panel/msyh.ttc'
    if font_path.exists():
        font_manager.fontManager.addfont(str(font_path))
        plt.rcParams['font.family']=font_manager.FontProperties(fname=str(font_path)).get_name()
    plt.rcParams['axes.unicode_minus']=False
    fig,axes=plt.subplots(len(captures),2,figsize=(12,3.5*len(captures)),squeeze=False)
    for row,cap in zip(axes,captures):
        for ax,key,title in zip(row,['aruco','depth'],['RGB离线标注','深度伪彩 0.25–3.00 m；无效值黑色']):
            im=cv2.imread(str(output/cap['files'][key]));ax.imshow(cv2.cvtColor(im,cv2.COLOR_BGR2RGB));ax.axis('off');ax.set_title(cap['stem']+' / '+title)
    fig.tight_layout();fig.savefig(output/'workflow_gallery.jpg',dpi=110);plt.close(fig)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--refresh-gallery',action='store_true',help='仅重绘已有派生目录的总览，不改写原始记录');a=p.parse_args()
    if a.refresh_gallery:
        manifest=json.loads((a.output/'manifest.json').read_text())
        if Path(manifest['source_run']).resolve()!=a.run.resolve():raise ValueError('原始记录与派生目录不对应')
        draw_gallery(a.output,manifest['captures'])
        return
    a.output.mkdir(parents=True,exist_ok=False)
    hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in a.run.iterdir() if f.is_file()}
    events=[json.loads(l) for l in (a.run/'events.jsonl').read_text().splitlines()]
    route=json.loads((a.run/'route_progress.json').read_text())['route']
    stages=[];captures=[]
    for index,item in enumerate(route):
        label=item['label'];planned=next(i for i,e in enumerate(events) if e['event']=='segment_planned' and e['label']==label)
        end=next((i for i in range(planned+1,len(events)) if events[i]['event']=='segment_planned'),len(events))
        group=events[planned:end];sends=[e for e in group if e['event']=='movej_sent'];arr=[e for e in group if e['event']=='arrived']
        bound=events[planned]['wall_time']-events[planned-1]['wall_time']
        q=np.asarray(item['path_rad']);delta=np.degrees(q[-1]-q[0]);cand=item.get('candidate',{})
        selection=next((e['wall_time'] for e in reversed(events[:planned]) if e['event']=='selecting_view'),None)
        row=dict(label=label,planning_interval_upper_s=bound,planning_interval_start_event=events[planned-1]['event'],
            selection_and_planning_upper_s=events[planned]['wall_time']-selection if 'target_id' in item and selection else None,
            execution_s=arr[-1]['wall_time']-sends[0]['wall_time'] if sends and arr else None,
            movej_commands=len(sends),planned_path_deg=degrees_path(q),endpoint_delta_sum_deg=float(abs(delta).sum()),
            camera_selected_distance_m=cand.get('D'),**{f'joint{i+1}_delta_deg':float(x) for i,x in enumerate(delta)})
        stages.append(row)
    for f in sorted(a.run.glob('*_rgb.png')):
        stem=f.stem[:-4];meta=json.loads((a.run/f'{stem}.json').read_text())
        raw_depth=cv2.imread(str(a.run/f'{stem}_depth.png'),cv2.IMREAD_UNCHANGED)
        if raw_depth is None or raw_depth.ndim!=2:raise ValueError('历史深度不是原始单通道数据')
        artifacts=save_capture_images(a.output,stem,cv2.imread(str(f)),raw_depth,meta['depth_encoding'],meta['camera_info']['k'],meta['camera_info']['d'])
        rec=dict(source=str(f.resolve()),derivation='offline_from_saved_rgb_and_depth',image_stamp_s=meta['image_stamp_s'],
            camera_info=meta['camera_info'],joint_positions=meta['joint_positions'],
            base_link_to_Link6_at_image=meta['base_link_to_Link6_at_image'],**artifacts)
        dump(a.output/f'{stem}.json',rec);captures.append(dict(stem=stem,label=meta['label'],ids=[o['id'] for o in artifacts['aruco_detections']],
            local_time=datetime.fromtimestamp(meta['image_stamp_s'],ZoneInfo('Asia/Shanghai')).isoformat(),**artifacts))
    dump(a.output/'manifest.json',dict(source_run=str(a.run.resolve()),source_sha256=hashes,captures=captures,stages=stages,quality_evaluation='not_performed'))
    write_csv(a.output/'stages.csv',stages)
    draw_gallery(a.output,captures)
    lines=['# 19:06:13 实机巡检作业记录（离线整理）','',f'来源：`{a.run.resolve()}`。原件未改写，本目录的ArUco标注全部是保存RGB的离线重识别。',
        '', '这轮速度为控制器10%，顺序为 Home → ID0 → ID2 → ID8 → ID15 → Home。四个巡检点均到位、六处均保存RGB和原始深度；本报告仅陈述作业记录，不作照片合规判定。',
        '', '原始16位深度PNG在通用看图器中近黑，是毫米值直接显示的结果；展示已按RViz的0.25–3.00 m固定TURBO范围映射，无效值置黑，范围外有效值饱和显示。原始深度无损保存在`raw_depth/`供程序使用。',
        '', '| 环节 | 相机选距(m) | 选点+规划区间(s) | 规划区间上界(s) | 关节总变化(°) | MoveJ执行(s) |','|---|---:|---:|---:|---:|---:|']
    for r in stages:
        fmt=lambda v:'—' if v is None else f'{v:.3f}'
        lines.append('|'+ '|'.join([r['label'],fmt(r['camera_selected_distance_m']),fmt(r['selection_and_planning_upper_s']),fmt(r['planning_interval_upper_s']),fmt(r['planned_path_deg']),fmt(r['execution_s'])])+'|')
    lines += ['', '规划RPC精确耗时未单独记录。表中“规划区间上界”取规划完成事件减去上一事件，包含请求准备/日志等开销；“选点+规划”包含IK选点，不能当作纯规划时间。角度为记录的规划路径总绝对变化，不是高频实测累计行程；本轮每段一条MoveJ，路径同向共线。六轴有符号变化详见`stages.csv`。',
        '', f"MoveJ执行累计 {sum(r['execution_s'] or 0 for r in stages):.2f} s；规划关节总行程 {sum(r['planned_path_deg'] for r in stages):.2f}°。开始到返回照片时间跨度 {json.loads((a.run/'006_home_return.json').read_text())['image_stamp_s']-json.loads((a.run/'001_home_start.json').read_text())['image_stamp_s']:.2f} s（含人工确认、选点、拍照）。",'']
    for c in captures:
        lines += [f"## {c['stem']} — {c['local_time']}",f"本张RGB离线检测ID：{c['ids']}。",'',f"![ArUco标注]({c['files']['aruco']})",f"![深度彩色]({c['files']['depth']})",'']
    (a.output/'README.md').write_text('\n'.join(lines)+'\n')
    # 确保离线补图没有覆盖任何历史图像、日志或JSON。
    assert hashes=={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in a.run.iterdir() if f.is_file()}
    print(json.dumps(dict(output=str(a.output),ids=[(x['stem'],x['ids']) for x in captures],stages=stages),ensure_ascii=False))
if __name__=='__main__':main()
