"""预览、执行和离线测试共用的关节路径规则，角度单位为弧度。"""
import math
import copy
import numpy as np

NAMES = [f'joint{i}' for i in range(1, 7)]
MARGIN = math.radians(5)
STEP = math.radians(.5)
# 用户确认的控制器最大速度，输入为度/秒；加速度不由此推断。
VELOCITY_CAPS = np.deg2rad([180, 180, 225, 225, 225, 225])

def scene_content(document):
    """场景签名保留几何与碰撞策略，剔除反馈角度和时间戳；起点另外回读检查。
    """
    result=copy.deepcopy(document)
    for key in ('joint_state','multi_dof_joint_state'):
        result.get('robot_state',{}).pop(key,None)
    # 腕部相机 TF 随反馈变化；仅保留环境几何实际引用的外部坐标系。
    world=result.get('world',{})
    referenced={o.get('header',{}).get('frame_id','') for o in world.get('collision_objects',[])}
    octomap=world.get('octomap',{})
    if octomap.get('octomap',{}).get('data'):
        referenced.add(octomap.get('header',{}).get('frame_id',''))
    if 'fixed_frame_transforms' in result:
        result['fixed_frame_transforms']=sorted([t for t in result['fixed_frame_transforms']
            if t.get('header',{}).get('frame_id') in referenced],
            key=lambda t:t.get('header',{}).get('frame_id',''))
    def clean(value):
        if isinstance(value,dict):
            if isinstance(value.get('header'),dict):value['header'].pop('stamp',None)
            for child in value.values():clean(child)
        elif isinstance(value,list):
            for child in value:clean(child)
    clean(result)
    return result

def ordered(names, positions):
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('Invalid joint names/positions')
    q = np.array([dict(zip(names, positions))[name] for name in NAMES], dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError('Six finite arm joints required')
    return q

def dense_path(start, points, max_step=STEP):
    start = ordered(NAMES, start)
    path = [start.copy()]
    for point in points:
        q = ordered(NAMES, point)
        n = max(1, math.ceil(float(np.max(abs(q-start)))/max_step))
        path.extend(np.linspace(start, q, n+1)[1:])
        start = q
    return path

def turning_points(start, points, tolerance=1e-8):
    """只合并同向共线采样点，保留绕障转折和反向；有限关节不作2π折返。
    """
    path=[ordered(NAMES,start)]
    for q in points:
        q=ordered(NAMES,q)
        if np.max(abs(q-path[-1]))<=tolerance: continue
        path.append(q)
        while len(path)>=3:
            a,b,c=path[-3:];v=c-a;length=float(v@v)
            if length<=tolerance*tolerance:break
            fraction=float((b-a)@v/length)
            error=np.max(abs(b-(a+fraction*v)))
            if not 0<=fraction<=1 or error>tolerance:break
            path.pop(-2)
    return path

def probes(q, lower, upper):
    q = ordered(NAMES, q)
    if np.any(q < np.asarray(lower)+MARGIN) or np.any(q > np.asarray(upper)-MARGIN):
        raise ValueError('Path enters five-degree joint-limit margin')
    yield q
    # 仅生成逐轴扰动探针，不能视为六维连续安全包络。
    for axis in range(6):
        for delta in (-MARGIN, -MARGIN/2, MARGIN/2, MARGIN):
            p = q.copy(); p[axis] += delta
            yield p

def validate_speed(percent):
    if isinstance(percent, bool) or not isinstance(percent, int) or not 1 <= percent <= 15:
        raise ValueError('Inspection speed is 1..15%')
    return percent

def meets_view_standoff(distance, tilt_deg=0.0, min_range=.40):
    """只检查相机到目标的斜距；不假设目标属于同一平面。"""
    del tilt_deg
    return float(distance) >= float(min_range)-1e-9
