"""预览、执行和离线测试共用的关节路径规则，角度单位为弧度。"""
import math
import copy
import numpy as np
from inspection_core.joint_paths import (
    dense_joint_path,
    ordered_joint_positions,
    turning_points as compress_joint_path,
)
from inspection_core.viewpoints import meets_view_standoff as core_meets_view_standoff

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
    """兼容旧入口，输出固定 RM65 关节顺序并忽略额外关节。"""
    return ordered_joint_positions(names, positions, NAMES)

def dense_path(start, points, max_step=STEP):
    """兼容旧路径加密入口，保留 RM65 顺序和原 0.5 度默认步长。"""
    return dense_joint_path(start, points, NAMES, max_step)

def turning_points(start, points, tolerance=1e-8):
    """只合并同向共线采样点，保留绕障转折和反向；有限关节不作2π折返。
    """
    return compress_joint_path(start, points, NAMES, tolerance)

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
    return core_meets_view_standoff(distance, min_range, 1e-9)
