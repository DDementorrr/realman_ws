"""仿真初始姿态、底盘策略和图像配对参数。离线预演只需标准库。"""
import json
import math
from pathlib import Path


PROFILE_PATH = Path(__file__).resolve().parents[2] / 'config/profiles/simulation/inspection.json'
# 与 rm65b_ctag2f120_gz.urdf.xacro 的 inspection_base_z 安装高度及行程一致。
BASE_HEIGHT_OFFSET = 0.10
MODEL_HEIGHT_MAX = BASE_HEIGHT_OFFSET + 0.40
POSE_AXES = ('x_m', 'y_m', 'yaw_rad', 'height_m')


def _unique_fields(pairs):
    result = {}
    for name, value in pairs:
        if name in result:
            raise ValueError(f'仿真参数重复 {name}')
        result[name] = value
    return result


def _positive_fields(data, section, names):
    values = data[section]
    if not isinstance(values, dict) or set(values) != set(names):
        raise ValueError(f'仿真参数 {section} 字段应为 {names}')
    for key, value in values.items():
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{section}.{key} 必须为有限正数')
    return values


def _read_profile(path):
    data = json.loads(path.read_text(encoding='utf-8'), object_pairs_hook=_unique_fields)
    if not isinstance(data, dict) or set(data) != {
            'home_joint_state_rad', 'feedback_freshness_s', 'departure_tolerances',
            'arrival_tolerances', 'station_search', 'image_sync', 'view_search'}:
        raise ValueError('仿真配置缺项或包含未知分组')
    home = data['home_joint_state_rad']
    if (not isinstance(home, list) or len(home) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in home)):
        raise ValueError('home_joint_state_rad 需要按 joint1 至 joint6 给出六个有限角度')
    freshness = data['feedback_freshness_s']
    if type(freshness) not in (int, float) or not math.isfinite(freshness) or freshness <= 0:
        raise ValueError('feedback_freshness_s 必须为有限正数')
    for section in ('departure_tolerances', 'arrival_tolerances'):
        _positive_fields(data, section, POSE_AXES)
    search = _positive_fields(data, 'station_search', (
        'height_min_m', 'height_max_m', 'height_step_m', 'gap_min_m', 'gap_max_m',
        'tangent_limit_m', 'target_keepout_m', 'navigation_margin_m'))
    if search['height_min_m'] > search['height_max_m'] or search['gap_min_m'] > search['gap_max_m']:
        raise ValueError('站位高度或间距下限大于上限')
    if search['height_min_m'] < BASE_HEIGHT_OFFSET or search['height_max_m'] > MODEL_HEIGHT_MAX:
        raise ValueError('站位搜索高度超出仿真底盘升降范围')
    sync = _positive_fields(data, 'image_sync', (
        'future_tolerance_s', 'max_age_s', 'depth_skew_s', 'joint_skew_s',
        'joint_recheck_s', 'stationary_pair_attempts'))
    if type(sync['stationary_pair_attempts']) is not int:
        raise ValueError('stationary_pair_attempts 必须是正整数')
    if sync['joint_recheck_s'] < sync['joint_skew_s']:
        raise ValueError('关节复查窗口不能小于首次配对窗口')
    view = data['view_search']
    if not isinstance(view, dict) or set(view) != {
            'first_stage_max_views', 'first_stage_budget_s',
            'max_joint_delta_rad', 'min_joint_margin_ratio'}:
        raise ValueError('view_search 的首阶段预算和三阶段关节阈值必须完整指定')
    count = view['first_stage_max_views']
    seconds = view['first_stage_budget_s']
    if type(count) is not int or count <= 0:
        raise ValueError('first_stage_max_views 必须是正整数')
    if type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('first_stage_budget_s 必须为有限正数')
    for key in ('max_joint_delta_rad', 'min_joint_margin_ratio'):
        values = view[key]
        if (not isinstance(values, list) or len(values) != 3
                or any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
                       for v in values)):
            raise ValueError(f'{key} 需要按降级顺序提供三个有限正数')
    delta = view['max_joint_delta_rad']
    margin = view['min_joint_margin_ratio']
    if not (delta[0] <= delta[1] <= delta[2] and 1 >= margin[0] >= margin[1] >= margin[2]):
        raise ValueError('视点降级时关节变化上限应不减，余量比例应不增且不超过 1')
    return data


def _initial_values(data):
    return (tuple(data['home_joint_state_rad']),
            tuple(data['arrival_tolerances'][key] for key in POSE_AXES),
            data['feedback_freshness_s'])


def load_profile(path):
    """保留预演入口原有的初始姿态、到站容差和反馈时效三项返回值。"""
    return _initial_values(_read_profile(path))


# 仅加载一次，记录写入使用相同快照，不在任务途中重读配置。
PROFILE = _read_profile(PROFILE_PATH)
SIM_HOME, SIM_ARRIVAL_TOLERANCES, SIM_FEEDBACK_FRESHNESS_S = _initial_values(PROFILE)
SIM_DEPARTURE_TOLERANCES = tuple(PROFILE['departure_tolerances'][key] for key in POSE_AXES)
STATION_SEARCH = PROFILE['station_search']
IMAGE_SYNC = PROFILE['image_sync']
VIEW_SEARCH = PROFILE['view_search']
VIEW_JOINT_GATES = tuple(zip(VIEW_SEARCH['max_joint_delta_rad'], VIEW_SEARCH['min_joint_margin_ratio']))
