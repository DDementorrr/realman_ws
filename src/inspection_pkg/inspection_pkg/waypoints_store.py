#!/usr/bin/env python3
"""巡检点位配置文件读写工具（持久化 + 原子保存 + 启动引导）。

背景：waypoints.yaml 过去从 install 的 share 目录读写。非 symlink 安装时，
录点会写到 install 副本，下次 colcon build 被覆盖丢失；且不同工具各写各的。

规则（arm_node / record_waypoint 共用，保证读写同一份文件）：
  1. 优先使用 ROS 参数 waypoints_file / 环境变量 INSPECTION_WAYPOINTS_FILE 指定的路径；
  2. 否则默认取安装 share 下 config/waypoints.yaml 的 realpath——
     symlink 安装时会解析回 src 源码里的 config/waypoints.yaml（与宿主机同步、可版本管理）；
     普通安装（realpath 不在 .../src/... 下）则落到 ~/.config/inspection_pkg/waypoints.yaml，
     避免被 colcon build 清掉；
  3. 文件缺失时自动用包内自带默认点表引导一份；
  4. 保存一律原子写（临时文件 + os.replace），并保留一份 <file>.bak。
"""
import os
import shutil

import yaml
from ament_index_python.packages import get_package_share_directory

PKG = 'inspection_pkg'
SEED_REL = os.path.join('config', 'waypoints.yaml')
_SEP = os.sep


def default_waypoints():
    """空点表结构（与旧文件一致：stow/home/waypoints）。"""
    return {'stow': [0.0] * 6, 'home': [0.0] * 6, 'waypoints': []}


def seed_path():
    """包安装目录内的默认点表（作为引导种子）。"""
    return os.path.join(get_package_share_directory(PKG), SEED_REL)


def resolve_waypoints_path(param_value=None):
    """确定实际使用/写入的点位文件路径。param_value 为 ROS 参数值（空则忽略）。"""
    if param_value:
        return os.path.abspath(os.path.expanduser(param_value))
    env = os.environ.get('INSPECTION_WAYPOINTS_FILE')
    if env:
        return os.path.abspath(os.path.expanduser(env))
    rp = os.path.realpath(seed_path())
    # symlink 安装：realpath 会解析回 .../src/<pkg>/config/waypoints.yaml —— 直接用它
    if (_SEP + 'src' + _SEP) in rp:
        return rp
    # 普通安装/只读环境：落到用户配置目录，避免被 colcon build 覆盖
    home_cfg = os.path.join(
        os.path.expanduser('~'), '.config', PKG, 'waypoints.yaml')
    return os.path.abspath(home_cfg)


def ensure_waypoints_file(path):
    """目标文件不存在时，用包内默认点表引导创建。返回 True 表示新建。"""
    if os.path.exists(path):
        return False
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        seed = seed_path()
        if os.path.abspath(seed) != os.path.abspath(path):
            shutil.copy2(seed, path)
        else:
            save_waypoints(path, default_waypoints())
        return True
    except Exception:  # noqa: BLE001 引导失败不致命，加载时兜底默认表
        return False


def load_waypoints(path):
    """读取点表；文件缺失/解析失败时回退为空点表（调用方决定是否引导）。"""
    if not os.path.exists(path):
        return default_waypoints()
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    data.setdefault('stow', [0.0] * 6)
    data.setdefault('home', [0.0] * 6)
    data.setdefault('waypoints', [])
    return data


def save_waypoints(path, data):
    """原子保存：先写 <path>.tmp 再 os.replace；保留 <path>.bak。"""
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    bak = path + '.bak'
    if os.path.exists(path):
        shutil.copy2(path, bak)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    os.replace(tmp, path)
    return path
