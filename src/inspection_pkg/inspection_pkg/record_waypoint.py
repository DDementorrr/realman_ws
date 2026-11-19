#!/usr/bin/env python3
"""一键录点脚本 (record_waypoint)

用法：
  1. 起真机驱动：ros2 launch rm_driver rm_65_driver.launch.py
  2. 运行本脚本：ros2 run inspection_pkg record_waypoint
  3. 把机械臂【拖到】目标姿态（拖动示教模式）
  4. 输入点位名称回车，自动记录当前 6 个关节角
  5. 输入 q 退出并保存到点位文件

点位名称约定：
  stow     -> 回收位（机器狗行驶时的收拢姿态）
  home     -> 安全初始位
  巡检点N  -> 第 N 个巡检点（如：巡检点1、巡检点2）

说明：
  - 与 arm_node 使用同一路径解析（waypoints_store）：ROS 参数 waypoints_file /
    环境变量 INSPECTION_WAYPOINTS_FILE / 自动解析（symlink 安装落到 src config）；
  - 自动按 joint1~joint6 顺序读取（/joint_states 里的顺序是乱的，脚本已纠正）；
  - 单位是弧度 rad，直接从 /joint_states 读，无需换算；
  - 保存为原子写 + 自动保留 <file>.bak 备份。
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from inspection_pkg import waypoints_store as wstore

# 机械臂关节的正确顺序
JOINT_ORDER = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


class RecordWaypoint(Node):
    def __init__(self):
        super().__init__('record_waypoint')
        self.declare_parameter('waypoints_file', '')
        self.latest = {}  # {关节名: 关节角}
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

        # 与 arm_node 共用同一路径解析/引导逻辑
        self.cfg = wstore.resolve_waypoints_path(
            self.get_parameter('waypoints_file').value)
        wstore.ensure_waypoints_file(self.cfg)
        self.data = wstore.load_waypoints(self.cfg)

    def cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.latest[name] = float(pos)

    def _refresh(self, seconds=0.5):
        """spin 一小段时间，拿到最新关节角（因为 input 阻塞期间不会更新）"""
        import time
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def get_ordered_joints(self):
        """按 joint1~joint6 顺序返回当前关节角"""
        return [round(self.latest.get(j, 0.0), 6) for j in JOINT_ORDER]

    def _save(self):
        path = wstore.save_waypoints(self.cfg, self.data)
        print(f'\n已保存到 {path}')
        print(f'备份: {path}.bak')

    def run(self):
        print('=' * 56)
        print('一键录点脚本')
        print('拖动机械臂到目标姿态后，输入点位名称回车记录')
        print('  stow     -> 回收位')
        print('  home     -> 安全位')
        print('  巡检点N  -> 第 N 个巡检点（如：巡检点1）')
        print('  q        -> 退出并保存')
        print(f'点位文件: {self.cfg}')
        print('=' * 56)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                name = input('点位名称（q退出）: ').strip()
            except (EOFError, KeyboardInterrupt):
                break
            if name.lower() == 'q':
                break
            if not name:
                continue
            if not self.latest:
                print('[警告] 还没收到 /joint_states 数据，请确认驱动已启动')
                continue

            # 输入后重新刷新，拿到用户拖动后的最新关节角
            self._refresh(seconds=0.5)
            joints = self.get_ordered_joints()
            print(f'  当前关节角(j1~j6): {joints}')

            if name == 'stow':
                self.data['stow'] = joints
            elif name == 'home':
                self.data['home'] = joints
            else:
                wp = self.data.setdefault('waypoints', [])
                found = False
                for w in wp:
                    if w.get('name') == name:
                        w['joints'] = joints
                        found = True
                        break
                if not found:
                    wp.append({'name': name, 'joints': joints, 'wait': 1.0})
            print(f'  [已记录] {name}')

        self._save()


def main(args=None):
    rclpy.init(args=args)
    node = RecordWaypoint()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
