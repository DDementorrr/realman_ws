#!/usr/bin/env python3
"""顶层巡检状态机 (task_node) —— **已废弃（legacy），没有任何地方启动它**

它的职责（go_stow → 逐点 move_next_waypoint → 调用 vision/capture → go_home）
已被 `inspect_run.sh` + `tools/run/run_target.py` + `align_node` 完整取代，
而且它是 `/inspection/vision/capture`（vision_node）的唯一调用者 ——
这就是 vision_node 现在默认不启动的原因。留着仅作参考，不要接新流程。

原说明：顶层巡检状态机 (task_node)

一次运行完成：
  reset -> go_stow -> (导航到点 TODO) -> (锁底盘 TODO)
        -> 逐点 [move_next_waypoint -> capture] x N
        -> go_stow -> go_home

参数（ros2 run inspection_pkg task_node --ros-args -p 参数:=值）：
  all_waypoints   bool   默认 true  : true=循环跑完所有巡检点；false=只跑一个点（旧行为）
  capture         bool   默认 true  : 每个点到位后调用 /inspection/vision/capture
  retry           int    默认 1     : 单点运动失败的额外重试次数
  max_points      int    默认 0     : >0 时本次最多跑几个点（0=不限）
  call_timeout    double 默认 10.0  : 等待服务/单次调用超时（秒）

说明：
  - 单点持续失败会中止本次巡检（不盲目继续），随后仍会 go_stow/go_home 收回；
  - capture 依赖相机，失败只告警不中止巡检；
  - 导航/锁底盘仍是占位 TODO，接入 Nav2 与宇树底盘后补上。
"""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

NO_MORE = '__NO_MORE__'   # 没有更多巡检点
FAILED = '__FAILED__'     # 该点重试后仍失败


class TaskNode(Node):
    def __init__(self):
        super().__init__('task_node')
        self.declare_parameter('all_waypoints', True)
        self.declare_parameter('capture', True)
        self.declare_parameter('retry', 1)
        self.declare_parameter('max_points', 0)
        self.declare_parameter('call_timeout', 10.0)
        self.all_waypoints = self.get_parameter('all_waypoints').value
        self.do_capture = self.get_parameter('capture').value
        self.retry = max(0, int(self.get_parameter('retry').value))
        self.max_points = int(self.get_parameter('max_points').value)
        self.call_timeout = float(self.get_parameter('call_timeout').value)

        self.reset = self.create_client(Trigger, '/inspection/arm/reset_waypoints')
        self.stow = self.create_client(Trigger, '/inspection/arm/go_stow')
        self.home = self.create_client(Trigger, '/inspection/arm/go_home')
        self.next_wp = self.create_client(Trigger, '/inspection/arm/move_next_waypoint')
        self.capture = self.create_client(Trigger, '/inspection/vision/capture')

    def call(self, client, name):
        if not client.wait_for_service(timeout_sec=self.call_timeout):
            self.get_logger().error(f'服务不可用: {name}')
            return None
        fut = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self.call_timeout)
        if not fut.done():
            self.get_logger().error(f'服务调用超时: {name}')
            return None
        return fut.result()

    # ---------- 单点：运动（带重试），返回点名 / NO_MORE / FAILED ----------
    def move_one(self):
        for attempt in range(self.retry + 1):
            r = self.call(self.next_wp, 'move_next_waypoint')
            if r is None:
                self.get_logger().warn(
                    f'move_next_waypoint 无响应（第 {attempt + 1} 次）')
                continue
            if r.success:
                self.get_logger().info(f'到位: {r.message}')
                return r.message
            if '无更多' in r.message:
                return NO_MORE
            self.get_logger().warn(
                f'运动失败: {r.message}（第 {attempt + 1}/{self.retry + 1} 次）')
        return FAILED

    def run(self):
        self.get_logger().info(
            f'开始巡检: all_waypoints={self.all_waypoints} capture={self.do_capture} '
            f'retry={self.retry} max_points={self.max_points}')

        self.call(self.reset, 'reset_waypoints')          # 游标归零
        r = self.call(self.stow, 'go_stow')               # 1. 收拢回收位
        if r is not None and not r.success:
            self.get_logger().warn(f'去回收位失败: {r.message}')

        ok_cnt, cap_ok, cap_fail = 0, 0, 0
        failed_point = None

        while True:
            if self.max_points and ok_cnt >= self.max_points:
                self.get_logger().info(f'达到 max_points={self.max_points}，停止')
                break

            # 2. TODO: 调 Nav2 /navigate_to_pose 到巡检点
            self.get_logger().info('[占位] 底盘导航到巡检点')
            # 3. TODO: 停车锁死底盘（停 cmd_vel / 宇树锁定）
            self.get_logger().info('[占位] 停车锁底盘')

            name = self.move_one()
            if name == NO_MORE:
                self.get_logger().info('无更多巡检点')
                break
            if name == FAILED:
                failed_point = ok_cnt + 1
                self.get_logger().error(f'第 {failed_point} 个巡检点持续失败，中止本次巡检')
                break

            ok_cnt += 1

            # 4. 拍照识别（相机缺失只告警）
            if self.do_capture:
                cr = self.call(self.capture, 'capture')
                if cr is None or not cr.success:
                    cap_fail += 1
                    self.get_logger().warn(
                        f'[{name}] 拍照失败: {cr.message if cr else "服务无响应"}')
                else:
                    cap_ok += 1
                    self.get_logger().info(f'[{name}] 识别: {cr.message}')

            if not self.all_waypoints:
                self.get_logger().info('all_waypoints=false，只跑一个点')
                break

        # 5. 收回
        self.call(self.stow, 'go_stow')
        self.call(self.home, 'go_home')

        summary = (f'巡检结束: 完成 {ok_cnt} 个点'
                   f'，拍照成功 {cap_ok} / 失败 {cap_fail}')
        if failed_point is not None:
            summary += f'，第 {failed_point} 个点失败中止'
        self.get_logger().info(summary)


def main(args=None):
    rclpy.init(args=args)
    node = TaskNode()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
