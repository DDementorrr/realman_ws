#!/usr/bin/env python3
"""机械臂巡检控制节点 (arm_node)

支持双模式，用 ROS 参数 simulation 切换（默认 false=真机）：

  真机模式（simulation=false）：
    发布 Movej 消息到 rm_driver/movej_cmd，订阅 rm_driver/movej_result
    上电/使能（【inspection定制】rm_driver 新话题）：
      发指令  rm_driver/arm_power_cmd    (std_msgs/Int8, 1上电 0断电)
      回结果  rm_driver/arm_power_result  (std_msgs/Bool)
      发指令  rm_driver/arm_enable_cmd    (std_msgs/Int8, 1上使能 0掉使能, 全部关节)
      回结果  rm_driver/arm_enable_result (std_msgs/Bool)
    使能状态：订阅 rm_driver/udp_joint_en_flag (bool[]) 实时感知

  仿真模式（simulation=true）：
    调 FollowJointTrajectory action 到 /rm_group_controller/follow_joint_trajectory

对外服务（两种模式通用）：
  /inspection/arm/go_stow             -> 回收位
  /inspection/arm/go_home             -> 安全位
  /inspection/arm/move_next_waypoint  -> 下一个巡检点
  /inspection/arm/reset_waypoints     -> 游标归零
  /inspection/arm/reload_waypoints    -> 重新读取点位文件（热重载）
  /inspection/arm/set_power           -> 上电/断电 (std_srvs/SetBool)
  /inspection/arm/set_enable          -> 上使能/掉使能 (std_srvs/SetBool)
  /inspection/arm/status              -> 运行状态摘要

参数：
  simulation       bool   默认 false：true=仿真
  waypoints_file   string 默认 ''：点位文件路径；空=自动解析（见 waypoints_store）
  auto_enable      bool   默认 true ：真机每次运动前自动确保关节已使能
  power_on_start   bool   默认 false：启动后自动上电一次（随后按 auto_enable 使能）
  cmd_timeout      double 默认 10.0 ：单次运动/上下电/使能命令等待结果超时（秒）

说明：
  - 回调分组：服务与订阅分属不同 MutuallyExclusive 组，配合 MultiThreadedExecutor，
    避免"服务回调里等结果事件、结果订阅回调被同一回调组挡住"的死锁/超时。
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger, SetBool
from std_msgs.msg import Bool, Int8
from rm_ros_interfaces.msg import Movej, Jointenflag
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from inspection_pkg import waypoints_store as wstore

MOVEJ_CMD_TOPIC = 'rm_driver/movej_cmd'
MOVEJ_RESULT_TOPIC = 'rm_driver/movej_result'
POWER_CMD_TOPIC = 'rm_driver/arm_power_cmd'
POWER_RESULT_TOPIC = 'rm_driver/arm_power_result'
ENABLE_CMD_TOPIC = 'rm_driver/arm_enable_cmd'
ENABLE_RESULT_TOPIC = 'rm_driver/arm_enable_result'
JOINT_EN_FLAG_TOPIC = 'rm_driver/udp_joint_en_flag'
TRAJ_ACTION = '/rm_group_controller/follow_joint_trajectory'
JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')

        # 回调组：io(订阅/定时器) 与 srv(服务) 分开，避免互等
        self._io_grp = MutuallyExclusiveCallbackGroup()
        self._srv_grp = MutuallyExclusiveCallbackGroup()

        self.declare_parameter('simulation', False)
        self.declare_parameter('trajectory_action', TRAJ_ACTION)
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('auto_enable', True)
        self.declare_parameter('power_on_start', False)
        self.declare_parameter('cmd_timeout', 10.0)
        self.declare_parameter('sim_move_time', 0.8)
        self.declare_parameter('speed', 50.0)
        self.simulation = self.get_parameter('simulation').value
        self.auto_enable = self.get_parameter('auto_enable').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.sim_move_time = self.get_parameter('sim_move_time').value
        self.speed = float(self.get_parameter('speed').value)

        # ---------- 点位表（持久化路径 + 引导 + 读取） ----------
        cfg_path = wstore.resolve_waypoints_path(
            self.get_parameter('waypoints_file').value)
        created = wstore.ensure_waypoints_file(cfg_path)
        self._cfg_path = cfg_path
        data = wstore.load_waypoints(cfg_path)
        self.stow = data['stow']
        self.home = data['home']
        self.waypoints = data['waypoints']
        self.index = 0
        self._move_done_event = None
        self.get_logger().info(
            f'点位表: {cfg_path}'
            + (' (已用默认表引导)' if created else '')
            + f', 共 {len(self.waypoints)} 个巡检点, 模式: '
            + ('仿真' if self.simulation else '真机'))

        if self.simulation:
            self._traj_client = ActionClient(self, FollowJointTrajectory, self.get_parameter('trajectory_action').value)
            self.get_logger().info('arm_node 就绪（仿真模式：FollowJointTrajectory）')
        else:
            # 运动
            self.movej_pub = self.create_publisher(Movej, MOVEJ_CMD_TOPIC, 10)
            self._last_result = None
            self.create_subscription(
                Bool, MOVEJ_RESULT_TOPIC, self._on_move_result, 10,
                callback_group=self._io_grp)
            # 上电/使能命令与结果
            self.power_pub = self.create_publisher(Int8, POWER_CMD_TOPIC, 10)
            self._power_result = None
            self._power_event = None
            self.create_subscription(
                Bool, POWER_RESULT_TOPIC, self._on_power_result, 10,
                callback_group=self._io_grp)
            self.enable_pub = self.create_publisher(Int8, ENABLE_CMD_TOPIC, 10)
            self._enable_result = None
            self._enable_event = None
            self.create_subscription(
                Bool, ENABLE_RESULT_TOPIC, self._on_enable_result, 10,
                callback_group=self._io_grp)
            # 实际关节使能状态（驱动 UDP 主动上报）
            self.joint_en = None  # None=未知, else list[bool]
            self.create_subscription(
                Jointenflag, JOINT_EN_FLAG_TOPIC, self._on_joint_en_flag, 10,
                callback_group=self._io_grp)
            self.get_logger().info(
                f'arm_node 就绪（真机模式）auto_enable={self.auto_enable} '
                f'power_on_start={self.get_parameter("power_on_start").value}')
            # 启动后可选：自动上电+使能
            if self.get_parameter('power_on_start').value:
                self._auto_prepare_timer = self.create_timer(
                    1.0, self._auto_prepare_once, callback_group=self._io_grp)

        # ---------- 对外服务 ----------
        self.create_service(Trigger, '/inspection/arm/go_stow', self.cb_stow,
                            callback_group=self._srv_grp)
        self.create_service(Trigger, '/inspection/arm/go_home', self.cb_home,
                            callback_group=self._srv_grp)
        self.create_service(Trigger, '/inspection/arm/move_next_waypoint', self.cb_next,
                            callback_group=self._srv_grp)
        self.create_service(Trigger, '/inspection/arm/reset_waypoints', self.cb_reset,
                            callback_group=self._srv_grp)
        self.create_service(Trigger, '/inspection/arm/reload_waypoints', self.cb_reload,
                            callback_group=self._srv_grp)
        self.create_service(SetBool, '/inspection/arm/set_power', self.cb_set_power,
                            callback_group=self._srv_grp)
        self.create_service(SetBool, '/inspection/arm/set_enable', self.cb_set_enable,
                            callback_group=self._srv_grp)
        self.create_service(Trigger, '/inspection/arm/status', self.cb_status,
                            callback_group=self._srv_grp)

    # ================= 真机：上下电 / 使能（【inspection定制】） =================
    def _on_power_result(self, msg):
        self._power_result = msg.data
        if self._power_event is not None:
            self._power_event.set()

    def _on_enable_result(self, msg):
        self._enable_result = msg.data
        if self._enable_event is not None:
            self._enable_event.set()

    def _on_joint_en_flag(self, msg):
        # Jointenflag.msg: bool[] joint_en_flag
        self.joint_en = list(msg.joint_en_flag)

    def _send_power(self, on, timeout=None):
        """发上电/断电指令并等 rm_driver 结果。返回 bool|None(None=超时/无结果)。"""
        timeout = timeout or self.cmd_timeout
        self._power_result = None
        self._power_event = threading.Event()
        self.power_pub.publish(Int8(data=1 if on else 0))
        if self._power_event.wait(timeout=timeout):
            return self._power_result
        self.get_logger().warn(f'上电/断电({"上电" if on else "断电"})结果超时')
        return None

    def _send_enable(self, on, timeout=None):
        """发使能/掉使能指令并等结果。返回 bool|None(None=超时/无结果)。"""
        timeout = timeout or self.cmd_timeout
        self._enable_result = None
        self._enable_event = threading.Event()
        self.enable_pub.publish(Int8(data=1 if on else 0))
        if self._enable_event.wait(timeout=timeout):
            return self._enable_result
        self.get_logger().warn(f'使能/掉使能({"上使能" if on else "掉使能"})结果超时')
        return None

    def _joints_enabled(self):
        """根据最新 udp_joint_en_flag 判断是否全部已使能。未知时返回 False。"""
        if self.joint_en is None or len(self.joint_en) == 0:
            return False
        return bool(all(self.joint_en))

    def _ensure_enabled(self):
        """确保关节已使能（auto_enable=True 时在运动前调用）。"""
        if self._joints_enabled():
            return True
        if self._send_enable(True) is True:
            self.get_logger().info('运动前自动上使能: 成功')
            return True
        self.get_logger().error('运动前自动上使能失败（驱动未连/未上电/关节报错?）')
        return False

    def _auto_prepare_once(self):
        """启动后自动上电序列的入口：放到独立线程，避免阻塞 io 回调组。"""
        self.destroy_timer(self._auto_prepare_timer)
        threading.Thread(target=self._auto_prepare_worker, daemon=True).start()

    def _auto_prepare_worker(self):
        """上电 -> (auto_enable)使能。只尝试若干次；等待结果靠事件，不占回调组。"""
        for attempt in range(1, 4):
            if self._send_power(True) is True:
                self.get_logger().info(f'启动自动上电成功(第{attempt}次)')
                if self.auto_enable:
                    self._ensure_enabled()
                return
            self.get_logger().warn(f'启动自动上电失败(第{attempt}次)，重试...')
            time.sleep(2.0)
        self.get_logger().error('启动自动上电重试3次仍失败，请手动检查驱动/机械臂连接')

    # ================= 真机：MoveJ =================
    def _on_move_result(self, msg):
        self._last_result = msg.data
        if self._move_done_event is not None:
            self._move_done_event.set()

    def _move_joint_real(self, joints, speed=5.0):
        if self.auto_enable and not self._ensure_enabled():
            return False
        msg = Movej()
        msg.joint = [float(x) for x in joints]
        msg.speed = int(speed)
        msg.dof = len(joints)
        msg.trajectory_connect = 0
        msg.block = True
        self._last_result = None
        self._move_done_event = threading.Event()
        self.movej_pub.publish(msg)
        if not self._move_done_event.wait(timeout=self.cmd_timeout):
            self.get_logger().warn('真机运动结果超时')
            return False
        if self._last_result is False:
            self.get_logger().warn('真机运动返回失败（机械臂拒绝/报错?）')
        return bool(self._last_result)

    # ================= 仿真：FollowJointTrajectory =================
    def _move_joint_sim(self, joints, duration=2.0):
        if not self._traj_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('仿真控制器不可用：' + TRAJ_ACTION)
            return False
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in joints]
        pt.time_from_start = rclpy.duration.Duration(seconds=duration).to_msg()
        traj.points = [pt]
        goal.trajectory = traj

        accept_event = threading.Event()
        goal_handle = {}

        def _goal_done(f):
            goal_handle['gh'] = f.result()
            accept_event.set()

        fut = self._traj_client.send_goal_async(goal)
        fut.add_done_callback(_goal_done)
        if not accept_event.wait(timeout=15.0):
            self.get_logger().warn('仿真运动目标响应超时')
            return False
        gh = goal_handle['gh']
        if gh is None or not gh.accepted:
            self.get_logger().warn('仿真运动目标被拒绝')
            return False
        done_event = threading.Event()
        result = {}

        def _done(f):
            result['r'] = f.result()
            done_event.set()

        res_fut = gh.get_result_async()
        res_fut.add_done_callback(_done)
        if not done_event.wait(timeout=30.0):
            self.get_logger().warn('仿真运动执行超时')
            return False
        res = result['r']
        # rclpy 中 get_result 返回外层 GetResult_Response，字段在 .result 上
        inner = getattr(res, 'result', res)
        error_code = getattr(inner, 'error_code', 0)
        if error_code != 0:
            self.get_logger().warn(f'仿真运动结果 error_code={error_code}')
            return False
        return True

    # ================= 统一入口 =================
    def move_joint(self, joints, speed=None):
        """speed=None 时用参数 speed（真机为百分比 1~100）。"""
        if speed is None:
            speed = self.speed
        if self.simulation:
            return self._move_joint_sim(joints, duration=self.sim_move_time)
        return self._move_joint_real(joints, speed)

    # ================= 服务回调 =================
    def _ok(self, resp, ok, msg):
        resp.success = bool(ok)
        resp.message = msg
        return resp

    def cb_stow(self, req, resp):
        ok = self.move_joint(self.stow)
        return self._ok(resp, ok, '已到回收位 stow' if ok else '回收位运动失败/超时')

    def cb_home(self, req, resp):
        ok = self.move_joint(self.home)
        return self._ok(resp, ok, '已回安全位 home' if ok else '安全位运动失败/超时')

    def cb_next(self, req, resp):
        if self.index >= len(self.waypoints):
            return self._ok(resp, False, '无更多巡检点')
        wp = self.waypoints[self.index]
        ok = self.move_joint(wp['joints'], wp.get('speed'))   # 点位可单独设速度
        if not ok:
            return self._ok(resp, False,
                            f"巡检点'{wp.get('name', self.index + 1)}'运动失败/超时")
        time.sleep(float(wp.get('wait', 1.0)))
        self.index += 1
        return self._ok(resp, True, wp['name'])

    def cb_reset(self, req, resp):
        self.index = 0
        return self._ok(resp, True, '游标已归零')

    def cb_reload(self, req, resp):
        if self._move_done_event is not None and not self._move_done_event.is_set():
            return self._ok(resp, False, '机械臂运动中，拒绝重载点位表')
        try:
            data = wstore.load_waypoints(self._cfg_path)
            self.stow = data['stow']
            self.home = data['home']
            self.waypoints = data['waypoints']
            self.index = 0
        except Exception as e:  # noqa: BLE001
            return self._ok(resp, False, f'重载失败: {e}')
        return self._ok(resp, True,
                        f'已热重载 {self._cfg_path}，{len(self.waypoints)} 个巡检点，游标归零')

    def cb_set_power(self, req, resp):
        if self.simulation:
            return self._ok(resp, False, '仿真模式无上电操作')
        res = self._send_power(req.data)
        if res is None:
            return self._ok(resp, False, '上电指令结果超时')
        return self._ok(resp, res, ('上电成功' if res else '上电失败（驱动未连或控制器拒绝）'))

    def cb_set_enable(self, req, resp):
        if self.simulation:
            return self._ok(resp, False, '仿真模式无使能操作')
        res = self._send_enable(req.data)
        if res is None:
            return self._ok(resp, False, '使能指令结果超时')
        return self._ok(resp, res, ('上使能成功' if res else '上使能失败（未上电/关节报错?）'))

    def cb_status(self, req, resp):
        lines = [
            f"mode: {'sim' if self.simulation else 'real'}",
            f"waypoints_file: {self._cfg_path}",
            f"waypoints: {len(self.waypoints)}",
            f"index: {self.index}",
        ]
        if not self.simulation:
            if self.joint_en is None:
                lines.append('joint_en: unknown (未收到驱动上报)')
            else:
                lines.append('joint_en: ' + ','.join(
                    '1' if x else '0' for x in self.joint_en))
        return self._ok(resp, True, '; '.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = ArmNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
