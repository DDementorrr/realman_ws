#!/usr/bin/env python3
"""旧版实机巡检流程，保留用于对应 2026-11-13 历史记录。

此实现通过 FollowJointTrajectory action 执行，和当前 v2 的官方 MoveJ
请求流程不同。它没有注册为 console entry，当前操作入口使用
``hardware_auto_inspection_v2`` 或 ``hardware_auto_inspection_v2_continuous``。
两套接口行为不同，因此不能把此模块当作 v2 的兼容转发或安全替代。
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState, Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState, Constraints, JointConstraint
from inspection_pkg.srv import PlanBestPose
import json
import time
import sys
from pathlib import Path
from datetime import datetime

class HardwareAutoInspection(Node):
    """实机自动巡检"""
    
    def __init__(self):
        super().__init__('hardware_auto_inspection')
        
        # 参数
        self.declare_parameter('safe_speed_percent', 5)
        self.declare_parameter('max_speed_percent', 15)
        self.declare_parameter('collision_margin_deg', 5.0)
        self.declare_parameter('output_dir', '')
        self.declare_parameter('target_ids', [0, 2, 8, 15])
        self.declare_parameter('visualization_preview', True)
        
        self.safe_speed = self.get_parameter('safe_speed_percent').value / 100.0
        self.max_speed = self.get_parameter('max_speed_percent').value / 100.0
        self.collision_margin_deg = self.get_parameter('collision_margin_deg').value
        self.output_dir = Path(self.get_parameter('output_dir').value)
        self.target_ids = self.get_parameter('target_ids').value
        self.viz_preview = self.get_parameter('visualization_preview').value
        
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        # 回调组
        self.cb_group = ReentrantCallbackGroup()
        
        # 服务客户端
        self.plan_best_pose_client = self.create_client(
            PlanBestPose,
            '/inspection/align/plan_best_pose',
            callback_group=self.cb_group
        )
        
        # Action客户端
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/rm_group_controller/follow_joint_trajectory',
            callback_group=self.cb_group
        )
        
        # 订阅
        self.current_joints = None
        self.latest_rgb = None
        self.latest_camera_info = None
        self.latest_observations = None
        
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states',
            self.joint_callback, 10, callback_group=self.cb_group
        )
        
        self.rgb_sub = self.create_subscription(
            Image, '/camera/color/image_raw',
            self.rgb_callback, 10, callback_group=self.cb_group
        )
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo, '/camera/color/camera_info',
            self.camera_info_callback, 10, callback_group=self.cb_group
        )
        
        self.aruco_sub = self.create_subscription(
            String, '/commissioning/aruco/observations',
            self.aruco_callback, 10, callback_group=self.cb_group
        )
        
        self.get_logger().info('实机自动巡检初始化')
        self.get_logger().info(f'  安全速度: {self.safe_speed*100:.1f}%')
        self.get_logger().info(f'  最大速度: {self.max_speed*100:.1f}%')
        self.get_logger().info(f'  碰撞余量: {self.collision_margin_deg}°')
        self.get_logger().info(f'  目标ID: {self.target_ids}')
        self.get_logger().info(f'  输出目录: {self.output_dir}')
        
    def joint_callback(self, msg):
        self.current_joints = {
            'header': msg.header,
            'names': list(msg.name),
            'positions': list(msg.position),
            'velocities': list(msg.velocity) if msg.velocity else [],
        }
        
    def rgb_callback(self, msg):
        self.latest_rgb = msg
        
    def camera_info_callback(self, msg):
        self.latest_camera_info = msg
        
    def aruco_callback(self, msg):
        try:
            self.latest_observations = json.loads(msg.data)
        except json.JSONDecodeError:
            pass
            
    def wait_for_data(self, timeout_sec=10.0):
        """等待必要数据"""
        start = time.time()
        while rclpy.ok():
            if (self.current_joints and self.latest_rgb and 
                self.latest_camera_info and self.latest_observations is not None):
                return True
            if time.time() - start > timeout_sec:
                self.get_logger().error('超时：未收到完整数据')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return False
        
    def check_joint_limits(self, positions):
        """检查关节限位（预留5°安全余量）"""
        limits = [
            (-3.1, 3.1), (-2.268, 2.268), (-2.355, 2.355),
            (-3.1, 3.1), (-2.355, 2.355), (-3.1, 3.1)
        ]
        margin_rad = self.collision_margin_deg * 3.141592653589793 / 180.0
        
        for i, pos in enumerate(positions):
            lower, upper = limits[i]
            if pos < (lower + margin_rad) or pos > (upper - margin_rad):
                self.get_logger().error(
                    f'joint{i+1}={pos:.3f} 超出安全范围 '
                    f'[{lower+margin_rad:.3f}, {upper-margin_rad:.3f}]'
                )
                return False
        return True
        
    def call_plan_best_pose(self, marker_id):
        """调用视点选择服务"""
        if not self.plan_best_pose_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('plan_best_pose服务不可用')
            return None
            
        req = PlanBestPose.Request()
        req.marker_id = marker_id
        req.plan_execute = False  # 只返回候选，不执行
        
        self.get_logger().info(f'请求ID {marker_id}的最佳视点...')
        future = self.plan_best_pose_client.call_async(req)
        
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        
        if not future.done():
            self.get_logger().error('plan_best_pose超时')
            return None
            
        response = future.result()
        if not response.success:
            self.get_logger().warn(f'ID {marker_id}无可行视点')
            return None
            
        return response
        
    def execute_trajectory_safe(self, joint_goal, speed_scale):
        """安全执行轨迹"""
        # 检查目标是否在安全范围
        if not self.check_joint_limits(joint_goal):
            self.get_logger().error('目标超出安全范围，拒绝执行')
            return False
            
        # 构造FollowJointTrajectory goal
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = JointTrajectory()
        goal_msg.trajectory.joint_names = self.current_joints['names']
        
        # 起点（当前位置）
        start_point = JointTrajectoryPoint()
        start_point.positions = self.current_joints['positions']
        start_point.time_from_start.sec = 0
        
        # 终点
        end_point = JointTrajectoryPoint()
        end_point.positions = joint_goal
        # 简单时间估算：最大关节变化 / 速度
        max_delta = max(abs(a - b) for a, b in zip(
            self.current_joints['positions'], joint_goal
        ))
        duration_sec = max_delta / (speed_scale * 0.5)  # 假设标称0.5rad/s
        end_point.time_from_start.sec = int(duration_sec)
        end_point.time_from_start.nanosec = int((duration_sec % 1) * 1e9)
        
        goal_msg.trajectory.points = [start_point, end_point]
        
        self.get_logger().info(f'发送轨迹（速度{speed_scale*100:.1f}%，预计{duration_sec:.1f}s）')
        
        if not self.trajectory_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('FollowJointTrajectory action不可用')
            return False
            
        future = self.trajectory_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('轨迹被拒绝')
            return False
            
        self.get_logger().info('轨迹已接受，等待执行完成...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        
        result = result_future.result().result
        success = result.error_code == 0
        self.get_logger().info(f'执行{"成功" if success else "失败"}，error_code={result.error_code}')
        
        return success
        
    def save_observation(self, marker_id, phase):
        """保存观测数据"""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        prefix = self.output_dir / f'id_{marker_id}_{phase}_{timestamp}'
        
        # 保存关节状态
        if self.current_joints:
            with open(f'{prefix}_joints.json', 'w') as f:
                json.dump(self.current_joints, f, indent=2)
                
        # 保存ArUco观测
        if self.latest_observations:
            with open(f'{prefix}_aruco.json', 'w') as f:
                json.dump(self.latest_observations, f, indent=2)
                
        self.get_logger().info(f'已保存观测数据: {prefix}')
        
    def run_inspection(self):
        """执行完整巡检流程"""
        self.get_logger().info('=== 开始实机自动巡检 ===')
        
        # 1. 等待数据
        self.get_logger().info('等待传感器数据...')
        if not self.wait_for_data():
            return False
            
        self.get_logger().info('✓ 数据就绪')
        self.get_logger().info(f'  当前关节: {[f"{p:.3f}" for p in self.current_joints["positions"]]}')
        
        # 2. 检查当前ArUco观测
        detected_ids = [m['id'] for m in self.latest_observations if 'id' in m]
        self.get_logger().info(f'  检测到ID: {detected_ids}')
        
        # 3. 逐个目标处理
        results = []
        for target_id in self.target_ids:
            self.get_logger().info(f'\n--- 处理目标 ID {target_id} ---')
            
            if target_id not in detected_ids:
                self.get_logger().warn(f'ID {target_id}当前不可见，跳过')
                results.append({'id': target_id, 'status': 'not_visible'})
                continue
                
            # 调用视点选择
            response = self.call_plan_best_pose(target_id)
            if not response or len(response.joint_solution) == 0:
                self.get_logger().warn(f'ID {target_id}无可行视点')
                results.append({'id': target_id, 'status': 'no_solution'})
                continue
                
            joint_goal = list(response.joint_solution)
            self.get_logger().info(f'✓ 获得视点候选')
            self.get_logger().info(f'  目标关节: {[f"{p:.3f}" for p in joint_goal]}')
            
            # 可视化预览
            if self.viz_preview:
                self.get_logger().info('请在RViz中检查规划路径')
                user_input = input(f'确认执行ID {target_id}的运动? (y/N): ')
                if user_input.lower() != 'y':
                    self.get_logger().info('用户取消')
                    results.append({'id': target_id, 'status': 'user_cancelled'})
                    continue
                    
            # 执行运动
            success = self.execute_trajectory_safe(joint_goal, self.safe_speed)
            if not success:
                results.append({'id': target_id, 'status': 'execution_failed'})
                continue
                
            # 等待稳定
            time.sleep(1.0)
            
            # 保存观测
            self.save_observation(target_id, 'capture')
            results.append({'id': target_id, 'status': 'success'})
            
        # 4. 总结
        self.get_logger().info('\n=== 巡检完成 ===')
        success_count = sum(1 for r in results if r['status'] == 'success')
        self.get_logger().info(f'成功: {success_count}/{len(self.target_ids)}')
        
        # 保存总结
        summary_file = self.output_dir / 'inspection_summary.json'
        with open(summary_file, 'w') as f:
            json.dump({
                'timestamp': datetime.now().isoformat(),
                'target_ids': self.target_ids,
                'results': results,
                'success_count': success_count,
                'total_count': len(self.target_ids)
            }, f, indent=2)
            
        return success_count == len(self.target_ids)

def main(args=None):
    rclpy.init(args=args)
    node = HardwareAutoInspection()
    
    try:
        success = node.run_inspection()
        return 0 if success else 1
    except KeyboardInterrupt:
        node.get_logger().info('用户中断')
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    sys.exit(main())
