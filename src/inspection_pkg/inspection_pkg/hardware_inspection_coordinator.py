#!/usr/bin/env python3
"""
实机巡检协调器（2026-11-13）
功能：
1. 可视化预览全流程路径
2. 用户明确允许后执行自动巡检
3. 安全速度5%，碰撞检查预留5°余量
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import RobotTrajectory
import json
import sys
from pathlib import Path

class HardwareInspectionCoordinator(Node):
    """实机巡检协调器"""
    
    def __init__(self):
        super().__init__('hardware_inspection_coordinator')
        
        # 参数
        self.declare_parameter('safe_speed_percent', 5)
        self.declare_parameter('visualization_only', True)
        self.declare_parameter('collision_margin_deg', 5.0)
        self.declare_parameter('output_dir', '')
        
        self.safe_speed = self.get_parameter('safe_speed_percent').value
        self.viz_only = self.get_parameter('visualization_only').value
        self.collision_margin = self.get_parameter('collision_margin_deg').value
        self.output_dir = Path(self.get_parameter('output_dir').value)
        
        # MoveIt服务客户端
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        
        # FollowJointTrajectory action客户端
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/rm_group_controller/follow_joint_trajectory'
        )
        
        # 订阅当前状态
        self.current_joints = None
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )
        
        self.get_logger().info(f'实机巡检协调器初始化')
        self.get_logger().info(f'  安全速度: {self.safe_speed}%')
        self.get_logger().info(f'  碰撞余量: {self.collision_margin}°')
        self.get_logger().info(f'  仅可视化: {self.viz_only}')
        
    def joint_callback(self, msg):
        """保存当前关节状态"""
        self.current_joints = {
            'names': list(msg.name),
            'positions': list(msg.position)
        }
        
    def wait_for_current_state(self, timeout_sec=5.0):
        """等待获取当前关节状态"""
        import time
        start = time.time()
        while self.current_joints is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - start > timeout_sec:
                self.get_logger().error('超时：未收到joint_states')
                return False
        return True
        
    def check_joint_limits(self, positions):
        """检查关节是否在安全范围内（预留5°余量）"""
        limits = [
            (-3.1, 3.1),      # joint1
            (-2.268, 2.268),  # joint2
            (-2.355, 2.355),  # joint3
            (-3.1, 3.1),      # joint4
            (-2.355, 2.355),  # joint5
            (-3.1, 3.1),      # joint6
        ]
        
        margin_rad = self.collision_margin * 3.141592653589793 / 180.0
        
        for i, pos in enumerate(positions):
            lower, upper = limits[i]
            if pos < (lower + margin_rad) or pos > (upper - margin_rad):
                self.get_logger().warn(
                    f'joint{i+1}={pos:.3f}接近限位 [{lower:.3f}, {upper:.3f}]，'
                    f'安全余量{self.collision_margin}°'
                )
                return False
        return True

def main(args=None):
    rclpy.init(args=args)
    coordinator = HardwareInspectionCoordinator()
    
    try:
        if not coordinator.wait_for_current_state():
            return 1
            
        coordinator.get_logger().info('当前关节状态已获取')
        coordinator.get_logger().info('完整流程待实现')
        
    except KeyboardInterrupt:
        pass
    finally:
        coordinator.destroy_node()
        rclpy.shutdown()
    
    return 0

if __name__ == '__main__':
    sys.exit(main())
