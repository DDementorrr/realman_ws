"""Official deployed topics backed ONLY by Gazebo controller feedback/actions.

No SDK, serial or network device access. Refuses to run without use_sim_time.
MoveJ's Bool is command acceptance, never a fabricated reached-position result.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.duration import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from std_msgs.msg import Bool, Empty
from rm_ros_interfaces.msg import Movej, Jointpos, Jointspeed, Jointerrorcode, Jointenflag
from tf2_ros import Buffer, TransformListener
from rm65b_deployment_adapter.contract import ARM_NAMES, validate_arm


class SimBridge(Node):
    def __init__(self):
        super().__init__('deployed_sim_bridge')
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('deployed_sim_bridge requires use_sim_time=true (simulation only)')
        self.max_speed = float(self.declare_parameter('sim_joint_speed_deg_s', 20.0).value)
        self.movej_speed = float(self.declare_parameter('sim_movej_full_speed_deg_s', 10.0).value)
        if not 0 < self.max_speed <= 20 or not 0 < self.movej_speed <= self.max_speed:
            raise ValueError('simulation speeds must be positive and <=20 deg/s')
        self.arm = ActionClient(self, FollowJointTrajectory, '/rm_group_controller/follow_joint_trajectory')
        self.joints = {}; self.velocity = {}; self.received = 0.0; self.stamp = None
        self.handles = {}; self.pending = set(); self.stream = None
        self.arm_generation = 0
        self.target_p = 0; self.force = 40
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_subscription(Movej, '/rm_driver/movej_cmd', self.movej, 10)
        self.create_subscription(Jointpos, '/rm_driver/movej_canfd_cmd', self.canfd, 20)
        self.create_subscription(Empty, '/rm_driver/move_stop_cmd', self.stop, 10)
        self.movej_result = self.create_publisher(Bool, '/rm_driver/movej_result', 10)
        self.pose_pub = self.create_publisher(Pose, '/rm_driver/udp_arm_position', 10)
        self.speed_pub = self.create_publisher(Jointspeed, '/rm_driver/udp_joint_speed', 10)
        self.error_pub = self.create_publisher(Jointerrorcode, '/rm_driver/udp_joint_error_code', 10)
        self.enable_pub = self.create_publisher(Jointenflag, '/rm_driver/udp_joint_en_flag', 10)
        self.create_timer(.05, self.feedback)

    def fresh(self):
        if not self.stamp or time.monotonic() - self.received > .5:
            return False
        age = (self.get_clock().now() - Time.from_msg(self.stamp)).nanoseconds / 1e9
        return -.1 <= age <= .5 and all(n in self.joints for n in ARM_NAMES)

    def on_joints(self, msg):
        if len(msg.name) != len(msg.position) or any(not math.isfinite(x) for x in msg.position):
            return
        self.joints = dict(zip(msg.name, msg.position))
        self.velocity = dict(zip(msg.name, msg.velocity))
        self.received = time.monotonic(); self.stamp = msg.header.stamp

    def send(self, key, client, names, positions, seconds, accepted=None, generation=None):
        if not self.fresh() or not client.server_is_ready() or key in self.pending:
            if accepted: accepted(False)
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        point = JointTrajectoryPoint(); point.positions = list(map(float, positions))
        point.time_from_start = Duration(seconds=max(.15, seconds)).to_msg()
        goal.trajectory.points = [point]
        self.pending.add(key)
        def done(future):
            self.pending.discard(key)
            try:
                h = future.result()
                if h.accepted:
                    if key == 'arm' and generation is not None and generation != self.arm_generation:
                        h.cancel_goal_async()
                        if accepted: accepted(False)
                        return
                    self.handles[key] = h
                    h.get_result_async().add_done_callback(lambda _: self.handles.pop(key, None)
                                                           if self.handles.get(key) is h else None)
                if accepted: accepted(h.accepted)
            except Exception as exc:
                self.get_logger().error(str(exc))
                if accepted: accepted(False)
        client.send_goal_async(goal).add_done_callback(done)
        return True

    def movej(self, msg):
        ok = (validate_arm(msg.joint, msg.dof) and 1 <= msg.speed <= 100 and
              msg.trajectory_connect == 0 and not msg.block and 'arm' not in self.handles)
        if not ok or not self.fresh():
            self.movej_result.publish(Bool(data=False)); return
        self.stream = None
        self.arm_generation += 1
        generation = self.arm_generation
        delta = max(abs(self.joints[n]-q) for n,q in zip(ARM_NAMES,msg.joint))
        self.send('arm', self.arm, ARM_NAMES, msg.joint,
                  delta / math.radians(self.movej_speed * msg.speed/100),
                  lambda accepted: self.movej_result.publish(
                      Bool(data=accepted and generation == self.arm_generation)))

    def canfd(self, msg):
        # Only the deployed low-follow/no-expansion mode is emulated.
        if validate_arm(msg.joint, msg.dof) and not msg.follow and msg.expand == 0 and self.fresh():
            self.stream = list(msg.joint)
            if 'arm' not in self.pending:
                self.arm_generation += 1
                generation = self.arm_generation
                delta = max(abs(self.joints[n]-q) for n,q in zip(ARM_NAMES,self.stream))
                self.send('arm', self.arm, ARM_NAMES, self.stream,
                          delta / math.radians(self.max_speed), generation=generation)
        else:
            self.get_logger().warning('Rejected unsupported/stale CANFD command')

    def stop(self, _):
        self.stream = None
        self.arm_generation += 1
        h = self.handles.get('arm')
        if h is not None:
            h.cancel_goal_async()

    def feedback(self):
        if not self.fresh(): return
        self.speed_pub.publish(Jointspeed(joint_speed=[math.degrees(self.velocity.get(n,0.)) for n in ARM_NAMES]))
        self.error_pub.publish(Jointerrorcode(joint_error=[0]*6,dof=6))
        self.enable_pub.publish(Jointenflag(joint_en_flag=[True]*6))
        try:
            t = self.tf.lookup_transform('base_link','Link6',Time.from_msg(self.stamp))
            p = Pose(); p.position.x=t.transform.translation.x; p.position.y=t.transform.translation.y; p.position.z=t.transform.translation.z
            p.orientation=t.transform.rotation; self.pose_pub.publish(p)
        except Exception: pass


def main():
    rclpy.init(); node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if rclpy.ok():
            raise
        node.get_logger().debug(f'simulation bridge stopped with ROS context shutdown: {exc}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
