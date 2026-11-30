#pragma once
#include <rviz_common/panel.hpp>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.h>
#include <moveit/motion_planning_rviz_plugin/motion_planning_frame.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <rm_ros_interfaces/msg/movej.hpp>
#include <rm_ros_interfaces/msg/jointspeed.hpp>
#include <rm_ros_interfaces/msg/jointerrorcode.hpp>
#include <rm_ros_interfaces/msg/jointenflag.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <QPointer>
#include <QTimer>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QTableWidget>
#include <QPushButton>
#include <QComboBox>
#include <chrono>

namespace rm65b_operator_panel {
class OperatorPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit OperatorPanel(QWidget* parent = nullptr);
  void onInitialize() override;
  ~OperatorPanel() override;
private:
  bool eventFilter(QObject*, QEvent*) override;
  void tick();
  bool bindDisplay();
  void initializeModel();
  void syncGoal();
  void invalidate();
  void applyPose(const geometry_msgs::msg::PoseStamped&);
  void applyJoints();
  void applyLimits();
  void receiveObject(const geometry_msgs::msg::PoseStamped&);
  void notice(const QString&);
  bool freshJoints() const;
  geometry_msgs::msg::PoseStamped stamped(const Eigen::Isometry3d&, const std::string&) const;
  Eigen::Isometry3d inBase(const geometry_msgs::msg::PoseStamped&);
  void displayPose(int row, const Eigen::Isometry3d&);
  void publishLimits();
  void guardNativeControls();
  void callInspection(const std::string& name);
  void updateDriverStatus();
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr input_sub_, live_object_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr goal_joints_sub_;
  rclcpp::Subscription<visualization_msgs::msg::InteractiveMarkerFeedback>::SharedPtr marker_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pub_, goal_pub_, requested_pub_, object_base_pub_, object_tcp_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr goal_joints_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, limits_pub_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Movej>::SharedPtr movej_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr driver_pose_sub_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointspeed>::SharedPtr speed_sub_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointerrorcode>::SharedPtr error_sub_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointenflag>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr movej_result_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripper_status_sub_;
  std::map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> inspection_clients_;
  std::vector<double> driver_speeds_;
  std::vector<uint16_t> driver_errors_;
  std::vector<bool> driver_enabled_;
  geometry_msgs::msg::Pose driver_pose_;
  std::map<std::string, std::chrono::steady_clock::time_point> driver_received_;
  bool deployed_ = false, inspection_pending_ = false;
  QLabel *driver_status_, *gripper_status_;
  QPushButton *movej_send_, *stop_button_, *measure_button_, *photo_button_;
  QDoubleSpinBox* movej_speed_;
  QPointer<moveit_rviz_plugin::MotionPlanningDisplay> display_;
  QPointer<moveit_rviz_plugin::MotionPlanningFrame> native_;
  QPointer<QDoubleSpinBox> native_scale_;
  QPointer<QPushButton> execute_, plan_, plan_execute_;
  QTimer timer_;
  QTableWidget *poses_, *joints_;
  QLabel *status_, *connection_, *limits_label_;
  QDoubleSpinBox *tcp_limit_, *requested_scale_;
  QPushButton *pose_apply_, *joint_apply_, *limits_apply_, *inspection_plan_, *inspection_align_;
  std::vector<QDoubleSpinBox*> pose_edits_, joint_edits_, limit_edits_;
  std::vector<std::string> variables_;
  std::vector<double> vmax_, radii_, last_goal_;
  moveit::core::RobotModelConstPtr model_;
  std::unique_ptr<moveit::core::RobotState> actual_;
  const moveit::core::JointModelGroup* group_ = nullptr;
  std::string base_ = "base_link", tcp_, group_name_;
  sensor_msgs::msg::JointState last_joints_;
  geometry_msgs::msg::PoseStamped object_;
  std::chrono::steady_clock::time_point joints_received_{}, object_received_{};
  bool initialized_ = false, received_joints_ = false, received_object_ = false;
  bool object_pending_ = false;
  double object_period_sec_ = 0.25;
  bool limits_dirty_ = false, goal_valid_ = true, limits_supported_ = false;
  bool plan_valid_ = false, syncing_ = false;
  double cap_ = 1.0, joint_cap_ = 1.0, tcp_bound_ = 0.0;
  std::uint64_t revision_ = 0, planning_revision_ = 0;
  int ticks_ = 0;
};
}
