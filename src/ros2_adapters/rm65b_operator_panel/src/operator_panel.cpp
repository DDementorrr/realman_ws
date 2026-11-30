#include "rm65b_operator_panel/operator_panel.hpp"
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <moveit/robot_interaction/robot_interaction.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <QApplication>
#include <QBoxLayout>
#include <QHeaderView>
#include <QEvent>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QSignalBlocker>
#include <QDockWidget>
#include <QMainWindow>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QDebug>
#include <cmath>
#include <algorithm>
#include <vector>
#include <cstdlib>

namespace rm65b_operator_panel {
namespace {
constexpr const char* PREFIX = "/manipulation/rm65b/";
QDoubleSpinBox* spin(QWidget* parent, double lo, double hi, int decimals = 5) {
  auto* w = new QDoubleSpinBox(parent); w->setRange(lo, hi); w->setDecimals(decimals);
  w->setSingleStep(0.01); w->setKeyboardTracking(false); return w;
}
std::array<double, 6> xyzrpy(const Eigen::Isometry3d& t) {
  const auto q = Eigen::Quaterniond(t.rotation());
  tf2::Quaternion qt(q.x(), q.y(), q.z(), q.w()); double r, p, y;
  tf2::Matrix3x3(qt).getRPY(r, p, y);
  return {t.translation().x(), t.translation().y(), t.translation().z(), r, p, y};
}
moveit_rviz_plugin::MotionPlanningDisplay* findDisplay(rviz_common::DisplayGroup* group) {
  for (int i = 0; i < group->numDisplays(); ++i) {
    auto* d = group->getDisplayAt(i);
    if (auto* planning = qobject_cast<moveit_rviz_plugin::MotionPlanningDisplay*>(d)) return planning;
    if (auto* nested = qobject_cast<rviz_common::DisplayGroup*>(d))
      if (auto* found = findDisplay(nested)) return found;
  }
  return nullptr;
}
}
OperatorPanel::OperatorPanel(QWidget* parent) : Panel(parent) {
  // Select a real CJK font for this panel; never change RViz's global font.
  const QFontDatabase fonts;
  bool cjk_font = false;
  for (const auto& family : fonts.families(QFontDatabase::SimplifiedChinese)) {
    QFont candidate(font()); candidate.setFamily(family);
    if (!QFontMetrics(candidate).inFont(QChar(0x5173))) continue;  // 关
    setFont(candidate); cjk_font = true; break;
  }
  if (!cjk_font) qWarning() << "RM65B panel: CJK font missing; run scripts/setup_operator_panel_fonts.sh and restart RViz.";
  auto* layout = new QVBoxLayout(this);
  connection_ = new QLabel("等待 MoveIt", this);
  connection_->setWordWrap(true); layout->addWidget(connection_);
  poses_ = new QTableWidget(5, 6, this); poses_->setObjectName("tcp_table");
  poses_->setHorizontalHeaderLabels({"X m", "Y m", "Z m", "Roll rad", "Pitch rad", "Yaw rad"});
  poses_->setVerticalHeaderLabels({"当前 TCP", "目标 TCP", "物体/基座", "物体/TCP", "TCP 编辑"});
  for (int r = 0; r < 4; ++r) for (int c = 0; c < 6; ++c) {
    auto* item = new QTableWidgetItem("--"); item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    poses_->setItem(r, c, item);
  }
  for (int c = 0; c < 6; ++c) {
    auto* w = spin(this, c < 3 ? -5.0 : -M_PI, c < 3 ? 5.0 : M_PI);
    w->setObjectName(QString("tcp_edit_%1").arg(c)); pose_edits_.push_back(w); poses_->setCellWidget(4, c, w);
  }
  poses_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  poses_->setMinimumHeight(185); poses_->setMaximumHeight(205); layout->addWidget(poses_);
  auto* buttons = new QHBoxLayout;
  pose_apply_ = new QPushButton("应用 TCP", this); pose_apply_->setObjectName("apply_tcp");
  auto* copy = new QPushButton("读取当前", this); copy->setObjectName("copy_current");
  buttons->addWidget(pose_apply_); buttons->addWidget(copy); layout->addLayout(buttons);
  joints_ = new QTableWidget(0, 6, this); joints_->setObjectName("joint_table");
  joints_->setHorizontalHeaderLabels({"关节", "当前 rad", "目标 rad", "模型上限\nrad/s", "请求上限\nrad/s", "生效上限\nrad/s"});
  joints_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  joints_->setMinimumHeight(220); layout->addWidget(joints_);
  joint_apply_ = new QPushButton("应用关节", this); joint_apply_->setObjectName("apply_joints");
  layout->addWidget(joint_apply_);
  auto* speed = new QHBoxLayout; speed->addWidget(new QLabel("TCP 上限 m/s", this));
  tcp_limit_ = spin(this, 0, 2, 4); tcp_limit_->setObjectName("tcp_speed_limit"); tcp_limit_->setValue(0.1);
  tcp_limit_->setSingleStep(0.05); tcp_limit_->setSpecialValueText("不限"); speed->addWidget(tcp_limit_);
  speed->addWidget(new QLabel("规划倍率", this));
  requested_scale_ = spin(this, 0.000001, 1, 6); requested_scale_->setObjectName("requested_velocity_scaling");
  requested_scale_->setSingleStep(0.05); requested_scale_->setValue(0.1); speed->addWidget(requested_scale_);
  layout->addLayout(speed);
  limits_apply_ = new QPushButton("应用限速", this); limits_apply_->setObjectName("apply_limits"); layout->addWidget(limits_apply_);
  limits_label_ = new QLabel("限速：--", this); limits_label_->setWordWrap(true); layout->addWidget(limits_label_);
  layout->addWidget(new QLabel("目标来自当前视觉观测或手动输入", this));
  inspection_plan_ = new QPushButton("求取景位姿并移动", this);
  inspection_plan_->setObjectName("inspection_plan_viewpoint");
  inspection_align_ = new QPushButton("视觉对准", this);
  inspection_align_->setObjectName("inspection_align_target");
  auto* inspection_task_buttons = new QHBoxLayout;
  inspection_task_buttons->addWidget(inspection_plan_);
  inspection_task_buttons->addWidget(inspection_align_);
  layout->addLayout(inspection_task_buttons);
  status_ = new QLabel("未连接", this); status_->setObjectName("operator_status"); status_->setWordWrap(true); layout->addWidget(status_);
  connect(pose_apply_, &QPushButton::clicked, this, [this] {
    if (!actual_) return;
    tf2::Quaternion q; q.setRPY(pose_edits_[3]->value(), pose_edits_[4]->value(), pose_edits_[5]->value());
    geometry_msgs::msg::PoseStamped p; p.header.frame_id = base_; p.header.stamp = node_->now();
    p.pose.position.x = pose_edits_[0]->value(); p.pose.position.y = pose_edits_[1]->value(); p.pose.position.z = pose_edits_[2]->value();
    p.pose.orientation.x = q.x(); p.pose.orientation.y = q.y(); p.pose.orientation.z = q.z(); p.pose.orientation.w = q.w(); applyPose(p);
  });
  connect(copy, &QPushButton::clicked, this, [this] {
    if (!actual_ || !freshJoints()) return;
    const auto values = xyzrpy(actual_->getGlobalLinkTransform(base_).inverse() * actual_->getGlobalLinkTransform(tcp_));
    for (size_t i = 0; i < 6; ++i) pose_edits_[i]->setValue(values[i]);
    for (size_t i = 0; i < variables_.size(); ++i) joint_edits_[i]->setValue(actual_->getVariablePosition(variables_[i]));
  });
  connect(joint_apply_, &QPushButton::clicked, this, &OperatorPanel::applyJoints);
  connect(limits_apply_, &QPushButton::clicked, this, &OperatorPanel::applyLimits);
  connect(tcp_limit_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this] { limits_dirty_ = true; invalidate(); });
  connect(requested_scale_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this] { limits_dirty_ = true; invalidate(); });
  connect(inspection_plan_, &QPushButton::clicked, this, [this] { callInspection("plan_best_pose"); });
  connect(inspection_align_, &QPushButton::clicked, this, [this] { callInspection("align_to_target"); });
  auto* deployed_controls = new QHBoxLayout;
  movej_speed_ = spin(this, 1, 100, 0); movej_speed_->setValue(20); movej_speed_->setObjectName("deployed_movej_speed");
  movej_speed_->setPrefix("MoveJ % ");
  movej_send_ = new QPushButton("发送关节 MoveJ", this); movej_send_->setObjectName("deployed_send_movej");
  stop_button_ = new QPushButton("停止", this); stop_button_->setObjectName("deployed_stop");
  deployed_controls->addWidget(movej_speed_); deployed_controls->addWidget(movej_send_); deployed_controls->addWidget(stop_button_);
  layout->addLayout(deployed_controls);
  auto* inspection_controls = new QHBoxLayout;
  measure_button_ = new QPushButton("测量目标", this); measure_button_->setObjectName("deployed_measure");
  photo_button_ = new QPushButton("拍照并测偏差", this); photo_button_->setObjectName("deployed_photo");
  inspection_controls->addWidget(measure_button_); inspection_controls->addWidget(photo_button_); layout->addLayout(inspection_controls);
  driver_status_ = new QLabel(this); driver_status_->setObjectName("deployed_driver_feedback"); driver_status_->setWordWrap(true); layout->addWidget(driver_status_);
  gripper_status_ = new QLabel(this); gripper_status_->setObjectName("deployed_gripper_feedback"); gripper_status_->setWordWrap(true); layout->addWidget(gripper_status_);
  connect(movej_send_, &QPushButton::clicked, this, [this] {
    if (!deployed_ || !actual_ || !freshJoints() || !goal_valid_) { notice("MoveJ：目标或实际反馈无效"); return; }
    const auto now = std::chrono::steady_clock::now();
    for (const auto& key : {"error", "enable"})
      if (!driver_received_.count(key) || std::chrono::duration<double>(now-driver_received_[key]).count()>2) {
        notice("MoveJ：驱动报警/使能反馈缺失或过期"); return;
      }
    if (driver_errors_.size()!=6 || driver_enabled_.size()!=6 ||
        std::any_of(driver_errors_.begin(),driver_errors_.end(),[](auto e){return e!=0;}) ||
        std::any_of(driver_enabled_.begin(),driver_enabled_.end(),[](bool e){return !e;})) {
      notice("MoveJ：驱动未使能或存在报警"); return;
    }
    rm_ros_interfaces::msg::Movej msg; msg.dof=6; msg.speed=static_cast<uint8_t>(movej_speed_->value());
    msg.block=false; msg.trajectory_connect=0;
    const auto goal=display_->getQueryGoalState();
    for (int i=1;i<=6;++i) msg.joint.push_back(goal->getVariablePosition("joint"+std::to_string(i)));
    movej_pub_->publish(msg); notice("已发送 MoveJ；等待真实关节反馈，命令应答不表示到位");
  });
  connect(stop_button_, &QPushButton::clicked, this, [this] { if (stop_pub_) { stop_pub_->publish(std_msgs::msg::Empty()); notice("已发布运动停止请求；请查看实际反馈"); } });
  connect(measure_button_, &QPushButton::clicked, this, [this] { callInspection("measure"); });
  connect(photo_button_, &QPushButton::clicked, this, [this] { callInspection("snap_measure"); });
  connect(&timer_, &QTimer::timeout, this, &OperatorPanel::tick);
}
OperatorPanel::~OperatorPanel() { timer_.stop(); if (node_) executor_.remove_node(node_); }
void OperatorPanel::onInitialize() {
  auto raw = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const bool sim = raw->has_parameter("use_sim_time") && raw->get_parameter("use_sim_time").as_bool();
  node_ = std::make_shared<rclcpp::Node>("rm65b_operator_panel", rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", sim)}));
  const char* profile_env = std::getenv("RM65B_INTERFACE_PROFILE");
  const bool profile_param = raw->has_parameter("interface_profile") &&
      raw->get_parameter("interface_profile").as_string() == "deployed";
  deployed_ = profile_param || (profile_env && std::string(profile_env) == "deployed");
  if (deployed_) movej_speed_->setValue(1);
  RCLCPP_INFO(node_->get_logger(), "RViz interface profile: %s", deployed_ ? "deployed" : "simulation");
  const std::vector<QWidget*> deployed_widgets{movej_speed_, movej_send_, stop_button_, measure_button_, photo_button_, driver_status_, gripper_status_, inspection_plan_, inspection_align_};
  for (auto* w : deployed_widgets) w->setVisible(deployed_);
  if (deployed_) {
    poses_->setVerticalHeaderLabels({"Link6 FK", "目标 Link6", "扩展目标/基座", "扩展目标/Link6", "Link6 编辑"});
    movej_pub_=node_->create_publisher<rm_ros_interfaces::msg::Movej>("/rm_driver/movej_cmd",10);
    stop_pub_=node_->create_publisher<std_msgs::msg::Empty>("/rm_driver/move_stop_cmd",10);
    driver_pose_sub_=node_->create_subscription<geometry_msgs::msg::Pose>("/rm_driver/udp_arm_position",10,[this](geometry_msgs::msg::Pose::ConstSharedPtr m){driver_pose_=*m;driver_received_["pose"]=std::chrono::steady_clock::now();});
    speed_sub_=node_->create_subscription<rm_ros_interfaces::msg::Jointspeed>("/rm_driver/udp_joint_speed",10,[this](rm_ros_interfaces::msg::Jointspeed::ConstSharedPtr m){driver_speeds_.assign(m->joint_speed.begin(),m->joint_speed.end());driver_received_["speed"]=std::chrono::steady_clock::now();});
    error_sub_=node_->create_subscription<rm_ros_interfaces::msg::Jointerrorcode>("/rm_driver/udp_joint_error_code",10,[this](rm_ros_interfaces::msg::Jointerrorcode::ConstSharedPtr m){driver_errors_.assign(m->joint_error.begin(),m->joint_error.end());driver_received_["error"]=std::chrono::steady_clock::now();});
    enable_sub_=node_->create_subscription<rm_ros_interfaces::msg::Jointenflag>("/rm_driver/udp_joint_en_flag",10,[this](rm_ros_interfaces::msg::Jointenflag::ConstSharedPtr m){driver_enabled_.clear();for(auto e:m->joint_en_flag)driver_enabled_.push_back(e!=0);driver_received_["enable"]=std::chrono::steady_clock::now();});
    movej_result_sub_=node_->create_subscription<std_msgs::msg::Bool>("/rm_driver/movej_result",10,[this](std_msgs::msg::Bool::ConstSharedPtr m){notice(m->data?"MoveJ 命令已接受（不代表到位）":"MoveJ 命令拒绝/失败");});
    gripper_status_sub_=node_->create_subscription<std_msgs::msg::String>("/ctag2f120/feedback",10,[this](std_msgs::msg::String::ConstSharedPtr m){gripper_status_->setText("CTAG："+QString::fromStdString(m->data));driver_received_["gripper"]=std::chrono::steady_clock::now();});
    for(const auto& name:{"measure","snap_measure","plan_best_pose","align_to_target"}) inspection_clients_[name]=node_->create_client<std_srvs::srv::Trigger>(std::string("/inspection/vision/")+name);
  }
  executor_.add_node(node_);
  tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_, node_, false);
  auto qos = rclcpp::QoS(1).reliable().transient_local();
  auto publisher = [this, &qos](const std::string& suffix) { return node_->create_publisher<geometry_msgs::msg::PoseStamped>(std::string(PREFIX) + suffix, qos); };
  current_pub_ = publisher("current_pose"); goal_pub_ = publisher("goal_pose"); requested_pub_ = publisher("ik_target_pose");
  // Live observations must not be replayed as retained task snapshots.
  object_base_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(std::string(PREFIX) + "object_in_base", 10);
  object_tcp_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(std::string(PREFIX) + "object_in_tcp", 10);
  goal_joints_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(std::string(PREFIX) + "goal_joints", qos);
  status_pub_ = node_->create_publisher<std_msgs::msg::String>(std::string(PREFIX) + "panel_status", qos);
  limits_pub_ = node_->create_publisher<std_msgs::msg::String>(std::string(PREFIX) + "planning_limits", qos);
  joints_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr p) {
    last_joints_ = *p; joints_received_ = std::chrono::steady_clock::now(); received_joints_ = true;
  });
  input_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(std::string(PREFIX) + "set_goal_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr p) { applyPose(*p); });
  goal_joints_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(std::string(PREFIX) + "set_goal_joints", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr p) {
    if (!initialized_ || !freshJoints()) { notice("等待有效关节反馈"); return; }
    try {
      if (p->name.size() != p->position.size()) throw std::runtime_error("关节名称与角度数量不一致");
      moveit::core::RobotState candidate(*actual_);
      for (size_t i = 0; i < p->name.size(); ++i) {
        if (std::find(variables_.begin(), variables_.end(), p->name[i]) == variables_.end() || !std::isfinite(p->position[i]))
          throw std::runtime_error("关节目标包含未知名称或非有限角度");
        candidate.setVariablePosition(p->name[i], p->position[i]);
      }
      candidate.update();
      if (!candidate.satisfiesBounds(group_)) throw std::runtime_error("关节目标超出模型限位");
      if (display_->getPlanningSceneRO()->isStateColliding(candidate, group_name_)) throw std::runtime_error("关节目标与当前规划场景碰撞");
      display_->setQueryGoalState(candidate); syncGoal(); notice("关节目标已更新；请在原生 MoveIt 面板中 Plan");
    } catch (const std::exception& e) { invalidate(); notice(QString("关节目标拒绝：") + e.what()); }
  });
  live_object_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>("/inspection/adapter/target_pose", rclcpp::SensorDataQoS(), [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr p) { receiveObject(*p); });
  // Per-frame target_visible is diagnostic. Expire the last actual observation
  // after the bounded hold below instead of clearing on an individual miss.
  QTimer::singleShot(0, this, [this] {
    auto* dock = qobject_cast<QDockWidget*>(parentWidget());
    auto* window = dock ? qobject_cast<QMainWindow*>(dock->parentWidget()) : nullptr;
    if (window) {
      window->addDockWidget(Qt::RightDockWidgetArea, dock);
      dock->setMinimumWidth(620);
      window->resizeDocks({dock}, {650}, Qt::Horizontal);
    }
  });
  timer_.start(40);
}
bool OperatorPanel::bindDisplay() {
  if (display_ && native_ && initialized_ && display_->getRobotModel()) return true;
  display_ = findDisplay(getDisplayContext()->getRootDisplayGroup());
  if (!display_ || !display_->getRobotModel() || !display_->getRobotInteraction() ||
      !display_->getQueryGoalStateHandler() || !display_->getQueryStartStateHandler()) return false;
  for (auto* w : QApplication::allWidgets()) if (auto* f = qobject_cast<moveit_rviz_plugin::MotionPlanningFrame*>(w)) { native_ = f; break; }
  if (!native_) return false;
  native_scale_ = native_->findChild<QDoubleSpinBox*>("velocity_scaling_factor");
  execute_ = native_->findChild<QPushButton*>("execute_button");
  plan_ = native_->findChild<QPushButton*>("plan_button");
  plan_execute_ = native_->findChild<QPushButton*>("plan_and_execute_button");
  if (!native_scale_ || !execute_ || !plan_ || !plan_execute_) { notice("原生 MoveIt 控件版本不兼容；面板未接管目标"); return false; }
  native_scale_->setDecimals(6); native_scale_->setRange(0.000001, 1.0); native_scale_->setSingleStep(0.01);
  { QSignalBlocker block(requested_scale_); requested_scale_->setValue(native_scale_->value()); }
  for (auto* button : {execute_.data(), plan_.data(), plan_execute_.data()}) button->installEventFilter(this);
  connect(display_, &moveit_rviz_plugin::MotionPlanningDisplay::queryGoalStateChanged, this, &OperatorPanel::syncGoal, Qt::QueuedConnection);
  connect(native_, &moveit_rviz_plugin::MotionPlanningFrame::planningFinished, this, [this] {
    // The native worker enables Execute before this queued signal. Our timer
    // may already have disabled it; inspect the native result, then restore it.
    auto* result = native_->findChild<QLabel*>("result_label");
    const bool success = result && result->text().startsWith("Time:");
    plan_valid_ = success && planning_revision_ == revision_ && goal_valid_ && !limits_dirty_;
    execute_->setEnabled(plan_valid_ && freshJoints());
  }, Qt::QueuedConnection);
  connect(plan_, &QPushButton::clicked, this, [this] { planning_revision_ = revision_; plan_valid_ = false; execute_->setEnabled(false); });
  connect(native_scale_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double value) {
    if (syncing_) return;
    invalidate();
    { QSignalBlocker block(requested_scale_); requested_scale_->setValue(value); }
    if (initialized_ && value > cap_) { QSignalBlocker block(native_scale_); native_scale_->setValue(cap_); }
    if (initialized_) publishLimits();
  });
  const auto topic = display_->getRobotInteraction()->getServerTopic() + "/feedback";
  marker_sub_ = node_->create_subscription<visualization_msgs::msg::InteractiveMarkerFeedback>(topic, 10, [this](visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr p) {
    if (p->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE || p->marker_name.find("goal") == std::string::npos) return;
    geometry_msgs::msg::PoseStamped requested; requested.header = p->header; requested.pose = p->pose;
    requested_pub_->publish(requested);
  });
  initializeModel(); return initialized_;
}
void OperatorPanel::initializeModel() {
  model_ = display_->getRobotModel(); group_name_ = display_->getCurrentPlanningGroup();
  group_ = model_->getJointModelGroup(group_name_);
  if (!group_ || (group_name_ != "rm65_arm" && group_name_ != "rm_group") || !model_->hasLinkModel(base_)) { notice("面板需要 rm65_arm/rm_group 规划组与 base_link"); return; }
  tcp_ = "Link6";
  if (deployed_) {
    const char* configured_tip = std::getenv("RM65B_DEPLOYED_TIP");
    if (configured_tip && *configured_tip) {
      if (!model_->hasLinkModel(configured_tip)) { notice("部署末端坐标系不在机器人模型中"); return; }
      tcp_ = configured_tip;
      poses_->setVerticalHeaderLabels({QString::fromStdString(tcp_) + " FK", "目标末端", "扩展目标/基座", "扩展目标/末端", "末端编辑"});
    }
  }
  actual_ = std::make_unique<moveit::core::RobotState>(model_); actual_->setToDefaultValues(); actual_->update();
  variables_ = group_->getVariableNames(); joints_->setRowCount(static_cast<int>(variables_.size()));
  limits_supported_ = true;
  for (size_t i = 0; i < variables_.size(); ++i) {
    const auto& b = model_->getVariableBounds(variables_[i]); vmax_.push_back(b.max_velocity_);
    if (!b.velocity_bounded_ || !std::isfinite(b.max_velocity_) || b.max_velocity_ <= 0) limits_supported_ = false;
    auto* position = spin(this, b.position_bounded_ ? b.min_position_ : -2*M_PI, b.position_bounded_ ? b.max_position_ : 2*M_PI);
    position->setObjectName(QString("joint_edit_%1").arg(i)); joint_edits_.push_back(position); joints_->setCellWidget(i, 2, position);
    auto* limit = spin(this, 0.00001, std::max(0.00001, b.max_velocity_), 6); limit->setValue(b.max_velocity_);
    limit->setObjectName(QString("joint_limit_%1").arg(i)); limit_edits_.push_back(limit); joints_->setCellWidget(i, 4, limit);
    connect(limit, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this] { limits_dirty_ = true; invalidate(); });
    for (int c : {0, 1, 3, 5}) {
      auto* item = new QTableWidgetItem(c == 0 ? QString::fromStdString(variables_[i]) : c == 3 ? QString::number(b.max_velocity_, 'f', 5) : "--");
      item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable); joints_->setItem(i, c, item);
    }
  }
  // For a serial revolute chain, the sum of downstream origin lengths bounds each
  // translational Jacobian column for every configuration, including between waypoints.
  std::map<std::string, double> radii; double radius = 0;
  for (auto* link = model_->getLinkModel(tcp_); link && link->getParentJointModel(); link = link->getParentLinkModel()) {
    const auto* joint = link->getParentJointModel();
    if (joint->getType() == moveit::core::JointModel::REVOLUTE) radii[joint->getName()] = radius;
    else if (joint->getType() != moveit::core::JointModel::FIXED) limits_supported_ = false;
    radius += link->getJointOriginTransform().translation().norm();
  }
  for (const auto& name : variables_) {
    const auto* joint = model_->getJointOfVariable(name);
    if (!radii.count(joint->getName())) limits_supported_ = false;
    radii_.push_back(radii[joint->getName()]);
  }
  initialized_ = true;
  connection_->setText(QString("%1 | TCP %2 | %3").arg(QString::fromStdString(base_), QString::fromStdString(tcp_), QString::fromStdString(group_name_)));
  applyLimits(); syncGoal();
}
void OperatorPanel::invalidate() {
  ++revision_; plan_valid_ = false;
  if (execute_) execute_->setEnabled(false);
  if (display_ && initialized_) display_->dropVisualizedTrajectory();
}
void OperatorPanel::guardNativeControls() {
  if (execute_ && (!plan_valid_ || limits_dirty_ || !goal_valid_ || !freshJoints())) execute_->setEnabled(false);
}
bool OperatorPanel::eventFilter(QObject* obj, QEvent* event) {
  if (event->type() == QEvent::MouseButtonPress || event->type() == QEvent::KeyPress) {
    if (obj == execute_ || obj == plan_ || obj == plan_execute_) {
      if (!initialized_ || !freshJoints() || !goal_valid_ || limits_dirty_ || !limits_supported_ ||
          display_->getCurrentPlanningGroup() != group_name_ || (obj == execute_ && !plan_valid_)) {
        notice("未就绪或计划已过期"); return true;
      }
      if (obj == plan_ || obj == plan_execute_) {
        display_->setQueryStartState(*actual_);
        plan_valid_ = false;
      }
    }
  }
  return Panel::eventFilter(obj, event);
}
bool OperatorPanel::freshJoints() const {
  if (!received_joints_ || !initialized_) return false;
  if (std::chrono::duration<double>(std::chrono::steady_clock::now() - joints_received_).count() > 2.0) return false;
  const double age = (node_->now() - rclcpp::Time(last_joints_.header.stamp, node_->get_clock()->get_clock_type())).seconds();
  if (!std::isfinite(age) || age < -0.1 || age > 2.0) return false;
  for (const auto& name : variables_) {
    auto it = std::find(last_joints_.name.begin(), last_joints_.name.end(), name);
    const auto index = std::distance(last_joints_.name.begin(), it);
    if (it == last_joints_.name.end() || size_t(index) >= last_joints_.position.size() || !std::isfinite(last_joints_.position[index])) return false;
  }
  return true;
}
geometry_msgs::msg::PoseStamped OperatorPanel::stamped(const Eigen::Isometry3d& t, const std::string& frame) const {
  geometry_msgs::msg::PoseStamped p; p.header.frame_id = frame; p.header.stamp = node_->now(); p.pose = tf2::toMsg(t); return p;
}
Eigen::Isometry3d OperatorPanel::inBase(const geometry_msgs::msg::PoseStamped& p) {
  if (p.header.frame_id.empty()) throw std::runtime_error("frame_id 不能为空");
  const auto& a = p.pose; const double norm = std::sqrt(a.orientation.x*a.orientation.x + a.orientation.y*a.orientation.y + a.orientation.z*a.orientation.z + a.orientation.w*a.orientation.w);
  if (!std::isfinite(a.position.x) || !std::isfinite(a.position.y) || !std::isfinite(a.position.z) || !std::isfinite(norm) || norm < 1e-9) throw std::runtime_error("位姿包含非有限值或无效四元数");
  auto pose = a; pose.orientation.x /= norm; pose.orientation.y /= norm; pose.orientation.z /= norm; pose.orientation.w /= norm;
  Eigen::Isometry3d t; tf2::fromMsg(pose, t);
  if (p.header.frame_id != base_) t = tf2::transformToEigen(static_cast<tf2::BufferCore&>(*tf_).lookupTransform(base_, p.header.frame_id, tf2::TimePoint(std::chrono::nanoseconds(rclcpp::Time(p.header.stamp).nanoseconds())))) * t;
  return t;
}
void OperatorPanel::applyPose(const geometry_msgs::msg::PoseStamped& p) {
  requested_pub_->publish(p);
  if (!initialized_ || !freshJoints()) { notice("等待有效关节反馈"); return; }
  try {
    const auto target = actual_->getGlobalLinkTransform(base_) * inBase(p);
    moveit::core::RobotState candidate(*actual_);
    if (!candidate.setFromIK(group_, target, tcp_, 0.1)) throw std::runtime_error("IK 无解");
    candidate.update();
    if (!candidate.satisfiesBounds(group_)) throw std::runtime_error("IK 超出关节限位");
    if (display_->getPlanningSceneRO()->isStateColliding(candidate, group_name_)) throw std::runtime_error("IK 目标与场景碰撞");
    display_->setQueryGoalState(candidate); syncGoal(); notice("目标已更新");
  } catch (const std::exception& e) { invalidate(); notice(QString("目标拒绝：") + e.what()); }
}
void OperatorPanel::applyJoints() {
  if (!initialized_ || !freshJoints()) { notice("等待有效关节反馈"); return; }
  moveit::core::RobotState candidate(*actual_);
  for (size_t i = 0; i < variables_.size(); ++i) candidate.setVariablePosition(variables_[i], joint_edits_[i]->value());
  candidate.update();
  if (!candidate.satisfiesBounds(group_) || display_->getPlanningSceneRO()->isStateColliding(candidate, group_name_)) { invalidate(); notice("目标超限或碰撞"); return; }
  display_->setQueryGoalState(candidate); syncGoal(); notice("关节目标已更新");
}
void OperatorPanel::syncGoal() {
  if (!initialized_ || !display_ || display_->getCurrentPlanningGroup() != group_name_) return;
  const auto query_goal = display_->getQueryGoalState(); if (!query_goal) return;
  moveit::core::RobotState goal(*query_goal); goal.update();
  std::vector<double> q; goal.copyJointGroupPositions(group_, q);
  if (q.size() == last_goal_.size() && std::equal(q.begin(), q.end(), last_goal_.begin(), [](double a, double b) { return std::abs(a-b) < 1e-7; })) return;
  last_goal_ = q; invalidate();
  goal_valid_ = goal.satisfiesBounds(group_) && !display_->getPlanningSceneRO()->isStateColliding(goal, group_name_);
  const auto t = goal.getGlobalLinkTransform(base_).inverse() * goal.getGlobalLinkTransform(tcp_);
  displayPose(1, t); const auto values = xyzrpy(t);
  for (size_t i = 0; i < 6; ++i) { QSignalBlocker b(pose_edits_[i]); pose_edits_[i]->setValue(values[i]); }
  for (size_t i = 0; i < q.size(); ++i) { QSignalBlocker b(joint_edits_[i]); joint_edits_[i]->setValue(q[i]); }
  goal_pub_->publish(stamped(t, base_));
  sensor_msgs::msg::JointState msg; msg.header.stamp = node_->now(); msg.name = variables_; msg.position = q; goal_joints_pub_->publish(msg);
  notice(goal_valid_ ? "目标已更新" : "目标超限或碰撞");
}
void OperatorPanel::applyLimits() {
  if (!initialized_ || !limits_supported_) { notice("限速模型不支持"); return; }
  joint_cap_ = 1.0; tcp_bound_ = 0.0;
  for (size_t i = 0; i < vmax_.size(); ++i) {
    joint_cap_ = std::min(joint_cap_, limit_edits_[i]->value()/vmax_[i]);
    tcp_bound_ += radii_[i]*vmax_[i];
  }
  cap_ = std::min(1.0, joint_cap_);
  if (tcp_limit_->value() > 0 && tcp_bound_ > 0) cap_ = std::min(cap_, tcp_limit_->value()/tcp_bound_);
  cap_ = std::floor(cap_*1e6)/1e6;
  if (cap_ < 1e-6) { limits_dirty_ = true; invalidate(); notice("限速低于支持精度"); return; }
  // Keep the user's request separate from the constrained value. Reusing the
  // previous effective value would make a low TCP cap permanently latch slow speed.
  syncing_ = true; native_scale_->setValue(std::min(requested_scale_->value(), cap_)); syncing_ = false;
  limits_dirty_ = false; invalidate(); publishLimits(); notice("限速已更新，需 Plan");
}
void OperatorPanel::publishLimits() {
  QJsonObject data; QJsonArray requested, effective, radii, names;
  const double scale = native_scale_->value();
  const double tcp_scale_cap = tcp_limit_->value() > 0 && tcp_bound_ > 0 ? tcp_limit_->value()/tcp_bound_ : 1.0;
  for (size_t i = 0; i < vmax_.size(); ++i) {
    requested.append(limit_edits_[i]->value()); effective.append(vmax_[i]*scale); radii.append(radii_[i]); names.append(QString::fromStdString(variables_[i]));
    joints_->item(i, 5)->setText(QString::number(vmax_[i]*scale, 'f', 6));
  }
  data["joint_names"] = names; data["requested_rad_s"] = requested; data["effective_rad_s"] = effective;
  data["jacobian_radius_bounds_m"] = radii; data["tcp_translation_m_s"] = tcp_limit_->value(); data["native_velocity_scaling"] = scale;
  data["requested_velocity_scaling"] = requested_scale_->value(); data["maximum_velocity_scaling"] = cap_;
  data["joint_velocity_scale_cap"] = joint_cap_; data["tcp_geometry_bound_m_s_at_scale_1"] = tcp_bound_;
  data["tcp_velocity_scale_cap"] = tcp_scale_cap;
  data["tcp_limit_enabled"] = tcp_limit_->value() > 0;
  data["scope"] = "this RViz native MotionPlanning only; conservative common scaling";
  std_msgs::msg::String msg; msg.data = QJsonDocument(data).toJson(QJsonDocument::Compact).toStdString(); limits_pub_->publish(msg);
  QString limiter = "规划倍率";
  if (joint_cap_ < 1.0 && joint_cap_ <= tcp_scale_cap) limiter = "关节上限";
  else if (tcp_limit_->value() > 0 && tcp_scale_cap < 1.0) limiter = "TCP几何上限";
  limits_label_->setText(QString("倍率 %1 / 可用上限 %2（%3）")
      .arg(scale, 0, 'f', 6).arg(cap_, 0, 'f', 6).arg(limiter));
}
void OperatorPanel::receiveObject(const geometry_msgs::msg::PoseStamped& p) {
  const auto now = std::chrono::steady_clock::now();
  const double period = std::chrono::duration<double>(now-object_received_).count();
  if (received_object_ && period > 0 && period < 2.0)
    object_period_sec_ = .8*object_period_sec_ + .2*period;
  object_ = p; object_received_ = now; received_object_ = true;
  object_pending_ = true;
}
void OperatorPanel::displayPose(int row, const Eigen::Isometry3d& t) {
  const auto values = xyzrpy(t); for (int c = 0; c < 6; ++c) poses_->item(row, c)->setText(QString::number(values[c], 'f', 5));
}
void OperatorPanel::notice(const QString& message) {
  status_->setText(message);
  if (status_pub_) { std_msgs::msg::String msg; msg.data = message.toStdString(); status_pub_->publish(msg); }
}
void OperatorPanel::callInspection(const std::string& name) {
  auto client = inspection_clients_.find(name);
  if (inspection_pending_ || client == inspection_clients_.end() || !client->second->service_is_ready()) {
    notice("巡检服务未就绪或正在处理");
    return;
  }
  inspection_pending_ = true;
  notice(QString::fromStdString("巡检服务：" + name));
  client->second->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        inspection_pending_ = false;
        try {
          const auto result = future.get();
          notice(QString(result->success ? "巡检返回成功：" : "巡检返回失败：") +
                 QString::fromStdString(result->message));
        } catch (const std::exception& error) {
          notice(QString("巡检服务异常：") + error.what());
        }
      });
}
void OperatorPanel::updateDriverStatus() {
  const auto now=std::chrono::steady_clock::now();
  auto fresh=[&](const std::string& key){return driver_received_.count(key) && std::chrono::duration<double>(now-driver_received_[key]).count()<=2.;};
  QString text="驱动反馈（接收时效；Pose 无源时间/frame）：";
  if(fresh("pose")) text+=QString("TCP[%1,%2,%3]m ").arg(driver_pose_.position.x,0,'f',4).arg(driver_pose_.position.y,0,'f',4).arg(driver_pose_.position.z,0,'f',4);
  else text+="TCP过期/缺失 ";
  if(fresh("speed")) { text+="速度°/s["; for(auto v:driver_speeds_)text+=QString::number(v,'f',2)+" "; text+="] "; } else text+="速度过期/缺失 ";
  if(fresh("error")) { text+="错误["; for(auto e:driver_errors_)text+=QString::number(e)+" ";text+="] "; } else text+="错误过期/缺失 ";
  if(fresh("enable")) { text+="使能[";for(bool e:driver_enabled_)text+=e?"1 ":"0 ";text+="]"; } else text+="使能过期/缺失";
  driver_status_->setText(text);
  if(!fresh("gripper")) gripper_status_->setText("CTAG：反馈过期/未启动可选适配器（不以目标值补位）");
}
void OperatorPanel::tick() {
  executor_.spin_some(std::chrono::milliseconds(2));
  if (deployed_) {
    updateDriverStatus();
    const bool can_call=!inspection_pending_;
    inspection_plan_->setEnabled(can_call && inspection_clients_["plan_best_pose"]->service_is_ready());
    inspection_align_->setEnabled(can_call && inspection_clients_["align_to_target"]->service_is_ready());
    measure_button_->setEnabled(can_call && inspection_clients_["measure"]->service_is_ready());
    photo_button_->setEnabled(can_call && inspection_clients_["snap_measure"]->service_is_ready());
    movej_send_->setEnabled(!inspection_pending_ && freshJoints() && goal_valid_);
  }
  if (++ticks_ % 2) return;
  if (!bindDisplay()) return;
  // Signal notifications cover normal RViz edits. This low-rate check also
  // recovers if a target update notification is missed during reconfiguration.
  syncGoal();
  if (!freshJoints()) {
    for (int c = 0; c < 6; ++c) poses_->item(0, c)->setText("反馈过期/缺失");
    for (int row : {2, 3}) for (int c = 0; c < 6; ++c) poses_->item(row, c)->setText("反馈过期/缺失");
    for (size_t i = 0; i < variables_.size(); ++i) joints_->item(i, 1)->setText("--");
    guardNativeControls(); return;
  }
  for (size_t i = 0; i < last_joints_.name.size() && i < last_joints_.position.size(); ++i)
    if (std::find(model_->getVariableNames().begin(), model_->getVariableNames().end(), last_joints_.name[i]) != model_->getVariableNames().end() && std::isfinite(last_joints_.position[i])) actual_->setVariablePosition(last_joints_.name[i], last_joints_.position[i]);
  actual_->update(); const auto tcp_base = actual_->getGlobalLinkTransform(base_).inverse() * actual_->getGlobalLinkTransform(tcp_);
  displayPose(0, tcp_base); auto current = stamped(tcp_base, base_); current.header.stamp = last_joints_.header.stamp; current_pub_->publish(current);
  for (size_t i = 0; i < variables_.size(); ++i) joints_->item(i, 1)->setText(QString::number(actual_->getVariablePosition(variables_[i]), 'f', 5));
  try {
    const double age = (node_->now() - rclcpp::Time(object_.header.stamp, node_->get_clock()->get_clock_type())).seconds();
    const double hold = std::clamp(4*object_period_sec_, 1.5, 2.0);
    if (!received_object_ || age < -0.1 || age > hold || std::chrono::duration<double>(std::chrono::steady_clock::now()-object_received_).count() > hold) throw std::runtime_error("物体输入过期/缺失");
    if (object_pending_) {
      auto base_object = inBase(object_); auto tcp_object = tcp_base.inverse()*base_object;
      displayPose(2, base_object); displayPose(3, tcp_object);
      auto b = stamped(base_object, base_); b.header.stamp = object_.header.stamp; object_base_pub_->publish(b);
      auto t = stamped(tcp_object, tcp_); t.header.stamp = object_.header.stamp; object_tcp_pub_->publish(t);
      object_pending_ = false;
    }
  } catch (const std::exception&) {
    for (int row : {2, 3}) for (int c = 0; c < 6; ++c) poses_->item(row, c)->setText("未识别/输入过期");
  }
  guardNativeControls();
}
}
PLUGINLIB_EXPORT_CLASS(rm65b_operator_panel::OperatorPanel, rviz_common::Panel)
