// Integration fixture: loads the real RViz/MoveIt widgets against a simulation.
// It only runs when explicitly invoked; no test-command subscriber is shipped.
#include <rviz_common/visualization_frame.hpp>
#include "rm65b_operator_panel/operator_panel.hpp"
#include <rviz_rendering/render_window.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/srv/get_interactive_markers.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <moveit/robot_interaction/robot_interaction.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <QApplication>
#include <QTimer>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTableWidget>
#include <QLabel>
#include <QTest>
#include <QScreen>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QFile>
#include <QRawFont>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <chrono>
#include <execinfo.h>
#include <signal.h>
#include <unistd.h>

int main(int argc, char** argv) {
  signal(SIGSEGV, +[](int){void* trace[40];int n=backtrace(trace,40);backtrace_symbols_fd(trace,n,2);_exit(139);});
  QApplication::setAttribute(Qt::AA_UseDesktopOpenGL);
  QApplication app(argc, argv);
  if (argc < 3) { std::cerr << "native_panel_probe CONFIG OUTPUT_PREFIX [--ros-args ...]\nnative_panel_probe --font-only OUTPUT_PREFIX\n"; return 2; }
  const QString config = argv[1], output = argv[2];
  const bool replan_only = app.arguments().contains("--mtc-replan-only");
  const bool replan_test = replan_only || app.arguments().contains("--mtc-replan");
  // Font-only regression: construct the actual plugin without a scene, plan or motion.
  if (config == "--font-only") {
    rclcpp::init(argc, argv);
    bool ok = true;
    {
      rm65b_operator_panel::OperatorPanel panel;
      panel.resize(660, 880); panel.show(); app.processEvents();
      QJsonObject result; QJsonArray missing; int checked = 0;
      auto check = [&](const QString& text, const QFont& font) {
        const auto raw = QRawFont::fromFont(font);
        for (uint codepoint : text.toUcs4()) {
          if (codepoint < 128) continue;
          ++checked;
          if (codepoint == 0xfffd || !raw.supportsCharacter(codepoint)) {
            missing.append(QString("U+%1").arg(codepoint, 4, 16, QChar('0'))); ok = false;
          }
        }
      };
      for (auto* w : panel.findChildren<QLabel*>()) check(w->text(), w->font());
      for (auto* w : panel.findChildren<QPushButton*>()) check(w->text(), w->font());
      for (auto* table : panel.findChildren<QTableWidget*>()) {
        for (int c = 0; c < table->columnCount(); ++c)
          if (auto* item = table->horizontalHeaderItem(c)) check(item->text(), table->font());
        for (int r = 0; r < table->rowCount(); ++r)
          if (auto* item = table->verticalHeaderItem(r)) check(item->text(), table->font());
      }
      const bool screenshot = panel.grab().save(output + ".png");
      ok = ok && checked > 0 && screenshot;
      result["accepted"] = ok; result["font_family"] = panel.font().family();
      result["checked_non_ascii_characters"] = checked; result["missing_glyphs"] = missing;
      result["screenshot_saved"] = screenshot;
      QFile file(output + ".json");
      if (!file.open(QIODevice::WriteOnly)) ok = false;
      else file.write(QJsonDocument(result).toJson());
      std::cout << QJsonDocument(result).toJson().toStdString();
    }
    rclcpp::shutdown(); return ok ? 0 : 1;
  }
  rviz_common::ros_integration::RosClientAbstraction ros;
  auto abstraction = ros.init(argc, argv, "rviz_panel_probe", false);
  auto frame = std::make_unique<rviz_common::VisualizationFrame>(abstraction);
  frame->setApp(&app); frame->setSplashPath(""); frame->initialize(abstraction, config); frame->resize(1900, 1000); frame->show();
  auto node = std::make_shared<rclcpp::Node>("panel_probe_observer", rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  rclcpp::executors::SingleThreadedExecutor exec; exec.add_node(node);
  // No robot or execution server: verify the real panel's discovery and
  // diagnostic recovery without dispatching a plan or motion request.
  if (app.arguments().contains("--task-services")) {
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr plan_service, replan_service, execute_service;
    auto status = node->create_publisher<std_msgs::msg::String>("/pick_place/planning_status", rclcpp::QoS(1).transient_local());
    auto callback = [](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr) {
      throw std::runtime_error("service discovery test must never dispatch a request");
    };
    auto send = [&](const char* value) { std_msgs::msg::String msg; msg.data=value; status->publish(msg); };
    int stage=0, ticks=0;
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&] {
      exec.spin_some(std::chrono::milliseconds(2));
      if (++ticks>250) { std::cerr<<"FAIL task services stage "<<stage<<std::endl; app.exit(1); return; }
      rm65b_operator_panel::OperatorPanel* panel=nullptr;
      for (auto* w: QApplication::allWidgets())
        if ((panel=qobject_cast<rm65b_operator_panel::OperatorPanel*>(w))) break;
      if (!panel) return;
      auto* replan=panel->findChild<QPushButton*>("replan_pick_place");
      auto* execute=panel->findChild<QPushButton*>("execute_pick_place");
      auto* label=panel->findChild<QLabel*>("pick_place_planning_status");
      switch(stage) {
      case 0:
        if (!label->text().contains("执行服务未启动")) return;
        if (replan->isEnabled()||execute->isEnabled()) { app.exit(1); return; }
        replan_service=node->create_service<std_srvs::srv::Trigger>("/pick_place/replan",callback);
        execute_service=node->create_service<std_srvs::srv::Trigger>("/pick_place/execute",callback);
        ++stage; break;
      case 1:
        if (!label->text().contains("MTC 规划服务未启动")) return;
        if (replan->isEnabled()||execute->isEnabled()) { app.exit(1); return; }
        plan_service=node->create_service<std_srvs::srv::Trigger>("/pick_place/plan",callback);
        send("state: ready\ndetail: test-candidate"); ++stage; break;
      case 2:
        if (!replan->isEnabled()||!execute->isEnabled()) return;
        send("state: planning\ndetail: test-planning"); ++stage; break;
      case 3:
        if (replan->isEnabled()||execute->isEnabled()) return;
        send("state: failed\ndetail: test-failure"); ++stage; break;
      case 4:
        if (!replan->isEnabled()||!execute->isEnabled()||!label->text().contains("test-failure")) return;
        plan_service.reset(); ++stage; break;
      case 5:
        if (!label->text().contains("MTC 规划服务未启动")||replan->isEnabled()||execute->isEnabled()) return;
        QJsonObject result; result["accepted"]=true;
        result["reason"]="missing services, discovery recovery, planning interlock, failed-plan retry and planner loss";
        QFile file(output+".json");file.open(QIODevice::WriteOnly);file.write(QJsonDocument(result).toJson());
        frame->grab().save(output+".png");
        std::cout<<"PASS real panel service discovery and planning interlocks; no requests dispatched"<<std::endl;
        timer.stop(); app.exit(0); break;
      }
    });
    timer.start(100);const int result=app.exec();timer.stop();exec.remove_node(node);frame.reset();ros.shutdown();return result;
  }
  geometry_msgs::msg::PoseStamped current, accepted, object_base, object_tcp;
  sensor_msgs::msg::JointState actual;
  moveit_msgs::msg::DisplayTrajectory trajectory;
  QJsonObject limits, result; QJsonArray passed;
  YAML::Node mtc_report;
  std::string previous_candidate;
  auto mtc_sub = node->create_subscription<std_msgs::msg::String>("/pick_place/planning_metrics", rclcpp::QoS(1).transient_local().reliable(),
    [&](std_msgs::msg::String::ConstSharedPtr p) { mtc_report = YAML::Load(p->data); });
  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  auto sub_current = node->create_subscription<geometry_msgs::msg::PoseStamped>("/manipulation/rm65b/current_pose", qos, [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr p){current=*p;});
  auto sub_goal = node->create_subscription<geometry_msgs::msg::PoseStamped>("/manipulation/rm65b/goal_pose", qos, [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr p){accepted=*p;});
  int object_messages = 0;
  auto sub_object_base = node->create_subscription<geometry_msgs::msg::PoseStamped>("/manipulation/rm65b/object_in_base", 10, [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr p){object_base=*p; ++object_messages;});
  auto sub_object_tcp = node->create_subscription<geometry_msgs::msg::PoseStamped>("/manipulation/rm65b/object_in_tcp", 10, [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr p){object_tcp=*p;});
  int valid_frames=0, invalid_frames=0, monitor_samples=0, monitor_empty=0;
  auto visibility_sub = node->create_subscription<std_msgs::msg::Bool>("/perception/target_visible",10,
    [&](std_msgs::msg::Bool::ConstSharedPtr p){if(p->data)++valid_frames;else ++invalid_frames;});
  auto sub_joints = node->create_subscription<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS(), [&](sensor_msgs::msg::JointState::ConstSharedPtr p){actual=*p;});
  auto sub_traj = node->create_subscription<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path", 10, [&](moveit_msgs::msg::DisplayTrajectory::ConstSharedPtr p){trajectory=*p;});
  auto sub_limits = node->create_subscription<std_msgs::msg::String>("/manipulation/rm65b/planning_limits", qos, [&](std_msgs::msg::String::ConstSharedPtr p){limits=QJsonDocument::fromJson(QByteArray::fromStdString(p->data)).object();});
  auto input = node->create_publisher<geometry_msgs::msg::PoseStamped>("/manipulation/rm65b/set_goal_pose", 10);
  const bool live_object_test = app.arguments().contains("--live-object-only");
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr live_fixture, task_fixture, truth_fixture;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr visible_fixture;
  geometry_msgs::msg::PoseStamped observation;
  if (live_object_test) {
    if (!node->get_publishers_info_by_topic("/perception/object_pose_live").empty())
      throw std::runtime_error("live-object fixture requires a basic simulation without a vision publisher");
    live_fixture=node->create_publisher<geometry_msgs::msg::PoseStamped>("/perception/object_pose_live",10);
    task_fixture=node->create_publisher<geometry_msgs::msg::PoseStamped>("/object_pose",qos);
    truth_fixture=node->create_publisher<geometry_msgs::msg::PoseStamped>("/pick_place/sim/object_pose",10);
    visible_fixture=node->create_publisher<std_msgs::msg::Bool>("/perception/target_visible",10);
  }
  QPointer<QPushButton> plan, execute; QPointer<QWidget> panel;
  QPointer<moveit_rviz_plugin::MotionPlanningDisplay> display;
  rclcpp::Publisher<visualization_msgs::msg::InteractiveMarkerFeedback>::SharedPtr feedback;
  rclcpp::Client<visualization_msgs::srv::GetInteractiveMarkers>::SharedPtr markers;
  geometry_msgs::msg::PoseStamped before;
  double initial_j1=0, target_j1=0; int stage=0, stage_ticks=0, total=0;
  double low_speed_scale=0, raised_speed_scale=0;
  bool marker_requested=false, marker_response=false; std::string marker_name;
  auto click = [&](const char* name) { auto* w=panel->findChild<QPushButton*>(name); if(!w) throw std::runtime_error(name); QTest::mouseClick(w, Qt::LeftButton); };
  auto edit = [&](const char* name)->QDoubleSpinBox* {auto* w=panel->findChild<QDoubleSpinBox*>(name); if(!w) throw std::runtime_error(name);return w;};
  auto passed_test=[&](const char* name){passed.append(name);std::cout<<"PASS "<<name<<std::endl;};
  auto finish=[&](bool ok, const QString& reason){
    result["accepted"]=ok;result["reason"]=reason;result["checks"]=passed;result["limits"]=limits;
    QFile f(output+".json");f.open(QIODevice::WriteOnly);f.write(QJsonDocument(result).toJson());f.close();
    frame->grab().save(output+".png");
    frame->getRenderWindow()->captureScreenShot((output+"-scene.png").toStdString());std::cout<<(ok?"ACCEPTED ":"FAILED ")<<reason.toStdString()<<std::endl;
    app.exit(ok?0:1);
  };
  QTimer timer;
  QObject::connect(&timer, &QTimer::timeout, [&]{
    exec.spin_some(std::chrono::milliseconds(2)); ++total; ++stage_ticks;
    try {
      if(total>(replan_test ? 6000 : 1000)) { finish(false,QString("timeout stage %1").arg(stage));timer.stop();return; }
      if(!panel) {
        for(auto* w:QApplication::allWidgets()) {
          if(w->metaObject()->className()==QString("rm65b_operator_panel::OperatorPanel")) panel=w;
          if(auto* button=qobject_cast<QPushButton*>(w)) {if(button->objectName()=="plan_button")plan=button;if(button->objectName()=="execute_button")execute=button;}
        }
        auto* root=frame->getManager()->getRootDisplayGroup();
        for(int i=0;i<root->numDisplays();++i) if(auto* d=qobject_cast<moveit_rviz_plugin::MotionPlanningDisplay*>(root->getDisplayAt(i)))display=d;
      }
      if(!panel||!plan||!execute||!display||current.header.frame_id.empty()||!display->getRobotModel()||limits.isEmpty()||actual.position.empty())return;
      if (app.arguments().contains("--live-monitor-only")) {
        if (object_base.header.frame_id.empty()) return;
        auto* table=panel->findChild<QTableWidget*>("tcp_table");
        bool numeric=false;table->item(2,0)->text().toDouble(&numeric);
        ++monitor_samples;if(!numeric)++monitor_empty;
        if(monitor_samples<200)return;
        result["valid_frames"]=valid_frames;result["invalid_frames"]=invalid_frames;
        result["display_samples"]=monitor_samples;result["empty_samples"]=monitor_empty;
        finish(monitor_empty==0 && valid_frames>10,"real camera visual display stability without motion");
        timer.stop();return;
      }
      if (live_object_test) {
        auto* table=panel->findChild<QTableWidget*>("tcp_table");
        auto publish_live=[&] {
          observation.header.frame_id="base_link";observation.header.stamp=node->now();
          observation.pose.position.x=.43;observation.pose.position.y=-.18;observation.pose.position.z=.37;
          observation.pose.orientation.w=1.;live_fixture->publish(observation);
        };
        if (stage==0) {
          auto bogus=observation;bogus.header.frame_id="base_link";bogus.header.stamp=node->now();
          bogus.pose.position.x=4.;bogus.pose.orientation.w=1.;task_fixture->publish(bogus);truth_fixture->publish(bogus);
          if (stage_ticks<15) return;
          if (object_messages) throw std::runtime_error("panel consumed frozen known/truth input");
          passed_test("known task coordinates and simulator truth cannot populate object display");
          publish_live();stage=1;stage_ticks=0;
        } else if (stage==1) {
          if (stage_ticks<3 || object_messages<1 || object_tcp.header.frame_id.empty()) return;
          if (object_messages!=1 || object_base.header.stamp!=observation.header.stamp || object_tcp.header.stamp!=observation.header.stamp)
            throw std::runtime_error("observation was re-stamped or republished without a new detection");
          if (std::abs(table->item(2,0)->text().toDouble()-.43)>1e-5) throw std::runtime_error("live coordinate display incorrect");
          passed_test("one detection produces one coordinate update with original image stamp");
          std_msgs::msg::Bool lost;lost.data=false;visible_fixture->publish(lost);stage=2;stage_ticks=0;
        } else if (stage==2) {
          if (stage_ticks==3) {
            if (table->item(2,0)->text().contains("未识别") || object_messages!=1)
              throw std::runtime_error("short detection gap cleared the displayed observation");
            passed_test("short detection gaps keep the last observation without republishing it");
          }
          if (stage_ticks<20) return;
          if (!table->item(2,0)->text().contains("未识别") || object_messages!=1)
            throw std::runtime_error("lost recognition retained visible coordinates or published a pose");
          passed_test("sustained recognition loss expires coordinates and stops pose output");
          publish_live();stage=3;stage_ticks=0;
        } else if (stage==3) {
          if (stage_ticks<30) return;
          if (object_messages!=2 || !table->item(2,0)->text().contains("过期"))
            throw std::runtime_error("reacquisition or image-stop expiry failed");
          passed_test("new recognition restores output; stopped image input expires display");
          finish(true,"live-only object display passed without motion");timer.stop();
        }
        return;
      }
      if (replan_test) {
        auto* replan = panel->findChild<QPushButton*>("replan_pick_place");
        auto* task_execute = panel->findChild<QPushButton*>("execute_pick_place");
        auto* task_status = panel->findChild<QLabel*>("pick_place_planning_status");
        if (!replan || !task_execute || !task_status) throw std::runtime_error("MTC controls missing");
        auto current_j1 = [&] {
          return actual.position.at(std::distance(actual.name.begin(), std::find(actual.name.begin(), actual.name.end(), "joint1")));
        };
        auto verify_mtc = [&] {
          if (!mtc_report["selected_id"] || mtc_report["selected_id"].as<std::string>() == previous_candidate)
            throw std::runtime_error("replan reused archived candidate");
          const double bound_start = mtc_report["binding"]["start_positions"]["joint1"].as<double>();
          if (std::abs(bound_start-current_j1()) > .01) throw std::runtime_error("MTC start does not match new feedback");
          previous_candidate = mtc_report["selected_id"].as<std::string>();
        };
        switch (stage) {
        case 0:
          if (!replan->isEnabled()) break;
          initial_j1 = current_j1();
          if (mtc_report["selected_id"]) previous_candidate = mtc_report["selected_id"].as<std::string>();
          click("replan_pick_place");
          if (task_execute->isEnabled()) throw std::runtime_error("execute allowed while replanning");
          stage=1; stage_ticks=0; break;
        case 1:
          if (stage_ticks < 10 || !replan->isEnabled()) break;
          if (!task_status->text().contains("就绪")) throw std::runtime_error(task_status->text().toStdString());
          verify_mtc();
          if (std::abs(current_j1()-initial_j1) > .002) throw std::runtime_error("replan caused motion");
          passed_test("panel replan publishes a fresh MTC candidate without execution");
          if (replan_only) {
            if (!task_execute->isEnabled()) throw std::runtime_error("task Execute stayed disabled after replan");
            finish(true,"panel replan and task Execute discovery passed without motion");timer.stop();break;
          }
          click("copy_current"); edit("joint_edit_0")->setValue(initial_j1+.04); click("apply_joints");
          target_j1=edit("joint_edit_0")->value(); trajectory.trajectory.clear();
          QTest::mouseClick(plan,Qt::LeftButton); stage=2; stage_ticks=0; break;
        case 2:
          if (stage_ticks<15 || !execute->isEnabled() || trajectory.trajectory.empty()) break;
          QTest::mouseClick(execute,Qt::LeftButton); stage=3; stage_ticks=0; break;
        case 3:
          if (stage_ticks<20 || std::abs(current_j1()-target_j1)>.003) break;
          if (!replan->isEnabled()) break;
          passed_test("native A-B execution changes simulated start while retaining camera visibility");
          click("replan_pick_place"); stage=4; stage_ticks=0; break;
        case 4:
          if (stage_ticks<10 || !replan->isEnabled()) break;
          if (!task_status->text().contains("就绪")) throw std::runtime_error(task_status->text().toStdString());
          verify_mtc();
          if (std::abs(current_j1()-target_j1)>.003) throw std::runtime_error("second replan caused motion");
          passed_test("same panel and planner regenerate MTC from changed actual joints and a new camera snapshot");
          result["candidate_id"]=QString::fromStdString(previous_candidate);
          finish(true,"MTC replan from two simulated starts passed");timer.stop();break;
        }
        return;
      }
      switch(stage) {
      case 0:
        initial_j1=actual.position.at(std::distance(actual.name.begin(), std::find(actual.name.begin(), actual.name.end(), "joint1"))); click("copy_current");
        edit("joint_edit_0")->setValue(initial_j1+0.04);click("apply_joints");target_j1=edit("joint_edit_0")->value();
        passed_test("plugin loaded and actual feedback/FK available");stage=1;stage_ticks=0;break;
      case 1:
        if(stage_ticks<8)break;
        if(std::abs(display->getQueryGoalState()->getVariablePosition("joint1")-target_j1)>1e-4)throw std::runtime_error("native goal did not follow joint editor");
        if(std::abs(actual.position.at(std::distance(actual.name.begin(), std::find(actual.name.begin(), actual.name.end(), "joint1")))-initial_j1)>0.002)throw std::runtime_error("editing caused motion");
        passed_test("joint edit synchronizes native goal without execution");
        input->publish(accepted); before=accepted;stage=2;stage_ticks=0;break;
      case 2:
        if(stage_ticks<10)break;
        if(std::abs(accepted.pose.position.x-before.pose.position.x)>0.002)throw std::runtime_error("preview topic IK mismatch");
        passed_test("terminal preview pose performs IK without motion");
        edit("tcp_edit_0")->setValue(4);click("apply_tcp");stage=3;stage_ticks=0;break;
      case 3:
        if(stage_ticks<5)break;
        if(std::abs(accepted.pose.position.x-before.pose.position.x)>0.002)throw std::runtime_error("failed IK replaced accepted target");
        passed_test("unreachable IK refused and prior goal retained");
        click("copy_current");edit("joint_edit_0")->setValue(initial_j1+0.04);click("apply_joints");
        if(edit("tcp_speed_limit")->maximum()<2.0||edit("requested_velocity_scaling")->maximum()!=1.0||edit("joint_limit_0")->maximum()<3.0)
          throw std::runtime_error("speed input range unexpectedly restricted");
        edit("requested_velocity_scaling")->setValue(1);edit("tcp_speed_limit")->setValue(0.1);click("apply_limits");
        stage=10;stage_ticks=0;break;
      case 10:
        if(stage_ticks<5)break;
        low_speed_scale=limits["native_velocity_scaling"].toDouble();
        if(low_speed_scale<=0||limits["requested_velocity_scaling"].toDouble()!=1.0)throw std::runtime_error("requested scaling was overwritten by cap");
        passed_test("editable TCP, joint and planning-factor ranges retain user request");
        edit("tcp_speed_limit")->setValue(0.5);click("apply_limits");stage=11;stage_ticks=0;break;
      case 11:
        if(stage_ticks<5)break;
        raised_speed_scale=limits["native_velocity_scaling"].toDouble();
        if(raised_speed_scale<low_speed_scale*4.9||raised_speed_scale>low_speed_scale*5.1)throw std::runtime_error("raising TCP limit did not restore effective speed");
        result["low_speed_scale"]=low_speed_scale;result["raised_speed_scale"]=raised_speed_scale;
        passed_test("raising TCP cap from 0.1 to 0.5 restores a fivefold scaling");
        edit("joint_limit_0")->setValue(0.03);click("apply_limits");stage=12;stage_ticks=0;break;
      case 12:
        if(stage_ticks<5)break;
        if(limits["effective_rad_s"].toArray()[0].toDouble()>0.030001||limits["native_velocity_scaling"].toDouble()>=raised_speed_scale)
          throw std::runtime_error("joint request no longer constrains speed");
        passed_test("joint request still constrains effective speed");
        edit("joint_limit_0")->setValue(edit("joint_limit_0")->maximum());click("apply_limits");stage=13;stage_ticks=0;break;
      case 13:
        if(stage_ticks<5)break;
        if(std::abs(limits["native_velocity_scaling"].toDouble()-raised_speed_scale)>1e-6)throw std::runtime_error("raising joint limit left speed latched low");
        passed_test("raising joint cap restores speed without editing native factor");
        edit("tcp_speed_limit")->setValue(0);edit("requested_velocity_scaling")->setValue(0.8);click("apply_limits");stage=14;stage_ticks=0;break;
      case 14:
        if(stage_ticks<5)break;
        if(limits["tcp_limit_enabled"].toBool()||std::abs(limits["native_velocity_scaling"].toDouble()-0.8)>1e-6)
          throw std::runtime_error("TCP opt-out or independent planning factor failed");
        passed_test("TCP opt-out preserves joint caps and independent 0.8 planning factor");
        edit("joint_edit_0")->setValue(initial_j1+0.2);click("apply_joints");
        edit("tcp_speed_limit")->setValue(0.5);edit("requested_velocity_scaling")->setValue(1);click("apply_limits");
        trajectory.trajectory.clear();QTest::mouseClick(plan,Qt::LeftButton);stage=15;stage_ticks=0;break;
      case 15:
        if(stage_ticks<15||!execute->isEnabled()||trajectory.trajectory.empty())break;
        {
          const auto& jt=trajectory.trajectory[0].joint_trajectory;
          const auto effective=limits["effective_rad_s"].toArray(),radii=limits["jacobian_radius_bounds_m"].toArray(),names=limits["joint_names"].toArray();
          if(jt.points.size()<2)throw std::runtime_error("raised-speed plan is empty");
          for(const auto& p:jt.points){
            if(p.velocities.size()!=jt.joint_names.size())throw std::runtime_error("raised-speed plan lacks velocity data");
            double bound=0;
            for(size_t i=0;i<jt.joint_names.size();++i)for(int k=0;k<names.size();++k)if(names[k].toString().toStdString()==jt.joint_names[i]){
              if(std::abs(p.velocities[i])>effective[k].toDouble()*1.01+1e-6)throw std::runtime_error("raised-speed plan exceeds joint cap");
              bound+=radii[k].toDouble()*std::abs(p.velocities[i]);
            }
            if(bound>0.501)throw std::runtime_error("raised-speed plan exceeds TCP cap");
          }
        }
        if(std::abs(actual.position.at(std::distance(actual.name.begin(),std::find(actual.name.begin(),actual.name.end(),"joint1")))-initial_j1)>0.002)
          throw std::runtime_error("speed edits or high-speed planning caused motion");
        passed_test("native raised-speed Plan obeys caps without executing");
        edit("joint_edit_0")->setValue(target_j1);click("apply_joints");
        edit("requested_velocity_scaling")->setValue(0.1);edit("joint_limit_0")->setValue(0.12);edit("tcp_speed_limit")->setValue(0.1);click("apply_limits");
        trajectory.trajectory.clear();QTest::mouseClick(plan,Qt::LeftButton);stage=4;stage_ticks=0;break;
      case 4:
        if(!execute->isEnabled()||trajectory.trajectory.empty())break;
        if(trajectory.trajectory[0].joint_trajectory.points.size()<2)throw std::runtime_error("empty native plan");
        {
          const auto effective=limits["effective_rad_s"].toArray(),radii=limits["jacobian_radius_bounds_m"].toArray();
          const auto names=limits["joint_names"].toArray();const auto& jt=trajectory.trajectory[0].joint_trajectory;
          double bound=0;
          for(const auto& p:jt.points) {
            if(p.velocities.size()!=jt.joint_names.size())throw std::runtime_error("trajectory missing velocities");
            double tcp=0;
            for(size_t i=0;i<jt.joint_names.size();++i)for(int k=0;k<names.size();++k)if(names[k].toString().toStdString()==jt.joint_names[i]){
              if(std::abs(p.velocities[i])>effective[k].toDouble()*1.01+1e-6)throw std::runtime_error("planned joint velocity exceeds panel cap");
              tcp+=radii[k].toDouble()*std::abs(p.velocities[i]);
            }
            bound=std::max(bound,tcp);
          }
          if(bound>0.101)throw std::runtime_error("TCP conservative speed cap exceeded");result["max_tcp_bound_m_s"]=bound;
        }
        passed_test("native Plan trajectory obeys joint and TCP conservative velocity caps");
        edit("joint_limit_0")->setValue(0.1);click("apply_limits");
        if(execute->isEnabled())throw std::runtime_error("old plan still executable after limits changed");
        passed_test("limit changes invalidate native Execute");
        trajectory.trajectory.clear();QTest::mouseClick(plan,Qt::LeftButton);stage=5;stage_ticks=0;break;
      case 5:
        if(stage_ticks<15||!execute->isEnabled()||trajectory.trajectory.empty())break;
        std::cout << "EXECUTING native q1=" << display->getQueryGoalState()->getVariablePosition("joint1") << " intended=" << target_j1 << std::endl;
        QTest::mouseClick(execute,Qt::LeftButton);stage=6;stage_ticks=0;break;
      case 6:
        if(stage_ticks%30==0) std::cout << "WAIT actual q1=" << actual.position.at(std::distance(actual.name.begin(), std::find(actual.name.begin(), actual.name.end(), "joint1"))) << " target=" << target_j1 << " " << panel->findChild<QLabel*>("operator_status")->text().toStdString() << std::endl;
        if(stage_ticks<15||std::abs(actual.position.at(std::distance(actual.name.begin(), std::find(actual.name.begin(), actual.name.end(), "joint1")))-target_j1)>0.003)break;
        passed_test("native Execute moves Gazebo actual joints to accepted target");
        if(object_base.header.frame_id!="base_link"||object_tcp.header.frame_id!="ctm2f110_tool0")throw std::runtime_error("object frame telemetry missing");
        passed_test("object base and TCP telemetry available");
        {
          const auto topic=display->getRobotInteraction()->getServerTopic();
          feedback=node->create_publisher<visualization_msgs::msg::InteractiveMarkerFeedback>(topic+"/feedback",10);
          markers=node->create_client<visualization_msgs::srv::GetInteractiveMarkers>(topic+"/get_interactive_markers");
        }
        before=accepted;stage=7;stage_ticks=0;break;
      case 7:
        if(!marker_requested&&markers->service_is_ready()) {
          marker_requested=true;
          markers->async_send_request(std::make_shared<visualization_msgs::srv::GetInteractiveMarkers::Request>(),[&](rclcpp::Client<visualization_msgs::srv::GetInteractiveMarkers>::SharedFuture f){
            for(const auto& m:f.get()->markers)if(m.name.find("goal")!=std::string::npos){
              visualization_msgs::msg::InteractiveMarkerFeedback p;p.header=m.header;p.client_id="panel_integration_probe";p.marker_name=m.name;
              p.event_type=p.POSE_UPDATE;p.pose=m.pose;p.pose.position.x+=0.003;feedback->publish(p);marker_name=m.name;marker_response=true;break;
            }
          });
        }
        if(!marker_response||stage_ticks<15)break;
        if(std::abs(accepted.pose.position.x-before.pose.position.x)<0.001)break;
        if(std::abs(actual.position.at(std::distance(actual.name.begin(), std::find(actual.name.begin(), actual.name.end(), "joint1")))-target_j1)>0.004)throw std::runtime_error("marker preview caused execution");
        result["marker_name"]=QString::fromStdString(marker_name);passed_test("native marker feedback synchronizes accepted goal without motion");
        finish(true,"RViz native-widget + Gazebo integration passed");timer.stop();break;
      }
    }catch(const std::exception& e){finish(false,e.what());timer.stop();}
  });
  timer.start(100);const int rc=app.exec();timer.stop();exec.remove_node(node);frame.reset();ros.shutdown();return rc;
}
