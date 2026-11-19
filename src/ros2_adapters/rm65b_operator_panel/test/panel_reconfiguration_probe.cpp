// Native RViz investigation: only Plan and target changes, never Execute.
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <moveit/motion_planning_rviz_plugin/motion_planning_display.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/motion_plan_request.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>
#include <QTest>
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QSignalBlocker>
#include <algorithm>
#include <cmath>
#include <iostream>

int main(int argc, char** argv) {
  QApplication::setAttribute(Qt::AA_UseDesktopOpenGL); QApplication app(argc, argv);
  if (argc < 3) return 2;
  const QString output = argv[2];
  rviz_common::ros_integration::RosClientAbstraction ros;
  auto abstraction = ros.init(argc, argv, "rviz_reconfiguration_probe", false);
  auto frame = std::make_unique<rviz_common::VisualizationFrame>(abstraction);
  frame->setApp(&app); frame->setSplashPath(""); frame->initialize(abstraction, argv[1]); frame->resize(1900,1000); frame->show();
  auto node = std::make_shared<rclcpp::Node>("reconfiguration_observer",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time",true)}));
  rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(node);
  QJsonObject limits,result; QJsonArray checks,samples; geometry_msgs::msg::PoseStamped accepted;
  sensor_msgs::msg::JointState actual,initial; moveit_msgs::msg::DisplayTrajectory trajectory;
  moveit_msgs::msg::MotionPlanRequest request;
  int trajectories=0,requests=0,before_trajectory=0,before_request=0;
  const auto qos=rclcpp::QoS(1).reliable().transient_local();
  auto sl=node->create_subscription<std_msgs::msg::String>("/manipulation/rm65b/planning_limits",qos,
      [&](std_msgs::msg::String::ConstSharedPtr p){limits=QJsonDocument::fromJson(QByteArray::fromStdString(p->data)).object();});
  auto sg=node->create_subscription<geometry_msgs::msg::PoseStamped>("/manipulation/rm65b/goal_pose",qos,
      [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr p){accepted=*p;});
  auto sj=node->create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::JointState::ConstSharedPtr p){actual=*p;});
  auto st=node->create_subscription<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path",10,
      [&](moveit_msgs::msg::DisplayTrajectory::ConstSharedPtr p){trajectory=*p;++trajectories;});
  auto sr=node->create_subscription<moveit_msgs::msg::MotionPlanRequest>("/motion_plan_request",10,
      [&](moveit_msgs::msg::MotionPlanRequest::ConstSharedPtr p){request=*p;++requests;});
  QWidget* panel=nullptr; moveit_rviz_plugin::MotionPlanningDisplay* display=nullptr;
  moveit_rviz_plugin::MotionPlanningFrame* native=nullptr;
  int stage=0,ticks=0,total=0,round=0,plan_index=0;double default_accel_peak_joint=0;
  auto edit=[&](const char* name){auto* w=panel->findChild<QDoubleSpinBox*>(name);if(!w)throw std::runtime_error(name);return w;};
  auto click=[&](const char* name){auto* w=panel->findChild<QPushButton*>(name);if(!w)throw std::runtime_error(name);QTest::mouseClick(w,Qt::LeftButton);};
  auto combo=[&](const char* name){auto* w=native->findChild<QComboBox*>(name);if(!w)throw std::runtime_error(name);return w;};
  auto passed=[&](const char* name){checks.append(name);std::cout<<"PASS "<<name<<std::endl;};
  auto finish=[&](bool ok,const QString& reason){
    result["accepted"]=ok;result["reason"]=reason;result["checks"]=checks;result["samples"]=samples;result["last_limits"]=limits;
    QFile file(output+".json");file.open(QIODevice::WriteOnly);file.write(QJsonDocument(result).toJson());file.close();
    frame->grab().save(output+".png");std::cout<<(ok?"ACCEPTED ":"FAILED ")<<reason.toStdString()<<std::endl;app.exit(ok?0:1);
  };
  auto next=[&](int s){stage=s;ticks=0;};
  auto check_goal=[&]{
    moveit::core::RobotState goal(*display->getQueryGoalState());goal.update();
    const auto t=goal.getGlobalLinkTransform("base_link").inverse()*goal.getGlobalLinkTransform("ctm2f110_tool0");
    const Eigen::Vector3d p(accepted.pose.position.x,accepted.pose.position.y,accepted.pose.position.z);
    const Eigen::Quaterniond q(accepted.pose.orientation.w,accepted.pose.orientation.x,accepted.pose.orientation.y,accepted.pose.orientation.z);
    if((t.translation()-p).norm()>2e-5||Eigen::Quaterniond(t.rotation()).angularDistance(q)>2e-5)throw std::runtime_error("goal telemetry differs from native FK");
    auto* table=panel->findChild<QTableWidget*>("tcp_table");
    for(int c=0;c<3;++c)if(std::abs(table->item(1,c)->text().toDouble()-t.translation()[c])>2e-5)throw std::runtime_error("goal table differs from native FK");
  };
  QTimer timer;
  QObject::connect(&timer,&QTimer::timeout,[&]{
    executor.spin_some(std::chrono::milliseconds(2));++ticks;++total;
    try{
      if(total>2200)throw std::runtime_error(("timeout stage "+std::to_string(stage)).c_str());
      if(!panel){
        for(auto* w:QApplication::allWidgets()){
          if(QString(w->metaObject()->className())=="rm65b_operator_panel::OperatorPanel")panel=w;
          if(auto* f=qobject_cast<moveit_rviz_plugin::MotionPlanningFrame*>(w))native=f;
        }
        auto* root=frame->getManager()->getRootDisplayGroup();
        for(int i=0;i<root->numDisplays();++i)if(auto* d=qobject_cast<moveit_rviz_plugin::MotionPlanningDisplay*>(root->getDisplayAt(i)))display=d;
      }
      if(!panel||!native||!display||!display->getRobotModel()||limits.isEmpty()||actual.position.empty()||accepted.header.frame_id.empty())return;
      if(initial.position.empty())initial=actual;
      for(size_t i=0;i<initial.name.size();++i){
        auto it=std::find(actual.name.begin(),actual.name.end(),initial.name[i]);
        if(it!=actual.name.end()&&std::abs(actual.position.at(it-actual.name.begin())-initial.position[i])>0.003)throw std::runtime_error("planning-only probe detected motion");
      }
      switch(stage){
      case 0:
        edit("tcp_speed_limit")->setValue(2);edit("requested_velocity_scaling")->setValue(1);click("apply_limits");next(1);break;
      case 1:{
        if(ticks<8)break;const double s=limits["native_velocity_scaling"].toDouble();
        if(s<0.211||s>0.213)throw std::runtime_error("2 m/s did not produce predicted 0.212 cap");
        result["two_m_s_scaling"]=s;result["two_m_s_limit_telemetry"]=limits;
        passed("0.212 ceiling reproduced from panel TCP geometry, not planner");
        edit("tcp_speed_limit")->setValue(0);edit("requested_velocity_scaling")->setValue(0.8);click("apply_limits");next(2);break;
      }
      case 2:
        if(ticks<8)break;if(std::abs(limits["native_velocity_scaling"].toDouble()-0.8)>1e-6)throw std::runtime_error("0.21 ceiling persisted without TCP cap");
        passed("native RViz accepts scaling 0.8 with TCP cap disabled");next(3);break;
      case 3:{
        auto* a=combo("planning_algorithm_combo_box");int index=a->findText(round%2?"RRTConnectkConfigDefault":"RRTkConfigDefault");if(index<0)break;a->setCurrentIndex(index);
        auto* selection=combo("goal_state_combo_box");const QString name=round%3==0?"<random>":round%3==1?"<random valid>":"ready";
        selection->setCurrentIndex(selection->findText(name));QMetaObject::invokeMethod(selection,"activated",Qt::DirectConnection,Q_ARG(QString,name));next(4);break;
      }
      case 4:
        if(ticks<15)break;check_goal();if(++round<12)next(3);else{passed("12 native planner and random/named target changes keep synchronization");next(5);}break;
      case 5:display->changePlanningGroup("rm65_hand");next(6);break;
      case 6:if(ticks<30)break;display->changePlanningGroup("rm65_arm");next(7);break;
      case 7:
        if(ticks<35||combo("planning_algorithm_combo_box")->count()<2)break;check_goal();
        passed("arm-hand-arm planning group roundtrip restores target");next(8);break;
      case 8:{
        // Fault injection drops only this panel's notification connection.
        QObject::disconnect(display,&moveit_rviz_plugin::MotionPlanningDisplay::queryGoalStateChanged,panel,nullptr);
        moveit::core::RobotState goal(*display->getQueryGoalState());goal.setVariablePosition("joint2",goal.getVariablePosition("joint2")+0.03);goal.update();
        display->setQueryGoalState(goal);next(9);break;
      }
      case 9:
        if(ticks<12)break;check_goal();passed("target polling recovers after its update signal is disconnected");next(10);break;
      case 10:{
        auto* s=combo("goal_state_combo_box");const QString name="ready";s->setCurrentIndex(s->findText(name));
        QMetaObject::invokeMethod(s,"activated",Qt::DirectConnection,Q_ARG(QString,name));next(11);break;
      }
      case 11:
        if(ticks<20)break;click("copy_current");
        edit("joint_edit_1")->setValue(edit("joint_edit_1")->value()+0.45);edit("joint_edit_2")->setValue(edit("joint_edit_2")->value()-0.25);
        edit("joint_edit_4")->setValue(edit("joint_edit_4")->value()-0.20);click("apply_joints");next(12);break;
      case 12:{
        if(ticks<10)break;const double s[]={0.1,0.4,0.8,0.8};edit("tcp_speed_limit")->setValue(0);edit("requested_velocity_scaling")->setValue(s[plan_index]);click("apply_limits");next(13);break;
      }
      case 13:
        if(ticks<10)break;before_request=requests;before_trajectory=trajectories;QTest::mouseClick(native->findChild<QPushButton*>("plan_button"),Qt::LeftButton);next(14);break;
      case 14:{
        if(ticks<15||requests<=before_request||trajectories<=before_trajectory)break;
        if(trajectory.trajectory.empty())throw std::runtime_error("empty trajectory");
        const double expected[]={0.1,0.4,0.8,0.8};
        if(std::abs(request.max_velocity_scaling_factor-expected[plan_index])>1e-6)throw std::runtime_error("backend request differs from panel scaling");
        const double expected_accel=plan_index<3?0.1:1.0;
        if(std::abs(request.max_acceleration_scaling_factor-expected_accel)>1e-6)throw std::runtime_error("backend request differs from acceleration control");
        auto model=display->getRobotModel();const auto* group=model->getJointModelGroup("rm65_arm");
        moveit::core::RobotState state(model);state.setToDefaultValues();const auto& jt=trajectory.trajectory.front().joint_trajectory;
        double peak_tcp=0,peak_joint=0;
        for(const auto& p:jt.points){
          if(p.positions.size()!=jt.joint_names.size()||p.velocities.size()!=jt.joint_names.size())throw std::runtime_error("trajectory missing positions/velocities");
          for(size_t i=0;i<jt.joint_names.size();++i){state.setVariablePosition(jt.joint_names[i],p.positions[i]);state.setVariableVelocity(jt.joint_names[i],p.velocities[i]);peak_joint=std::max(peak_joint,std::abs(p.velocities[i]));}
          state.update();Eigen::VectorXd velocity(group->getVariableCount());
          for(size_t i=0;i<group->getVariableCount();++i)velocity[i]=state.getVariableVelocity(group->getVariableNames()[i]);
          Eigen::MatrixXd jacobian;if(!state.getJacobian(group,model->getLinkModel("ctm2f110_tool0"),Eigen::Vector3d::Zero(),jacobian))throw std::runtime_error("TCP Jacobian unavailable");
          peak_tcp=std::max(peak_tcp,(jacobian.topRows(3)*velocity).norm());
        }
        const auto& last=jt.points.back().time_from_start;
        samples.append(QJsonObject{{"requested_scale",expected[plan_index]},{"request_scale",request.max_velocity_scaling_factor},
          {"acceleration_scale",request.max_acceleration_scaling_factor},{"peak_planned_tcp_m_s",peak_tcp},{"peak_planned_joint_rad_s",peak_joint},
          {"duration_s",last.sec+last.nanosec*1e-9},{"planner_id",QString::fromStdString(request.planner_id)}});
        if(plan_index==2)default_accel_peak_joint=peak_joint;
        if(plan_index==3){
          if(peak_joint<default_accel_peak_joint*1.5)throw std::runtime_error("raising acceleration scaling did not increase planned joint speed");
          passed("request scales reach MoveIt; raising acceleration scaling raises planned speed");
          finish(true,"native reconfiguration investigation passed");timer.stop();
        }else{
          ++plan_index;
          if(plan_index==3)native->findChild<QDoubleSpinBox*>("acceleration_scaling_factor")->setValue(1.0);
          next(12);
        }break;
      }
      }
    }catch(const std::exception& e){finish(false,QString("stage %1: %2").arg(stage).arg(e.what()));timer.stop();}
  });
  timer.start(100);const int rc=app.exec();timer.stop();executor.remove_node(node);frame.reset();ros.shutdown();return rc;
}
