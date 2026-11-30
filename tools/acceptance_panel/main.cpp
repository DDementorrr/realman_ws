// Loads the actual project panel with live hardware feedback. All panel MoveJ
// output MUST be remapped to an unconnected capture topic. Never plans/executes.
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualizer_app.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rm_ros_interfaces/msg/movej.hpp>
#include <QApplication>
#include <QTimer>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTableWidget>
#include <QLabel>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QFile>
#include <iostream>

int main(int argc,char** argv) {
  QApplication::setAttribute(Qt::AA_UseDesktopOpenGL);
  QApplication app(argc,argv);
  if(argc<3)return 2;
  QString config=argv[1],output=argv[2];
  auto visualizer=std::make_unique<rviz_common::VisualizerApp>(
    std::make_unique<rviz_common::ros_integration::RosClientAbstraction>());
  visualizer->setApp(&app);
  std::vector<std::string> args{argv[0],"-d",argv[1]};
  for(int i=3;i<argc;++i)args.push_back(argv[i]);
  std::vector<char*> argv2;for(auto& arg:args)argv2.push_back(arg.data());
  if(!visualizer->init(static_cast<int>(argv2.size()),argv2.data()))return 2;
  rviz_common::VisualizationFrame* frame=nullptr;
  for(auto* w:QApplication::topLevelWidgets())if(auto* f=qobject_cast<rviz_common::VisualizationFrame*>(w))frame=f;
  if(!frame)return 2;
  frame->resize(1900,1080);frame->show();
  auto n=std::make_shared<rclcpp::Node>("hardware_panel_observer");
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(n);
  QJsonObject report;QJsonArray messages;
  auto sub=n->create_subscription<rm_ros_interfaces::msg::Movej>("/commissioning/blocked_movej_cmd",10,
    [&](rm_ros_interfaces::msg::Movej::ConstSharedPtr m){
      QJsonArray joints;for(auto x:m->joint)joints.append(x);
      messages.append(QJsonObject{{"joint_rad",joints},{"speed",m->speed},{"dof",m->dof},
        {"block",m->block},{"trajectory_connect",m->trajectory_connect}});
    });
  int tick=0,stage=0;QTimer timer;
  auto finish=[&](bool ok,const QString& reason){
    report["passed"]=ok;report["reason"]=reason;report["captured_movej"]=messages;
    QJsonObject labels;for(auto* w:frame->findChildren<QLabel*>())if(!w->objectName().isEmpty())labels[w->objectName()]=w->text();
    report["labels"]=labels;
    for(const char* name:{"joint_table","pose_table"}){
      if(auto* t=frame->findChild<QTableWidget*>(name)){
        QJsonArray rows;for(int i=0;i<t->rowCount();++i){QJsonArray row;
          for(int j=0;j<t->columnCount();++j)row.append(t->item(i,j)?t->item(i,j)->text():QString());rows.append(row);}
        report[name]=rows;
      }
    }
    report["screenshot_saved"]=frame->grab().save(output+".png");
    QFile file(output+".json");file.open(QIODevice::WriteOnly);file.write(QJsonDocument(report).toJson());file.close();
    std::cout<<QJsonDocument(report).toJson().toStdString();
    timer.stop();QTimer::singleShot(500,&app,[&,ok]{app.exit(ok?0:1);});
  };
  QObject::connect(&timer,&QTimer::timeout,[&]{
    executor.spin_some();++tick;
    if(tick>600){finish(false,"timeout waiting for actual model/panel");return;}
    auto* table=frame->findChild<QTableWidget*>("joint_table");
    auto* send=frame->findChild<QPushButton*>("deployed_send_movej");
    auto* speed=frame->findChild<QDoubleSpinBox*>("deployed_movej_speed");
    if(!table||table->rowCount()!=6||!send||!speed||tick<150)return;
    if(stage==0){
      // Refuse to interact with any output connected to the real command topic.
      if(!n->get_publishers_info_by_topic("/rm_driver/movej_cmd").empty()){
        finish(false,"real command publisher present; refusing panel interaction");return;}
      bool remapped=false;
      for(const auto& ep:n->get_publishers_info_by_topic("/commissioning/blocked_movej_cmd"))
        if(ep.node_name()=="rm65b_operator_panel")remapped=true;
      if(!remapped){finish(false,"panel output remap not verified");return;}
      speed->setValue(1);speed->setMaximum(1);
      auto* copy=frame->findChild<QPushButton*>("copy_current");
      auto* edit=frame->findChild<QDoubleSpinBox*>("joint_edit_0");
      auto* apply=frame->findChild<QPushButton*>("apply_joints");
      if(!copy||!edit||!apply){finish(false,"preview controls not found");return;}
      copy->click();edit->setValue(edit->value()+0.03490658503988659);apply->click();
      report["panel_preview_only"]=true;stage=1;tick=150;
    }else if(stage==1&&tick>180){
      if(!send->isEnabled()){finish(false,"panel rejected preview goal/live feedback");return;}
      send->click();stage=2;
    }else if(stage==2&&tick>200){
      finish(messages.size()==1,"panel MoveJ captured on disconnected test topic; no physical motion");
    }
  });
  timer.start(100);int rc=app.exec();executor.remove_node(n);visualizer.reset();return rc;
}
