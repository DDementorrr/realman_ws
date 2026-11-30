// Read-only SDK link probe. No setters, motion, UDP reconfiguration or ROS publishers.
#include "rm_interface.h"
#include <iostream>
template<typename T> void arr(const char* name, int rc, const T* values) {
    std::cout << name << " rc=" << rc << " values=[";
    if (rc==0) for(int i=0;i<6;++i) std::cout<<(i?",":"")<<+values[i];
    std::cout<<"]\n";
}
int main(int argc,char**argv) {
    if(argc!=2) { std::cerr<<"usage: probe_rm65_readonly ARM_IP\n"; return 2; }
    std::cout<<"sdk="<<rm_api_version()<<"\n";
    if(rm_init(RM_DUAL_MODE_E)!=0) return 3;
    auto h=rm_create_robot_arm(argv[1],8080);
    if(!h || h->id<=0) { rm_destroy(); return 4; }
    rm_robot_info_t info{};
    int ir=rm_get_robot_info(h,&info);
    std::cout<<"robot_info rc="<<ir<<" dof="<<+info.arm_dof<<" model_enum="<<info.arm_model
             <<" force_enum="<<info.force_type<<" controller_generation="<<+info.robot_controller_version<<"\n";
    int power=-1,mode=-1,err=-1; float v=0,c=0,t=0;
    std::cout<<"power rc="<<rm_get_arm_power_state(h,&power)<<" value="<<power<<"\n";
    std::cout<<"run_mode rc="<<rm_get_arm_run_mode(h,&mode)<<" value="<<mode<<"\n";
    int rc=rm_get_controller_state(h,&v,&c,&t,&err);
    std::cout<<"controller rc="<<rc<<" voltage="<<v<<" current="<<c<<" temperature="<<t<<" err="<<err<<"\n";
    uint8_t en[7]={}; uint16_t e[7]={},brake[7]={}; float a[7]={};
    rc=rm_get_joint_en_state(h,en); arr("joint_enable",rc,en);
    rc=rm_get_joint_err_flag(h,e,brake); arr("joint_error",rc,e);arr("joint_brake",rc,brake);
    rc=rm_get_joint_degree(h,a);arr("joint_degree",rc,a);
    rc=rm_get_joint_min_pos(h,a);arr("joint_min_degree",rc,a);
    rc=rm_get_joint_max_pos(h,a);arr("joint_max_degree",rc,a);
    rc=rm_get_joint_max_speed(h,a);arr("joint_max_speed_degree_s",rc,a);
    rc=rm_get_joint_max_acc(h,a);arr("joint_max_acc_degree_s2",rc,a);
    rm_delete_robot_arm(h);rm_destroy();
    return 0;
}
