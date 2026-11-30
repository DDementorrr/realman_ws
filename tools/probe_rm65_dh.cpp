// Read controller DH and state; compare with offline factory algorithm.
// No setter, UDP receiver, enable, power or motion calls.
#include "rm_interface.h"
#include <iostream>
#include <iomanip>
void array(const float* p){std::cout<<'[';for(int i=0;i<8;++i)std::cout<<(i?",":"")<<p[i];std::cout<<']';}
void dh(const rm_dh_t& p){std::cout<<"{\"d\":";array(p.d);std::cout<<",\"a\":";array(p.a);std::cout<<",\"alpha\":";array(p.alpha);std::cout<<",\"offset\":";array(p.offset);std::cout<<'}';}
void pose(const rm_pose_t& p){std::cout<<'['<<p.position.x<<','<<p.position.y<<','<<p.position.z<<','<<p.quaternion.x<<','<<p.quaternion.y<<','<<p.quaternion.z<<','<<p.quaternion.w<<']';}
int main(int argc,char**argv){
 if(argc!=2)return 2;
 std::cout<<std::setprecision(10);
 if(rm_init(RM_DUAL_MODE_E)!=0)return 3;
 auto h=rm_create_robot_arm(argv[1],8080);if(!h||h->id<=0)return 4;
 rm_dh_t actual{};int rc=rm_get_DH_data(h,&actual);
 rm_current_arm_state_t s{};int sr=rm_get_current_arm_state(h,&s);
 std::cout<<"{\"controller_dh_rc\":"<<rc<<",\"controller_dh\":";dh(actual);
 std::cout<<",\"state_rc\":"<<sr<<",\"joint_deg\":[";
 for(int i=0;i<6;++i)std::cout<<(i?",":"")<<s.joint[i];
 std::cout<<"],\"controller_pose\":";pose(s.pose);
 rm_delete_robot_arm(h);rm_destroy();
 rm_algo_init_sys_data(RM_MODEL_RM_65_E,RM_MODEL_RM_B_E);
 rm_algo_set_angle(0,0,0);rm_frame_t id{};id.pose.quaternion.w=1;
 rm_algo_set_workframe(&id);rm_algo_set_toolframe(&id);
 auto factory=rm_algo_get_dh();
 std::cout<<",\"factory_dh\":";dh(factory);
 std::cout<<",\"factory_fk\":";pose(rm_algo_forward_kinematics(nullptr,s.joint));
 std::cout<<"}\n";return 0;
}
