// Read-only SDK UDP callback probe. Never configures push, power, enable or motion.
#include "rm_interface.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>
#include <algorithm>
static std::mutex mu;
static std::vector<double> times;
static unsigned parse_errors=0, nonfinite=0;
static rm_realtime_arm_joint_state_t last{};
static void callback(rm_realtime_arm_joint_state_t s){
    std::lock_guard<std::mutex> lock(mu);
    times.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count());
    if(s.errCode!=0)++parse_errors;
    for(int i=0;i<6;++i)if(!std::isfinite(s.joint_status.joint_position[i]))++nonfinite;
    last=s;
}
int main(int argc,char**argv){
    if(argc!=2){std::cerr<<"usage: probe_rm65_udp_callback ARM_IP\n";return 2;}
    if(rm_init(RM_TRIPLE_MODE_E)!=0)return 3;
    rm_realtime_arm_state_call_back(callback);
    auto h=rm_create_robot_arm(argv[1],8080);
    if(!h||h->id<=0){rm_destroy();return 4;}
    rm_realtime_push_config_t cfg{};
    int rc=rm_get_realtime_push(h,&cfg);
    std::cout<<"get_push rc="<<rc<<" target="<<cfg.ip<<":"<<cfg.port
             <<" cycle="<<cfg.cycle<<" enable="<<cfg.enable<<std::endl;
    std::cout<<"observing 20 seconds; no set_realtime_push call"<<std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(20));
    rm_delete_robot_arm(h);rm_destroy();
    std::lock_guard<std::mutex> lock(mu);
    double hz=times.size()>1?(times.size()-1)/(times.back()-times.front()):0;
    std::vector<double> gaps;for(size_t i=1;i<times.size();++i)gaps.push_back((times[i]-times[i-1])*1000);
    std::sort(gaps.begin(),gaps.end());
    std::cout<<"callbacks="<<times.size()<<" hz="<<hz<<" parse_errors="<<parse_errors<<" nonfinite="<<nonfinite;
    if(!gaps.empty())std::cout<<" p95_gap_ms="<<gaps[std::min(gaps.size()-1,size_t(.95*gaps.size()))]<<" max_gap_ms="<<gaps.back();
    std::cout<<"\nlast_source="<<last.arm_ip<<" last_joint_degree=[";
    if(!times.empty())for(int i=0;i<6;++i)std::cout<<(i?",":"")<<last.joint_status.joint_position[i];
    std::cout<<"]\n";
    return times.empty()?1:0;
}
