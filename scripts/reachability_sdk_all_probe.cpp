// Offline RealMan algorithm API probe: no handle creation or transport calls.
#include "rm_interface.h"
#include <cmath>
#include <iomanip>
#include <iostream>

int main() {
  rm_algo_init_sys_data(RM_MODEL_RM_65_E, RM_MODEL_RM_B_E);
  rm_algo_set_angle(0, 0, 0);
  rm_frame_t identity{};
  identity.pose.quaternion.w = 1;
  rm_algo_set_workframe(&identity);
  rm_algo_set_toolframe(&identity);
  double q[6];
  std::cout << std::setprecision(10);
  while (std::cin >> q[0] >> q[1] >> q[2] >> q[3] >> q[4] >> q[5]) {
    rm_inverse_kinematics_params_t params{};
    for (int i=0; i<6; ++i) params.q_in[i] = q[i]*180/M_PI;
    params.q_pose = rm_algo_forward_kinematics(nullptr, params.q_in);
    params.flag = 0;
    auto all = rm_algo_inverse_kinematics_all(nullptr, params);
    std::cout << "{\"result\":" << all.result << ",\"num\":" << all.num << ",\"q_rad\":[";
    for (int b=0; b<all.num && b<8; ++b) {
      if (b) std::cout << ',';
      std::cout << '[';
      for (int j=0; j<6; ++j) {
        if (j) std::cout << ',';
        std::cout << all.q_solve[b][j]*M_PI/180;
      }
      std::cout << ']';
    }
    std::cout << "]}" << std::endl;
  }
}
