// Pure offline algorithm APIs only: no rm_init, handle creation, transport or motion calls.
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
  float lo[ARM_DOF]{}, hi[ARM_DOF]{};
  rm_algo_get_joint_min_limit(lo);
  rm_algo_get_joint_max_limit(hi);
  std::cout << std::setprecision(10);
  std::cout << "{\"api_version\":\"" << rm_api_version()
            << "\",\"algo_version\":\"" << rm_algo_version() << "\",\"default_limits_deg\":[";
  for (int i=0; i<6; ++i) {
    if (i) std::cout << ',';
    std::cout << '[' << lo[i] << ',' << hi[i] << ']';
  }
  std::cout << "]}" << std::endl;
  // Input and output q are radians; SDK inputs/outputs are explicitly converted degrees.
  double radians[6];
  while (std::cin >> radians[0] >> radians[1] >> radians[2]
                  >> radians[3] >> radians[4] >> radians[5]) {
    float degrees[ARM_DOF]{};
    for (int i=0; i<6; ++i) degrees[i] = radians[i]*180/M_PI;
    auto pose = rm_algo_forward_kinematics(nullptr, degrees);
    rm_inverse_kinematics_params_t params{};
    for (int i=0; i<6; ++i) params.q_in[i] = degrees[i];
    params.q_pose = pose;
    params.flag = 0;
    float solution[ARM_DOF]{};
    int status = rm_algo_inverse_kinematics(nullptr, params, solution);
    std::cout << "{\"pose\":[" << pose.position.x << ',' << pose.position.y << ',' << pose.position.z
              << ',' << pose.quaternion.x << ',' << pose.quaternion.y << ',' << pose.quaternion.z
              << ',' << pose.quaternion.w << "],\"ik_status\":" << status << ",\"ik_q_rad\":[";
    for (int i=0; i<6; ++i) {
      if (i) std::cout << ',';
      std::cout << solution[i]*M_PI/180;
    }
    std::cout << "]}" << std::endl;
  }
}
