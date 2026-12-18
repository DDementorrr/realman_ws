cmake_minimum_required(VERSION 3.16)
project(manipulation_bringup)
find_package(ament_cmake REQUIRED)
# 历史记录中有此源码的安装符号链接；保留源路径供记录解析，但不将实机入口安装进仿真包。
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "hardware.launch.py" EXCLUDE)
ament_package()
