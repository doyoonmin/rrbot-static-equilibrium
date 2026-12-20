cmake_minimum_required(VERSION 3.8)
project(rrbot_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# rrbot_sim/ 파이썬 모듈 설치
ament_python_install_package(${PROJECT_NAME})

# 제어 노드를 ros2 run 으로 실행할 수 있게 설치
install(PROGRAMS
  rrbot_sim/static_equilibrium_controller.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME static_equilibrium_controller
)

install(DIRECTORY
  config
  launch
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
