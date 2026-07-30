cmake_minimum_required(VERSION 3.8)
project(ur5e_robotiq_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY meshes urdf launch worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
