cmake_minimum_required(VERSION 3.16)
project(esasim_ros2_sim_bringup NONE)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
