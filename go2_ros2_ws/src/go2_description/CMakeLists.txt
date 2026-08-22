cmake_minimum_required(VERSION 3.5)
project(go2_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY dae urdf DESTINATION share/${PROJECT_NAME})

ament_package()
