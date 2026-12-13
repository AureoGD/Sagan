cmake_minimum_required(VERSION 3.16)
project(swerve_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY models urdf DESTINATION share/${PROJECT_NAME})

ament_package()
