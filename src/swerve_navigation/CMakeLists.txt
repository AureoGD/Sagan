cmake_minimum_required(VERSION 3.16)
project(swerve_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gyro_bias_filter.py DESTINATION lib/${PROJECT_NAME})

ament_package()
