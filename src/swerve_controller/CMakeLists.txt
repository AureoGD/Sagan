cmake_minimum_required(VERSION 3.16)
project(swerve_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(DEPS controller_interface hardware_interface pluginlib rclcpp rclcpp_lifecycle
  realtime_tools geometry_msgs nav_msgs tf2_msgs)

add_library(swerve_controller SHARED src/swerve_controller.cpp)
target_include_directories(swerve_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(swerve_controller Eigen3::Eigen)
ament_target_dependencies(swerve_controller ${DEPS})
pluginlib_export_plugin_description_file(controller_interface swerve_controller_plugin.xml)

install(TARGETS swerve_controller
  EXPORT export_swerve_controller
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # The kinematics are plain C++: tested without ROS.
  ament_add_gtest(test_swerve_kinematics test/test_swerve_kinematics.cpp)
  target_include_directories(test_swerve_kinematics PRIVATE include)
  target_link_libraries(test_swerve_kinematics Eigen3::Eigen)
endif()

ament_export_targets(export_swerve_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
