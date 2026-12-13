cmake_minimum_required(VERSION 3.16)
project(swerve_hardware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(swerve_msgs REQUIRED)

set(DEPS hardware_interface pluginlib rclcpp rclcpp_lifecycle swerve_msgs)

add_library(swerve_hardware SHARED src/swerve_system.cpp)
target_include_directories(swerve_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(swerve_hardware ${DEPS})
pluginlib_export_plugin_description_file(hardware_interface swerve_hardware.xml)

install(TARGETS swerve_hardware
  EXPORT export_swerve_hardware
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_swerve_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
