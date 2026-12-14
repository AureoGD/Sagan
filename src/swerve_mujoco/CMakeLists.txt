cmake_minimum_required(VERSION 3.16)
project(swerve_mujoco)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(swerve_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(glfw3 REQUIRED)

# MuJoCo: give -DMUJOCO_DIR=<folder with include/ and libmujoco.so*>,
# otherwise the library shipped with the mujoco Python package is used
# (pip install mujoco).
set(MUJOCO_DIR "" CACHE PATH "Folder with include/mujoco and libmujoco.so")
if(NOT MUJOCO_DIR)
  execute_process(
    COMMAND python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
    OUTPUT_VARIABLE MUJOCO_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h
  PATHS ${MUJOCO_DIR}/include NO_DEFAULT_PATH)
file(GLOB MUJOCO_LIBRARY ${MUJOCO_DIR}/libmujoco.so* ${MUJOCO_DIR}/lib/libmujoco.so*)
if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR
    "MuJoCo not found. Run 'pip install mujoco' or pass -DMUJOCO_DIR=<path>.")
endif()
list(GET MUJOCO_LIBRARY 0 MUJOCO_LIBRARY)
get_filename_component(MUJOCO_LIB_DIR ${MUJOCO_LIBRARY} DIRECTORY)
message(STATUS "MuJoCo: ${MUJOCO_LIBRARY}")

add_executable(swerve_mujoco_node src/swerve_mujoco_node.cpp)
target_include_directories(swerve_mujoco_node PRIVATE include ${MUJOCO_INCLUDE_DIR})
target_link_libraries(swerve_mujoco_node ${MUJOCO_LIBRARY} glfw)
ament_target_dependencies(swerve_mujoco_node
  rclcpp rosgraph_msgs nav_msgs geometry_msgs sensor_msgs std_msgs swerve_msgs ament_index_cpp)
set_target_properties(swerve_mujoco_node PROPERTIES INSTALL_RPATH "${MUJOCO_LIB_DIR}")

install(TARGETS swerve_mujoco_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # The actuator models are plain C++: tested without MuJoCo or ROS.
  ament_add_gtest(test_actuator_models test/test_actuator_models.cpp)
  target_include_directories(test_actuator_models PRIVATE include)
endif()

ament_package()
