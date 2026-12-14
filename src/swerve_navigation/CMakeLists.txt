cmake_minimum_required(VERSION 3.16)
project(swerve_navigation)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Custom BT node(s), loaded by bt_navigator (plugin_lib_names in nav2_params.yaml).
add_library(swerve_bt_nodes SHARED src/swerve_bt_nodes.cpp)
target_compile_features(swerve_bt_nodes PUBLIC cxx_std_17)
target_compile_definitions(swerve_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(swerve_bt_nodes behaviortree_cpp_v3 nav_msgs geometry_msgs)
install(TARGETS swerve_bt_nodes
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

install(DIRECTORY behavior_trees config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gyro_bias_filter.py scripts/cloud_deskew.py
  scripts/trekking_referee.py scripts/trekking_mission.py scripts/plan_route.py
  scripts/record_field.py scripts/save_map.py DESTINATION lib/${PROJECT_NAME})

ament_package()
