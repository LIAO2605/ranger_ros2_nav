cmake_minimum_required(VERSION 3.8)
project(ranger_nav2)

find_package(ament_cmake REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_critics REQUIRED)
find_package(pluginlib REQUIRED)

add_library(ranger_arrival SHARED src/arrival_critic.cpp)
target_compile_features(ranger_arrival PUBLIC cxx_std_17)
ament_target_dependencies(ranger_arrival dwb_core dwb_critics pluginlib)
pluginlib_export_plugin_description_file(dwb_core critics.xml)
install(TARGETS ranger_arrival LIBRARY DESTINATION lib)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES scripts/scan_match.py scripts/localization_state.py scripts/primary_tracking.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/localization_guard.py
  scripts/mobile_base_nav2_bridge.py
  scripts/scan_qos_relay.py
  scripts/record_waypoint.py
  scripts/cmd_vel_arbiter.py
  scripts/ros2_nav_cli.py
  scripts/path_recorder.py
  scripts/path_player.py
  scripts/set_initial_pose.py
  scripts/pose_saver.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(nav2_controller REQUIRED)
  ament_add_gtest(test_arrival test/test_arrival.cpp
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169)
  if(TARGET test_arrival)
    target_compile_features(test_arrival PRIVATE cxx_std_17)
    ament_target_dependencies(test_arrival dwb_core nav2_controller)
  endif()
endif()

ament_package()
