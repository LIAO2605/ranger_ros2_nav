cmake_minimum_required(VERSION 3.8)
project(ranger_nav2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES scripts/scan_match.py scripts/localization_state.py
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

ament_package()
