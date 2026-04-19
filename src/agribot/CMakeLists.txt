cmake_minimum_required(VERSION 3.8)
project(agribot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  config
  launch
  worlds
  maps
  DESTINATION share/${PROJECT_NAME}
)

# Python nodes
install(PROGRAMS
  agribot/mission_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mission_node
)

install(PROGRAMS
  agribot/set_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME set_initial_pose
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()