cmake_minimum_required(VERSION 3.0.2)
project(indooruav_waypoint)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  std_srvs
  std_msgs
  geometry_msgs
  nav_msgs
  diagnostic_msgs
  indooruav_avoidance
  indooruav_msgs
)

find_package(yaml-cpp REQUIRED)

catkin_package(
  LIBRARIES indooruav_cruise_route
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp roslib std_srvs std_msgs geometry_msgs nav_msgs diagnostic_msgs indooruav_avoidance indooruav_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}
)

add_library(indooruav_cruise_route
  src/cruise_route.cpp
)
target_link_libraries(indooruav_cruise_route ${catkin_LIBRARIES} ${YAML_CPP_LIBRARIES})

# ----- waypoint_tracker -----
add_executable(waypoint_tracker_node
  node/waypoint_tracker_node.cpp
  src/waypoint_tracker.cpp
  src/avoidance_execution.cpp
  src/detour_execution.cpp
)
add_dependencies(waypoint_tracker_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(waypoint_tracker_node
  indooruav_cruise_route
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)

# ----- waypoint_recorder -----
add_executable(waypoint_recorder_node
  node/waypoint_recorder_node.cpp
  src/waypoint_recorder.cpp
)
target_link_libraries(waypoint_recorder_node
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)
add_dependencies(waypoint_recorder_node ${catkin_EXPORTED_TARGETS})

add_executable(rth_preview_distance src/rth_preview_distance.cpp)
target_link_libraries(rth_preview_distance ${YAML_CPP_LIBRARIES})

install(TARGETS indooruav_cruise_route waypoint_tracker_node waypoint_recorder_node rth_preview_distance
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/waypoint_record_button.py
  scripts/rth_preview.py
  scripts/fake_route_odometry.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES waypoints/fangz1.yaml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/waypoints
)

if(CATKIN_ENABLE_TESTING)
  add_executable(detour_tracker_test test/detour_tracker_test.cpp
    src/waypoint_tracker.cpp src/avoidance_execution.cpp src/detour_execution.cpp)
  add_dependencies(detour_tracker_test ${catkin_EXPORTED_TARGETS})
  target_link_libraries(detour_tracker_test indooruav_cruise_route ${catkin_LIBRARIES} ${YAML_CPP_LIBRARIES})
  add_test(NAME indooruav_detour_tracker
    COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/run_detour_tracker_test.py
      --binary $<TARGET_FILE:detour_tracker_test>)
  # 纯离线时效判定测试：不启动 ROS、不启动仿真、不依赖 master。
  add_executable(detour_transient_evidence_test test/detour_transient_evidence_test.cpp)
  add_dependencies(detour_transient_evidence_test ${catkin_EXPORTED_TARGETS})
  target_link_libraries(detour_transient_evidence_test ${catkin_LIBRARIES})
  add_test(NAME indooruav_detour_transient_evidence
    COMMAND $<TARGET_FILE:detour_transient_evidence_test>)
endif()
