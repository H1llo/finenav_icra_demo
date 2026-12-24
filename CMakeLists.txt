cmake_minimum_required(VERSION 3.22)
project(finenav_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(OpenMP REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(finenav_core REQUIRED)
find_package(finenav_engine_cpp REQUIRED)
find_package(finenav_localizer REQUIRED)
find_package(finenav_navigator REQUIRED)
find_package(finenav_interfaces REQUIRED)
find_package(finenav_route_planner REQUIRED)
find_package(finenav_rotate_shim REQUIRED)
find_package(finenav_ndt_hierarchical_map REQUIRED)
find_package(ndt_local_mppi_view REQUIRED)

generate_parameter_library(topo_route_world_view_params topo_route_world_view.yaml)

add_executable(finenav_demo src/finenav_demo.cpp)
ament_target_dependencies(finenav_demo
  rclcpp nav_msgs geometry_msgs finenav_engine_cpp finenav_navigator finenav_interfaces)

add_executable(finenav_topo_demo
  src/finenav_topo_demo.cpp
  src/topo_route_world_view.cpp
)
target_include_directories(finenav_topo_demo PRIVATE
  ${finenav_route_planner_DIR}/../../../include/finenav_route_planner
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(finenav_topo_demo
  topo_route_world_view_params
  ${finenav_route_planner_LIBRARIES}
  ${OpenCV_LIBRARIES})
ament_target_dependencies(finenav_topo_demo
  rclcpp std_msgs nav_msgs geometry_msgs visualization_msgs
  finenav_core finenav_engine_cpp finenav_navigator finenav_interfaces
  finenav_route_planner finenav_ndt_hierarchical_map)

function(configure_wheelchair_target target)
  target_sources(${target} PRIVATE
    src/finenav_wheelchair_demo.cpp
    src/topo_route_world_view.cpp
    src/ndt_rotate_world_view.cpp)
  target_include_directories(${target} PRIVATE
    ${finenav_route_planner_DIR}/../../../include/finenav_route_planner
    ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(${target}
    topo_route_world_view_params
    ${finenav_route_planner_LIBRARIES}
    ${OpenCV_LIBRARIES})
  ament_target_dependencies(${target}
    rclcpp std_msgs nav_msgs geometry_msgs visualization_msgs
    finenav_core finenav_engine_cpp finenav_navigator finenav_interfaces
    finenav_route_planner finenav_rotate_shim finenav_ndt_hierarchical_map ndt_local_mppi_view)
endfunction()

add_executable(finenav_wheelchair_demo)
configure_wheelchair_target(finenav_wheelchair_demo)

add_executable(finenav_ndt_mapping src/finenav_ndt_mapping.cpp)
ament_target_dependencies(finenav_ndt_mapping
  rclcpp sensor_msgs std_srvs
  finenav_core finenav_localizer finenav_ndt_hierarchical_map)

foreach(bt_plugin IN ITEMS publish_navigation_state follow_target_with_gate)
  add_library(${bt_plugin} SHARED src/bt_plugins/${bt_plugin}.cpp)
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
  ament_target_dependencies(${bt_plugin}
    behaviortree_cpp finenav_navigator geometry_msgs rclcpp std_msgs)
  install(TARGETS ${bt_plugin} LIBRARY DESTINATION lib/${PROJECT_NAME}/bt_plugins)
endforeach()

install(TARGETS finenav_demo finenav_topo_demo finenav_wheelchair_demo finenav_ndt_mapping
  DESTINATION lib/${PROJECT_NAME})
install(FILES
  behavior_trees/navigate_to_pose.xml
  behavior_trees/topo_navigate_to_pose.xml
  DESTINATION share/${PROJECT_NAME}/behavior_trees)
# The legacy navigators scan their entire tree directory without wheelchair plugins.
install(FILES behavior_trees/wheelchair_navigate.xml
  DESTINATION share/${PROJECT_NAME}/wheelchair_behavior_trees)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(finenav_ndt_octomap REQUIRED)
  find_package(action_msgs REQUIRED)
  ament_add_gtest(ndt_mppi_navigation_demo test/test_navigation.cpp src/finenav_demo.cpp TIMEOUT 90)
  target_compile_definitions(ndt_mppi_navigation_demo PRIVATE
    FINENAV_DEMO_NO_MAIN FINENAV_DEMO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_target_dependencies(ndt_mppi_navigation_demo
    rclcpp nav_msgs geometry_msgs action_msgs finenav_engine_cpp finenav_navigator
    finenav_interfaces finenav_ndt_octomap)

  ament_add_gtest(test_topo_route_world_view
    test/test_topo_route_world_view.cpp
    src/topo_route_world_view.cpp
    TIMEOUT 120)
  target_include_directories(test_topo_route_world_view PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${finenav_route_planner_DIR}/../../../include/finenav_route_planner
    ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_topo_route_world_view
    topo_route_world_view_params
    ${finenav_route_planner_LIBRARIES}
    ${OpenCV_LIBRARIES})
  ament_target_dependencies(test_topo_route_world_view
    rclcpp std_msgs nav_msgs geometry_msgs visualization_msgs finenav_core
    finenav_route_planner finenav_ndt_hierarchical_map)

  ament_add_gtest(test_wheelchair_bt_plugins test/test_wheelchair_bt_plugins.cpp
    APPEND_ENV "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}"
    ENV "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs" "ROS_LOCALHOST_ONLY=1"
    TIMEOUT 120)
  target_compile_definitions(test_wheelchair_bt_plugins PRIVATE
    FINENAV_DEMO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_target_dependencies(test_wheelchair_bt_plugins
    behaviortree_cpp finenav_core finenav_interfaces finenav_navigator
    geometry_msgs rclcpp std_msgs)

  ament_add_gtest(test_wheelchair_navigation test/test_wheelchair_navigation.cpp TIMEOUT 120)
  configure_wheelchair_target(test_wheelchair_navigation)
  target_compile_definitions(test_wheelchair_navigation PRIVATE
    FINENAV_WHEELCHAIR_DEMO_NO_MAIN FINENAV_DEMO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_target_dependencies(test_wheelchair_navigation sensor_msgs)

  find_package(visualization_msgs REQUIRED)
  ament_add_gtest(test_ndt_mapping test/test_ndt_mapping.cpp src/finenav_ndt_mapping.cpp TIMEOUT 90)
  target_compile_definitions(test_ndt_mapping PRIVATE
    FINENAV_NDT_MAPPING_NO_MAIN FINENAV_DEMO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_target_dependencies(test_ndt_mapping
    rclcpp geometry_msgs sensor_msgs std_srvs visualization_msgs
    finenav_core finenav_localizer finenav_ndt_hierarchical_map finenav_ndt_octomap)

  # Optional process-level ROS test for hosts with DDS networking enabled.
  option(FINENAV_DEMO_PROCESS_TEST "Run cross-process DDS integration test" OFF)
  if(FINENAV_DEMO_PROCESS_TEST)
    add_executable(create_demo_test_map test/create_test_map.cpp)
    ament_target_dependencies(create_demo_test_map finenav_ndt_octomap)
    ament_add_test(ndt_mppi_navigation_process
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_navigation.py"
        --executable "$<TARGET_FILE:finenav_demo>"
        --map-generator "$<TARGET_FILE:create_demo_test_map>"
        --config "${CMAKE_CURRENT_SOURCE_DIR}/config/sim.yaml"
      TIMEOUT 90 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  endif()

endif()

ament_package()
