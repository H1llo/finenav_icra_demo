cmake_minimum_required(VERSION 3.22)
project(finenav_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(finenav_engine_cpp REQUIRED)
find_package(finenav_navigator REQUIRED)
find_package(finenav_interfaces REQUIRED)

add_executable(finenav_demo src/finenav_demo.cpp)
ament_target_dependencies(finenav_demo
  rclcpp nav_msgs geometry_msgs finenav_engine_cpp finenav_navigator finenav_interfaces)

install(TARGETS finenav_demo DESTINATION lib/${PROJECT_NAME})
install(FILES behavior_trees/navigate_to_pose.xml DESTINATION share/${PROJECT_NAME}/behavior_trees)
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

  # Optional process-level ROS test for hosts with DDS networking enabled.
  option(FINENAV_DEMO_PROCESS_TEST "Run cross-process DDS integration test" OFF)
  if(FINENAV_DEMO_PROCESS_TEST)
    add_executable(create_demo_test_map test/create_test_map.cpp)
    ament_target_dependencies(create_demo_test_map finenav_ndt_octomap)
    ament_add_test(ndt_mppi_navigation_process
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_navigation.py"
        --executable "$<TARGET_FILE:finenav_demo>"
        --map-generator "$<TARGET_FILE:create_demo_test_map>"
        --config "${CMAKE_CURRENT_SOURCE_DIR}/config/finenav_demo.yaml"
      TIMEOUT 90 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  endif()

endif()

ament_package()
