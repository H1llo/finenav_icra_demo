cmake_minimum_required(VERSION 3.22)
project(finenav_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(finenav_cmake REQUIRED)
find_package(Temperal_voxel_map REQUIRED)
find_package(finenav_route_planner REQUIRED)
find_package(finenav_detour_planner REQUIRED)
find_package(finenav_mppi_SE2 REQUIRED)
find_package(finenav_rotate_shim REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_library(FINENAV_ROUTE_PLANNER_LIBRARY NAMES finenav_route_planner_lib
  PATHS "${finenav_route_planner_DIR}/../../../lib" REQUIRED NO_DEFAULT_PATH)
find_package(finenav_engine_cpp REQUIRED)
find_package(finenav_navigator REQUIRED)
find_package(finenav_interfaces REQUIRED)

add_executable(finenav_demo src/finenav_demo.cpp)
add_executable(finenav_wheelchair_demo src/finenav_wheelchair_demo.cpp)
add_executable(odom_to_twist_node src/odom_to_twist_node.cpp)
target_include_directories(finenav_wheelchair_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(finenav_wheelchair_demo rclcpp nav_msgs geometry_msgs finenav_engine_cpp finenav_navigator finenav_interfaces)
ament_target_dependencies(odom_to_twist_node rclcpp nav_msgs geometry_msgs)
ament_target_dependencies(finenav_demo
  rclcpp nav_msgs geometry_msgs finenav_engine_cpp finenav_navigator finenav_interfaces)

generate_parameter_library(stvl_detour_world_view_params stvl_detour_world_view.yaml)
generate_parameter_library(stvl_mppi_world_view_params stvl_mppi_world_view.yaml)
generate_parameter_library(stvl_rotate_world_view_params stvl_rotate_world_view.yaml)
generate_parameter_library(stvl_topo_route_world_view_params stvl_topo_route_world_view.yaml)
add_library(stvl_world_views SHARED src/stvl_world_views.cpp)
target_include_directories(stvl_world_views PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${finenav_route_planner_INCLUDE_DIRS})
target_link_libraries(stvl_world_views ${FINENAV_ROUTE_PLANNER_LIBRARY} stvl_detour_world_view_params stvl_mppi_world_view_params stvl_rotate_world_view_params stvl_topo_route_world_view_params ${OpenCV_LIBS} Eigen3::Eigen)
target_include_directories(stvl_world_views PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(stvl_world_views rclcpp geometry_msgs nav_msgs std_msgs sensor_msgs visualization_msgs
  Temperal_voxel_map finenav_route_planner finenav_detour_planner finenav_mppi_SE2 finenav_rotate_shim)
finenav_register_algo_plugin(stvl_world_views)

add_library(publish_navigation_state_bt SHARED src/bt_plugins/publish_navigation_state.cpp)
target_compile_definitions(publish_navigation_state_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(publish_navigation_state_bt rclcpp std_msgs behaviortree_cpp)
add_library(follow_target_with_gate_bt SHARED src/bt_plugins/follow_target_with_gate.cpp)
target_compile_definitions(follow_target_with_gate_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(follow_target_with_gate_bt rclcpp geometry_msgs finenav_navigator behaviortree_cpp)
add_library(wait_for_global_plan_bt SHARED src/bt_plugins/wait_for_global_plan.cpp)
target_compile_definitions(wait_for_global_plan_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(wait_for_global_plan_bt rclcpp finenav_interfaces finenav_navigator behaviortree_cpp)

install(TARGETS finenav_demo finenav_wheelchair_demo odom_to_twist_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS stvl_world_views LIBRARY DESTINATION lib)
install(TARGETS publish_navigation_state_bt follow_target_with_gate_bt wait_for_global_plan_bt
  LIBRARY DESTINATION lib/${PROJECT_NAME}/bt_plugins)
install(FILES behavior_trees/navigate_to_pose.xml DESTINATION share/${PROJECT_NAME}/behavior_trees)
install(FILES behavior_trees/wheelchair_navigate.xml DESTINATION share/${PROJECT_NAME}/wheelchair_trees)
install(FILES stvl_detour_world_view.yaml stvl_mppi_world_view.yaml stvl_rotate_world_view.yaml stvl_topo_route_world_view.yaml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(finenav_ndt_octomap QUIET)
  find_package(action_msgs QUIET)
  ament_add_gtest(test_stvl_local_costmap test/test_stvl_local_costmap.cpp TIMEOUT 90)
  target_include_directories(test_stvl_local_costmap PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_stvl_local_costmap rclcpp nav_msgs geometry_msgs sensor_msgs Temperal_voxel_map)
  target_include_directories(test_stvl_local_costmap PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_stvl_local_costmap stvl_world_views ${OpenCV_LIBS} Eigen3::Eigen)

  ament_add_test(test_wheelchair_assembly
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_wheelchair_assembly.py"
      "$<TARGET_FILE:finenav_wheelchair_demo>" "${CMAKE_CURRENT_SOURCE_DIR}/config/wheelchair_real.yaml"
    TIMEOUT 30 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)

  find_package(finenav_core REQUIRED)
  ament_add_gtest(test_bt_plugins test/test_bt_plugins.cpp TIMEOUT 120 ENV "ROS_LOCALHOST_ONLY=1")
  target_compile_definitions(test_bt_plugins PRIVATE FINENAV_DEMO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_target_dependencies(test_bt_plugins behaviortree_cpp finenav_core finenav_interfaces
    finenav_navigator geometry_msgs rclcpp std_msgs)
  add_dependencies(test_bt_plugins publish_navigation_state_bt follow_target_with_gate_bt)

  ament_add_gtest(test_stvl_world_views test/test_stvl_world_views.cpp TIMEOUT 90)
  target_include_directories(test_stvl_world_views PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${finenav_route_planner_INCLUDE_DIRS})
  ament_target_dependencies(test_stvl_world_views rclcpp nav_msgs geometry_msgs Temperal_voxel_map
    finenav_route_planner finenav_detour_planner finenav_mppi_SE2 finenav_rotate_shim)
  target_link_libraries(test_stvl_world_views stvl_world_views stvl_rotate_world_view_params Eigen3::Eigen)

  if(finenav_ndt_octomap_FOUND AND action_msgs_FOUND)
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
          --config "${CMAKE_CURRENT_SOURCE_DIR}/config/sim.yaml"
        TIMEOUT 90 GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    endif()
  endif()

endif()

ament_package()
