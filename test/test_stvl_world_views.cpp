#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <finenav_core/worldview/detail/world_view_registry.hpp>
#include <finenav_demo/stvl_world_views.hpp>

TEST(StvlWorldViews, RegistryTypesAndEmptyTopoMapList) {
  using finenav::core::detail::WorldViewRegistry;
  auto& registry=WorldViewRegistry::instance();
  const auto topo=registry.lookup("stvl_topo_route_world_view");
  const auto detour=registry.lookup("stvl_detour_world_view");
  const auto mppi=registry.lookup("stvl_mppi_world_view");
  const auto rotate=registry.lookup("stvl_rotate_world_view");
  ASSERT_TRUE(topo);ASSERT_TRUE(detour);ASSERT_TRUE(mppi);ASSERT_TRUE(rotate);
  EXPECT_TRUE(topo->map_types.empty());
  EXPECT_EQ(detour->map_types.size(),1u);
  EXPECT_EQ(mppi->map_types.size(),1u);
  EXPECT_EQ(rotate->map_types.size(),1u);
}

TEST(StvlWorldViews, MppiConstQueriesAreSafeAcrossWorkers) {
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("stvl_mppi_view_test");
  Temperal_voxel_map::TemperalVoxelMap map; Temperal_voxel_map::Params map_params;
  map_params.map_length=10.0;map_params.resolution=0.05;map.configure(map_params);
  finenav::demo::StvlMppiWorldView view(node,map);
  stvl_mppi_world_view::Params params;view.configure(params);
  finenav::core::RobotState state;state.pose.orientation.w=1.0;
  finenav::core::InputTrajectoryT<finenav_mppi_SE2::MPPISE2> ref;
  finenav::core::PlanningContext<finenav_mppi_SE2::MPPISE2> ctx{state,ref};view.prepare(ctx);
  std::vector<std::thread> workers;
  for(int t=0;t<4;++t) workers.emplace_back([&view,t]{
    for(int i=0;i<1000;++i){const float x=0.01f*(i+t);EXPECT_FALSE(view.isCollision(x,0.0f,0.0f));EXPECT_GE(view.getCost(x,0.0f,0.0f),0);}
  });
  for(auto& worker:workers)worker.join();
  rclcpp::shutdown();
}

TEST(StvlWorldViews, StaticMapGraphAndDetourClearance) {
  rclcpp::init(0, nullptr);
  using namespace finenav::demo;
  using Grid = nav_msgs::msg::OccupancyGrid;
  auto options = rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("topo.static_map_topic", "/test_stvl/grid"),
    rclcpp::Parameter("topo.geojson_topic", "/test_stvl/graph"),
    rclcpp::Parameter("detour.static_map_topic", "/test_stvl/grid"),
    rclcpp::Parameter("mppi.static_map_topic", "/test_stvl/grid")});
  auto node = rclcpp::Node::make_shared("test_stvl_views", options);
  auto grid_pub = node->create_publisher<Grid>("/test_stvl/grid", rclcpp::QoS(1).transient_local());
  auto graph_pub = node->create_publisher<std_msgs::msg::String>(
    "/test_stvl/graph", rclcpp::QoS(1).transient_local());
  Grid grid;
  grid.info.resolution = 0.05;
  grid.info.width = grid.info.height = 201;
  grid.info.origin.position.x = grid.info.origin.position.y = -5.025;
  grid.data.resize(201 * 201);
  grid.data[100 * 201 + 100] = 100;
  grid.data[100 * 201 + 140] = -1;
  grid_pub->publish(grid);
  std_msgs::msg::String graph;
  graph.data = R"({"type":"FeatureCollection","features":[
    {"type":"Feature","properties":{"id":1},"geometry":{"type":"Point","coordinates":[0,0]}},
    {"type":"Feature","properties":{"id":2},"geometry":{"type":"Point","coordinates":[3,0]}},
    {"type":"Feature","properties":{"startid":1,"endid":2},
     "geometry":{"type":"LineString","coordinates":[[0,0],[3,0]]}}]})";
  graph_pub->publish(graph);

  Temperal_voxel_map::TemperalVoxelMap map;
  Temperal_voxel_map::Params params;
  params.map_length = 10.0;
  params.resolution = 0.05;
  map.configure(params);
  StvlTopoRouteWorldView topo(node);
  StvlDetourWorldView detour(node, map);
  StvlMppiWorldView mppi(node, map);
  topo.configure(stvl_topo_route_world_view::ParamListener(node, "topo").get_params());
  detour.configure(stvl_detour_world_view::ParamListener(node, "detour").get_params());
  mppi.configure(stvl_mppi_world_view::ParamListener(node, "mppi").get_params());
  finenav::core::RobotState state{};
  finenav::core::InputTrajectoryT<finenav::RoutePathSearch> route_ref;
  finenav::core::InputTrajectoryT<finenav_detour_planner::DetourPlanner> detour_ref;
  finenav::core::InputTrajectoryT<finenav_mppi_SE2::MPPISE2> local_ref;
  for (int i = 0; i < 50; ++i) {
    rclcpp::spin_some(node);
    topo.prepare({state, route_ref});
    detour.prepare({state, detour_ref});
    mppi.prepare({state, local_ref});
    if (topo.getGraph() && topo.getCost({0,0,0}) && detour.getCost({0,0,0}) &&
        mppi.getCost(0,0,0)) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_NE(topo.getGraph(), nullptr);
  EXPECT_EQ(topo.getGraph()->nodes.size(), 2u);
  EXPECT_NEAR(topo.getStepSize(), 0.2, 1e-6);
  EXPECT_FALSE(topo.isWalkable({2,0,0}));
  EXPECT_DOUBLE_EQ(topo.getCost({0.08,0,0}), 254.0 / 255.0);
  EXPECT_TRUE(topo.isWalkable({0.4,0,0}));
  EXPECT_GT(topo.getCost({0.4,0,0}), 0);
  EXPECT_DOUBLE_EQ(detour.getStepSize(), 0.05);
  EXPECT_DOUBLE_EQ(detour.getCost({0,0,0}), 1.0);
  EXPECT_FALSE(detour.isWalkable({0.5,0,0}));
  EXPECT_TRUE(detour.isWalkable({0.55,0,0}));
  EXPECT_TRUE(detour.supportsPoseCheck());
  EXPECT_FALSE(detour.isPoseWalkable(-1.4,0,0));
  EXPECT_FALSE(detour.isPoseLethal(-1.4,0,0));
  EXPECT_TRUE(detour.isPoseLethal(-1.2,0,0));
  EXPECT_EQ(mppi.getCost(0,0,0), 254);
  EXPECT_TRUE(mppi.isCollision(-1.2,0,0));
  EXPECT_FALSE(mppi.isCollision(2,0,0));
  rclcpp::shutdown();
}
TEST(StvlWorldViews, RotateViewUsesAsymmetricFootprint) {
  rclcpp::init(0, nullptr);
  using Grid = nav_msgs::msg::OccupancyGrid;
  auto node = rclcpp::Node::make_shared("stvl_rotate_view_test");
  auto grid_pub = node->create_publisher<Grid>("/rotate_test/map", rclcpp::QoS(1).transient_local());
  Grid grid;
  grid.info.resolution = 0.05;
  grid.info.width = grid.info.height = 201;
  grid.info.origin.position.x = grid.info.origin.position.y = -5.0;
  grid.data.assign(201 * 201, 0);
  grid.data[100 * 201 + 110] = 100;
  grid_pub->publish(grid);

  Temperal_voxel_map::TemperalVoxelMap map;
  Temperal_voxel_map::Params map_params;
  map_params.map_length = 10.0;
  map_params.resolution = 0.05;
  map.configure(map_params);
  finenav::demo::StvlRotateWorldView view(node, map);
  stvl_rotate_world_view::Params params;
  params.front = 0.75;
  params.back = 0.25;
  params.left = 0.34;
  params.right = 0.34;
  params.static_map_topic = "/rotate_test/map";
  params.cost_scaling_factor = 3.0;
  view.configure(params);
  finenav::core::RobotState state{};
  state.pose.orientation.w = 1.0;
  finenav::core::InputTrajectoryT<finenav::RotateShim> ref;
  finenav::core::PlanningContext<finenav::RotateShim> ctx{state, ref};
  for (int i = 0; i < 50; ++i) {
    rclcpp::spin_some(node);
    view.prepare(ctx);
    if (view.isCollision(0.0, 0.0, 0.0)) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(view.isCollision(0.0, 0.0, 0.0));
  EXPECT_FALSE(view.isCollision(0.0, 0.0, M_PI));
  rclcpp::shutdown();
}

TEST(StvlWorldViews, RotateViewDynamicPointCloudBlocksThenResumesAfterDecay) {
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("stvl_rotate_dynamic_view_test");

  Temperal_voxel_map::TemperalVoxelMap map;
  Temperal_voxel_map::Params map_params;
  map_params.map_length = 10.0;
  map_params.map_height = 6.0;
  map_params.resolution = 0.05;
  map_params.decay_time_sec = 1.0;
  map.configure(map_params);

  finenav::demo::StvlRotateWorldView view(node, map);
  stvl_rotate_world_view::Params view_params;
  view_params.front = 0.75;
  view_params.back = 0.25;
  view_params.left = 0.34;
  view_params.right = 0.34;
  view_params.footprint_margin = 0.0;
  view_params.z_obstacle_threshold = 0.185;
  view_params.static_map_topic = "";
  view.configure(view_params);

  finenav::RotateShim shim;
  finenav::RotateShim::ConfigType shim_params;
  shim_params.angular_speed = 0.6;
  shim_params.angular_dist_threshold = 0.15;
  shim_params.collision_check_step_rad = 0.05;
  shim.configure(shim_params);

  finenav::core::RobotState state{};
  state.pose.orientation.w = 1.0;
  finenav::core::InputTrajectoryT<finenav::RotateShim> ref;
  geometry_msgs::msg::Pose target;
  target.position.y = 2.0;
  ref.poses.push_back(target);
  finenav::core::PlanningContext<finenav::RotateShim> ctx{state, ref};

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  *x = 0.45F;
  *y = 0.45F;
  *z = 0.40F;
  const auto t0 = Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{};
  map.insertPointCloud(cloud, state, t0);

  ctx.maps_changed = true;
  view.prepare(ctx);
  auto result = shim.plan(ctx, view);
  ASSERT_TRUE(result);
  ASSERT_FALSE(result->twists.empty());
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.0);

  map.pruneExpiredCells(t0 + std::chrono::seconds(2));
  ctx.maps_changed = true;
  view.prepare(ctx);
  result = shim.plan(ctx, view);
  ASSERT_TRUE(result);
  ASSERT_FALSE(result->twists.empty());
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.6);

  rclcpp::shutdown();
}
