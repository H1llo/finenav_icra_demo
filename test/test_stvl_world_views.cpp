#include <gtest/gtest.h>
#include <thread>
#include <vector>
#include <finenav_core/worldview/detail/world_view_registry.hpp>
#include <finenav_demo/stvl_world_views.hpp>

TEST(StvlWorldViews, RegistryTypesAndEmptyTopoMapList) {
  using finenav::core::detail::WorldViewRegistry;
  auto& registry=WorldViewRegistry::instance();
  const auto topo=registry.lookup("stvl_topo_route_world_view");
  const auto detour=registry.lookup("stvl_detour_world_view");
  const auto mppi=registry.lookup("stvl_mppi_world_view");
  ASSERT_TRUE(topo);ASSERT_TRUE(detour);ASSERT_TRUE(mppi);
  EXPECT_TRUE(topo->map_types.empty());
  EXPECT_EQ(detour->map_types.size(),1u);
  EXPECT_EQ(mppi->map_types.size(),1u);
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
