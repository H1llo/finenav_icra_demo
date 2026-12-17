// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "topo_route_world_view.hpp"

namespace {
using finenav::RoutePathSearch;
using finenav::common::Position3D;
using finenav::demo::TopoRouteWorldView;
using finenav::hierarchical::NdtHierarchicalMap;
using namespace std::chrono_literals;

class TopoRouteWorldViewTest : public testing::Test {
protected:
    static void SetUpTestSuite() {
        if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override {
        node = rclcpp::Node::make_shared("topo_route_world_view_test");
        ndt_hierarchical_map::Params map_params;
        map_params.global_resolution = 0.05;
        map_params.local_resolution = 0.05;
        map_params.local_length_x = 8.0;
        map_params.local_length_y = 8.0;
        map_params.local_length_z = 4.0;
        map_params.min_consecutive_hits = 1;
        map_params.viz_enabled = false;
        map.configure(map_params);
        map.initializeLocalAt({0.0, 0.0, 0.0});

        robot.pose.position.z = 0.0;
        robot.pose.orientation.w = 1.0;
        view = std::make_unique<TopoRouteWorldView>(node, map);
        view_params.geojson_file.clear();
        view_params.geojson_topic.clear();
        view_params.use_local_map_obstacles = true;
        view_params.min_sample_count = 1;
        view_params.ground_clearance = 0.1;
        view_params.robot_height = 0.5;
        view_params.obstacle_inflation_radius = 0.0;
        view_params.static_map_topic.clear();
        view->configure(view_params);
    }

    void TearDown() override {
        view.reset();
        if (!graph_file.empty()) {
            std::error_code error;
            std::filesystem::remove(graph_file, error);
        }
    }

    void addNdtObstacle(double x, double y, double z = 0.3) {
        const std::vector<Eigen::Vector3d> points{{x, y, z}};
        const auto result = map.integratePointCloud(points);
        ASSERT_FALSE(result.changed_indices.empty());
    }

    std::string writeGraph(const std::string& graph_json) {
        static std::atomic_uint64_t sequence{0};
        graph_file = std::filesystem::temp_directory_path() /
            ("topo_route_world_view_" + std::to_string(sequence++) + ".geojson");
        std::ofstream file(graph_file);
        file << graph_json;
        file.close();
        EXPECT_TRUE(file.good());
        return graph_file.string();
    }

    void loadGraph(const std::string& json) {
        view_params.geojson_file = writeGraph(json);
        view->configure(view_params);
    }

    void prepare() { view->prepare({robot, reference}); }

    RoutePathSearch makePlanner() {
        RoutePathSearch planner;
        RoutePathSearch::ConfigType params;
        params.path_density = 0.1;
        params.obstacle_cost_weight = 1.0;
        params.include_connectors = true;
        params.max_planning_time = 0.15;
        params.viz_enabled = false;
        planner.configure(params);
        return planner;
    }

    static nav_msgs::msg::OccupancyGrid makeDoorMap() {
        nav_msgs::msg::OccupancyGrid msg;
        msg.info.resolution = 0.05F;
        msg.info.width = 1000;   // 50 m
        msg.info.height = 400;   // 20 m
        msg.info.origin.position.x = 0.0;
        msg.info.origin.position.y = 0.0;
        msg.info.origin.orientation.w = 1.0;
        msg.data.assign(static_cast<std::size_t>(msg.info.width) * msg.info.height, 0);
        const int wall_x = 500;  // x = 25 m
        for (int y = 0; y < static_cast<int>(msg.info.height); ++y) {
            // Door opening x=25 m, y in [9, 11) m.
            if (y >= 180 && y < 220) continue;
            msg.data[static_cast<std::size_t>(y) * msg.info.width + wall_x] = 100;
        }
        return msg;
    }

    static nav_msgs::msg::OccupancyGrid makeFreeMap(
        std::uint32_t width = 1000, std::uint32_t height = 400,
        double origin_x = 0.0, double origin_y = 0.0) {
        nav_msgs::msg::OccupancyGrid msg;
        msg.info.resolution = 0.05F;
        msg.info.width = width;
        msg.info.height = height;
        msg.info.origin.position.x = origin_x;
        msg.info.origin.position.y = origin_y;
        msg.info.origin.orientation.w = 1.0;
        msg.data.assign(static_cast<std::size_t>(width) * height, 0);
        return msg;
    }

    void setGoal(double x, double y) {
        reference.poses.resize(1);
        reference.poses.back().position.x = x;
        reference.poses.back().position.y = y;
        reference.poses.back().orientation.w = 1.0;
    }

    void expectOutputWalkable(const RoutePathSearch::Result& output) {
        ASSERT_TRUE(output.has_value());
        ASSERT_FALSE(output->poses.empty());
        for (const auto& pose : output->poses) {
            EXPECT_TRUE(view->isWalkable(
                {pose.position.x, pose.position.y, pose.position.z}))
                << "blocked output pose at " << pose.position.x << ", " << pose.position.y;
        }
    }

    NdtHierarchicalMap map;
    rclcpp::Node::SharedPtr node;
    std::unique_ptr<TopoRouteWorldView> view;
    TopoRouteWorldView::ConfigType view_params;
    finenav::core::RobotState robot;
    finenav::core::InputTrajectoryT<RoutePathSearch> reference;
    std::filesystem::path graph_file;
};

TEST_F(TopoRouteWorldViewTest, PureNdtAvoidsLocalObstacleAndSnapsOffGraphRemoteGoal) {
    addNdtObstacle(1.4, 0.0);
    loadGraph(R"json({
      "type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"id":1},"geometry":{"type":"Point","coordinates":[3,0]}}
      ]})json");
    robot.pose.position.x = 0.0;
    robot.pose.position.y = 0.0;
    setGoal(3.2, 0.0);
    prepare();

    EXPECT_DOUBLE_EQ(view->getStepSize(), view_params.step_size);
    EXPECT_FALSE(view->isWalkable({1.4, 0.0, 0.0}));
    EXPECT_TRUE(view->isWalkable({8.0, 0.0, 0.0}));

    auto planner = makePlanner();
    const auto output = planner.plan({robot, reference}, *view);
    expectOutputWalkable(output);
    EXPECT_NEAR(output->poses.back().position.x, 3.2, 1e-6);
    EXPECT_NEAR(output->poses.back().position.y, 0.0, 1e-6);
    double max_lateral_offset = 0.0;
    for (const auto& pose : output->poses) {
        max_lateral_offset = std::max(max_lateral_offset, std::abs(pose.position.y));
    }
    EXPECT_GT(max_lateral_offset, 0.05);
}

TEST_F(TopoRouteWorldViewTest, GoalSnapCrossesStaticMapDoorToRoadNetworkOnOtherSide) {
    view_params.static_map_topic = "/map";
    view_params.snap_step_multiplier = 4.0;
    view->configure(view_params);
    const auto map_msg = makeDoorMap();
    view->updateStaticMap(map_msg);
    loadGraph(R"json({
      "type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"id":1},"geometry":{"type":"Point","coordinates":[20,10]}},
        {"type":"Feature","properties":{"id":2},"geometry":{"type":"Point","coordinates":[22,10]}},
        {"type":"Feature","properties":{"startid":1,"endid":2},"geometry":{"type":"LineString","coordinates":[[20,10],[22,10]]}}
      ]})json");
    robot.pose.position.x = 20.0;
    robot.pose.position.y = 5.0;
    setGoal(28.0, 5.0);
    prepare();

    EXPECT_NEAR(view->getStepSize(), 0.2, 1e-6);
    EXPECT_FALSE(view->isWalkable({25.0, 5.0, 0.0}));
    EXPECT_TRUE(view->isWalkable({25.0, 10.0, 0.0}));

    auto planner = makePlanner();
    const auto start = std::chrono::steady_clock::now();
    const auto output = planner.plan({robot, reference}, *view);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    expectOutputWalkable(output);
    EXPECT_LT(elapsed, 150ms);
    bool passed_through_door = false;
    for (const auto& pose : output->poses) {
        if (std::abs(pose.position.x - 25.0) < 0.35) {
            EXPECT_GE(pose.position.y, 9.0);
            EXPECT_LT(pose.position.y, 11.0);
            passed_through_door = true;
        }
    }
    EXPECT_TRUE(passed_through_door);
    EXPECT_NEAR(output->poses.back().position.x, 28.0, 1e-6);
    EXPECT_NEAR(output->poses.back().position.y, 5.0, 1e-6);
}

TEST_F(TopoRouteWorldViewTest, LocalNdtObstacleDetoursRobotToRoadConnectorOnFreeStaticMap) {
    addNdtObstacle(1.4, 0.0);
    view_params.static_map_topic = "/map";
    view_params.snap_step_multiplier = 4.0;
    view->configure(view_params);
    auto free_map = makeFreeMap(1000, 400, -10.0, -10.0);
    view->updateStaticMap(free_map);
    loadGraph(R"json({
      "type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"id":1},"geometry":{"type":"Point","coordinates":[3,0]}}
      ]})json");
    robot.pose.position.x = 0.0;
    robot.pose.position.y = 0.0;
    setGoal(3.1, 0.0);
    prepare();

    EXPECT_FALSE(view->isWalkable({1.4, 0.0, 0.0}));
    auto planner = makePlanner();
    const auto output = planner.plan({robot, reference}, *view);
    expectOutputWalkable(output);
    EXPECT_NEAR(output->poses.back().position.x, 3.1, 1e-6);
    EXPECT_NEAR(output->poses.back().position.y, 0.0, 1e-6);
    double max_lateral_offset = 0.0;
    for (const auto& pose : output->poses) {
        max_lateral_offset = std::max(max_lateral_offset, std::abs(pose.position.y));
    }
    EXPECT_GT(max_lateral_offset, 0.05);
}

TEST_F(TopoRouteWorldViewTest, StaticMapCoarseAndSingleCellBoundariesAreStable) {
    constexpr double origin_x = -10.3;
    constexpr double origin_y = -4.7;
    auto map_msg = makeFreeMap(40, 40, origin_x, origin_y);
    map_msg.data[10 * map_msg.info.width + 4] = 100;

    view_params.step_size = 0.37;
    view_params.static_map_topic = "/map";
    view_params.snap_step_multiplier = 4.0;
    view_params.lethal_inflation_radius = 0.0;
    view_params.inflation_radius = 0.0;
    view->configure(view_params);
    view->updateStaticMap(map_msg);
    prepare();

    const double resolution = map_msg.info.resolution;
    const double half = 2.0 * resolution;
    const double edge_aligned_x = origin_x + half;
    const double obstacle_edge_y = origin_y + 10.0 * resolution;
    EXPECT_TRUE(view->isWalkable({edge_aligned_x, obstacle_edge_y, 0.0}));
    EXPECT_DOUBLE_EQ(view->getCost({edge_aligned_x, obstacle_edge_y, 0.0}), 0.0);
    EXPECT_FALSE(view->isWalkable({edge_aligned_x - 1e-5, obstacle_edge_y, 0.0}));

    const double crossing_x = edge_aligned_x + 1e-5;
    EXPECT_FALSE(view->isWalkable({crossing_x, obstacle_edge_y, 0.0}));
    EXPECT_GT(view->getCost({crossing_x, obstacle_edge_y, 0.0}), 0.0);

    std::fill(map_msg.data.begin(), map_msg.data.end(), 0);
    map_msg.data[10 * map_msg.info.width + 10] = 100;
    view_params.snap_step_multiplier = 1.0;
    view->configure(view_params);
    view->updateStaticMap(map_msg);
    prepare();

    const double free_cell_x = origin_x + 9.5 * resolution;
    const double cell_y = origin_y + 10.5 * resolution;
    EXPECT_TRUE(view->isWalkable({free_cell_x, cell_y, 0.0}));
    EXPECT_DOUBLE_EQ(view->getCost({free_cell_x, cell_y, 0.0}), 0.0);
    const double occupied_cell_x = origin_x + 10.5 * resolution;
    EXPECT_FALSE(view->isWalkable({occupied_cell_x, cell_y, 0.0}));
    EXPECT_GT(view->getCost({occupied_cell_x, cell_y, 0.0}), 0.0);

    view_params.static_map_topic.clear();
    view->configure(view_params);
    prepare();
    EXPECT_DOUBLE_EQ(view->getStepSize(), view_params.step_size);
    EXPECT_TRUE(view->isWalkable({occupied_cell_x, cell_y, 0.0}));
    EXPECT_DOUBLE_EQ(view->getCost({occupied_cell_x, cell_y, 0.0}), 0.0);
}

}  // namespace
