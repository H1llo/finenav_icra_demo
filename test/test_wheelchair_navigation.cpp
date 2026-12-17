// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include "finenav_interfaces/msg/task_feedback.hpp"

namespace finenav::demo { int runWheelchair(int argc, char** argv); }
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Cloud = sensor_msgs::msg::PointCloud2;
using Feedback = finenav_interfaces::msg::TaskFeedback;
using Grid = nav_msgs::msg::OccupancyGrid;
using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;
using Localization = geometry_msgs::msg::PoseWithCovarianceStamped;
using Twist = geometry_msgs::msg::Twist;
using String = std_msgs::msg::String;

// A flat floor in world coordinates, optionally with a box across the route at x=2.5.
Cloud makeCloud(bool obstacle) {
    Cloud cloud;
    cloud.header.frame_id = "map";
    cloud.height = 1;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(130 * 60 + (obstacle ? 4 * 4 * 5 : 0));
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    auto point = [&](int i, int j, int k) {
        *x = (i + 0.5) * 0.1;
        *y = (j + 0.5) * 0.1;
        *z = k * 0.1 + 0.01;
        ++x; ++y; ++z;
    };
    for (int i = -30; i < 100; ++i)
        for (int j = -30; j < 30; ++j) point(i, j, 0);
    if (obstacle) {
        for (int i = 23; i < 27; ++i)
            for (int j = -2; j < 2; ++j)
                for (int k = 1; k <= 5; ++k) point(i, j, k);
    }
    return cloud;
}

TEST(WheelchairNavigation, AlignDetourFollowResumeAndStop) {
    std::vector<std::string> args{"finenav_wheelchair_demo", "--ros-args", "--params-file",
                                  FINENAV_DEMO_SOURCE_DIR "/config/wheelchair_real.yaml"};
    std::vector<char*> argv;
    for (auto& arg : args) argv.push_back(arg.data());
    std::atomic<int> result{-1};
    std::thread demo([&] { result = finenav::demo::runWheelchair(argv.size(), argv.data()); });
    struct Cleanup {
        std::thread& demo;
        ~Cleanup() { rclcpp::shutdown(); demo.join(); }
    } cleanup{demo};
    const auto deadline = Clock::now() + 5s;
    while (!rclcpp::ok() && result == -1 && Clock::now() < deadline) std::this_thread::sleep_for(10ms);
    ASSERT_TRUE(rclcpp::ok());
    auto node = rclcpp::Node::make_shared("wheelchair_observer");
    const auto latched = rclcpp::QoS(10).transient_local();
    auto geo_pub = node->create_publisher<String>("/geojson", latched);
    auto map_pub = node->create_publisher<Grid>("/map", latched);
    auto cloud_pub = node->create_publisher<Cloud>("/cloud_registered_body", 2);
    auto pose_pub = node->create_publisher<Localization>("/localization_pose", 10);
    auto goal_pub = node->create_publisher<Pose>("/goal_pose", 1);
    auto target_pub = node->create_publisher<Pose>("/target_pose", 1);

    Path global, detour, trimmed;
    int plans = 0, detours = 0, forward = 0, commands = 0, navigating = 0;
    bool rotated = false, reached = false, stopped = false, grid_ready = false, following = false;
    auto global_sub = node->create_subscription<Path>("/global_path", latched, [&](Path::ConstSharedPtr p) {
        if (!p->poses.empty()) { global = *p; ++plans; }
    });
    auto detour_sub = node->create_subscription<Path>("/detour_path", 10, [&](Path::ConstSharedPtr p) {
        if (!p->poses.empty()) { detour = *p; ++detours; }
    });
    auto trimmed_sub = node->create_subscription<Path>("/trimmed_ref_path", 10, [&](Path::ConstSharedPtr p) {
        trimmed = *p;
    });
    auto grid_sub = node->create_subscription<Grid>("/local_mppi_costmap", 10, [&](Grid::ConstSharedPtr g) {
        grid_ready = !g->data.empty() && g->data.size() == g->info.width * g->info.height;
    });
    auto cmd_sub = node->create_subscription<Twist>("/cmd_vel", 100, [&](Twist::ConstSharedPtr cmd) {
        ++commands;
        const double vx = cmd->linear.x, wz = cmd->angular.z;
        EXPECT_TRUE(std::isfinite(vx) && std::isfinite(wz));
        if (std::abs(vx) < 1e-3 && std::abs(wz) > 0.1) rotated = true;
        if (vx > 1e-3) ++forward;
        stopped = std::abs(vx) + std::abs(cmd->linear.y) + std::abs(wz) < 1e-6;
    });
    auto state_sub = node->create_subscription<String>("/navigation_state", latched, [&](String::ConstSharedPtr s) {
        if (s->data == "NAVIGATING") ++navigating;
        if (s->data == "GOAL_REACHED") reached = true;
    });
    std::vector<double> root_goals;
    auto root_sub = node->create_subscription<Feedback>(
        "/finenav_wheelchair_demo/_root/__feedback", 10, [&](Feedback::ConstSharedPtr f) {
            if (f->status == Feedback::RUNNING && !f->trajectory.poses.empty()) {
                root_goals.push_back(f->trajectory.poses.back().position.x);
            }
        });
    bool detour_stopped = false;
    auto detour_status_sub = node->create_subscription<Feedback>(
        "/finenav_wheelchair_demo/detour_planner/__feedback", 10, [&](Feedback::ConstSharedPtr f) {
            detour_stopped = f->status == Feedback::STOPPED;
        });
    int local_updates = 0;
    auto local_sub = node->create_subscription<Feedback>(
        "/finenav_wheelchair_demo/local_planner/__feedback", 10, [&](Feedback::ConstSharedPtr f) {
            if (f->status == Feedback::RUNNING && !f->trajectory.twists.empty()) ++local_updates;
        });
    double follow_goal = 0;
    auto follow_sub = node->create_subscription<Feedback>(
        "/finenav_wheelchair_demo/follow_path_builder/__feedback", 10, [&](Feedback::ConstSharedPtr f) {
            if (f->status == Feedback::RUNNING && !f->trajectory.poses.empty()) {
                follow_goal = f->trajectory.poses.back().position.x;
                if (!following) {
                    EXPECT_NEAR(follow_goal, 1.5, 0.06);
                }
                following = true;
            }
        });

    Localization pose;
    pose.header.frame_id = "map";
    pose.pose.pose.orientation.w = 0;
    pose.pose.pose.orientation.z = 1;
    Pose goal, target;
    goal.header.frame_id = target.header.frame_id = "map";
    goal.pose.position.x = 6.0;
    target.pose.position.x = 2.0;
    auto cloud = makeCloud(false);
    bool send_target = false;
    auto next_cloud = Clock::now();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto wait = [&](auto ready, std::chrono::milliseconds timeout = 10s) {
        const auto end = Clock::now() + timeout;
        while (rclcpp::ok() && result == -1 && Clock::now() < end) {
            pose.header.stamp = node->now();
            pose_pub->publish(pose);
            if (Clock::now() >= next_cloud) {
                cloud.header.stamp = node->now() - rclcpp::Duration::from_seconds(0.04);
                cloud_pub->publish(cloud);
                next_cloud = Clock::now() + 80ms;
            }
            if (send_target) {
                target.header.stamp = node->now();
                target_pub->publish(target);
            }
            executor.spin_some();
            if (ready()) return true;
            std::this_thread::sleep_for(15ms);
        }
        return false;
    };
    ASSERT_TRUE(wait([&] {
        return geo_pub->get_subscription_count() && map_pub->get_subscription_count() &&
               goal_pub->get_subscription_count() && pose_pub->get_subscription_count() &&
               cloud_pub->get_subscription_count() && global_sub->get_publisher_count();
    }));
    String geo;
    geo.data = R"({"type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"id":1},"geometry":{"type":"Point","coordinates":[0,0]}},
        {"type":"Feature","properties":{"id":2},"geometry":{"type":"Point","coordinates":[6,0]}},
        {"type":"Feature","properties":{"startid":1,"endid":2},"geometry":{"type":"LineString","coordinates":[[0,0],[6,0]]}}
    ]})";
    geo_pub->publish(geo);
    Grid map;
    map.header.frame_id = "map";
    map.header.stamp = node->now();
    map.info.resolution = 0.1;
    map.info.width = 160;
    map.info.height = 100;
    map.info.origin.position.x = map.info.origin.position.y = -5;
    map.data.resize(map.info.width * map.info.height, 0);
    map_pub->publish(map);
    wait([] { return false; }, 1s);  // Populate the rolling NDT map over consecutive frames.
    goal.header.stamp = node->now();
    goal_pub->publish(goal);
    ASSERT_TRUE(wait([&] { return rotated && plans == 1; }));
    EXPECT_EQ(forward, 0);
    pose.pose.pose.orientation.z = 0;
    pose.pose.pose.orientation.w = 1;
    ASSERT_TRUE(wait([&] { return forward && detours && !trimmed.poses.empty() && grid_ready; }))
        << forward << " forward, " << detours << " detours, " << trimmed.poses.size() << " trimmed, grid=" << grid_ready;
    EXPECT_EQ(plans, 1);
    for (const auto& p : global.poses) EXPECT_NEAR(p.pose.position.y, 0, 0.1);

    cloud = makeCloud(true);
    ASSERT_TRUE(wait([&] {
        bool offset = false;
        for (const auto& p : detour.poses) {
            const auto& pos = p.pose.position;
            if (std::abs(pos.x - 2.5) < 0.25 && std::abs(pos.y) > 0.45) offset = true;
            if (offset && pos.x > 3.0 && std::abs(pos.y) < 0.1) return true;
        }
        return false;
    }));
    const int before_follow = forward;
    ASSERT_TRUE(wait([&] { return forward >= before_follow + 3 && target_pub->get_subscription_count(); }));
    EXPECT_EQ(plans, 1);

    send_target = true;
    ASSERT_TRUE(wait([&] { return following && detour_stopped; }));
    wait([] { return false; }, 250ms);  // Drain any in-flight detour feedback.
    const int paused = detours, tracking = commands, updates = local_updates;
    // Move the target and chair together, maintaining the 2 m separation.
    pose.pose.pose.position.x = 0.3;
    target.pose.position.x = 2.3;
    wait([] { return false; }, 650ms);
    EXPECT_TRUE(detour_stopped);
    EXPECT_EQ(detours, paused);
    EXPECT_NEAR(follow_goal, 1.8, 0.06);
    EXPECT_GE(commands - tracking, 4);
    EXPECT_GE(local_updates - updates, 4);
    EXPECT_EQ(navigating, 1);
    send_target = false;
    const auto last_target = Clock::now();
    ASSERT_TRUE(wait([&] { return navigating >= 2 && plans >= 2 && detours > paused; }));
    EXPECT_GE(Clock::now() - last_target, 1450ms);
    ASSERT_GE(root_goals.size(), 4u);
    EXPECT_NEAR(root_goals.front(), goal.pose.position.x, 1e-6);
    EXPECT_NEAR(root_goals[1], 1.5, 0.06);
    EXPECT_NEAR(root_goals.back(), goal.pose.position.x, 1e-6);
    EXPECT_NEAR(global.poses.front().pose.position.x, 0.3, 0.08);
    EXPECT_NEAR(global.poses.back().pose.position.x, goal.pose.position.x, 0.1);
    EXPECT_NEAR(global.poses.back().pose.position.y, goal.pose.position.y, 0.1);

    // Advance past the obstacle within the observed floor. Give the rolling map
    // time to collect consecutive hits around the goal before injecting arrival.
    const int resumed = local_updates;
    ASSERT_TRUE(wait([&] { return local_updates >= resumed + 3; }));
    pose.pose.pose.position.x = 3.5;
    wait([] { return false; }, 1s);
    const int before_stop = commands;
    pose.pose.pose = goal.pose;
    ASSERT_TRUE(wait([&] { return reached && commands > before_stop && stopped; }));
    wait([] { return false; }, 250ms);
    EXPECT_TRUE(stopped);
}
}  // namespace
