// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include "finenav_engine_cpp/finenav_engine.hpp"
#include "finenav_interfaces/msg/task_feedback.hpp"
#include "finenav_navigator/chassis_command/chassis_cmd_vel.hpp"


namespace finenav::demo {
namespace {
using Feedback = finenav_interfaces::msg::TaskFeedback;
using Path = nav_msgs::msg::Path;
// Keep visualization independent of branch routing and chassis commands.
auto forwardPath(rclcpp::Node& node, const std::string& layer, const std::string& topic,
                 rclcpp::QoS qos = rclcpp::QoS(1)) {
    rclcpp::PublisherOptions options;
    // Humble intra-process publishers do not support transient local durability.
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    auto pub = node.create_publisher<Path>(topic, qos, options);
    return node.create_subscription<Feedback>(
        std::string(node.get_fully_qualified_name()) + "/" + layer + "/__feedback", 10,
        [pub, clock = node.get_clock()](Feedback::ConstSharedPtr feedback) {
            if (feedback->status == Feedback::STOPPED) return;
            Path path;
            path.header.frame_id = common::frames().world_fixed;
            path.header.stamp = clock->now();
            const auto& trajectory = feedback->trajectory;
            if (feedback->status == Feedback::RUNNING &&
                (trajectory.valid_fields & finenav_interfaces::msg::Trajectory::TRAJ_POSE)) {
                path.poses.reserve(trajectory.poses.size());
                for (const auto& pose : trajectory.poses) {
                    auto& waypoint = path.poses.emplace_back();
                    waypoint.header = path.header;
                    waypoint.pose = pose;
                }
            }
            pub->publish(path);
        });
}
}  // namespace

int runWheelchair(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("finenav_wheelchair_demo");
    int result = 0;
    try {
        auto engine = std::make_shared<FineNavEngine>(node);

        engine->setChassisCommand(std::make_shared<navigator::ChassisCmdVel>(node, "/cmd_vel"));
        engine->setDefaultBehaviorTree("WheelchairNavigate");
        auto global = forwardPath(*node, "global_planner", "/route_path", rclcpp::QoS(1).transient_local());
        auto detour = forwardPath(*node, "detour_planner", "/detour_path");
        auto trimmed = forwardPath(*node, "path_decorator", "/trimmed_ref_path");

        const std::vector<std::string> plugins = {
            // stvl_world_views links Temperal_voxel_map, which self-registers on load.
            "finenav_route_planner", "finenav_detour_planner",
            "finenav_rotate_shim", "finenav_path_decorator", "finenav_mppi_SE2",
            "finenav_demo"};
        const bool plugins_loaded = engine->loadAlgoPlugins(plugins);
        const bool assembled = plugins_loaded &&
            engine->createControlLayer("stvl_topo_route_world_view", "global_planner", core::EventDrivenPolicy{}) &&
            engine->createControlLayer("stvl_rotate_world_view", "rotate_shim", core::PeriodicPolicy{20.0}) &&
            engine->createControlLayer("stvl_detour_world_view", "detour_planner", core::PeriodicPolicy{8.0}) &&
            engine->createControlLayer("path_decorator", "path_decorator", core::EventDrivenPolicy{}) &&
            engine->createControlLayer("follow_path_builder", "follow_path_builder", core::EventDrivenPolicy{}) &&
            engine->createControlLayer("stvl_mppi_world_view", "local_planner", core::PeriodicPolicy{20.0}) &&
            engine->registerControlBranch("route", {"global_planner"}) &&
            engine->registerControlBranch("align", {"global_planner", "rotate_shim"}) &&
            engine->registerControlBranch("navigate", {"global_planner", "detour_planner",
                                                        "path_decorator", "local_planner"}) &&
            engine->registerControlBranch("follow", {"follow_path_builder", "local_planner"});
        if (!assembled) throw std::runtime_error("Failed to assemble wheelchair control branches");
        RCLCPP_INFO(node->get_logger(), "WheelchairNavigate ready (align, navigate, follow)");
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
}  // namespace finenav::demo

int main(int argc, char** argv) { return finenav::demo::runWheelchair(argc, argv); }
