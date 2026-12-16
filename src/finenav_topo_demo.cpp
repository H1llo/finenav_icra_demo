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

int runTopo(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("finenav_topo_demo");
    int result = 0;
    try {
        auto engine = std::make_shared<finenav::FineNavEngine>(node);
        engine->setChassisCommand(std::make_shared<finenav::navigator::ChassisCmdVel>(node, "/cmd_vel"));
        engine->setDefaultBehaviorTree("TopoMppiNavigate");

        // Forward global topological route output to /global_path for RViz and diagnostics.
        auto path_pub = node->create_publisher<nav_msgs::msg::Path>(
            "/global_path", rclcpp::QoS(1).transient_local());
        auto path_sub = node->create_subscription<finenav_interfaces::msg::TaskFeedback>(
            std::string("/") + node->get_name() + "/global_planner/__feedback", 10,
            [path_pub, clock = node->get_clock()](finenav_interfaces::msg::TaskFeedback::ConstSharedPtr feedback) {
                if (feedback->status == finenav_interfaces::msg::TaskFeedback::STOPPED) return;
                nav_msgs::msg::Path path;
                path.header.frame_id = finenav::common::frames().world_fixed;
                path.header.stamp = clock->now();
                if (feedback->status == finenav_interfaces::msg::TaskFeedback::RUNNING &&
                    (feedback->trajectory.valid_fields & finenav_interfaces::msg::Trajectory::TRAJ_POSE)) {
                    for (const auto& pose : feedback->trajectory.poses) {
                        geometry_msgs::msg::PoseStamped waypoint;
                        waypoint.header = path.header;
                        waypoint.pose = pose;
                        path.poses.push_back(waypoint);
                    }
                }
                path_pub->publish(path);
            });

        // topo_route_world_view is compiled into this executable and registered statically.
        const std::vector<std::string> plugins = {
            "finenav_ndt_hierarchical_map", "finenav_route_planner",
            "finenav_mppi_SE2", "ndt_local_mppi_view"};
        const bool assembled =
            engine->loadAlgoPlugins(plugins) &&
            engine->createControlLayer("topo_route_world_view", "global_planner",
                                       finenav::core::EventDrivenPolicy{}) &&
            engine->createControlLayer("ndt_local_mppi_view", "local_planner",
                                       finenav::core::PeriodicPolicy{20.0}) &&
            engine->registerControlBranch("navigate", {"global_planner", "local_planner"});
        if (!assembled) {
            throw std::runtime_error(
                "Cannot assemble topological + MPPI navigation; ensure finenav_route_planner "
                "(with route_planner), finenav_ndt_hierarchical_map, finenav_mppi_SE2, and "
                "ndt_local_mppi_view are built and sourced.");
        }

        RCLCPP_INFO(node->get_logger(),
                    "Ready: /goal_pose -> topological RoutePathSearch + 20 Hz MPPI -> /cmd_vel");
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}

}  // namespace finenav::demo

#ifndef FINENAV_TOPO_DEMO_NO_MAIN
int main(int argc, char** argv) { return finenav::demo::runTopo(argc, argv); }
#endif
