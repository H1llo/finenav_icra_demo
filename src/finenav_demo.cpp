#include <memory>
#include <stdexcept>

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include "finenav_engine_cpp/finenav_engine.hpp"
#include "finenav_interfaces/msg/task_feedback.hpp"
#include "finenav_navigator/chassis_command/chassis_cmd_vel.hpp"

namespace finenav::demo {
// Also used by the integration test in the same ROS context, allowing the
// full pipeline to be exercised on hosts without DDS network transports.
int run(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("finenav_demo");
    int result = 0;
    try {
        const bool enable_local_planner =
            node->declare_parameter<bool>("enable_local_planner", true);
        auto engine = std::make_shared<finenav::FineNavEngine>(node);
        engine->setChassisCommand(std::make_shared<finenav::navigator::ChassisCmdVel>(node, "/cmd_vel"));
        engine->setDefaultBehaviorTree("NdtMppiNavigate");

        // Observe the global stage independently of the local velocity output.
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
        std::vector<std::string> plugins = {
            "finenav_ndt_hierarchical_map", "finenav_route_planner", "tomography_ndt_view"};
        if (enable_local_planner) {
            plugins.push_back("finenav_mppi_SE2");
            plugins.push_back("ndt_local_mppi_view");
        }
        bool assembled = engine->loadAlgoPlugins(plugins) &&
                         engine->createControlLayer("tomography_ndt_view", "global_planner",
                                                    finenav::core::EventDrivenPolicy{});
        if (assembled && enable_local_planner) {
            assembled = engine->createControlLayer("ndt_local_mppi_view", "local_planner",
                                                   finenav::core::PeriodicPolicy{20.0}) &&
                        engine->registerControlBranch("navigate", {"global_planner", "local_planner"});
        } else if (assembled) {
            assembled = engine->registerControlBranch("navigate", {"global_planner"});
        }
        if (!assembled) {
            throw std::runtime_error(
                "Cannot assemble NDT navigation; install/source finenav_route_planner "
                "and build tomography_ndt_view with "
                "-DTOMOGRAPHY_NDT_WITH_FINENAV=ON and source the workspace.");
        }
        if (enable_local_planner) {
            RCLCPP_INFO(node->get_logger(),
                        "Ready: /localization_pose + /goal_pose -> /global_map_viz + /tomography_costmap + /global_path + /global_path_viz + /local_mppi_costmap + /cmd_vel");
        } else {
            RCLCPP_INFO(node->get_logger(),
                        "Ready (global-only): /localization_pose + /goal_pose -> /global_map_viz + /tomography_costmap + /global_path + /global_path_viz");
        }
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
}  // namespace finenav::demo

#ifndef FINENAV_DEMO_NO_MAIN
int main(int argc, char** argv) { return finenav::demo::run(argc, argv); }
#endif
