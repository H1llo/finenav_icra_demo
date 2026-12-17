// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "finenav_core/map/map_server.hpp"
#include "finenav_localizer/finenav_localizer.hpp"
#include "finenav_ndt_hierarchical_map/ndt_hierarchical_map.hpp"

namespace finenav::demo {
namespace {

sensor_msgs::msg::PointCloud2 buildLocalCloud(
    const finenav::ndt_gridmap::NdtGridMap& local,
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
    const auto& grid = local.grid();
    const auto size = grid.getSize();
    const auto lo = grid.getMinIndex();

    std::vector<Eigen::Vector3f> points;
    if (size.x > 0 && size.y > 0 && size.z > 0) {
        for (int ix = 0; ix < size.x; ++ix) {
            for (int iy = 0; iy < size.y; ++iy) {
                for (int iz = 0; iz < size.z; ++iz) {
                    const auto& cell = grid.at({lo.x + ix, lo.y + iy, lo.z + iz});
                    if (cell.sample_count > 0 && cell.mean.allFinite()) {
                        points.emplace_back(cell.mean.cast<float>());
                    }
                }
            }
        }
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame_id;
    cloud.header.stamp = stamp;
    cloud.height = 1;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto& pt : points) {
        *x = pt.x();
        *y = pt.y();
        *z = pt.z();
        ++x;
        ++y;
        ++z;
    }
    return cloud;
}

}  // namespace

/// Runs a dedicated NDT hierarchical mapping node that fuses point clouds into
/// a global IGOT v1 .ot map, publishes global/local RViz2 visualizations, and
/// flushes + saves the complete .ot file on exit or via ~/save_map.
int runNdtMapping(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("finenav_ndt_mapping");
    int result = 0;
    try {
        const auto local_viz_topic =
            node->declare_parameter<std::string>("local_viz_topic", "/local_map_viz");
        const auto local_viz_frame =
            node->declare_parameter<std::string>("local_viz_frame", "map");
        const auto local_viz_rate_hz =
            node->declare_parameter<double>("local_viz_rate_hz", 2.0);
        const auto save_map_path =
            node->declare_parameter<std::string>("save_map_path", "");

        auto localizer = std::make_unique<finenav::localizer::FineNavLocalizer>(node);
        auto map_server =
            std::make_shared<finenav::core::MapServer<finenav::hierarchical::NdtHierarchicalMap>>(
                node, "ndt_hierarchical_map", "ndt_hierarchical_map", localizer.get());

        // Publish registered voxels in the active rolling window so RViz2 shows
        // live mapping progress even before cells are flushed to /global_map_viz.
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_viz_pub;
        rclcpp::TimerBase::SharedPtr local_viz_timer;
        if (!local_viz_topic.empty() && local_viz_rate_hz > 0.0) {
            local_viz_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
                local_viz_topic, rclcpp::QoS(1).reliable());
            const auto period = std::chrono::duration<double>(1.0 / local_viz_rate_hz);
            local_viz_timer = node->create_wall_timer(
                std::chrono::duration_cast<std::chrono::milliseconds>(period),
                [node, map_server, local_viz_pub, local_viz_frame]() {
                    if (local_viz_pub->get_subscription_count() == 0) return;
                    auto locked = map_server->getLockedReadView();
                    if (!locked->isReady()) return;
                    local_viz_pub->publish(
                        buildLocalCloud(locked->localMap(), local_viz_frame, node->now()));
                });
        }

        // Allow on-demand checkpoint saves without stopping the mapping session.
        auto save_srv = node->create_service<std_srvs::srv::Trigger>(
            "~/save_map",
            [node, map_server, save_map_path](
                const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                if (save_map_path.empty()) {
                    response->success = false;
                    response->message =
                        "save_map_path parameter is empty; set output_map_file or save_map_path.";
                    return;
                }
                auto locked = map_server->getLockedWriteView();
                const bool ok = locked->save(save_map_path);
                response->success = ok;
                response->message = ok
                    ? ("Saved complete NDT .ot map to " + save_map_path)
                    : ("Failed to save NDT .ot map to " + save_map_path);
                if (ok) {
                    RCLCPP_INFO(node->get_logger(), "%s", response->message.c_str());
                } else {
                    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
                }
            });

        RCLCPP_INFO(
            node->get_logger(),
            "NDT mapping ready: global viz on /global_map_viz (MarkerArray), "
            "local window viz on %s (PointCloud2). Press Ctrl+C to flush and save .ot map.",
            local_viz_topic.c_str());
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}

}  // namespace finenav::demo

#ifndef FINENAV_NDT_MAPPING_NO_MAIN
int main(int argc, char** argv) { return finenav::demo::runNdtMapping(argc, argv); }
#endif
