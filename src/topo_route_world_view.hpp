// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "finenav_core/plugin_world_view.hpp"
#include "finenav_demo/topo_route_world_view_params.hpp"
#include "finenav_ndt_hierarchical_map/ndt_hierarchical_map.hpp"
#include "finenav_route_planner/common/route_world_view.hpp"
#include "finenav_route_planner/route_path_search.hpp"

namespace finenav::demo {

/// WorldView bridging NdtHierarchicalMap + GeoJSON topological graph to RoutePathSearch.
/// Supports loading the graph from a static GeoJSON file and/or live /geojson topic updates,
/// and optionally marks local NDT obstacles within the robot vertical band as non-walkable
/// during obstacle-aware snapping.
class TopoRouteWorldView : public finenav::IRouteWorldView {
public:
    using ConfigType = topo_route_world_view::Params;

    TopoRouteWorldView(rclcpp::Node::SharedPtr node,
                       const finenav::hierarchical::NdtHierarchicalMap& map);

    void configure(const ConfigType& params);
    void setLogger(const rclcpp::Logger& logger) { logger_ = logger; }
    void prepare(const finenav::core::PlanningContext<finenav::RoutePathSearch>& ctx);
    /// Inject or replace the static OccupancyGrid, primarily for offline use and tests.
    void updateStaticMap(const nav_msgs::msg::OccupancyGrid& msg);

    bool isWalkable(const finenav::common::Position3D& p) const override;
    double getCost(const finenav::common::Position3D& p) const override;
    double getStepSize() const override;
    const route::Graph* getGraph() const override;

private:
    struct StaticMapSnapshot;

    void loadGraphFromFile(const std::string& path);
    void loadGraphFromString(const std::string& geojson, const std::string& source);
    void updateSubscription(const std::string& topic);
    void updateStaticMapSubscription(const std::string& topic);
    void updateVizPublisher();
    void publishGraphVisualization(const route::Graph& graph);
    void applyStaticMap(const nav_msgs::msg::OccupancyGrid& msg,
                        const std::optional<std::string>& expected_topic);
    void buildLocalObstacleMask(double robot_z);

    rclcpp::Node::SharedPtr node_;
    const finenav::hierarchical::NdtHierarchicalMap& map_;
    rclcpp::Logger logger_;
    ConfigType params_;

    std::string loaded_file_;
    std::string subscribed_topic_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr geojson_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr static_map_sub_;
    std::string static_map_subscribed_topic_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_viz_pub_;
    std::string graph_viz_topic_;

    struct StaticMapSnapshot {
        double resolution = 0.0;
        double snap_step_multiplier = 4.0;
        int width = 0;
        int height = 0;
        double origin_x = 0.0;
        double origin_y = 0.0;
        std::vector<std::uint8_t> costs;
    };
    mutable std::mutex static_map_mutex_;
    std::optional<nav_msgs::msg::OccupancyGrid> cached_static_map_message_;
    std::shared_ptr<const StaticMapSnapshot> cached_static_map_;
    std::shared_ptr<const StaticMapSnapshot> active_static_map_;
    std::uint64_t static_map_config_version_ = 0;

    mutable std::mutex graph_mutex_;
    std::optional<route::Graph> cached_graph_;
    std::optional<route::Graph> active_graph_;

    // Flattened 2D local obstacle mask (1 = blocked, 0 = walkable) built in prepare().
    bool mask_ready_ = false;
    int width_ = 0;
    int height_ = 0;
    double resolution_ = 0.05;
    double origin_x_ = 0.0;
    double origin_y_ = 0.0;
    std::vector<std::uint8_t> blocked_;
};

}  // namespace finenav::demo
