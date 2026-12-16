// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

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

    bool isWalkable(const finenav::common::Position3D& p) const override;
    double getCost(const finenav::common::Position3D& p) const override;
    double getStepSize() const override;
    const route::Graph* getGraph() const override;

private:
    void loadGraphFromFile(const std::string& path);
    void loadGraphFromString(const std::string& geojson, const std::string& source);
    void updateSubscription(const std::string& topic);
    void buildLocalObstacleMask(double robot_z);

    rclcpp::Node::SharedPtr node_;
    const finenav::hierarchical::NdtHierarchicalMap& map_;
    rclcpp::Logger logger_;
    ConfigType params_;

    std::string loaded_file_;
    std::string subscribed_topic_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr geojson_sub_;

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
