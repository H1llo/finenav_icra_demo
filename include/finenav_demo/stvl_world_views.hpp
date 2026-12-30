#pragma once
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <Temperal_voxel_map/Temperal_voxel_map.hpp>
#include <finenav_detour_planner/detour_planner.hpp>
#include <finenav_mppi_SE2/mppi_se2.hpp>
#include <finenav_rotate_shim/rotate_shim.hpp>
#include <finenav_route_planner/route_path_search.hpp>
#include <finenav_demo/stvl_local_costmap.hpp>
#include <stvl_detour_world_view_params.hpp>
#include <stvl_mppi_world_view_params.hpp>
#include <stvl_rotate_world_view_params.hpp>
#include <stvl_topo_route_world_view_params.hpp>

namespace finenav::demo {
class StvlDetourWorldView final : public finenav_detour_planner::IWorldView {
public:
  using ConfigType = stvl_detour_world_view::Params;
  StvlDetourWorldView(rclcpp::Node::SharedPtr node, const Temperal_voxel_map::TemperalVoxelMap& map);
  void configure(const ConfigType& p);
  void prepare(const finenav::core::PlanningContext<finenav_detour_planner::DetourPlanner>& ctx);
  double getStepSize() const override { return cfg_.resolution; }
  bool isWalkable(const finenav::common::Position3D& p) const override;
  double getCost(const finenav::common::Position3D& p) const override;
  bool supportsPoseCheck() const override {
    return std::abs(cfg_.front - cfg_.back) > 1e-4 ||
           std::abs(cfg_.left - cfg_.right) > 1e-4 ||
           std::abs(cfg_.front - cfg_.left) > 1e-4;
  }
  bool isPoseWalkable(double x,double y,double yaw) const override { return !costmap_.collides(x,y,yaw,cfg_.footprint_margin); }
  bool isPoseLethal(double x,double y,double yaw) const override { return costmap_.collides(x,y,yaw); }
private:
  rclcpp::Node::SharedPtr node_; const Temperal_voxel_map::TemperalVoxelMap& map_;
  ConfigType cfg_{}; StvlLocalCostmap costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  std::mutex map_mutex_; std::shared_ptr<const nav_msgs::msg::OccupancyGrid> static_map_;
  bool costmap_ready_{false};
  const nav_msgs::msg::OccupancyGrid* last_static_map_{nullptr};
  double last_robot_z_{0.0};
};

class StvlMppiWorldView final : public finenav_mppi_SE2::IWorldView {
public:
  using ConfigType = stvl_mppi_world_view::Params;
  StvlMppiWorldView(rclcpp::Node::SharedPtr node, const Temperal_voxel_map::TemperalVoxelMap& map);
  void configure(const ConfigType& p);
  void prepare(const finenav::core::PlanningContext<finenav_mppi_SE2::MPPISE2>& ctx);
  bool isCollision(float x,float y,float theta) const override { return costmap_.collides(x,y,theta); }
  int getCost(float x,float y,float /*theta*/) const override { return costmap_.cost(x,y); }
private:
  rclcpp::Node::SharedPtr node_; const Temperal_voxel_map::TemperalVoxelMap& map_;
  ConfigType cfg_{}; StvlLocalCostmap costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  std::mutex map_mutex_; std::shared_ptr<const nav_msgs::msg::OccupancyGrid> static_map_;
  bool costmap_ready_{false};
  const nav_msgs::msg::OccupancyGrid* last_static_map_{nullptr};
  double last_robot_z_{0.0};
};

class StvlRotateWorldView final : public finenav::RotateShim::IWorldView {
public:
  using ConfigType = stvl_rotate_world_view::Params;
  StvlRotateWorldView(rclcpp::Node::SharedPtr node, const Temperal_voxel_map::TemperalVoxelMap& map);
  void configure(const ConfigType& p);
  void prepare(const finenav::core::PlanningContext<finenav::RotateShim>& ctx);
  bool isCollision(double x, double y, double yaw) const override {
    return costmap_.collides(x, y, yaw, cfg_.footprint_margin);
  }
private:
  rclcpp::Node::SharedPtr node_; const Temperal_voxel_map::TemperalVoxelMap& map_;
  ConfigType cfg_{}; StvlLocalCostmap costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  std::mutex map_mutex_; std::shared_ptr<const nav_msgs::msg::OccupancyGrid> static_map_;
  bool costmap_ready_{false};
  const nav_msgs::msg::OccupancyGrid* last_static_map_{nullptr};
  double last_robot_z_{0.0};
};

class StvlTopoRouteWorldView final : public finenav::IRouteWorldView {
public:
  using ConfigType = stvl_topo_route_world_view::Params;
  explicit StvlTopoRouteWorldView(rclcpp::Node::SharedPtr node);
  void configure(const ConfigType& p);
  void prepare(const finenav::core::PlanningContext<finenav::RoutePathSearch>&);
  bool isWalkable(const finenav::common::Position3D& p) const override;
  double getCost(const finenav::common::Position3D& p) const override;
  double getStepSize() const override;
  const route::Graph* getGraph() const override;
private:
  struct StaticMap { unsigned w{},h{}; double res{},ox{},oy{}; cv::Mat costs; };
  int snapCost(const common::Position3D& p, bool require_inside) const;
  void loadJson(const std::string& json);
  void subscribeMap(const std::string& topic);
  rclcpp::Node::SharedPtr node_; ConfigType cfg_{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr geo_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_pub_;
  mutable std::shared_ptr<const route::Graph> graph_;
  std::shared_ptr<const route::Graph> active_graph_;
  mutable std::shared_ptr<const StaticMap> map_;
};
} // namespace finenav::demo
