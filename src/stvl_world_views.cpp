#include "finenav_demo/stvl_world_views.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <finenav_core/algo_register_macros.hpp>

namespace finenav::demo {
namespace {
template <typename ParamsT>
StvlLocalCostmap::Config mapConfig(const ParamsT& p) {
  StvlLocalCostmap::Config c;
  c.resolution = p.resolution;
  c.cost_scaling_factor = p.cost_scaling_factor;
  c.robot_height = p.robot_height;
  c.ground_z_offset = p.ground_z_offset;
  c.z_obstacle_threshold = p.z_obstacle_threshold;
  c.allow_unknown = p.allow_unknown;
  c.front = p.front;
  c.back = p.back;
  c.left = p.left;
  c.right = p.right;
  c.use_sparse_coarse_to_fine = p.use_sparse_coarse_to_fine;
  c.sparse.ground_clearance = p.ground_clearance;
  c.sparse.robot_height = p.robot_height;
  c.sparse.max_step_height = p.max_step_height;
  c.sparse.slope_max = p.slope_max;
  c.sparse.roughness_max = p.roughness_max;
  c.sparse.coarse_scale = static_cast<int>(p.coarse_scale);
  c.sparse.coarse_slope_max = p.coarse_slope_max;
  c.sparse.max_ground_dev = p.max_ground_dev;
  c.sparse.neighbor_radius = static_cast<int>(p.neighbor_radius);
  c.sparse.min_pca_neighbors = static_cast<int>(p.min_pca_neighbors);
  c.sparse.isolated_obstacle_min_voxels = static_cast<int>(p.isolated_obstacle_min_voxels);
  return c;
}
std::shared_ptr<const nav_msgs::msg::OccupancyGrid> getStatic(
    std::mutex& m, const std::shared_ptr<const nav_msgs::msg::OccupancyGrid>& p) {
  std::lock_guard<std::mutex> lock(m); return p;
}
geometry_msgs::msg::PolygonStamped makeFootprintPolygon(
    const geometry_msgs::msg::Pose& pose,
    double front, double back, double left, double right, double margin,
    const rclcpp::Time& stamp) {
  geometry_msgs::msg::PolygonStamped msg;
  msg.header.frame_id = "map";
  msg.header.stamp = static_cast<builtin_interfaces::msg::Time>(stamp);
  const auto& q = pose.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double f = front + margin, b = back + margin, l = left + margin, r = right + margin;
  const double corners[4][2] = {{f, l}, {f, -r}, {-b, -r}, {-b, l}};
  msg.polygon.points.reserve(4);
  for (const auto& pt : corners) {
    geometry_msgs::msg::Point32 p;
    p.x = static_cast<float>(pose.position.x + c * pt[0] - s * pt[1]);
    p.y = static_cast<float>(pose.position.y + s * pt[0] + c * pt[1]);
    p.z = static_cast<float>(pose.position.z + 0.02);
    msg.polygon.points.push_back(p);
  }
  return msg;
}
}

StvlDetourWorldView::StvlDetourWorldView(rclcpp::Node::SharedPtr node,const Temperal_voxel_map::TemperalVoxelMap& map)
: node_(std::move(node)),map_(map) {}
void StvlDetourWorldView::configure(const ConfigType& p) {
  cfg_=p; costmap_=StvlLocalCostmap(mapConfig(p));
  costmap_ready_=false;
  cloud_pub_.reset(); if(p.visualization_enabled) cloud_pub_=node_->create_publisher<sensor_msgs::msg::PointCloud2>(p.visualization_topic, rclcpp::QoS(1));
  if(!footprint_pub_) footprint_pub_=node_->create_publisher<geometry_msgs::msg::PolygonStamped>("/detour_footprint", rclcpp::QoS(1));
  sub_.reset(); if(p.static_map_topic.empty()) return;
  rclcpp::SubscriptionOptions so; so.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
  sub_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>(p.static_map_topic,rclcpp::QoS(1).transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){std::lock_guard<std::mutex> l(map_mutex_);static_map_=m;},so);
}
void StvlDetourWorldView::prepare(const finenav::core::PlanningContext<finenav_detour_planner::DetourPlanner>& ctx) {
  auto m=getStatic(map_mutex_,static_map_);
  const double robot_z=ctx.robot_state.pose.position.z;
  const bool need_update=!costmap_ready_ || ctx.maps_changed || m.get()!=last_static_map_ ||
                         std::abs(robot_z-last_robot_z_)>=0.02;
  if(need_update) {
    costmap_.update(map_,robot_z,m.get());
    costmap_ready_=true; last_static_map_=m.get(); last_robot_z_=robot_z;
  }
  const auto now = node_->now();
  if(cloud_pub_ && cloud_pub_->get_subscription_count() > 0) cloud_pub_->publish(costmap_.toPointCloud2("map",now));
  if(footprint_pub_ && footprint_pub_->get_subscription_count() > 0) {
    footprint_pub_->publish(makeFootprintPolygon(
      ctx.robot_state.pose, cfg_.front, cfg_.back, cfg_.left, cfg_.right, cfg_.footprint_margin, now));
  }
}
bool StvlDetourWorldView::isWalkable(const finenav::common::Position3D& p) const {
  const int threshold=std::max(1,static_cast<int>(253.0*std::exp(-cfg_.cost_scaling_factor*(std::max(cfg_.left,cfg_.right)+cfg_.detour_radius_margin))));
  return costmap_.cost(p.x,p.y)<threshold;
}
double StvlDetourWorldView::getCost(const finenav::common::Position3D& p) const {return costmap_.cost(p.x,p.y)/254.0;}

StvlMppiWorldView::StvlMppiWorldView(rclcpp::Node::SharedPtr node,const Temperal_voxel_map::TemperalVoxelMap& map)
: node_(std::move(node)),map_(map) {}
void StvlMppiWorldView::configure(const ConfigType& p) {
  cfg_=p; costmap_=StvlLocalCostmap(mapConfig(p));
  costmap_ready_=false;
  cloud_pub_.reset(); if(p.visualization_enabled) cloud_pub_=node_->create_publisher<sensor_msgs::msg::PointCloud2>(p.visualization_topic, rclcpp::QoS(1));
  if(!footprint_pub_) footprint_pub_=node_->create_publisher<geometry_msgs::msg::PolygonStamped>("/robot_footprint", rclcpp::QoS(1));
  sub_.reset(); if(p.static_map_topic.empty()) return;
  rclcpp::SubscriptionOptions so; so.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
  sub_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>(p.static_map_topic,rclcpp::QoS(1).transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){std::lock_guard<std::mutex> l(map_mutex_);static_map_=m;},so);
}
void StvlMppiWorldView::prepare(const finenav::core::PlanningContext<finenav_mppi_SE2::MPPISE2>& ctx) {
  auto m=getStatic(map_mutex_,static_map_);
  const double robot_z=ctx.robot_state.pose.position.z;
  const bool need_update=!costmap_ready_ || ctx.maps_changed || m.get()!=last_static_map_ ||
                         std::abs(robot_z-last_robot_z_)>=0.02;
  if(need_update) {
    costmap_.update(map_,robot_z,m.get());
    costmap_ready_=true; last_static_map_=m.get(); last_robot_z_=robot_z;
  }
  const auto now = node_->now();
  if(cloud_pub_ && cloud_pub_->get_subscription_count() > 0) cloud_pub_->publish(costmap_.toPointCloud2("map",now));
  if(footprint_pub_ && footprint_pub_->get_subscription_count() > 0) {
    footprint_pub_->publish(makeFootprintPolygon(
      ctx.robot_state.pose, cfg_.front, cfg_.back, cfg_.left, cfg_.right, 0.0, now));
  }
}

StvlRotateWorldView::StvlRotateWorldView(rclcpp::Node::SharedPtr node,const Temperal_voxel_map::TemperalVoxelMap& map)
: node_(std::move(node)),map_(map) {}
void StvlRotateWorldView::configure(const ConfigType& p) {
  cfg_=p; costmap_=StvlLocalCostmap(mapConfig(p));
  costmap_ready_=false; sub_.reset(); if(p.static_map_topic.empty()) return;
  rclcpp::SubscriptionOptions so; so.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
  sub_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>(p.static_map_topic,rclcpp::QoS(1).transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){std::lock_guard<std::mutex> l(map_mutex_);static_map_=m;},so);
}
void StvlRotateWorldView::prepare(const finenav::core::PlanningContext<finenav::RotateShim>& ctx) {
  auto m=getStatic(map_mutex_,static_map_);
  const double robot_z=ctx.robot_state.pose.position.z;
  const bool need_update=!costmap_ready_ || ctx.maps_changed || m.get()!=last_static_map_ ||
                         std::abs(robot_z-last_robot_z_)>=0.02;
  if(need_update) {
    costmap_.update(map_,robot_z,m.get());
    costmap_ready_=true; last_static_map_=m.get(); last_robot_z_=robot_z;
  }
}

StvlTopoRouteWorldView::StvlTopoRouteWorldView(rclcpp::Node::SharedPtr n):node_(std::move(n)){}
void StvlTopoRouteWorldView::configure(const ConfigType& p) {
  cfg_=p;
  rclcpp::PublisherOptions po; po.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
  if(p.viz_enabled) viz_pub_=node_->create_publisher<visualization_msgs::msg::MarkerArray>(p.viz_topic,
    rclcpp::QoS(1).transient_local(),po); else viz_pub_.reset();
  geo_sub_.reset(); if(!p.geojson_topic.empty()) {
    rclcpp::SubscriptionOptions so; so.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
    geo_sub_=node_->create_subscription<std_msgs::msg::String>(p.geojson_topic,
      rclcpp::QoS(1).transient_local(),[this](std_msgs::msg::String::ConstSharedPtr m){loadJson(m->data);},so);
  }
  subscribeMap(p.static_map_topic);
  if(!p.geojson_file.empty()) {std::ifstream f(p.geojson_file); if(f){std::ostringstream b;b<<f.rdbuf();loadJson(b.str());}}
}
void StvlTopoRouteWorldView::subscribeMap(const std::string& topic) {
  map_sub_.reset(); if(topic.empty()) return;
  rclcpp::SubscriptionOptions so; so.use_intra_process_comm=rclcpp::IntraProcessSetting::Disable;
  map_sub_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>(topic,rclcpp::QoS(1).transient_local(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){
    const auto& info = m->info;
    if (!info.width || !info.height || !(info.resolution > 0) ||
        !std::isfinite(info.resolution) || !std::isfinite(info.origin.position.x) ||
        !std::isfinite(info.origin.position.y) ||
        size_t(info.width) * info.height != m->data.size()) return;
    auto s = std::make_shared<StaticMap>();
    s->w = info.width;
    s->h = info.height;
    s->res = info.resolution;
    s->ox = info.origin.position.x;
    s->oy = info.origin.position.y;
    // OccGridMapView uses a different inflation model from the local STVL projection.
    cv::Mat mask(s->h, s->w, CV_8UC1), distances;
    for (size_t i = 0; i < m->data.size(); ++i)
      mask.data[i] = m->data[i] < 0 || m->data[i] >= 50 ? 0 : 254;
    cv::distanceTransform(mask, distances, cv::DIST_L2, 5);
    s->costs.create(mask.size(), CV_8UC1);
    for (int y = 0; y < distances.rows; ++y) {
      for (int x = 0; x < distances.cols; ++x) {
        const float d = distances.at<float>(y,x) * info.resolution;
        s->costs.at<uint8_t>(y,x) = d == 0 ? 254 : d <= 0.1 ? 253 :
          d <= 0.55 ? static_cast<uint8_t>(253 * std::exp(-10.0 * (d - 0.1))) : 0;
      }
    }
    std::atomic_store(&map_, std::shared_ptr<const StaticMap>(s));
  },so);
}
void StvlTopoRouteWorldView::loadJson(const std::string& text) {
  auto g=route::loadFromJson(text);if(!g||g->nodes.empty()){RCLCPP_ERROR(node_->get_logger(),"Invalid/empty route GeoJSON");return;}
  auto s=std::make_shared<route::Graph>(std::move(*g));std::atomic_store(&graph_,std::shared_ptr<const route::Graph>(s));
  if(viz_pub_){ visualization_msgs::msg::MarkerArray a; visualization_msgs::msg::Marker line;
    line.header.frame_id="map";line.header.stamp=node_->now();line.ns="route_edges";line.id=0;
    line.type=visualization_msgs::msg::Marker::LINE_LIST;line.action=visualization_msgs::msg::Marker::ADD;
    line.scale.x=0.04;line.color.a=1.0;line.color.g=1.0;
    for(size_t i=0;i<s->adj.size();++i) for(const auto& e:s->adj[i]) { geometry_msgs::msg::Point p,q;
      const auto& from=s->nodes[i];const auto& to=s->nodes[e.to_index];p.x=from.x;p.y=from.y;q.x=to.x;q.y=to.y;line.points.push_back(p);line.points.push_back(q);}
    a.markers.push_back(line);viz_pub_->publish(a);
  }
}
void StvlTopoRouteWorldView::prepare(const finenav::core::PlanningContext<finenav::RoutePathSearch>&){active_graph_=std::atomic_load(&graph_);}
int StvlTopoRouteWorldView::snapCost(const common::Position3D& p, bool require_inside) const {
  auto m = std::atomic_load(&map_);
  if (!m) return require_inside ? 254 : 0;
  const double half = cfg_.snap_step_multiplier > 1 ? m->res * cfg_.snap_step_multiplier * 0.5 : 0;
  const int x0 = std::floor((p.x - half - m->ox) / m->res);
  const int y0 = std::floor((p.y - half - m->oy) / m->res);
  const int x1 = half ? std::ceil((p.x + half - m->ox) / m->res) : x0 + 1;
  const int y1 = half ? std::ceil((p.y + half - m->oy) / m->res) : y0 + 1;
  if (require_inside && (x0 < 0 || y0 < 0 || x1 > m->costs.cols || y1 > m->costs.rows))
    return 254;
  uint8_t worst = 0;
  for (int y = std::max(y0, 0); y < std::min(y1, m->costs.rows); ++y)
    for (int x = std::max(x0, 0); x < std::min(x1, m->costs.cols); ++x)
      worst = std::max(worst, m->costs.at<uint8_t>(y,x));
  return worst;
}

bool StvlTopoRouteWorldView::isWalkable(const common::Position3D& p) const {
  return snapCost(p, true) < 253;
}
double StvlTopoRouteWorldView::getCost(const common::Position3D& p) const {
  return snapCost(p, false) / 255.0;
}
double StvlTopoRouteWorldView::getStepSize() const {auto m=std::atomic_load(&map_);return (m?m->res:0.05)*cfg_.snap_step_multiplier;}
const route::Graph* StvlTopoRouteWorldView::getGraph() const {return active_graph_.get();}
} // namespace finenav::demo

FINENAV_REGISTER_WORLDVIEW(finenav::demo::StvlDetourWorldView, stvl_detour_world_view,
  finenav_detour_planner::DetourPlanner, Temperal_voxel_map::TemperalVoxelMap)
FINENAV_REGISTER_WORLDVIEW(finenav::demo::StvlMppiWorldView, stvl_mppi_world_view,
  finenav_mppi_SE2::MPPISE2, Temperal_voxel_map::TemperalVoxelMap)

namespace {
using View=finenav::demo::StvlTopoRouteWorldView;using Planner=finenav::RoutePathSearch;
using namespace finenav::core;
const detail::WorldViewSelfRegistrar topo_registrar{"stvl_topo_route_world_view",detail::WorldViewEntry{
  detail::typeName<Planner>(),{},[](MapAccess&,rclcpp::Node::SharedPtr node)->BuiltWorldView{
    auto v=std::make_shared<View>(node);auto* raw=v.get();
    BuiltWorldView::PrepareFn prep=[raw](const void* c){raw->prepare(*static_cast<const PlanningContext<Planner>*>(c));};
    std::shared_ptr<Planner::IWorldView> base=v;
    auto params=detail::makeWorldViewParams<View,stvl_topo_route_world_view::Params,
      stvl_topo_route_world_view::ParamListener,Planner>(node,base,"stvl_topo_route_world_view");
    return {std::move(base),std::move(params),std::move(prep)};
  }}};
}

FINENAV_REGISTER_WORLDVIEW(finenav::demo::StvlRotateWorldView, stvl_rotate_world_view,
  finenav::RotateShim, Temperal_voxel_map::TemperalVoxelMap)
