// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "topo_route_world_view.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include "finenav_core/algo_register_macros.hpp"

namespace finenav::demo {

TopoRouteWorldView::TopoRouteWorldView(rclcpp::Node::SharedPtr node,
                                       const finenav::hierarchical::NdtHierarchicalMap& map)
    : node_(std::move(node)),
      map_(map),
      logger_(node_ ? node_->get_logger() : rclcpp::get_logger("topo_route_world_view")) {}

void TopoRouteWorldView::configure(const ConfigType& params) {
    params_ = params;
    if (!params_.geojson_file.empty() && params_.geojson_file != loaded_file_) {
        loaded_file_ = params_.geojson_file;
        loadGraphFromFile(loaded_file_);
    }
    if (params_.geojson_topic != subscribed_topic_) {
        updateSubscription(params_.geojson_topic);
    }
}

void TopoRouteWorldView::updateSubscription(const std::string& topic) {
    geojson_sub_.reset();
    subscribed_topic_ = topic;
    if (!node_ || topic.empty()) return;

    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    geojson_sub_ = node_->create_subscription<std_msgs::msg::String>(
        topic, rclcpp::QoS(1).transient_local(),
        [this, topic](const std_msgs::msg::String::ConstSharedPtr msg) {
            if (!msg || msg->data.empty()) return;
            loadGraphFromString(msg->data, "topic " + topic);
        },
        sub_options);
    RCLCPP_INFO(logger_, "TopoRouteWorldView: subscribed to '%s' for GeoJSON updates.",
                topic.c_str());
}

void TopoRouteWorldView::loadGraphFromFile(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        RCLCPP_ERROR(logger_, "TopoRouteWorldView: failed to open geojson_file '%s'.", path.c_str());
        return;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    loadGraphFromString(buffer.str(), "file " + path);
}

void TopoRouteWorldView::loadGraphFromString(const std::string& geojson, const std::string& source) {
    auto parsed = route::loadFromJson(geojson);
    if (!parsed || parsed->nodes.empty()) {
        RCLCPP_ERROR(logger_, "TopoRouteWorldView: failed to parse GeoJSON from %s.", source.c_str());
        return;
    }
    const std::size_t node_count = parsed->nodes.size();
    {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        cached_graph_ = std::move(parsed);
    }
    RCLCPP_INFO(logger_, "TopoRouteWorldView: loaded topological graph (%zu nodes) from %s.",
                node_count, source.c_str());
}

void TopoRouteWorldView::prepare(
    const finenav::core::PlanningContext<finenav::RoutePathSearch>& ctx) {
    {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        active_graph_ = cached_graph_;
    }

    mask_ready_ = false;
    if (params_.use_local_map_obstacles && map_.isReady()) {
        buildLocalObstacleMask(ctx.robot_state.pose.position.z);
    }
}

void TopoRouteWorldView::buildLocalObstacleMask(double robot_z) {
    const auto& local = map_.localMap();
    const auto& grid = local.grid();
    const double res = grid.getResolution();
    if (!(res > 0.0) || !std::isfinite(res)) return;

    const auto size = grid.getSize();
    const int sx = size.x;
    const int sy = size.y;
    const int sz = size.z;
    if (sx <= 0 || sy <= 0 || sz <= 0) return;

    const auto lo = grid.getMinIndex();
    const auto world_lo = grid.getPosition(lo);
    resolution_ = res;
    width_ = sx;
    height_ = sy;
    origin_x_ = world_lo.x - 0.5 * res;
    origin_y_ = world_lo.y - 0.5 * res;

    const double z_ground = robot_z - params_.robot_base_height_offset;
    const double z_low = z_ground + params_.ground_clearance;
    const double z_high = z_ground + params_.robot_height;
    const std::uint64_t min_samples = static_cast<std::uint64_t>(params_.min_sample_count);

    std::vector<std::uint8_t> raw(static_cast<std::size_t>(sx) * static_cast<std::size_t>(sy), 0);
    for (int ix = 0; ix < sx; ++ix) {
        for (int iy = 0; iy < sy; ++iy) {
            for (int iz = 0; iz < sz; ++iz) {
                const auto& cell = grid.at({lo.x + ix, lo.y + iy, lo.z + iz});
                if (cell.sample_count < min_samples) continue;
                const double cz = cell.mean.z();
                if (!std::isfinite(cz)) continue;
                if (cz > z_low && cz <= z_high) {
                    raw[static_cast<std::size_t>(iy) * static_cast<std::size_t>(sx) +
                        static_cast<std::size_t>(ix)] = 1;
                    break;
                }
            }
        }
    }

    const int inflate_cells = static_cast<int>(std::ceil(params_.obstacle_inflation_radius / res));
    if (inflate_cells <= 0) {
        blocked_ = std::move(raw);
        mask_ready_ = true;
        return;
    }

    blocked_.assign(raw.size(), 0);
    const double r2 = params_.obstacle_inflation_radius * params_.obstacle_inflation_radius;
    for (int iy = 0; iy < sy; ++iy) {
        for (int ix = 0; ix < sx; ++ix) {
            if (!raw[static_cast<std::size_t>(iy) * static_cast<std::size_t>(sx) +
                     static_cast<std::size_t>(ix)]) {
                continue;
            }
            const int y0 = std::max(0, iy - inflate_cells);
            const int y1 = std::min(sy - 1, iy + inflate_cells);
            const int x0 = std::max(0, ix - inflate_cells);
            const int x1 = std::min(sx - 1, ix + inflate_cells);
            for (int ny = y0; ny <= y1; ++ny) {
                const double dy = static_cast<double>(ny - iy) * res;
                for (int nx = x0; nx <= x1; ++nx) {
                    const double dx = static_cast<double>(nx - ix) * res;
                    if (dx * dx + dy * dy <= r2) {
                        blocked_[static_cast<std::size_t>(ny) * static_cast<std::size_t>(sx) +
                                 static_cast<std::size_t>(nx)] = 1;
                    }
                }
            }
        }
    }
    mask_ready_ = true;
}

bool TopoRouteWorldView::isWalkable(const finenav::common::Position3D& p) const {
    if (!mask_ready_) return true;
    const int ix = static_cast<int>(std::floor((p.x - origin_x_) / resolution_));
    const int iy = static_cast<int>(std::floor((p.y - origin_y_) / resolution_));
    if (ix < 0 || ix >= width_ || iy < 0 || iy >= height_) {
        // Outside the rolling local window: allow snapping distant goals to the topological graph.
        return true;
    }
    return blocked_[static_cast<std::size_t>(iy) * static_cast<std::size_t>(width_) +
                    static_cast<std::size_t>(ix)] == 0;
}

double TopoRouteWorldView::getCost(const finenav::common::Position3D&) const {
    return 0.0;
}

double TopoRouteWorldView::getStepSize() const {
    return params_.step_size;
}

const route::Graph* TopoRouteWorldView::getGraph() const {
    return active_graph_.has_value() ? &(*active_graph_) : nullptr;
}

}  // namespace finenav::demo

FINENAV_REGISTER_WORLDVIEW(finenav::demo::TopoRouteWorldView, topo_route_world_view,
                           finenav::RoutePathSearch, finenav::hierarchical::NdtHierarchicalMap)
