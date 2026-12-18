// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "topo_route_world_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <sstream>

#include <opencv2/imgproc.hpp>

#include "finenav_core/algo_register_macros.hpp"

namespace finenav::demo {
namespace {

constexpr double kGridEpsilon = 1e-9;

bool overlappingCells(double lower, double upper, int limit, int& begin, int& end) {
    if (limit <= 0 || upper <= 0.0 || lower >= static_cast<double>(limit)) return false;
    const double clipped_lower = std::max(0.0, lower);
    const double clipped_upper = std::min(static_cast<double>(limit), upper);
    if (clipped_upper <= clipped_lower) return false;
    begin = std::clamp(static_cast<int>(std::floor(clipped_lower + kGridEpsilon)), 0, limit - 1);
    const int raw_end = std::max(
        begin + 1, static_cast<int>(std::ceil(clipped_upper - kGridEpsilon)));
    end = std::clamp(raw_end, begin + 1, limit);
    return true;
}

}  // namespace

TopoRouteWorldView::TopoRouteWorldView(rclcpp::Node::SharedPtr node,
                                       const finenav::hierarchical::NdtHierarchicalMap& map)
    : node_(std::move(node)),
      map_(map),
      logger_(node_ ? node_->get_logger() : rclcpp::get_logger("topo_route_world_view")) {}

void TopoRouteWorldView::configure(const ConfigType& params) {
    if (params.occupancy_threshold < 1 || params.occupancy_threshold > 100 ||
        !std::isfinite(params.lethal_inflation_radius) || params.lethal_inflation_radius < 0.0 ||
        !std::isfinite(params.inflation_radius) || params.inflation_radius < 0.0 ||
        !std::isfinite(params.cost_scaling_factor) || params.cost_scaling_factor <= 0.0 ||
        !std::isfinite(params.snap_step_multiplier) || params.snap_step_multiplier < 1.0) {
        throw std::invalid_argument("Invalid static map or snapping parameters");
    }
    bool static_topic_changed = false;
    std::optional<nav_msgs::msg::OccupancyGrid> rebuild_message;
    {
        std::lock_guard<std::mutex> lock(static_map_mutex_);
        const bool static_cost_config_changed =
            params.occupancy_threshold != params_.occupancy_threshold ||
            params.lethal_inflation_radius != params_.lethal_inflation_radius ||
            params.inflation_radius != params_.inflation_radius ||
            params.cost_scaling_factor != params_.cost_scaling_factor;
        const bool snap_step_changed = params.snap_step_multiplier != params_.snap_step_multiplier;
        static_topic_changed = params.static_map_topic != static_map_subscribed_topic_;
        params_ = params;
        ++static_map_config_version_;
        if (static_topic_changed) {
            static_map_subscribed_topic_ = params.static_map_topic;
            cached_static_map_message_.reset();
            cached_static_map_.reset();
        } else if (static_cost_config_changed) {
            rebuild_message = cached_static_map_message_;
        } else if (snap_step_changed && cached_static_map_) {
            auto updated = std::make_shared<StaticMapSnapshot>(*cached_static_map_);
            updated->snap_step_multiplier = params.snap_step_multiplier;
            cached_static_map_ = std::move(updated);
        }
    }

    updateVizPublisher();
    if (!params_.geojson_file.empty() && params_.geojson_file != loaded_file_) {
        loaded_file_ = params_.geojson_file;
        loadGraphFromFile(loaded_file_);
    } else {
        std::optional<route::Graph> existing_graph;
        {
            std::lock_guard<std::mutex> lock(graph_mutex_);
            existing_graph = cached_graph_;
        }
        if (existing_graph) publishGraphVisualization(*existing_graph);
    }
    if (params_.geojson_topic != subscribed_topic_) {
        updateSubscription(params_.geojson_topic);
    }
    if (static_topic_changed) {
        updateStaticMapSubscription(params_.static_map_topic);
    }
    if (rebuild_message) updateStaticMap(*rebuild_message);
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

void TopoRouteWorldView::updateStaticMapSubscription(const std::string& topic) {
    static_map_sub_.reset();
    if (!node_ || topic.empty()) return;

    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    static_map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        topic, rclcpp::QoS(1).transient_local(),
        [this, topic](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
            if (!msg) return;
            applyStaticMap(*msg, topic);
        },
        sub_options);
    RCLCPP_INFO(logger_, "TopoRouteWorldView: subscribed to '%s' for static OccupancyGrid updates.",
                topic.c_str());
}

void TopoRouteWorldView::updateStaticMap(const nav_msgs::msg::OccupancyGrid& msg) {
    applyStaticMap(msg, std::nullopt);
}

void TopoRouteWorldView::applyStaticMap(
    const nav_msgs::msg::OccupancyGrid& msg,
    const std::optional<std::string>& expected_topic) {
    const auto& info = msg.info;
    if (!(info.resolution > 0.0F) || !std::isfinite(info.resolution) ||
        info.width == 0 || info.height == 0 ||
        static_cast<std::uint64_t>(info.width) * info.height != msg.data.size() ||
        !std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y)) {
        RCLCPP_WARN(logger_, "TopoRouteWorldView: ignoring invalid static OccupancyGrid.");
        return;
    }
    if (info.width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
        info.height > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
        RCLCPP_WARN(logger_, "TopoRouteWorldView: static OccupancyGrid dimensions exceed OpenCV limits.");
        return;
    }

    const auto width = static_cast<int>(info.width);
    const auto height = static_cast<int>(info.height);
    for (;;) {
        int occupancy_threshold;
        double lethal_radius;
        double inflation_radius;
        double cost_scaling_factor;
        double snap_step_multiplier;
        std::uint64_t config_version;
        {
            std::lock_guard<std::mutex> lock(static_map_mutex_);
            if (expected_topic && *expected_topic != static_map_subscribed_topic_) return;
            occupancy_threshold = params_.occupancy_threshold;
            lethal_radius = params_.lethal_inflation_radius;
            inflation_radius = params_.inflation_radius;
            cost_scaling_factor = params_.cost_scaling_factor;
            snap_step_multiplier = params_.snap_step_multiplier;
            config_version = static_map_config_version_;
        }

        cv::Mat binary(height, width, CV_8UC1);
        for (int y = 0; y < height; ++y) {
            auto* row = binary.ptr<std::uint8_t>(y);
            for (int x = 0; x < width; ++x) {
                const auto value = msg.data[static_cast<std::size_t>(y) * width + x];
                row[x] = (value < 0 || value >= occupancy_threshold) ? 0 : 255;
            }
        }

        cv::Mat distances;
        cv::distanceTransform(binary, distances, cv::DIST_L2, 5);
        auto snapshot = std::make_shared<StaticMapSnapshot>();
        snapshot->resolution = info.resolution;
        snapshot->snap_step_multiplier = snap_step_multiplier;
        snapshot->width = width;
        snapshot->height = height;
        snapshot->origin_x = info.origin.position.x;
        snapshot->origin_y = info.origin.position.y;
        snapshot->costs.resize(msg.data.size(), 0);
        for (int y = 0; y < height; ++y) {
            const auto* distance_row = distances.ptr<float>(y);
            for (int x = 0; x < width; ++x) {
                const double distance = distance_row[x] * snapshot->resolution;
                std::uint8_t cost = 0;
                if (distance == 0.0) {
                    cost = 254;
                } else if (distance <= lethal_radius) {
                    cost = 253;
                } else if (distance <= inflation_radius) {
                    cost = static_cast<std::uint8_t>(std::clamp(
                        253.0 * std::exp(-cost_scaling_factor * (distance - lethal_radius)),
                        0.0, 252.0));
                }
                snapshot->costs[static_cast<std::size_t>(y) * width + x] = cost;
            }
        }

        std::lock_guard<std::mutex> lock(static_map_mutex_);
        if (expected_topic && *expected_topic != static_map_subscribed_topic_) return;
        if (config_version != static_map_config_version_) continue;
        cached_static_map_message_ = msg;
        cached_static_map_ = std::move(snapshot);
        return;
    }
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
    const route::Graph graph_copy = *parsed;
    {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        cached_graph_ = std::move(parsed);
    }
    publishGraphVisualization(graph_copy);
    RCLCPP_INFO(logger_, "TopoRouteWorldView: loaded topological graph (%zu nodes) from %s.",
                node_count, source.c_str());
}

void TopoRouteWorldView::updateVizPublisher() {
    if (!node_ || !params_.viz_enabled || params_.viz_topic.empty()) {
        graph_viz_pub_.reset();
        graph_viz_topic_.clear();
        return;
    }
    if (graph_viz_pub_ && graph_viz_topic_ == params_.viz_topic) return;
    graph_viz_topic_ = params_.viz_topic;
    rclcpp::PublisherOptions options;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    graph_viz_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        graph_viz_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(), options);
}

void TopoRouteWorldView::publishGraphVisualization(const route::Graph& graph) {
    if (!node_ || !graph_viz_pub_ || !params_.viz_enabled) return;

    visualization_msgs::msg::MarkerArray array;
    const auto stamp = node_->now();
    const std::string frame = params_.viz_frame_id.empty() ? "map" : params_.viz_frame_id;

    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = frame;
    clear.header.stamp = stamp;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(std::move(clear));

    visualization_msgs::msg::Marker edges;
    edges.header.frame_id = frame;
    edges.header.stamp = stamp;
    edges.ns = "topo_edges";
    edges.id = 0;
    edges.type = visualization_msgs::msg::Marker::LINE_LIST;
    edges.action = visualization_msgs::msg::Marker::ADD;
    edges.pose.orientation.w = 1.0;
    edges.scale.x = 0.06;
    edges.color.r = 0.0f;
    edges.color.g = 0.78f;
    edges.color.b = 1.0f;
    edges.color.a = 0.9f;

    for (std::size_t i = 0; i < graph.adj.size() && i < graph.nodes.size(); ++i) {
        for (const auto& nb : graph.adj[i]) {
            if (nb.to_index < i) continue;  // avoid duplicating undirected edges
            if (nb.polyline.size() >= 2) {
                for (std::size_t k = 0; k + 1 < nb.polyline.size(); ++k) {
                    geometry_msgs::msg::Point p0;
                    p0.x = nb.polyline[k].first;
                    p0.y = nb.polyline[k].second;
                    p0.z = 0.08;
                    geometry_msgs::msg::Point p1;
                    p1.x = nb.polyline[k + 1].first;
                    p1.y = nb.polyline[k + 1].second;
                    p1.z = 0.08;
                    edges.points.push_back(p0);
                    edges.points.push_back(p1);
                }
            } else if (nb.to_index < graph.nodes.size()) {
                geometry_msgs::msg::Point p0;
                p0.x = graph.nodes[i].x;
                p0.y = graph.nodes[i].y;
                p0.z = 0.08;
                geometry_msgs::msg::Point p1;
                p1.x = graph.nodes[nb.to_index].x;
                p1.y = graph.nodes[nb.to_index].y;
                p1.z = 0.08;
                edges.points.push_back(p0);
                edges.points.push_back(p1);
            }
        }
    }
    if (!edges.points.empty()) array.markers.push_back(std::move(edges));

    visualization_msgs::msg::Marker nodes;
    nodes.header.frame_id = frame;
    nodes.header.stamp = stamp;
    nodes.ns = "topo_nodes";
    nodes.id = 0;
    nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodes.action = visualization_msgs::msg::Marker::ADD;
    nodes.pose.orientation.w = 1.0;
    nodes.scale.x = 0.28;
    nodes.scale.y = 0.28;
    nodes.scale.z = 0.28;
    nodes.color.r = 1.0f;
    nodes.color.g = 0.6f;
    nodes.color.b = 0.0f;
    nodes.color.a = 0.95f;

    int label_id = 0;
    for (const auto& node : graph.nodes) {
        geometry_msgs::msg::Point pt;
        pt.x = node.x;
        pt.y = node.y;
        pt.z = 0.14;
        nodes.points.push_back(pt);

        visualization_msgs::msg::Marker label;
        label.header.frame_id = frame;
        label.header.stamp = stamp;
        label.ns = "topo_labels";
        label.id = label_id++;
        label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        label.action = visualization_msgs::msg::Marker::ADD;
        label.pose.position.x = node.x;
        label.pose.position.y = node.y;
        label.pose.position.z = 0.45;
        label.pose.orientation.w = 1.0;
        label.scale.z = 0.35;
        label.color.r = 1.0f;
        label.color.g = 1.0f;
        label.color.b = 1.0f;
        label.color.a = 0.95f;
        label.text = node.frame.empty()
                         ? std::to_string(node.id)
                         : (std::to_string(node.id) + ":" + node.frame);
        array.markers.push_back(std::move(label));
    }
    if (!nodes.points.empty()) array.markers.push_back(std::move(nodes));

    graph_viz_pub_->publish(array);
}

void TopoRouteWorldView::prepare(
    const finenav::core::PlanningContext<finenav::RoutePathSearch>& ctx) {
    {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        active_graph_ = cached_graph_;
    }

    {
        std::lock_guard<std::mutex> lock(static_map_mutex_);
        active_static_map_ = cached_static_map_;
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
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    if (mask_ready_) {
        const double local_x = (p.x - origin_x_) / resolution_;
        const double local_y = (p.y - origin_y_) / resolution_;
        if (local_x >= 0.0 && local_x < width_ && local_y >= 0.0 && local_y < height_) {
            const double step = getStepSize();
            int x0;
            int x1;
            int y0;
            int y1;
            if (step > resolution_) {
                const double half = 0.5 * step;
                const double gx0 = (p.x - half - origin_x_) / resolution_;
                const double gx1 = (p.x + half - origin_x_) / resolution_;
                const double gy0 = (p.y - half - origin_y_) / resolution_;
                const double gy1 = (p.y + half - origin_y_) / resolution_;
                if (overlappingCells(gx0, gx1, width_, x0, x1) &&
                    overlappingCells(gy0, gy1, height_, y0, y1)) {
                    for (int iy = y0; iy < y1; ++iy) {
                        for (int ix = x0; ix < x1; ++ix) {
                            if (blocked_[static_cast<std::size_t>(iy) * width_ + ix] != 0)
                                return false;
                        }
                    }
                }
            } else {
                const int ix = static_cast<int>(std::floor(local_x));
                const int iy = static_cast<int>(std::floor(local_y));
                if (blocked_[static_cast<std::size_t>(iy) * width_ + ix] != 0) return false;
            }
        }
    }

    const auto* map = active_static_map_.get();
    if (!map) return true;
    if (map->snap_step_multiplier <= 1.0) {
        const double gx = (p.x - map->origin_x) / map->resolution;
        const double gy = (p.y - map->origin_y) / map->resolution;
        if (gx < 0.0 || gx >= map->width || gy < 0.0 || gy >= map->height) return false;
        const int ix = static_cast<int>(std::floor(gx));
        const int iy = static_cast<int>(std::floor(gy));
        return map->costs[static_cast<std::size_t>(iy) * map->width + ix] < 253;
    }

    const double half = 0.5 * map->resolution * map->snap_step_multiplier;
    const double gx0 = (p.x - half - map->origin_x) / map->resolution;
    const double gx1 = (p.x + half - map->origin_x) / map->resolution;
    const double gy0 = (p.y - half - map->origin_y) / map->resolution;
    const double gy1 = (p.y + half - map->origin_y) / map->resolution;
    if (gx0 < -kGridEpsilon || gy0 < -kGridEpsilon ||
        gx1 > map->width + kGridEpsilon || gy1 > map->height + kGridEpsilon) return false;
    int x0;
    int x1;
    int y0;
    int y1;
    if (!overlappingCells(gx0, gx1, map->width, x0, x1) ||
        !overlappingCells(gy0, gy1, map->height, y0, y1)) return false;
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            if (map->costs[static_cast<std::size_t>(y) * map->width + x] >= 253) return false;
        }
    }
    return true;
}

double TopoRouteWorldView::getCost(const finenav::common::Position3D& p) const {
    const auto* map = active_static_map_.get();
    if (!map || !std::isfinite(p.x) || !std::isfinite(p.y)) return 0.0;
    if (map->snap_step_multiplier <= 1.0) {
        const double gx = (p.x - map->origin_x) / map->resolution;
        const double gy = (p.y - map->origin_y) / map->resolution;
        if (gx < 0.0 || gx >= map->width || gy < 0.0 || gy >= map->height) return 0.0;
        const int ix = static_cast<int>(std::floor(gx));
        const int iy = static_cast<int>(std::floor(gy));
        return static_cast<double>(map->costs[static_cast<std::size_t>(iy) * map->width + ix]) /
               255.0;
    }

    const double half = 0.5 * map->resolution * map->snap_step_multiplier;
    const double gx0 = (p.x - half - map->origin_x) / map->resolution;
    const double gx1 = (p.x + half - map->origin_x) / map->resolution;
    const double gy0 = (p.y - half - map->origin_y) / map->resolution;
    const double gy1 = (p.y + half - map->origin_y) / map->resolution;
    int x0;
    int x1;
    int y0;
    int y1;
    if (!overlappingCells(gx0, gx1, map->width, x0, x1) ||
        !overlappingCells(gy0, gy1, map->height, y0, y1)) return 0.0;
    std::uint8_t worst = 0;
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            worst = std::max(worst, map->costs[static_cast<std::size_t>(y) * map->width + x]);
        }
    }
    return static_cast<double>(worst) / 255.0;
}

double TopoRouteWorldView::getStepSize() const {
    const auto* map = active_static_map_.get();
    return map ? map->resolution * map->snap_step_multiplier : params_.step_size;
}

const route::Graph* TopoRouteWorldView::getGraph() const {
    return active_graph_.has_value() ? &(*active_graph_) : nullptr;
}

}  // namespace finenav::demo

FINENAV_REGISTER_WORLDVIEW(finenav::demo::TopoRouteWorldView, topo_route_world_view,
                           finenav::RoutePathSearch, finenav::hierarchical::NdtHierarchicalMap)
