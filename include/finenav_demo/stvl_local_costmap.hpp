#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <tuple>
#include <vector>
#include <opencv2/imgproc.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <Temperal_voxel_map/Temperal_voxel_map.hpp>

namespace finenav::demo {

// Immutable-by-convention snapshot. Build with update(), then share const queries
// across planner workers. Query methods allocate no shared mutable scratch state.
class StvlLocalCostmap {
public:
  struct Config {
    double resolution{0.05}, cost_scaling_factor{0.3}, robot_height{1.0};
    double ground_z_offset{0.125}, z_obstacle_threshold{0.06};
    bool allow_unknown{true};
    double front{1.3}, back{0.35}, left{0.45}, right{0.45};
  };
  StvlLocalCostmap() { skip_step_.fill(resolution_); }
  explicit StvlLocalCostmap(Config c) : config_(c), resolution_(c.resolution) {
    if (!std::isfinite(resolution_) || resolution_ <= 0 || c.robot_height < c.z_obstacle_threshold)
      throw std::invalid_argument("Invalid STVL projection resolution or height band");
    skip_step_.fill(resolution_);
  }

  void update(const Temperal_voxel_map::TemperalVoxelMap& map, double robot_z,
              const nav_msgs::msg::OccupancyGrid* static_map = nullptr) {
    const auto bounds = map.getWindowBounds();
    const auto center = map.getWindowCenter();
    resolution_ = config_.resolution;
    width_ = static_cast<int>(std::llround((bounds.max.x-bounds.min.x)/resolution_))+1;
    height_ = static_cast<int>(std::llround((bounds.max.y-bounds.min.y)/resolution_))+1;
    origin_x_ = center.x - (width_ / 2) * resolution_;
    origin_y_ = center.y - (height_ / 2) * resolution_;
    width_ = std::max(width_, 1); height_ = std::max(height_, 1);
    const auto cells = static_cast<std::size_t>(width_) * height_;
    std::vector<std::uint8_t> lethal;
    if (static_map) {
      const auto& info = static_map->info;
      const auto key = std::make_tuple(static_map, info.width, info.height, info.resolution,
          info.origin.position.x, info.origin.position.y, static_map->data.size(),
          width_, height_, origin_x_, origin_y_, resolution_);
      if (key != static_key_ || static_lethal_.size() != cells) {
        static_lethal_.assign(cells, 0);
        projectStatic(static_map);
        static_key_ = key;
      }
      lethal = static_lethal_;
    } else {
      lethal.assign(cells, 0);
    }
    const double zl = map.groundFilterEnabled()
                          ? robot_z - config_.ground_z_offset - 0.5
                          : robot_z - config_.ground_z_offset + config_.z_obstacle_threshold;
    const double zh = robot_z - config_.ground_z_offset + config_.robot_height;
    const double v_res = map.getResolution();
    const double half_v = 0.5 * v_res;
    const double zl_pad = zl - half_v - 1e-9;
    const double zh_pad = zh + half_v + 1e-9;
    std::vector<std::uint8_t> dynamic_lethal(cells, 0);
    // Sparse projection: iterate only active occupied voxels instead of scanning all W*H*Z cells.
    map.forEachOccupied([&](const finenav::common::Position3D& p) {
      if (p.z < zl_pad || p.z > zh_pad) return;
      if (v_res <= resolution_ + 1e-9) {
        const int ix = static_cast<int>(std::floor((p.x - origin_x_) / resolution_ + 0.5));
        const int iy = static_cast<int>(std::floor((p.y - origin_y_) / resolution_ + 0.5));
        if (ix >= 0 && iy >= 0 && ix < width_ && iy < height_)
          dynamic_lethal[static_cast<size_t>(iy) * width_ + ix] = 254;
      } else {
        const int x0 = std::max(0, static_cast<int>(std::ceil((p.x - half_v - origin_x_) / resolution_)));
        const int x1 = std::min(width_ - 1, static_cast<int>(std::floor((p.x + half_v - origin_x_) / resolution_)));
        const int y0 = std::max(0, static_cast<int>(std::ceil((p.y - half_v - origin_y_) / resolution_)));
        const int y1 = std::min(height_ - 1, static_cast<int>(std::floor((p.y + half_v - origin_y_) / resolution_)));
        for (int iy = y0; iy <= y1; ++iy)
          for (int ix = x0; ix <= x1; ++ix)
            dynamic_lethal[static_cast<size_t>(iy) * width_ + ix] = 254;
      }
    });
    // Drop isolated 1-cell dynamic specks (zero lethal 8-neighbors) when polar ground filter is active.
    if (map.groundFilterEnabled()) {
      const auto snap = dynamic_lethal;
      for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
          const size_t i = static_cast<size_t>(y) * width_ + x;
          if (snap[i] != 254) continue;
          bool has_nb = false;
          for (int dy = -1; dy <= 1 && !has_nb; ++dy) {
            const int ny = y + dy;
            if (ny < 0 || ny >= height_) continue;
            for (int dx = -1; dx <= 1; ++dx) {
              if (dx == 0 && dy == 0) continue;
              const int nx = x + dx;
              if (nx >= 0 && nx < width_ && snap[static_cast<size_t>(ny) * width_ + nx] == 254) {
                has_nb = true;
                break;
              }
            }
          }
          if (!has_nb) dynamic_lethal[i] = 0;
        }
      }
    }
    for (size_t i = 0; i < cells; ++i) {
      if (dynamic_lethal[i] == 254) lethal[i] = 254;
    }
    inflate(lethal);
  }
private:
  void projectStatic(const nav_msgs::msg::OccupancyGrid* static_map) {
    if (static_map->info.resolution > 0) {
      const auto& info = static_map->info;
      const double inv_sres = 1.0 / info.resolution;
      for (int y = 0; y < height_; ++y) {
        const double wy = origin_y_ + y * resolution_;
        const int sy = static_cast<int>(std::floor((wy - info.origin.position.y) * inv_sres));
        if (sy < 0 || sy >= static_cast<int>(info.height)) continue;
        const size_t srow = static_cast<size_t>(sy) * info.width;
        const size_t drow = static_cast<size_t>(y) * width_;
        for (int x = 0; x < width_; ++x) {
          const double wx = origin_x_ + x * resolution_;
          const int sx = static_cast<int>(std::floor((wx - info.origin.position.x) * inv_sres));
          if (sx >= 0 && sx < static_cast<int>(info.width)) {
            const size_t i = srow + static_cast<size_t>(sx);
            if (i < static_map->data.size() && static_map->data[i] == 100)
              static_lethal_[drow + x] = 254;
          }
        }
      }
    }
  }

  void inflate(const std::vector<std::uint8_t>& lethal) {
    cv::Mat free_mask(height_,width_,CV_8UC1);
    bool any=false;
    for (int y=0;y<height_;++y) for(int x=0;x<width_;++x) {
      const auto v=lethal[static_cast<size_t>(y)*width_+x]; any |= v==254;
      free_mask.at<std::uint8_t>(y,x)=v==254?0:255;
    }
    std::vector<std::uint8_t> costs(lethal.size(),0);
    std::vector<float> dist_m(lethal.size(), std::numeric_limits<float>::infinity());
    if (any) {
      cv::Mat dist; cv::distanceTransform(free_mask,dist,cv::DIST_L2,cv::DIST_MASK_PRECISE);
      const float max_dist_cells = config_.cost_scaling_factor > 1e-6
          ? static_cast<float>(std::log(253.0) / (config_.cost_scaling_factor * resolution_))
          : std::numeric_limits<float>::infinity();
      for(int y=0;y<height_;++y) for(int x=0;x<width_;++x) {
        const size_t i=static_cast<size_t>(y)*width_+x;
        const float d_cells = dist.at<float>(y,x);
        dist_m[i] = lethal[i]==254 ? 0.0F : static_cast<float>(d_cells * resolution_);
        if (d_cells > max_dist_cells) continue;
        costs[i]=lethal[i]==254?254:static_cast<std::uint8_t>(253.0*std::exp(-config_.cost_scaling_factor*d_cells*resolution_));
      }
    }
    costs_=std::move(costs);
    dist_m_=std::move(dist_m);
    skip_step_.fill(resolution_);
    if (config_.cost_scaling_factor > 1e-6) {
      const double inv_k = 1.0 / config_.cost_scaling_factor;
      for (int v = 1; v < 253; ++v) {
        const double d_lb = -std::log(static_cast<double>(v + 1) / 253.0) * inv_k;
        skip_step_[static_cast<std::size_t>(v)] = std::max(resolution_, d_lb - resolution_);
      }
    }
  }
public:
  std::uint8_t cost(double x,double y) const noexcept {
    const int ix=static_cast<int>(std::floor((x-origin_x_)/resolution_ + 0.5));
    const int iy=static_cast<int>(std::floor((y-origin_y_)/resolution_ + 0.5));
    if(ix<0||iy<0||ix>=width_||iy>=height_) return config_.allow_unknown?0:254;
    return costs_[static_cast<size_t>(iy)*width_+ix];
  }
  double distance(double x,double y) const noexcept {
    const int ix=static_cast<int>(std::floor((x-origin_x_)/resolution_ + 0.5));
    const int iy=static_cast<int>(std::floor((y-origin_y_)/resolution_ + 0.5));
    if(ix<0||iy<0||ix>=width_||iy>=height_) return config_.allow_unknown?std::numeric_limits<double>::infinity():0.0;
    return static_cast<double>(dist_m_[static_cast<size_t>(iy)*width_+ix]);
  }
  bool collides(double x,double y,double yaw,double margin=0.0) const noexcept {
    const double c=std::cos(yaw),s=std::sin(yaw);
    const double f=config_.front+margin,b=config_.back+margin,l=config_.left+margin,r=config_.right+margin;
    const double cx=0.5*(f-b), cy=0.5*(l-r);
    const double hx=0.5*(f+b), hy=0.5*(l+r);
    const double gx=x+c*cx-s*cy, gy=y+s*cx+c*cy;
    const auto center_cost=cost(gx,gy);
    if(center_cost>=254) return true;
    const double r_circ=std::hypot(hx,hy)+resolution_;
    const bool safe_bounds=config_.allow_unknown ||
      (gx-r_circ>=origin_x_ && gx+r_circ<=origin_x_+(width_-1)*resolution_ &&
       gy-r_circ>=origin_y_ && gy+r_circ<=origin_y_+(height_-1)*resolution_);
    if(safe_bounds) {
      const int safe_cost=static_cast<int>(253.0*std::exp(-config_.cost_scaling_factor*r_circ));
      if(center_cost<safe_cost) return false;
    }
    // Exact OBB scan with conservative distance-field step skipping (zero false negatives).
    for(double bx=-b;bx<=f+1e-9;bx+=resolution_) {
      for(double by=-r;by<=l+1e-9;) {
        const auto v=cost(x+c*bx-s*by,y+s*bx+c*by);
        if(v>=254) return true;
        by+=skip_step_[v];
      }
    }
    return false;
  }
  double resolution() const noexcept { return resolution_; }
  sensor_msgs::msg::PointCloud2 toPointCloud2(const std::string& frame, const rclcpp::Time& stamp) const {
    sensor_msgs::msg::PointCloud2 msg; msg.header.frame_id=frame; msg.header.stamp=static_cast<builtin_interfaces::msg::Time>(stamp);
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(4,"x",1,sensor_msgs::msg::PointField::FLOAT32,
      "y",1,sensor_msgs::msg::PointField::FLOAT32,"z",1,sensor_msgs::msg::PointField::FLOAT32,
      "intensity",1,sensor_msgs::msg::PointField::FLOAT32);
    size_t count=0; for(auto v:costs_) if(v>0) ++count; modifier.resize(count);
    if (!count) return msg;
    sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z"),intensity(msg,"intensity");
    for(int iy=0;iy<height_;++iy) for(int ix=0;ix<width_;++ix) {
      const auto v=costs_[static_cast<size_t>(iy)*width_+ix]; if(v==0) continue;
      *x=static_cast<float>(origin_x_+ix*resolution_); *y=static_cast<float>(origin_y_+iy*resolution_);
      *z=0.0F; *intensity=static_cast<float>(v); ++x;++y;++z;++intensity;
    }
    return msg;
  }
private:
  Config config_; double resolution_{0.05},origin_x_{0},origin_y_{0}; int width_{0},height_{0};
  std::vector<std::uint8_t> costs_;
  std::vector<float> dist_m_;
  // Grid contents must remain immutable for the same pointer and geometry.
  std::tuple<const nav_msgs::msg::OccupancyGrid*, std::uint32_t, std::uint32_t, float,
             double, double, std::size_t, int, int, double, double, double> static_key_{};
  std::vector<std::uint8_t> static_lethal_;
  std::array<double, 256> skip_step_{};
};
} // namespace finenav::demo
