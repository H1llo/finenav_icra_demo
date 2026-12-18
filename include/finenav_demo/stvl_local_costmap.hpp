#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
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
  StvlLocalCostmap() = default;
  explicit StvlLocalCostmap(Config c) : config_(c), resolution_(c.resolution) {
    if (!std::isfinite(resolution_) || resolution_ <= 0 || c.robot_height < c.z_obstacle_threshold)
      throw std::invalid_argument("Invalid STVL projection resolution or height band");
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
    std::vector<std::uint8_t> lethal(static_cast<std::size_t>(width_)*height_, 0);
    const double zl = robot_z-config_.ground_z_offset+config_.z_obstacle_threshold;
    const double zh = robot_z-config_.ground_z_offset+config_.robot_height;
    for (int y=0; y<height_; ++y) for (int x=0; x<width_; ++x) {
      const double wx=origin_x_+x*resolution_, wy=origin_y_+y*resolution_;
      for (double z=zl; z<=zh+1e-9; z+=resolution_) {
        if (map.isOccupied({wx,wy,z})) { lethal[static_cast<size_t>(y)*width_+x]=254; break; }
      }
      // Sample the static grid at each voxel centre, including when resolutions differ.
      if (static_map && static_map->info.resolution > 0) {
        const auto& info = static_map->info;
        const double sx = std::floor((wx - info.origin.position.x) / info.resolution);
        const double sy = std::floor((wy - info.origin.position.y) / info.resolution);
        if (sx >= 0 && sx < info.width && sy >= 0 && sy < info.height) {
          const size_t i = static_cast<size_t>(sy) * info.width + static_cast<size_t>(sx);
          if (i < static_map->data.size() && static_map->data[i] == 100)
            lethal[static_cast<size_t>(y) * width_ + x] = 254;
        }
      }
    }
    cv::Mat free_mask(height_,width_,CV_8UC1);
    bool any=false;
    for (int y=0;y<height_;++y) for(int x=0;x<width_;++x) {
      const auto v=lethal[static_cast<size_t>(y)*width_+x]; any |= v==254;
      free_mask.at<std::uint8_t>(y,x)=v==254?0:255;
    }
    std::vector<std::uint8_t> costs(lethal.size(),0);
    if (any) {
      cv::Mat dist; cv::distanceTransform(free_mask,dist,cv::DIST_L2,cv::DIST_MASK_PRECISE);
      for(int y=0;y<height_;++y) for(int x=0;x<width_;++x) {
        const size_t i=static_cast<size_t>(y)*width_+x;
        costs[i]=lethal[i]==254?254:static_cast<std::uint8_t>(253.0*std::exp(-config_.cost_scaling_factor*dist.at<float>(y,x)*resolution_));
      }
    }
    costs_=std::move(costs);
  }
  std::uint8_t cost(double x,double y) const noexcept {
    const int ix=static_cast<int>(std::floor((x-origin_x_)/resolution_ + 0.5));
    const int iy=static_cast<int>(std::floor((y-origin_y_)/resolution_ + 0.5));
    if(ix<0||iy<0||ix>=width_||iy>=height_) return config_.allow_unknown?0:254;
    return costs_[static_cast<size_t>(iy)*width_+ix];
  }
  bool collides(double x,double y,double yaw,double margin=0.0) const noexcept {
    const double c=std::cos(yaw),s=std::sin(yaw);
    const double f=config_.front+margin,b=config_.back+margin,l=config_.left+margin,r=config_.right+margin;
    for(double bx=-b;bx<=f+1e-9;bx+=resolution_) for(double by=-r;by<=l+1e-9;by+=resolution_)
      if(cost(x+c*bx-s*by,y+s*bx+c*by)>=254) return true;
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
};
} // namespace finenav::demo
