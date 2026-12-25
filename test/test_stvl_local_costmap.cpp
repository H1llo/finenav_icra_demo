#include <gtest/gtest.h>
#include <memory>
#include <vector>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <Temperal_voxel_map/Temperal_voxel_map.hpp>
#include <finenav_demo/stvl_local_costmap.hpp>

namespace {
sensor_msgs::msg::PointCloud2 cloudAt(const std::vector<geometry_msgs::msg::Point>& points) {
  sensor_msgs::msg::PointCloud2 cloud; cloud.header.frame_id="map";
  sensor_msgs::PointCloud2Modifier modifier(cloud); modifier.setPointCloud2FieldsByString(1,"xyz"); modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
  for(const auto& p:points){*x=static_cast<float>(p.x);*y=static_cast<float>(p.y);*z=static_cast<float>(p.z);++x;++y;++z;}
  return cloud;
}
std::unique_ptr<Temperal_voxel_map::TemperalVoxelMap> makeMap(const std::vector<geometry_msgs::msg::Point>& points) {
  auto map=std::make_unique<Temperal_voxel_map::TemperalVoxelMap>(); Temperal_voxel_map::Params cfg;
  cfg.map_length=10.0; cfg.resolution=0.05; cfg.decay_time_sec=2.0;
  map->configure(cfg);
  finenav::core::RobotState state; state.pose.orientation.w=1.0;
  map->insertPointCloud(cloudAt(points),state);
  return map;
}
geometry_msgs::msg::Point point(double x,double y,double z){geometry_msgs::msg::Point p;p.x=x;p.y=y;p.z=z;return p;}
}

TEST(StvlLocalCostmap, ZThresholdAndInflationCurve) {
  auto obstacle_map=makeMap({point(1.0,1.0,0.35)});
  finenav::demo::StvlLocalCostmap voxel_grid;
  voxel_grid.update(*obstacle_map,0.0);
  EXPECT_EQ(voxel_grid.cost(1.0,1.0),254);

  auto below_band=makeMap({point(-0.7,-0.7,-0.3)});
  finenav::demo::StvlLocalCostmap below_grid;
  below_grid.update(*below_band,0.0);
  EXPECT_EQ(below_grid.cost(-0.7,-0.7),0);
  EXPECT_EQ(below_grid.cost(100.0,100.0),0);

  auto empty_map=makeMap({});
  nav_msgs::msg::OccupancyGrid static_map;
  static_map.info.resolution=0.05; static_map.info.width=201; static_map.info.height=201;
  static_map.info.origin.position.x=-5.025; static_map.info.origin.position.y=-5.025;
  static_map.data.assign(201*201,0); static_map.data[100*201+100]=100;
  finenav::demo::StvlLocalCostmap inflated;
  inflated.update(*empty_map,0.0,&static_map);
  EXPECT_EQ(inflated.cost(0.0,0.0),254);
  EXPECT_EQ(inflated.cost(0.05,0.0),249);
  EXPECT_EQ(inflated.cost(0.3,0.4),static_cast<int>(253.0 * std::exp(-0.15)));
  EXPECT_EQ(inflated.toPointCloud2("map", rclcpp::Time(0)).width, 201u * 201u);
}

TEST(StvlLocalCostmap, StaticMapOverlayAndAllowUnknown) {
  auto map=makeMap({});
  nav_msgs::msg::OccupancyGrid static_map;
  static_map.info.resolution=0.05; static_map.info.width=201; static_map.info.height=201;
  static_map.info.origin.position.x=-5.025; static_map.info.origin.position.y=-5.025;
  static_map.data.assign(201*201,0); static_map.data[100*201+100]=100;
  finenav::demo::StvlLocalCostmap grid; grid.update(*map,0.0,&static_map);
  EXPECT_EQ(grid.cost(0.0,0.0),254);
  EXPECT_EQ(grid.cost(100.0,100.0),0);
  auto cfg=finenav::demo::StvlLocalCostmap::Config{};cfg.allow_unknown=false;
  finenav::demo::StvlLocalCostmap closed(cfg);closed.update(*map,0.0);
  EXPECT_EQ(closed.cost(100.0,100.0),254);
}

TEST(StvlLocalCostmap, AsymmetricFootprintRotatesWithYaw) {
  auto map=makeMap({point(0.55,0.0,0.35)});
  finenav::demo::StvlLocalCostmap grid;grid.update(*map,0.0);
  EXPECT_TRUE(grid.collides(0.0,0.0,0.0));
  EXPECT_FALSE(grid.collides(0.0,0.0,1.5707963267948966));
  EXPECT_TRUE(grid.collides(0.0,0.0,0.0,0.0));
  EXPECT_FALSE(grid.collides(0.0,0.0,1.5707963267948966,0.0));
  EXPECT_TRUE(grid.collides(0.0,0.0,1.5707963267948966,0.2));
}

TEST(StvlLocalCostmap, Sparse6StageRampTraversableAndObstacleDetected) {
  std::vector<geometry_msgs::msg::Point> pts;
  // 10 deg ramp along +X (tan 10 deg ~ 0.176), 4m x 3m
  for (int ix = -40; ix <= 40; ++ix) {
    for (int iy = -30; iy <= 30; ++iy) {
      const double x = ix * 0.05;
      const double y = iy * 0.05;
      pts.push_back(point(x, y, 0.176 * x));
    }
  }
  // Real 3D pillar at (1.0, 0.0) rising 0.15m..0.55m above the ramp surface
  for (int iz = 3; iz <= 11; ++iz) {
    pts.push_back(point(1.0, 0.0, 0.176 * 1.0 + iz * 0.05));
    pts.push_back(point(1.05, 0.0, 0.176 * 1.05 + iz * 0.05));
  }
  // Isolated single-voxel floating speck at (-1.0, 0.8)
  pts.push_back(point(-1.0, 0.8, 0.176 * (-1.0) + 0.25));

  auto map = makeMap(pts);
  finenav::demo::StvlLocalCostmap::Config cfg;
  cfg.ground_z_offset = 0.0;
  cfg.use_sparse_coarse_to_fine = true;
  finenav::demo::StvlLocalCostmap grid(cfg);
  grid.update(*map, 0.0);

  // Ramp surface (far from pillar) should be free (not lethal)
  EXPECT_LT(grid.cost(0.0, 0.0), 254);
  EXPECT_LT(grid.cost(1.5, 0.5), 254);
  EXPECT_LT(grid.cost(-1.0, -0.5), 254);
  // Real 3D pillar must be lethal
  EXPECT_EQ(grid.cost(1.0, 0.0), 254);
  // Isolated single-voxel speck must be filtered out
  EXPECT_LT(grid.cost(-1.0, 0.8), 254);
}
