// Copyright 2026 FineNav contributors. Licensed under Apache-2.0.
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <thread>
#include <unistd.h>
#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include "finenav_ndt_octomap/ndt_octomap.hpp"

namespace finenav::demo { int run(int argc, char** argv); }
namespace {
using namespace std::chrono_literals;
using Path = nav_msgs::msg::Path;
using Grid = nav_msgs::msg::OccupancyGrid;
using Twist = geometry_msgs::msg::Twist;
using Statuses = action_msgs::msg::GoalStatusArray;
using Status = action_msgs::msg::GoalStatus;

// Production main and observer share a ROS context, but communicate over real
// ROS topics, with the actual plugin loader, worker threads and behavior tree.
// No planner/map/chassis mocks and no external DDS transport are required.
TEST(NdtMppiNavigation, RealPluginsPublishAndStopForTwoGoalsAndUnreachableGoal) {
    const auto directory = std::filesystem::temp_directory_path() /
        ("ndt_mppi_demo_" + std::to_string(getpid()));
    std::filesystem::create_directories(directory);
    const auto map_file = directory / "ramp.bin";
    finenav::ndt::NdtOctomap map;
    ndt_octomap::Params map_cfg; map_cfg.resolution=0.1; map_cfg.max_depth=7;
    map.configure(map_cfg);
    for(int x=-20;x<20;++x) for(int y=-10;y<10;++y) {
        finenav::ndt::NdtCell cell;
        cell.mean={(x+0.5)*0.1,(y+0.5)*0.1,1.0+0.25*(x+0.5)*0.1};
        cell.covariance << 0.001,0,0.00025, 0,0.001,0, 0.00025,0,0.0000635;
        cell.sample_count=40;
        ASSERT_TRUE(map.setDistribution(cell.mean,cell));
    }
    ASSERT_TRUE(map.save(map_file.string()));
    std::ifstream input(std::string(FINENAV_DEMO_SOURCE_DIR)+"/config/finenav_demo.yaml");
    ASSERT_TRUE(input);
    std::string yaml((std::istreambuf_iterator<char>(input)),{});
    auto replace = [&](const std::string& key,const std::string& value) {
        for(auto pos=yaml.find(key);pos!=std::string::npos;pos=yaml.find(key)) yaml.replace(pos,key.size(),value);
    };
    replace("$(var map_file)",map_file.string()); replace("$(var map_resolution)","0.1");
    const auto config_file=directory/"params.yaml";
    { std::ofstream output(config_file); output<<yaml; }
    std::vector<std::string> arguments{"finenav_demo","--ros-args","--params-file",config_file.string()};
    std::vector<char*> argv;
    for(auto& a:arguments) argv.push_back(a.data());
    std::atomic<int> exit_code{-1};
    std::thread demo([&]{exit_code=finenav::demo::run(int(argv.size()),argv.data());});
    struct Cleanup {
        std::thread& thread; std::filesystem::path directory;
        ~Cleanup() { rclcpp::shutdown(); if(thread.joinable()) thread.join(); std::filesystem::remove_all(directory); }
    } cleanup{demo,directory};
    const auto start=std::chrono::steady_clock::now();
    while(!rclcpp::ok() && exit_code==-1 && std::chrono::steady_clock::now()-start<5s) std::this_thread::sleep_for(10ms);
    ASSERT_TRUE(rclcpp::ok());
    auto observer=rclcpp::Node::make_shared("ndt_mppi_demo_observer");
    std::vector<Path> paths; std::vector<Grid> grids; std::vector<Twist> commands; std::vector<Statuses> statuses;
    auto path_sub=observer->create_subscription<Path>("/global_path",rclcpp::QoS(10).transient_local(),
        [&](Path::ConstSharedPtr msg){paths.push_back(*msg);});
    auto grid_sub=observer->create_subscription<Grid>("/local_mppi_costmap",10,
        [&](Grid::ConstSharedPtr msg){grids.push_back(*msg);});
    auto cmd_sub=observer->create_subscription<Twist>("/cmd_vel",100,
        [&](Twist::ConstSharedPtr msg){commands.push_back(*msg);});
    auto status_sub=observer->create_subscription<Statuses>("/finenav_demo/navigate_to_pose/_action/status",
        rclcpp::QoS(10).transient_local(),[&](Statuses::ConstSharedPtr msg){statuses.push_back(*msg);});
    auto goal_pub=observer->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose",10);
    auto pose_pub=observer->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/localization_pose",10);
    Eigen::Vector3d position(0.05,0.05,1.0125);
    auto spin=[&](const std::function<bool()>& condition, bool publish_pose=true, double seconds=15) {
        const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
        while(rclcpp::ok() && exit_code==-1 && std::chrono::steady_clock::now()<end) {
            if(publish_pose) {
                geometry_msgs::msg::PoseWithCovarianceStamped pose;
                pose.header.frame_id="map"; pose.header.stamp=observer->now();
                pose.pose.pose.position.x=position.x(); pose.pose.pose.position.y=position.y(); pose.pose.pose.position.z=position.z();
                pose.pose.pose.orientation.w=1; pose_pub->publish(pose);
            }
            rclcpp::spin_some(observer);
            if(condition()) return true;
            std::this_thread::sleep_for(10ms);
        }
        return false;
    };
    auto send_goal=[&](double x,double y,double z) {
        geometry_msgs::msg::PoseStamped goal; goal.header.frame_id="map"; goal.header.stamp=observer->now();
        goal.pose.position.x=x; goal.pose.position.y=y; goal.pose.position.z=z; goal.pose.orientation.w=1;
        goal_pub->publish(goal);
    };
    auto count_status=[&](int status) {
        std::set<std::array<uint8_t,16>> ids;
        for(const auto& list:statuses) for(const auto& s:list.status_list) if(s.status==status) ids.insert(s.goal_info.goal_id.uuid);
        return ids.size();
    };
    auto moving=[](const Twist& t) {
        return std::abs(t.linear.x)+std::abs(t.linear.y)+std::abs(t.linear.z)+
               std::abs(t.angular.x)+std::abs(t.angular.y)+std::abs(t.angular.z)>1e-6;
    };
    auto valid_path=[&] { return std::any_of(paths.begin(),paths.end(),[](const Path& p){return !p.poses.empty();}); };
    auto check_path=[&](double x,double y,double z) {
        const auto path=std::find_if(paths.rbegin(),paths.rend(),[](const Path& p){return !p.poses.empty();});
        ASSERT_NE(path,paths.rend()); EXPECT_EQ(path->header.frame_id,"map");
        const auto& end=path->poses.back().pose.position;
        EXPECT_NEAR(end.x,x,0.2); EXPECT_NEAR(end.y,y,0.2); EXPECT_NEAR(end.z,z,0.1);
        double low=1e9,high=-1e9;
        for(const auto& p:path->poses) { EXPECT_EQ(p.header.frame_id,"map"); low=std::min(low,p.pose.position.z);high=std::max(high,p.pose.position.z); }
        EXPECT_GT(high-low,0.1);
    };
    ASSERT_TRUE(spin([&]{return goal_pub->get_subscription_count()>0 && pose_pub->get_subscription_count()>0;},false));
    send_goal(1.05,0.05,1.2625);
    spin([]{return false;},false,0.3);
    EXPECT_FALSE(valid_path());
    ASSERT_TRUE(spin([&]{return valid_path() && !grids.empty() && std::any_of(commands.begin(),commands.end(),moving);}));
    check_path(1.05,0.05,1.2625);
    const auto& grid=grids.back(); EXPECT_EQ(grid.header.frame_id,"map"); EXPECT_NEAR(grid.info.resolution,0.1,1e-6);
    EXPECT_NEAR(grid.info.origin.position.z,position.z(),0.05);
    EXPECT_EQ(grid.data.size(),grid.info.width*grid.info.height);
    EXPECT_TRUE(std::any_of(grid.data.begin(),grid.data.end(),[](auto c){return c>=0 && c<100;}));
    EXPECT_EQ(count_status(Status::STATUS_SUCCEEDED),0u);
    for(const auto& c:commands) { EXPECT_TRUE(std::isfinite(c.linear.x)); EXPECT_TRUE(std::isfinite(c.angular.z)); }
    auto before=commands.size(); position={1.05,0.05,1.2625};
    ASSERT_TRUE(spin([&]{return count_status(Status::STATUS_SUCCEEDED)==1 && commands.size()>before && !moving(commands.back());}));
    spin([]{return false;},true,0.3); EXPECT_FALSE(moving(commands.back()));
    paths.clear(); before=commands.size(); send_goal(-1.05,0.55,0.7375);
    ASSERT_TRUE(spin([&]{return valid_path() && std::any_of(commands.begin()+before,commands.end(),moving);}));
    check_path(-1.05,0.55,0.7375);
    before=commands.size(); position={-1.05,0.55,0.7375};
    ASSERT_TRUE(spin([&]{return count_status(Status::STATUS_SUCCEEDED)==2 && commands.size()>before && !moving(commands.back());}));
    spin([]{return false;},true,0.3); EXPECT_FALSE(moving(commands.back()));
    position={-1.05,0.55,1.2625};
    paths.clear();
    before=commands.size();
    send_goal(-1.05,0.55,0.7375);
    spin([]{return false;},true,0.3);
    EXPECT_EQ(count_status(Status::STATUS_SUCCEEDED),2u);
    EXPECT_EQ(count_status(Status::STATUS_ABORTED),0u);
    position={-1.05,0.55,0.7375};
    ASSERT_TRUE(spin([&]{return count_status(Status::STATUS_SUCCEEDED)==3 &&
                                 commands.size()>before && !moving(commands.back());}));
    spin([]{return false;},true,0.3); EXPECT_FALSE(moving(commands.back()));
    paths.clear(); before=commands.size(); send_goal(100,0,1);
    ASSERT_TRUE(spin([&]{return count_status(Status::STATUS_ABORTED)==1;}));
    EXPECT_FALSE(valid_path());
    ASSERT_TRUE(spin([&]{return commands.size()>before && !moving(commands.back());}));
}
}  // namespace
