// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "finenav_ndt_octomap/ndt_octomap.hpp"

namespace finenav::demo {
int runNdtMapping(int argc, char** argv);
}

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Cloud = sensor_msgs::msg::PointCloud2;
using Localization = geometry_msgs::msg::PoseWithCovarianceStamped;
using MarkerArray = visualization_msgs::msg::MarkerArray;
using Trigger = std_srvs::srv::Trigger;

Cloud makePatchCloud(double cx, double cy) {
    Cloud cloud;
    cloud.header.frame_id = "map";
    cloud.height = 1;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(10 * 10);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (int i = -5; i < 5; ++i) {
        for (int j = -5; j < 5; ++j) {
            *x = static_cast<float>(cx + (i + 0.5) * 0.1);
            *y = static_cast<float>(cy + (j + 0.5) * 0.1);
            *z = 0.05F;
            ++x;
            ++y;
            ++z;
        }
    }
    return cloud;
}

TEST(NdtMapping, PublishesGlobalAndLocalVizAndSavesCompleteOtMap) {
    const auto out_dir =
        std::filesystem::temp_directory_path() / ("ndt_mapping_test_" + std::to_string(getpid()));
    std::filesystem::create_directories(out_dir);
    const auto out_file = out_dir / "built_map.ot";
    std::error_code ec;
    std::filesystem::remove(out_file, ec);

    const auto override_yaml = out_dir / "override.yaml";
    {
        std::ofstream yaml(override_yaml);
        yaml << "/finenav_ndt_mapping:\n"
             << "  ros__parameters:\n"
             << "    save_map_path: \"" << out_file.string() << "\"\n"
             << "/finenav_ndt_mapping/ndt_hierarchical_map:\n"
             << "  ros__parameters:\n"
             << "    ndt_hierarchical_map:\n"
             << "      output_map_file: \"" << out_file.string() << "\"\n";
    }

    std::vector<std::string> args{
        "finenav_ndt_mapping",
        "--ros-args",
        "--params-file",
        FINENAV_DEMO_SOURCE_DIR "/config/ndt_mapping.yaml",
        "--params-file",
        override_yaml.string(),
    };
    std::vector<char*> argv;
    for (auto& arg : args) argv.push_back(arg.data());

    std::atomic<int> result{-1};
    std::thread mapper([&] { result = finenav::demo::runNdtMapping(argv.size(), argv.data()); });
    struct Cleanup {
        std::thread& mapper;
        std::filesystem::path dir;
        ~Cleanup() {
            if (rclcpp::ok()) rclcpp::shutdown();
            if (mapper.joinable()) mapper.join();
            std::error_code remove_ec;
            std::filesystem::remove_all(dir, remove_ec);
        }
    } cleanup{mapper, out_dir};

    const auto init_deadline = Clock::now() + 5s;
    while (!rclcpp::ok() && result == -1 && Clock::now() < init_deadline) {
        std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(rclcpp::ok());

    auto observer = rclcpp::Node::make_shared("ndt_mapping_observer");
    auto pose_pub = observer->create_publisher<Localization>("/localization_pose", 10);
    auto cloud_pub = observer->create_publisher<Cloud>("/cloud_registered_body", 5);
    auto save_client = observer->create_client<Trigger>("/finenav_ndt_mapping/save_map");

    bool got_local_viz = false;
    bool got_global_viz = false;
    auto local_sub = observer->create_subscription<Cloud>(
        "/local_map_viz", rclcpp::QoS(5).reliable(),
        [&](Cloud::ConstSharedPtr msg) {
            if (msg->width * msg->height > 0) got_local_viz = true;
        });
    auto global_sub = observer->create_subscription<MarkerArray>(
        "/global_map_viz", rclcpp::QoS(10).reliable(),
        [&](MarkerArray::ConstSharedPtr msg) {
            for (const auto& m : msg->markers) {
                if (!m.points.empty()) got_global_viz = true;
            }
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);

    Localization pose;
    pose.header.frame_id = "map";
    pose.pose.pose.orientation.w = 1.0;
    auto cloud = makePatchCloud(0.0, 0.0);

    auto pump = [&](auto ready, std::chrono::milliseconds timeout = 8s) {
        const auto end = Clock::now() + timeout;
        auto next_cloud = Clock::now();
        while (rclcpp::ok() && result == -1 && Clock::now() < end) {
            pose.header.stamp = observer->now();
            pose_pub->publish(pose);
            if (Clock::now() >= next_cloud) {
                cloud.header.stamp = observer->now() - rclcpp::Duration::from_seconds(0.04);
                cloud_pub->publish(cloud);
                next_cloud = Clock::now() + 80ms;
            }
            executor.spin_some();
            if (ready()) return true;
            std::this_thread::sleep_for(15ms);
        }
        return false;
    };

    ASSERT_TRUE(pump([&] {
        return pose_pub->get_subscription_count() > 0 && cloud_pub->get_subscription_count() > 0;
    }));

    // 1. Register voxels around (0, 0) and confirm live /local_map_viz output.
    ASSERT_TRUE(pump([&] { return got_local_viz; }));

    // 2. Shift robot outside the initial 10 m window so (0, 0) flushes into global tree
    //    (appearing on /global_map_viz) and (12, 0) registers in the new local window.
    got_local_viz = false;
    pose.pose.pose.position.x = 12.0;
    cloud = makePatchCloud(12.0, 0.0);
    ASSERT_TRUE(pump([&] { return got_global_viz && got_local_viz; }));

    // 3. Call ~/save_map and verify the saved .ot file loads with non-empty NDT cells.
    ASSERT_TRUE(save_client->wait_for_service(3s));
    auto future = save_client->async_send_request(std::make_shared<Trigger::Request>());
    ASSERT_TRUE(pump([&] {
        return future.wait_for(0s) == std::future_status::ready;
    }));
    const auto response = future.get();
    ASSERT_TRUE(response->success) << response->message;
    ASSERT_TRUE(std::filesystem::exists(out_file));

    finenav::ndt::NdtOctomap loaded;
    ASSERT_TRUE(loaded.load(out_file.string()));
    EXPECT_TRUE(loaded.distributionAt({0.05, 0.05, 0.05}).has_value());
    EXPECT_TRUE(loaded.distributionAt({12.05, 0.05, 0.05}).has_value());

    // 4. Clean shutdown triggers automatic flush + save on exit.
    std::filesystem::remove(out_file, ec);
    rclcpp::shutdown();
    mapper.join();
    EXPECT_EQ(result.load(), 0);
    ASSERT_TRUE(std::filesystem::exists(out_file));

    finenav::ndt::NdtOctomap loaded_on_exit;
    ASSERT_TRUE(loaded_on_exit.load(out_file.string()));
    EXPECT_TRUE(loaded_on_exit.distributionAt({0.05, 0.05, 0.05}).has_value());
    EXPECT_TRUE(loaded_on_exit.distributionAt({12.05, 0.05, 0.05}).has_value());
}

}  // namespace
