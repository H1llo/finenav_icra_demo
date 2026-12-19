// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <memory>
#include <string>

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace finenav::demo {

class OdomToTwistNode final : public rclcpp::Node {
public:
  OdomToTwistNode() : rclcpp::Node("odom_to_twist_node") {
    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/Odometry");
    const std::string twist_topic = declare_parameter<std::string>("twist_topic", "/odom_twist");

    pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      twist_topic, rclcpp::SystemDefaultsQoS());
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SystemDefaultsQoS(),
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        geometry_msgs::msg::TwistWithCovarianceStamped out;
        out.header = msg->header;
        out.twist = msg->twist;
        pub_->publish(out);
      });

    RCLCPP_INFO(get_logger(), "Relaying %s -> %s (TwistWithCovarianceStamped)",
                odom_topic.c_str(), twist_topic.c_str());
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

}  // namespace finenav::demo

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<finenav::demo::OdomToTwistNode>());
  rclcpp::shutdown();
  return 0;
}
