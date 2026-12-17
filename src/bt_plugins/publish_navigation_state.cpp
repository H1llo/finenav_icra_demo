// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace finenav::wheelchair
{

/// Publishes wheelchair navigation state strings on a transient-local ROS topic.
class PublishNavigationState final : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<rclcpp::Node::SharedPtr>("node", "{@_node}", "ROS node"),
      BT::InputPort<std::string>("topic_name", "/navigation_state", "Navigation state topic"),
      BT::InputPort<std::string>("state", "Navigation state to publish"),
    };
  }

  BT::NodeStatus tick() override
  {
    rclcpp::Node::SharedPtr node;
    std::string topic;
    std_msgs::msg::String message;
    if (!getInput("node", node) || !node || !getInput("state", message.data) ||
      message.data.empty() || !getInput("topic_name", topic) || topic.empty())
    {
      return BT::NodeStatus::FAILURE;
    }

    if (!publisher_ || node_.lock() != node || topic_ != topic) {
      // Humble only supports volatile durability for intra-process publishers.
      rclcpp::PublisherOptions options;
      options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      publisher_ = node->create_publisher<std_msgs::msg::String>(
        topic, rclcpp::QoS(10).reliable().transient_local(), options);
      node_ = node;
      topic_ = topic;
    }
    publisher_->publish(message);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::WeakPtr node_;
  std::string topic_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

}  // namespace finenav::wheelchair

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<finenav::wheelchair::PublishNavigationState>("PublishNavigationState");
}
