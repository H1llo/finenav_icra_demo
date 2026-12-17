// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/decorator_node.h>
#include <finenav_navigator/pipeline_controller.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace finenav::wheelchair
{

using Pose = geometry_msgs::msg::Pose;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using navigator::PipelineController;
using BT::NodeStatus;

/// Gates dynamic target-following execution by target freshness and planar distance,
/// injecting offset follow goals into the pipeline without overwriting {@goal_poses}.
class FollowTargetWithGate final : public BT::DecoratorNode
{
public:
  using BT::DecoratorNode::DecoratorNode;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<rclcpp::Node::SharedPtr>("node", "{@_node}", "ROS node"),
      BT::InputPort<PipelineController *>("pipeline", "{@_pipeline}", "Active control pipeline"),
      BT::InputPort<Pose>("robot_pose", "{@robot_pose}", "Robot pose in the target frame"),
      BT::InputPort<std::string>("topic_name", "/target_pose", "Target PoseStamped topic"),
      BT::OutputPort<std::vector<Pose>>(
        "follow_goal_poses", "{follow_goal_poses}", "Local follow goal"),
      BT::InputPort<double>("follow_distance", 0.5, "Offset behind the target [m]"),
      BT::InputPort<double>("update_distance", 0.1, "Minimum goal displacement [m]"),
      BT::InputPort<double>("min_distance", 0.4, "Stop below this distance [m]"),
      BT::InputPort<double>("max_distance", 6.0, "Ignore targets beyond this distance [m]"),
      BT::InputPort<double>("timeout_sec", 1.5, "Target reception timeout [s]"),
    };
  }

  void halt() override
  {
    // ReactiveFallback may immediately re-enter with the same, still fresh target.
    has_last_goal_ = false;
    BT::DecoratorNode::halt();
  }

  NodeStatus tick() override
  {
    if (!subscription_ && !initialize()) {
      return closeGate(NodeStatus::FAILURE);
    }
    callback_executor_.spin_some();

    double timeout;
    if (!last_msg_received_ || !getInput("timeout_sec", timeout) ||
      !std::isfinite(timeout) || timeout < 0.0 ||
      (node_->now() - last_msg_time_).seconds() > timeout)
    {
      return closeGate(NodeStatus::FAILURE);
    }

    Pose robot;
    double min_distance, max_distance, follow_distance, update_distance;
    if (!getInput("robot_pose", robot) || !std::isfinite(target_.position.z) ||
      !getInput("min_distance", min_distance) || !std::isfinite(min_distance) || min_distance < 0.0 ||
      !getInput("max_distance", max_distance) || !std::isfinite(max_distance) ||
      max_distance < min_distance ||
      !getInput("follow_distance", follow_distance) || !std::isfinite(follow_distance) ||
      !getInput("update_distance", update_distance) || !std::isfinite(update_distance) ||
      update_distance < 0.0)
    {
      return closeGate(NodeStatus::FAILURE);
    }
    const double dx = target_.position.x - robot.position.x;
    const double dy = target_.position.y - robot.position.y;
    const double dist = std::hypot(dx, dy);
    if (!std::isfinite(dist) || dist > max_distance) {
      return closeGate(NodeStatus::FAILURE);
    }
    if (dist < min_distance) {
      return closeGate(NodeStatus::SUCCESS);
    }

    PipelineController * pipeline = nullptr;
    if (!getInput("pipeline", pipeline) || !pipeline) {
      return closeGate(NodeStatus::FAILURE);
    }

    const double yaw = std::atan2(dy, dx);
    const double offset = std::min(dist, std::max(0.0, follow_distance));
    Pose goal = target_;
    goal.position.x -= offset * std::cos(yaw);
    goal.position.y -= offset * std::sin(yaw);
    goal.orientation.x = goal.orientation.y = 0.0;
    goal.orientation.z = std::sin(yaw / 2.0);
    goal.orientation.w = std::cos(yaw / 2.0);

    const auto & last = last_goal_.position;
    const double displacement = std::hypot(
      goal.position.x - last.x, goal.position.y - last.y, goal.position.z - last.z);
    if (!has_last_goal_ || displacement >= update_distance) {
      if (!writeFollowGoal(goal)) {
        return closeGate(NodeStatus::FAILURE);
      }
      pipeline->publishNavigationGoal({goal});
      last_goal_ = goal;
      has_last_goal_ = true;
    }

    setStatus(NodeStatus::RUNNING);
    const NodeStatus child_status = child_node_->executeTick();
    if (child_status != NodeStatus::RUNNING) {
      has_last_goal_ = false;
      resetChild();
    }
    return child_status;
  }

private:
  bool initialize()
  {
    std::string topic;
    if (!getInput("node", node_) || !node_ || !getInput("topic_name", topic) || topic.empty()) {
      return false;
    }
    callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node_->create_subscription<PoseStamped>(
      topic, rclcpp::QoS(1), [this](PoseStamped::ConstSharedPtr msg) {
        target_ = msg->pose;
        last_msg_time_ = node_->now();
        last_msg_received_ = true;
      }, options);
    return true;
  }

  NodeStatus closeGate(NodeStatus status)
  {
    // A completed decorator can be reset by its parent without a call to halt().
    has_last_goal_ = false;
    haltChild();
    return status;
  }

  bool writeFollowGoal(const Pose & goal)
  {
    // A SubTree can also alias a local output to the root navigation goal.
    const auto & board = config().blackboard;
    const auto & outputs = config().output_ports;
    const auto it = outputs.find("follow_goal_poses");
    if (it == outputs.end()) {
      return false;
    }
    const auto key = getRemappedKey("follow_goal_poses", it->second);
    if (!key || *key == "@goal_poses" || *key == "goal_poses") {
      return false;
    }
    const auto original = board->rootBlackboard()->getEntry("goal_poses");
    if (original && board->getEntry(std::string(*key)) == original) {
      return false;
    }
    return static_cast<bool>(setOutput("follow_goal_poses", std::vector<Pose>{goal}));
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_executor_;
  rclcpp::Subscription<PoseStamped>::SharedPtr subscription_;
  Pose target_;
  rclcpp::Time last_msg_time_{0, 0, RCL_ROS_TIME};
  bool last_msg_received_{false};
  Pose last_goal_;
  bool has_last_goal_{false};
};

}  // namespace finenav::wheelchair

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<finenav::wheelchair::FollowTargetWithGate>("FollowTargetWithGate");
}
