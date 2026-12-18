// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <finenav_interfaces/msg/task_feedback.hpp>
#include <finenav_navigator/pipeline_controller.hpp>

namespace finenav::wheelchair
{

using FeedbackMsg = finenav_interfaces::msg::TaskFeedback;
using navigator::PipelineController;

/// Activates a global-planning branch and waits until the named layer publishes
/// a fresh RUNNING trajectory, preventing downstream layers (e.g. rotate_shim)
/// from acting on a stale reference path after goal preemption.
class WaitForGlobalPlan final : public BT::StatefulActionNode
{
public:
  using BT::StatefulActionNode::StatefulActionNode;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<PipelineController *>("pipeline", "{@_pipeline}", "Active control pipeline"),
      BT::InputPort<std::string>("branch", "route", "Branch containing the global planner"),
      BT::InputPort<std::string>("layer", "global_planner", "Global planner layer name"),
    };
  }

  BT::NodeStatus onStart() override
  {
    PipelineController * pipeline = nullptr;
    if (!getInput("pipeline", pipeline) || !pipeline ||
      !getInput("branch", branch_) || !getInput("layer", layer_) ||
      !pipeline->hasBranch(branch_))
    {
      return BT::NodeStatus::FAILURE;
    }

    baseline_ = pipeline->feedback(layer_);
    pipeline->activateBranch(branch_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    PipelineController * pipeline = nullptr;
    if (!getInput("pipeline", pipeline) || !pipeline) {
      return BT::NodeStatus::FAILURE;
    }

    const auto fb = pipeline->feedback(layer_);
    if (!fb || fb == baseline_) {
      return BT::NodeStatus::RUNNING;
    }
    if (fb->status == FeedbackMsg::FAULTED) {
      return BT::NodeStatus::FAILURE;
    }
    if (fb->status == FeedbackMsg::RUNNING && !fb->trajectory.poses.empty()) {
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    PipelineController * pipeline = nullptr;
    if (getInput("pipeline", pipeline) && pipeline && pipeline->isActive(branch_)) {
      pipeline->stopAll();
    }
    baseline_.reset();
  }

private:
  std::string branch_;
  std::string layer_;
  std::shared_ptr<const FeedbackMsg> baseline_;
};

}  // namespace finenav::wheelchair

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<finenav::wheelchair::WaitForGlobalPlan>("WaitForGlobalPlan");
}
