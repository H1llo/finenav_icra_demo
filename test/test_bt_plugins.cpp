// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <finenav_core/plan/branch_table.hpp>
#include <finenav_core/task_bus/task_bus.hpp>
#include <finenav_interfaces/msg/task_feedback.hpp>
#include <finenav_navigator/behavior_tree_engine.hpp>
#include <finenav_navigator/pipeline_controller.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{
using namespace std::chrono_literals;
using BT::NodeStatus;
using Feedback = finenav_interfaces::msg::TaskFeedback;
using Pose = geometry_msgs::msg::Pose;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using Poses = std::vector<Pose>;
using String = std_msgs::msg::String;

struct Counts
{
  int ticks = 0;
  int halts = 0;
  NodeStatus result = NodeStatus::RUNNING;
};

class MockBranch : public BT::StatefulActionNode
{
public:
  MockBranch(const std::string & name, const BT::NodeConfig & config, Counts * counts)
  : BT::StatefulActionNode(name, config), counts_(*counts) {}

  static BT::PortsList providedPorts() {return {};}
  NodeStatus onStart() override {return onRunning();}
  NodeStatus onRunning() override
  {
    ++counts_.ticks;
    return counts_.result;
  }
  void onHalted() override {++counts_.halts;}

private:
  Counts & counts_;
};

class WheelchairPlugins : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    const std::string yaml = FINENAV_DEMO_SOURCE_DIR "/config/wheelchair_real.yaml";
    auto options = rclcpp::NodeOptions().arguments({"--ros-args", "--params-file", yaml});
    auto navigator = rclcpp::Node::make_shared(
      "finenav_navigator", "/finenav_wheelchair_demo", options);
    const auto plugins = navigator->declare_parameter("plugins", std::vector<std::string>{});
    ASSERT_EQ(plugins.size(), 1u);
    engine.registerPlugins(plugins);
    ASSERT_TRUE(factory.manifests().count("PublishNavigationState"));
    ASSERT_TRUE(factory.manifests().count("FollowTargetWithGate"));

    executor.add_node(node);
    blackboard->set("_node", node);
    blackboard->set("_pipeline", &pipeline);
    blackboard->set("robot_pose", Pose{});
    Pose goal;
    goal.position.x = 42.0;
    blackboard->set("goal_poses", Poses{goal});
    factory.registerNodeType<MockBranch>("MockFollowChild", &follow);
    factory.registerNodeType<MockBranch>("MockStaticChild", &navigation);
    factory.registerSimpleAction("MockStop", [this](BT::TreeNode &) {
      ++stops;
      return NodeStatus::SUCCESS;
    });
  }

  BT::Tree makeTree(const std::string & body)
  {
    return factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Main">)" + body +
      "</BehaviorTree></root>", blackboard);
  }

  template<class Predicate>
  bool waitFor(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    do {
      executor.spin_some();
      if (ready()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  void publishTarget(double x, double y = 0.0)
  {
    PoseStamped target;
    target.pose.position.x = x;
    target.pose.position.y = y;
    target_pub->publish(target);
  }

  rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared(
    "wheelchair_bt_test", rclcpp::NodeOptions().use_intra_process_comms(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  finenav::core::TaskMaster master{node};
  finenav::core::BranchTable branches;
  finenav::navigator::PipelineController pipeline{node, &master, &branches};
  finenav::navigator::BehaviorTreeEngine engine;
  BT::BehaviorTreeFactory & factory = engine.factory();
  BT::Blackboard::Ptr blackboard = BT::Blackboard::create();
  Counts follow, navigation;
  int stops = 0;
  std::vector<Poses> feedback;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_sub = node->create_subscription<Feedback>(
    "/_root/__feedback", 10, [this](Feedback::ConstSharedPtr msg) {
      feedback.push_back(msg->trajectory.poses);
    });
  rclcpp::Publisher<PoseStamped>::SharedPtr target_pub =
    node->create_publisher<PoseStamped>("/target_pose", 1);
};

TEST_F(WheelchairPlugins, PublishesStatesWithTransientLocalDurability)
{
  auto tree = makeTree(R"(<PublishNavigationState state="{state}"/>)");
  blackboard->set("state", std::string("IDLE"));
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::SUCCESS);

  // Subscribe after IDLE to verify delivery of the retained state.
  std::vector<std::string> states;
  rclcpp::SubscriptionOptions options;
  options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  auto sub = node->create_subscription<String>(
    "/navigation_state", rclcpp::QoS(10).reliable().transient_local(),
    [&](String::ConstSharedPtr msg) {states.push_back(msg->data);}, options);
  ASSERT_TRUE(waitFor([&] {return !states.empty();}));
  for (const std::string state : {"NAVIGATING", "GOAL_REACHED"}) {
    blackboard->set("state", state);
    ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::SUCCESS);
  }
  ASSERT_TRUE(waitFor([&] {return states.size() >= 3;}));
  EXPECT_EQ(states, (std::vector<std::string>{"IDLE", "NAVIGATING", "GOAL_REACHED"}));
}

TEST_F(WheelchairPlugins, RejectsMissingNodeOrEmptyState)
{
  auto tree = makeTree(R"(<PublishNavigationState state="{state}"/>)");
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  blackboard->set("state", std::string{});
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  blackboard->set("state", std::string("IDLE"));
  blackboard->unset("_node");
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
}

TEST_F(WheelchairPlugins, GatesPreemptionStopFallbackAndTimeoutRecovery)
{
  auto tree = makeTree(R"(
    <ReactiveFallback>
      <Sequence>
        <FollowTargetWithGate><MockFollowChild/></FollowTargetWithGate>
        <MockStop/>
      </Sequence>
      <MockStaticChild/>
    </ReactiveFallback>)");
  const auto original = blackboard->get<Poses>("goal_poses");
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(navigation.ticks, 2);
  EXPECT_EQ(navigation.halts, 0);
  EXPECT_EQ(follow.ticks, 0);
  EXPECT_EQ(stops, 0);
  ASSERT_EQ(target_pub->get_intra_process_subscription_count(), 1u);

  publishTarget(2.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(navigation.halts, 1);
  EXPECT_EQ(follow.ticks, 1);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 1;}));
  ASSERT_EQ(feedback.front().size(), 1u);
  const auto & goal = feedback.front().front();
  EXPECT_DOUBLE_EQ(goal.position.x, 1.5);
  EXPECT_DOUBLE_EQ(goal.position.y, 0.0);
  EXPECT_DOUBLE_EQ(goal.orientation.w, 1.0);
  EXPECT_EQ(blackboard->get<Poses>("follow_goal_poses"), feedback.front());
  EXPECT_EQ(blackboard->get<Poses>("goal_poses"), original);

  publishTarget(0.2);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::SUCCESS);
  EXPECT_EQ(follow.ticks, 1);
  EXPECT_EQ(follow.halts, 1);
  EXPECT_EQ(stops, 1);

  publishTarget(8.0);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(follow.ticks, 1);
  EXPECT_EQ(navigation.ticks, 3);
  EXPECT_EQ(stops, 1);

  publishTarget(2.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_EQ(follow.ticks, 2);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 2;}));
  std::this_thread::sleep_for(1550ms);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(follow.ticks, 2);
  EXPECT_EQ(follow.halts, 2);
  EXPECT_EQ(navigation.ticks, 4);

  publishTarget(2.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(follow.ticks, 3);
  EXPECT_EQ(navigation.halts, 3);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 3;}));
  EXPECT_EQ(feedback.back(), feedback.front());
  EXPECT_EQ(blackboard->get<Poses>("goal_poses"), original);
}

TEST_F(WheelchairPlugins, RetainsTargetAcrossHaltAndFiltersSmallGoalChanges)
{
  auto tree = makeTree(R"(<FollowTargetWithGate><MockFollowChild/></FollowTargetWithGate>)");
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  publishTarget(0.0, 2.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 1;}));
  ASSERT_EQ(feedback.front().size(), 1u);
  const auto goal = feedback.front().front();
  EXPECT_NEAR(goal.position.x, 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(goal.position.y, 1.5);
  EXPECT_NEAR(goal.orientation.z, std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(goal.orientation.w, std::sqrt(0.5), 1e-12);

  tree.haltTree();
  EXPECT_EQ(follow.halts, 1);
  EXPECT_EQ(target_pub->get_intra_process_subscription_count(), 1u);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 2;}));
  EXPECT_EQ(feedback.back(), feedback.front());

  publishTarget(0.0, 2.05);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(blackboard->get<Poses>("follow_goal_poses"), feedback.front());
  publishTarget(0.0, 2.125);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&] {return feedback.size() >= 3;}));
  ASSERT_EQ(feedback.back().size(), 1u);
  EXPECT_DOUBLE_EQ(feedback.back().front().position.y, 1.625);

  publishTarget(8.0);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(follow.halts, 2);
}

TEST_F(WheelchairPlugins, HoldsRobotPositionInsideFollowDistance)
{
  Pose robot;
  robot.position.x = 1.0;
  robot.position.y = 2.0;
  blackboard->set("robot_pose", robot);
  auto tree = makeTree("<FollowTargetWithGate><MockFollowChild/></FollowTargetWithGate>");
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  publishTarget(1.0, 2.45);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 1;}));
  ASSERT_EQ(feedback.front().size(), 1u);
  const auto & goal = feedback.front().front();
  EXPECT_NEAR(goal.position.x, robot.position.x, 1e-12);
  EXPECT_NEAR(goal.position.y, robot.position.y, 1e-12);
  EXPECT_NEAR(goal.orientation.z, std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(goal.orientation.w, std::sqrt(0.5), 1e-12);
}

TEST_F(WheelchairPlugins, RepublishesUnchangedGoalAfterChildFailure)
{
  auto tree = makeTree("<FollowTargetWithGate><MockFollowChild/></FollowTargetWithGate>");
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  publishTarget(2.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 1;}));
  follow.result = NodeStatus::FAILURE;
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  executor.spin_some();
  ASSERT_EQ(feedback.size(), 1u);
  follow.result = NodeStatus::RUNNING;
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_TRUE(waitFor([&] {return feedback.size() == 2;}));
  EXPECT_EQ(feedback.back(), feedback.front());
  EXPECT_EQ(follow.ticks, 3);
}

TEST_F(WheelchairPlugins, RejectsRemappingOverStaticGoal)
{
  auto tree = makeTree(R"(
    <FollowTargetWithGate follow_goal_poses="{@goal_poses}">
      <MockFollowChild/>
    </FollowTargetWithGate>)");
  const auto original = blackboard->get<Poses>("goal_poses");
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  publishTarget(2.0);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(follow.ticks, 0);
  EXPECT_EQ(blackboard->get<Poses>("goal_poses"), original);
}

TEST_F(WheelchairPlugins, GatesRealControlBranchActivation)
{
  engine.registerPlugins({"finenav_navigator/lib/finenav_navigator"});
  ASSERT_TRUE(branches.addBranch("static", {"static_stage"}));
  ASSERT_TRUE(branches.addBranch("follow", {"follow_stage"}));
  master.manageLayer("static_stage");
  master.manageLayer("follow_stage");
  auto tree = makeTree(R"(
    <ReactiveFallback>
      <FollowTargetWithGate>
        <ExecuteControlBranch branch="follow"/>
      </FollowTargetWithGate>
      <ExecuteControlBranch branch="static"/>
    </ReactiveFallback>)");

  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_TRUE(pipeline.isActive("static"));
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_TRUE(pipeline.isActive("static"));
  publishTarget(2.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_TRUE(pipeline.isActive("follow"));
  publishTarget(8.0);
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_TRUE(pipeline.isActive("static"));
  tree.haltTree();
  EXPECT_TRUE(pipeline.activeStages().empty());
}

}  // namespace
