// BehaviorTree.CPP 4 mission runner: detect -> navigate -> creep into reach -> pick -> place -> stow.
// Skills are std_srvs/Trigger services served by pick_cube.py (mode:=serve);
// navigation uses the Nav2 navigate_to_pose and drive_on_heading actions.
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace
{
rclcpp::Node::SharedPtr g_node;

using TriggerSrv = std_srvs::srv::Trigger;
using NavAction = nav2_msgs::action::NavigateToPose;
using DriveAction = nav2_msgs::action::DriveOnHeading;
using BackAction = nav2_msgs::action::BackUp;

// Send an action goal and block until it finishes. Returns true only on SUCCEEDED.
template<typename ActionT>
bool send_and_wait(
  const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
  const typename ActionT::Goal & goal, double timeout_s, const std::string & label)
{
  if (!client->wait_for_action_server(5s)) {
    RCLCPP_ERROR(g_node->get_logger(), "[%s] action server not available", label.c_str());
    return false;
  }
  auto goal_future = client->async_send_goal(goal);
  if (goal_future.wait_for(10s) != std::future_status::ready) {
    RCLCPP_ERROR(g_node->get_logger(), "[%s] no answer to the goal request", label.c_str());
    return false;
  }
  auto handle = goal_future.get();
  if (!handle) {
    RCLCPP_ERROR(g_node->get_logger(), "[%s] goal was rejected", label.c_str());
    return false;
  }
  auto result_future = client->async_get_result(handle);
  if (result_future.wait_for(std::chrono::duration<double>(timeout_s)) !=
    std::future_status::ready)
  {
    RCLCPP_ERROR(g_node->get_logger(), "[%s] timed out, cancelling", label.c_str());
    client->async_cancel_goal(handle);
    return false;
  }
  const bool ok = result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
  if (!ok) {
    RCLCPP_WARN(g_node->get_logger(), "[%s] goal did not succeed", label.c_str());
  }
  return ok;
}

// Calls a std_srvs/Trigger service; SUCCESS when response.success is true.
class CallSkill : public BT::SyncActionNode
{
public:
  CallSkill(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("service", "Trigger service to call"),
      BT::InputPort<double>("timeout", 120.0, "seconds to wait for the result")};
  }

  BT::NodeStatus tick() override
  {
    std::string service;
    if (!getInput("service", service)) {
      throw BT::RuntimeError("CallSkill: missing required input [service]");
    }
    double timeout = 120.0;
    getInput("timeout", timeout);

    auto it = clients_.find(service);
    if (it == clients_.end()) {
      it = clients_.emplace(service, g_node->create_client<TriggerSrv>(service)).first;
    }
    auto client = it->second;
    if (!client->wait_for_service(5s)) {
      RCLCPP_ERROR(g_node->get_logger(), "service %s is not available", service.c_str());
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_INFO(g_node->get_logger(), "calling %s", service.c_str());
    auto pending = client->async_send_request(std::make_shared<TriggerSrv::Request>());
    if (pending.future.wait_for(std::chrono::duration<double>(timeout)) !=
      std::future_status::ready)
    {
      RCLCPP_ERROR(g_node->get_logger(), "%s timed out after %.0f s", service.c_str(), timeout);
      client->remove_pending_request(pending.request_id);
      return BT::NodeStatus::FAILURE;
    }
    auto response = pending.future.get();
    if (response->success) {
      RCLCPP_INFO(g_node->get_logger(), "%s -> success", service.c_str());
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(g_node->get_logger(), "%s -> failed: %s", service.c_str(),
      response->message.c_str());
    return BT::NodeStatus::FAILURE;
  }

private:
  std::unordered_map<std::string, rclcpp::Client<TriggerSrv>::SharedPtr> clients_;
};

// Drives to a pose with Nav2.
class NavigateNode : public BT::SyncActionNode
{
public:
  NavigateNode(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config)
  {
    client_ = rclcpp_action::create_client<NavAction>(g_node, "navigate_to_pose");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("x", "goal x"),
      BT::InputPort<double>("y", "goal y"),
      BT::InputPort<double>("yaw", 0.0, "goal heading in radians"),
      BT::InputPort<std::string>("frame", "map", "frame of the goal"),
      BT::InputPort<double>("timeout", 180.0, "seconds")};
  }

  BT::NodeStatus tick() override
  {
    double x = 0.0, y = 0.0, yaw = 0.0, timeout = 180.0;
    std::string frame = "map";
    if (!getInput("x", x) || !getInput("y", y)) {
      throw BT::RuntimeError("NavigateToPose: inputs [x] and [y] are required");
    }
    getInput("yaw", yaw);
    getInput("frame", frame);
    getInput("timeout", timeout);

    NavAction::Goal goal;
    goal.pose.header.frame_id = frame;
    goal.pose.header.stamp = g_node->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    RCLCPP_INFO(g_node->get_logger(), "navigating to (%.2f, %.2f, yaw %.2f) in %s",
      x, y, yaw, frame.c_str());
    return send_and_wait<NavAction>(client_, goal, timeout, name()) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp_action::Client<NavAction>::SharedPtr client_;
};

// Straight-line move with Nav2's drive_on_heading behavior.
class DriveNode : public BT::SyncActionNode
{
public:
  DriveNode(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config)
  {
    client_ = rclcpp_action::create_client<DriveAction>(g_node, "drive_on_heading");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("distance", 0.1, "metres, negative drives backwards"),
      BT::InputPort<double>("speed", 0.1, "m/s"),
      BT::InputPort<double>("allowance", 15.0, "seconds")};
  }

  BT::NodeStatus tick() override
  {
    double distance = 0.1, speed = 0.1, allowance = 15.0;
    getInput("distance", distance);
    getInput("speed", speed);
    getInput("allowance", allowance);

    DriveAction::Goal goal;
    goal.target.x = distance;
    goal.target.y = 0.0;
    goal.target.z = 0.0;
    goal.speed = static_cast<float>(speed);
    goal.time_allowance.sec = static_cast<int32_t>(allowance);
    goal.time_allowance.nanosec = 0;

    RCLCPP_INFO(g_node->get_logger(), "driving %.2f m at %.2f m/s", distance, speed);
    return send_and_wait<DriveAction>(client_, goal, allowance + 10.0, name()) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp_action::Client<DriveAction>::SharedPtr client_;
};
// Straight reverse with Nav2's backup behavior.
// (drive_on_heading ignores the sign of the distance and always drives forward.)
class BackUpNode : public BT::SyncActionNode
{
public:
  BackUpNode(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config)
  {
    client_ = rclcpp_action::create_client<BackAction>(g_node, "backup");
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("distance", 0.3, "metres to reverse, give a positive number"),
      BT::InputPort<double>("speed", 0.1, "m/s"),
      BT::InputPort<double>("allowance", 20.0, "seconds")};
  }

  BT::NodeStatus tick() override
  {
    double distance = 0.3, speed = 0.1, allowance = 20.0;
    getInput("distance", distance);
    getInput("speed", speed);
    getInput("allowance", allowance);

    BackAction::Goal goal;
    goal.target.x = std::fabs(distance);
    goal.target.y = 0.0;
    goal.target.z = 0.0;
    goal.speed = static_cast<float>(std::fabs(speed));
    goal.time_allowance.sec = static_cast<int32_t>(allowance);
    goal.time_allowance.nanosec = 0;

    RCLCPP_INFO(g_node->get_logger(), "backing up %.2f m at %.2f m/s", std::fabs(distance),
      std::fabs(speed));
    return send_and_wait<BackAction>(client_, goal, allowance + 10.0, name()) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp_action::Client<BackAction>::SharedPtr client_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("bt_runner");

  const std::string default_tree =
    ament_index_cpp::get_package_share_directory("mobile_manip_bt") +
    "/trees/fetch_and_place.xml";
  const std::string tree_file = g_node->declare_parameter<std::string>("tree_file", default_tree);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(g_node);
  std::thread spinner([&executor]() {executor.spin();});

  int exit_code = 0;
  try {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<CallSkill>("CallSkill");
    factory.registerNodeType<NavigateNode>("NavigateToPose");
    factory.registerNodeType<DriveNode>("DriveOnHeading");
    factory.registerNodeType<BackUpNode>("BackUp");

    auto tree = factory.createTreeFromFile(tree_file);
    BT::StdCoutLogger logger(tree);
    RCLCPP_INFO(g_node->get_logger(), "running tree %s", tree_file.c_str());

    const auto status = tree.tickWhileRunning();
    const bool ok = status == BT::NodeStatus::SUCCESS;
    RCLCPP_INFO(g_node->get_logger(), "mission %s", ok ? "SUCCESS" : "FAILURE");
    exit_code = ok ? 0 : 1;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(g_node->get_logger(), "bt_runner error: %s", e.what());
    exit_code = 2;
  }

  executor.cancel();
  spinner.join();
  executor.remove_node(g_node);
  g_node.reset();
  rclcpp::shutdown();
  return exit_code;
}
