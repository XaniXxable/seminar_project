#pragma once

#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "ros2_valhalla_msg/action/compute_route.hpp"
#include "ros2_valhalla_msg/action/compute_trace_attributes.hpp"

#include "ros2_valhalla_msg/msg/route_result.hpp"
#include "ros2_valhalla_msg/msg/trace_result.hpp"

namespace valhalla_wayfarer
{
class WayfarerNode : public rclcpp::Node
{
public:
  WayfarerNode();
  ~WayfarerNode() override = default;

private:
  using ComputeRoute = ros2_valhalla_msg::action::ComputeRoute;
  using ComputeTraceAttributes = ros2_valhalla_msg::action::ComputeTraceAttributes;

  using GoalHandleRoute = rclcpp_action::ServerGoalHandle<ComputeRoute>;
  using GoalHandleTrace = rclcpp_action::ServerGoalHandle<ComputeTraceAttributes>;

  rclcpp_action::Server<ComputeRoute>::SharedPtr route_server_;
  rclcpp_action::Server<ComputeTraceAttributes>::SharedPtr trace_server_;

  rclcpp::Publisher<ros2_valhalla_msg::msg::RouteResult>::SharedPtr route_pub_;
  rclcpp::Publisher<ros2_valhalla_msg::msg::TraceResult>::SharedPtr trace_pub_;

  rclcpp_action::GoalResponse on_route_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const ComputeRoute::Goal> goal);

  rclcpp_action::CancelResponse on_route_cancel(
    const std::shared_ptr<GoalHandleRoute> goal_handle);

  void on_route_accepted(const std::shared_ptr<GoalHandleRoute> goal_handle);

  rclcpp_action::GoalResponse on_trace_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const ComputeTraceAttributes::Goal> goal);

  rclcpp_action::CancelResponse on_trace_cancel(
    const std::shared_ptr<GoalHandleTrace> goal_handle);

  void on_trace_accepted(const std::shared_ptr<GoalHandleTrace> goal_handle);

  void exec_route(const std::shared_ptr<GoalHandleRoute> goal_handle);
  void exec_trace(const std::shared_ptr<GoalHandleTrace> goal_handle);
};
}  // namespace valhalla_wayfarer