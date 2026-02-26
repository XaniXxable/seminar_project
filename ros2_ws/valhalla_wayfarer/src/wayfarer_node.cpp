#include "valhalla_wayfarer/wayfarer_node.hpp"

namespace valhalla_wayfarer
{
WayfarerNode::WayfarerNode()
: rclcpp::Node("valhalla_wayfarer")
{
  route_pub_ = this->create_publisher<ros2_valhalla_msg::msg::RouteResult>("/valhalla/route", 10);
  trace_pub_ = this->create_publisher<ros2_valhalla_msg::msg::TraceResult>("/valhalla/trace_attributes", 10);

  route_server_ = rclcpp_action::create_server<ComputeRoute>(
    this,
    "/valhalla/compute_route",
    std::bind(&WayfarerNode::on_route_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&WayfarerNode::on_route_cancel, this, std::placeholders::_1),
    std::bind(&WayfarerNode::on_route_accepted, this, std::placeholders::_1)
  );

  trace_server_ = rclcpp_action::create_server<ComputeTraceAttributes>(
    this,
    "/valhalla/compute_trace_attributes",
    std::bind(&WayfarerNode::on_trace_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&WayfarerNode::on_trace_cancel, this, std::placeholders::_1),
    std::bind(&WayfarerNode::on_trace_accepted, this, std::placeholders::_1)
  );
}

rclcpp_action::GoalResponse WayfarerNode::on_route_goal(
  const rclcpp_action::GoalUUID&, std::shared_ptr<const ComputeRoute::Goal>)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse WayfarerNode::on_route_cancel(
  const std::shared_ptr<GoalHandleRoute>)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void WayfarerNode::on_route_accepted(const std::shared_ptr<GoalHandleRoute> gh)
{
  std::thread{std::bind(&WayfarerNode::exec_route, this, gh)}.detach();
}

rclcpp_action::GoalResponse WayfarerNode::on_trace_goal(
  const rclcpp_action::GoalUUID&, std::shared_ptr<const ComputeTraceAttributes::Goal>)
{
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse WayfarerNode::on_trace_cancel(
  const std::shared_ptr<GoalHandleTrace>)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void WayfarerNode::on_trace_accepted(const std::shared_ptr<GoalHandleTrace> gh)
{
  std::thread{std::bind(&WayfarerNode::exec_trace, this, gh)}.detach();
}

void WayfarerNode::exec_route(const std::shared_ptr<GoalHandleRoute>)
{
  // TODO
}

void WayfarerNode::exec_trace(const std::shared_ptr<GoalHandleTrace>)
{
  // TODO
}
}  // namespace valhalla_wayfarer