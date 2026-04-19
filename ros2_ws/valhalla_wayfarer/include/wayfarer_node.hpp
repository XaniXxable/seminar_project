#pragma once

#ifndef WAYFARER_NODE_HPP
#define WAYFARER_NODE_HPP

#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "ros2_valhalla_msg/action/compute_route.hpp"
#include "ros2_valhalla_msg/action/compute_trace_attributes.hpp"

#include "ros2_valhalla_msg/msg/route_result.hpp"
#include "ros2_valhalla_msg/msg/trace_result.hpp"

#include "thread_pool.hpp"
#include "http_client.hpp"

namespace valhalla_wayfarer
{
  using ComputeRoute = ros2_valhalla_msg::action::ComputeRoute;
  using ComputeTraceAttributes = ros2_valhalla_msg::action::ComputeTraceAttributes;
  using GoalHandleRoute = rclcpp_action::ServerGoalHandle<ComputeRoute>;
  using GoalHandleTrace = rclcpp_action::ServerGoalHandle<ComputeTraceAttributes>;

  class WayfarerNode : public rclcpp::Node
  {
  public:
    WayfarerNode();
    ~WayfarerNode() override = default;

  private:
    std::string valhalla_base_url_;
    std::string valhalla_route_path_;
    std::string valhalla_trace_attributes_path_;
    int valhalla_timeout_ms_;
    int polyline_precision_;
    std::vector<std::string> attribute_enabled_groups_;
    
    rclcpp_action::Server<ComputeRoute>::SharedPtr route_server_;
    rclcpp_action::Server<ComputeTraceAttributes>::SharedPtr trace_server_;
    
    rclcpp::Publisher<ros2_valhalla_msg::msg::RouteResult>::SharedPtr route_pub_;
    rclcpp::Publisher<ros2_valhalla_msg::msg::TraceResult>::SharedPtr trace_pub_;
    
    ThreadPool thread_pool_;
    HttpClient http_client_;

    rclcpp_action::GoalResponse on_route_goal(
        const rclcpp_action::GoalUUID &uuid,
        std::shared_ptr<const ComputeRoute::Goal> goal);
    rclcpp_action::CancelResponse on_route_cancel(
        const std::shared_ptr<GoalHandleRoute> goal_handle);
    
    rclcpp_action::GoalResponse on_trace_goal(
      const rclcpp_action::GoalUUID &uuid,
      std::shared_ptr<const ComputeTraceAttributes::Goal> goal);
      rclcpp_action::CancelResponse on_trace_cancel(
        const std::shared_ptr<GoalHandleTrace> goal_handle);
        
    void on_route_accepted(const std::shared_ptr<GoalHandleRoute> goal_handle);
    void on_trace_accepted(const std::shared_ptr<GoalHandleTrace> goal_handle);
    void exec_route(const std::shared_ptr<GoalHandleRoute> goal_handle);
    void exec_trace(const std::shared_ptr<GoalHandleTrace> goal_handle);

    void declare_node_parameters();
    void set_node_parameters();

    std::string construct_request_route_data(const std::shared_ptr<const ComputeRoute::Goal>& goal);
    std::string construct_request_trace_data(const std::shared_ptr<const ComputeTraceAttributes::Goal>& goal);
    void parse_route_response(const std::string &response, const std::shared_ptr<ComputeRoute::Result> &result);
    void parse_response(const std::string &response, const std::shared_ptr<ComputeTraceAttributes::Result> &result, const uint64_t attr_bitmask);
    std::vector<std::string> trim_edge_prefix(const std::vector<std::string> &attributes);
  };
} // namespace valhalla_wayfarer

#endif // WAYFARER_NODE_HPP