#include "wayfarer_node.hpp"
#include "msg/valhalla_edge.hpp"

#include <nlohmann/json.hpp>
#include "ros2_valhalla_msg/msg/trace_matched_point.hpp"
#include "ros2_valhalla_msg/msg/trace_edge.hpp"

using json = nlohmann::json;

namespace valhalla_wayfarer
{
  WayfarerNode::WayfarerNode()
      : rclcpp::Node("valhalla_wayfarer"), thread_pool_(5)
  {
    this->declare_node_parameters();
    this->set_node_parameters();

    rcutils_logging_set_logger_level(this->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);

    this->route_pub_ = this->create_publisher<ros2_valhalla_msg::msg::RouteResult>("/valhalla/route", 10);
    this->trace_pub_ = this->create_publisher<ros2_valhalla_msg::msg::TraceResult>("/valhalla/trace_attributes", 10);

    this->route_server_ = rclcpp_action::create_server<ComputeRoute>(
        this,
        "/valhalla/compute_route",
        std::bind(&WayfarerNode::on_route_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&WayfarerNode::on_route_cancel, this, std::placeholders::_1),
        std::bind(&WayfarerNode::on_route_accepted, this, std::placeholders::_1));

    this->trace_server_ = rclcpp_action::create_server<ComputeTraceAttributes>(
        this,
        "/valhalla/compute_trace_attributes",
        std::bind(&WayfarerNode::on_trace_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&WayfarerNode::on_trace_cancel, this, std::placeholders::_1),
        std::bind(&WayfarerNode::on_trace_accepted, this, std::placeholders::_1));
  }

  void WayfarerNode::declare_node_parameters()
  {
    this->valhalla_base_url_ = this->declare_parameter<std::string>("valhalla.base_url", "http://localhost:8002");
    this->valhalla_route_path_ = this->declare_parameter<std::string>("valhalla.route_path", "/route");
    this->valhalla_trace_attributes_path_ = this->declare_parameter<std::string>("valhalla.trace_attributes_path", "/trace_attributes");
    this->valhalla_timeout_ms_ = this->declare_parameter<int>("valhalla.timeout_ms", 3000);
    this->polyline_precision_ = this->declare_parameter<int>("polyline.precision", 6);
    this->attribute_enabled_groups_ = this->declare_parameter<std::vector<std::string>>("attributes.enabled_groups", std::vector<std::string>{});
  }

  void WayfarerNode::set_node_parameters()
  {
    this->get_parameter("valhalla.base_url", this->valhalla_base_url_);
    this->get_parameter("valhalla.route_path", this->valhalla_route_path_);
    this->get_parameter("valhalla.trace_attributes_path", this->valhalla_trace_attributes_path_);
    this->get_parameter("valhalla.timeout_ms", this->valhalla_timeout_ms_);

    this->get_parameter("polyline.precision", this->polyline_precision_);

    this->get_parameter("attributes.enabled_groups", this->attribute_enabled_groups_);

    RCLCPP_INFO(this->get_logger(), "Valhalla Base URL: %s", this->valhalla_base_url_.c_str());
    RCLCPP_INFO(this->get_logger(), "Valhalla Route Path: %s", this->valhalla_route_path_.c_str());
    RCLCPP_INFO(this->get_logger(), "Valhalla Trace Attributes Path: %s", this->valhalla_trace_attributes_path_.c_str());
    RCLCPP_INFO(this->get_logger(), "Valhalla Timeout (ms): %d", this->valhalla_timeout_ms_);

    RCLCPP_INFO(this->get_logger(), "Polyline Precision: %d", this->polyline_precision_);

    std::string enabled_groups_str;
    for (const auto &group : this->attribute_enabled_groups_)
    {
      enabled_groups_str += group + ", ";
    }
    RCLCPP_INFO(this->get_logger(), "Enabled Attribute Groups: %s", enabled_groups_str.c_str());
  }

  rclcpp_action::GoalResponse WayfarerNode::on_route_goal(
      const rclcpp_action::GoalUUID &, std::shared_ptr<const ComputeRoute::Goal> goal)
  {
    RCLCPP_INFO(this->get_logger(), "Received goal request with request_id: %s", goal->request_id.c_str());
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse WayfarerNode::on_route_cancel(
      const std::shared_ptr<GoalHandleRoute>)
  {
    RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  rclcpp_action::GoalResponse WayfarerNode::on_trace_goal(
      const rclcpp_action::GoalUUID &, std::shared_ptr<const ComputeTraceAttributes::Goal>)
  {
    RCLCPP_INFO(this->get_logger(), "Goal accepted, executing...");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse WayfarerNode::on_trace_cancel(
      const std::shared_ptr<GoalHandleTrace>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void WayfarerNode::on_route_accepted(const std::shared_ptr<GoalHandleRoute> goal_handle)
  {
    this->thread_pool_.enqueue([this, goal_handle]
                               { this->exec_route(goal_handle); });
  }

  void WayfarerNode::on_trace_accepted(const std::shared_ptr<GoalHandleTrace> goal_handle)
  {
    // TODO check if more than 1 shape is provided.
    this->thread_pool_.enqueue([this, goal_handle]
                               { this->exec_trace(goal_handle); });
  }

  void WayfarerNode::exec_route(const std::shared_ptr<GoalHandleRoute> goal_handle)
  {

    auto goal = goal_handle->get_goal();
    auto start = goal->start;

    std::string url = this->valhalla_base_url_ + this->valhalla_route_path_;
    std::string request_data = "";

    try
    {
      std::string response = this->http_client_.post(url, request_data);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(this->get_logger(), "HTTP request failed: %s", e.what());
    }
  }

  void WayfarerNode::exec_trace(const std::shared_ptr<GoalHandleTrace> goal_handle)
  {
    auto goal = goal_handle->get_goal();
    auto filter_attributes = goal->edge_filters.attributes;
    std::string request_id = goal->request_id;
    auto input = goal->shape;

    RCLCPP_INFO(this->get_logger(), "Executing trace for request_id: %s", request_id.c_str());

    auto request = this->construct_request_trace_data(goal);
    std::string url = this->valhalla_base_url_ + this->valhalla_trace_attributes_path_;

    try
    {
      std::string response = this->http_client_.post(url, request);
      RCLCPP_DEBUG(this->get_logger(), "Valhalla Response JSON: \n%s", response.c_str());

      auto result = std::make_shared<ComputeTraceAttributes::Result>();
      result->request_id = request_id;
      result->ok = true;
      result->status_message = "Trace attributes computed successfully";

      this->parse_response(response, result, filter_attributes);

      goal_handle->succeed(result);
      RCLCPP_INFO(this->get_logger(), "Trace goal succeeded for request_id: %s", request_id.c_str());
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(this->get_logger(), "HTTP request failed: %s", e.what());
      auto result = std::make_shared<ComputeTraceAttributes::Result>();
      result->request_id = request_id;
      result->ok = false;
      result->status_message = "Trace attributes computation failed";
      result->error_code = "HTTP_REQUEST_FAILED";
      goal_handle->abort(result);
    }
  }

  std::string WayfarerNode::construct_request_trace_data(const std::shared_ptr<const ComputeTraceAttributes::Goal> &goal)
  {
    json request;
    auto shape_points = goal->shape;
    auto costing = goal->costing.costing_option;
    auto shape_match = goal->shape_match.shape_match_option;
    auto filters = goal->edge_filters.attributes;
    auto include = goal->edge_filters.action.include;

    json shape = json::array();
    for (const auto &point : shape_points)
    {
      shape.push_back({{"lat", point.fix.point.lat},
                       {"lon", point.fix.point.lon}});
    }
    request["shape"] = shape;
    request["costing"] = valhalla_wayfarer::costing_option_to_string(costing);
    request["shape_match"] = valhalla_wayfarer::shape_match_option_to_string(shape_match);
    request["filters"] = json::object();
    request["filters"]["attributes"] = valhalla_wayfarer::bitmask_to_attribute_list(filters);
    request["filters"]["action"] = include ? "include" : "exclude";

    std::string request_str = request.dump(4);
    RCLCPP_DEBUG(this->get_logger(), "Valhalla Request JSON: \n%s", request_str.c_str());

    return request_str;
  }

  void WayfarerNode::parse_response(const std::string &response, const std::shared_ptr<ComputeTraceAttributes::Result> &result, const uint64_t attr_bitmask)
  {
    try
    {
      json resp_josn = json::parse(response);

      result->confidence_score = resp_josn["confidence_score"].get<double>();
      result->country = resp_josn["admins"][0]["country_text"].get<std::string>();
      result->state = resp_josn["admins"][0]["state_text"].get<std::string>();

      for (const auto &point : resp_josn["matched_points"])
      {
        ros2_valhalla_msg::msg::TraceMatchedPoint matched_point;
        matched_point.index = point.at("edge_index").get<uint32_t>();
        matched_point.matched.point.lat = point.at("lat").get<double>();
        matched_point.matched.point.lon = point.at("lon").get<double>();
        matched_point.distance_from_input_m = point["distance_from_trace_point"].get<double>();

        // TODO add calculations
        matched_point.is_valid = true;
        matched_point.confidence = 1.0;

        result->matched_points.push_back(matched_point);
      }

      if (!resp_josn.at("edges").empty())
      {
        RCLCPP_INFO(this->get_logger(), "Edges:");
      }

      auto attributes = bitmask_to_attribute_list(attr_bitmask);
      auto trimmed_attributes = this->trim_edge_prefix(attributes);
      // for (const auto &edge : resp_josn["edges"])
      // {
      //   ros2_valhalla_msg::msg::TraceEdge edge_info;
        // edge_info.edge_index = edge.at("id").get<uint32_t>();
        // edge_info.way_id = std::to_string(edge.at("way_id").get<int64_t>());
        // edge_info.road_name = edge.at("names").at(0).get<std::string>();
        // edge_info.road_class = valhalla_wayfarer::string_to_road_class(edge["road_class"].get<std::string>());
        // edge_info.length_m = edge.at("length").get<double>();
        // edge_info.speed_mps = edge.at("speed").get<double>();

        // result->edges.push_back(edge_info);
      // }
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(rclcpp::get_logger("valhalla_wayfarer"), "Failed to parse response: %s", e.what());
    }
  }

  std::vector<std::string> WayfarerNode::trim_edge_prefix(const std::vector<std::string> &attributes)
  {
    std::vector<std::string> trimmed;
    const std::string prefix = "edge.";
    for (const auto &attr : attributes)
    {
      if (attr.compare(0, prefix.size(), prefix) == 0)
      {
        trimmed.push_back(attr.substr(prefix.size()));
      }
      else
      {
        trimmed.push_back(attr);
      }
    }
    return trimmed;
  }

} // namespace valhalla_wayfarer