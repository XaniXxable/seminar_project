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
    std::string response = "";
    try
    {
      response = this->http_client_.post(url, request);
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
    RCLCPP_DEBUG(this->get_logger(), "Valhalla Response JSON: \n%s", response.c_str());
    try
    {
      auto result = std::make_shared<ComputeTraceAttributes::Result>();
      result->request_id = request_id;
      result->ok = true;
      result->status_message = "Trace attributes computed successfully";

      this->parse_response(response, result, filter_attributes);

      goal_handle->succeed(result);
      RCLCPP_INFO(this->get_logger(), "Trace goal succeeded for request_id: %s", request_id.c_str());
    }
    catch (const json::parse_error &e)
    {
      auto result = std::make_shared<ComputeTraceAttributes::Result>();
      auto error_msg = "JSON error: " + std::string(e.what());
      RCLCPP_ERROR(this->get_logger(), "%s", error_msg.c_str());
      result->request_id = request_id;
      result->ok = false;
      result->status_message = error_msg;
      result->error_code = "JSON parser error";
      goal_handle->abort(result);
    }
    catch (const std::invalid_argument &e)
    {
      auto result = std::make_shared<ComputeTraceAttributes::Result>();
      auto error_msg = "Failed to process edge: " + std::string(e.what());
      RCLCPP_ERROR(this->get_logger(), "%s", error_msg.c_str());
      result->request_id = request_id;
      result->ok = false;
      result->status_message = error_msg;
      result->error_code = "Invalid Argument";
      goal_handle->abort(result);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Unknown error occured: %s", e.what());
      auto result = std::make_shared<ComputeTraceAttributes::Result>();
      result->request_id = request_id;
      result->ok = false;
      result->status_message = "Unknown error: " + std::string(e.what());
      result->error_code = "Unknown";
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
    uint64_t way_id = -1;
    uint64_t valhalla_id = -1;
    uint64_t length = -1;
    uint64_t source_perc_along = -1;
    std::string road_class = "unknown";
    std::string traversability = "unknown";
    bool drive_on_right = false;
    std::string surface = "unknown";
    uint64_t speed = -1;
    bool roundabout = false;
    bool tunnel = false;
    bool bridge = false;
    bool forward = false;
    std::string use = "unknown";

    json resp_josn = json::parse(response);
    RCLCPP_DEBUG(this->get_logger(), "Raw Response: \n%s", response.c_str());

    for (auto &edge : resp_josn.at("edges"))
    {
      way_id = edge.value("way_id", -1);
      valhalla_id = edge.value("id", -1);
      length = edge.value("length", -1);
      source_perc_along = edge.value("source_percent_along", -1);
      road_class = edge.value("road_class", "unknown");
      traversability = edge.value("traversability", "unknown");
      drive_on_right = edge.value("drive_on_right", false);
      surface = edge.value("surface", "unknown");
      speed = edge.value("speed", -1);
      roundabout = edge.value("roundabout", false);
      bridge = edge.value("bridge", false);
      tunnel = edge.value("tunnel", false);
      forward = edge.value("forward", false);
      use = edge.value("use", "unknown");
    }

    ros2_valhalla_msg::msg::TraceEdge edge;
    edge.way_id = way_id;
    edge.valhalla_id = valhalla_id;
    edge.length_m = length;
    edge.distance_from_start_node = length * source_perc_along;
    edge.road_class = valhalla_wayfarer::string_to_road_class(road_class);
    edge.travers = valhalla_wayfarer::string_to_travers(traversability);
    edge.surface = valhalla_wayfarer::string_to_surface(surface);
    edge.use = valhalla_wayfarer::string_to_use(use);
    edge.drive_on_right = drive_on_right;
    edge.speed_m = speed;
    edge.roundabout = roundabout;
    edge.bridge = bridge;
    edge.tunnel = tunnel;
    edge.forward = forward;

    result->edges.emplace_back(edge);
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