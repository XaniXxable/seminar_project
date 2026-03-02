cmake_minimum_required(VERSION 3.8)
project(ros2_valhalla_msg)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/Covariance2D.msg"
  "msg/PolylineWgs84Stamped.msg"
  "msg/RouteLeg.msg"
  "msg/RouteManeuver.msg"
  "msg/RouteResult.msg"
  "msg/TraceAdmin.msg"
  "msg/TraceEdge.msg"
  "msg/TraceInputPoint.msg"
  "msg/TraceMatchedPoint.msg"
  "msg/TraceNode.msg"
  "msg/TraceResult.msg"
  "msg/TraceShapePoint.msg"
  "msg/Wgs84Point.msg"
  "msg/Wgs84PointStamped.msg"
  "msg/CostingOptions.msg"
  "msg/Surface.msg"
  "msg/RoadClass.msg"
  "msg/Travers.msg"
  "msg/Use.msg"
  "msg/Attributes.msg"
  "msg/Filter.msg"
  "msg/ShapeMatchOptions.msg"
  "msg/Action.msg"
)

set(action_files
  "action/ComputeRoute.action"
  "action/ComputeTraceAttributes.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${action_files}
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()