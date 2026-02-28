#pragma once

#include <string>
#include <vector>

namespace valhalla_wayfarer
{
struct HttpResponse
{
  int status_code{0};
  std::string body;
  std::string error;
};

struct RouteRequest
{
  double start_lat{0.0};
  double start_lon{0.0};
  double goal_lat{0.0};
  double goal_lon{0.0};
};

struct TraceRequestPoint
{
  double lat{0.0};
  double lon{0.0};
};

struct TraceRequest
{
  std::vector<TraceRequestPoint> points;
};
}  // namespace valhalla_wayfarer