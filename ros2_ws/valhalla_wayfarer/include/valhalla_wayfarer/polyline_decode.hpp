#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace valhalla_wayfarer
{
struct LatLon
{
  double lat;
  double lon;
};

std::vector<LatLon> decode_polyline(const std::string& polyline_str, uint8_t precision);
}  // namespace valhalla_wayfarer