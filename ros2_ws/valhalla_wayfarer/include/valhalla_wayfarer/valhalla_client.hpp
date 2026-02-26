#pragma once

#include <string>
#include <nlohmann/json.hpp>
#include "valhalla_wayfarer/types.hpp"

namespace valhalla_wayfarer
{
class ValhallaClient
{
public:
  struct Config
  {
    std::string base_url;
    std::string route_path{"/route"};
    std::string trace_attributes_path{"/trace_attributes"};
    int timeout_ms{3000};
  };

  explicit ValhallaClient(Config cfg);

  HttpResponse post_route(const nlohmann::json& request_json) const;
  HttpResponse post_trace_attributes(const nlohmann::json& request_json) const;

private:
  HttpResponse post_json_(const std::string& url, const nlohmann::json& request_json) const;

  Config cfg_;
};
}  // namespace valhalla_wayfarer