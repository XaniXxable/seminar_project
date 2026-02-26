#include "valhalla_wayfarer/valhalla_client.hpp"

#include <cpr/cpr.h>

namespace valhalla_wayfarer
{
ValhallaClient::ValhallaClient(Config cfg) : cfg_(std::move(cfg)) {}

HttpResponse ValhallaClient::post_route(const nlohmann::json& request_json) const
{
  return post_json_(cfg_.base_url + cfg_.route_path, request_json);
}

HttpResponse ValhallaClient::post_trace_attributes(const nlohmann::json& request_json) const
{
  return post_json_(cfg_.base_url + cfg_.trace_attributes_path, request_json);
}

HttpResponse ValhallaClient::post_json_(const std::string& url, const nlohmann::json& request_json) const
{
  // TODO: implement retry/backoff if you want
  HttpResponse out;

  auto r = cpr::Post(
    cpr::Url{url},
    cpr::Header{{"Content-Type", "application/json"}},
    cpr::Body{request_json.dump()},
    cpr::Timeout{cfg_.timeout_ms}
  );

  out.status_code = static_cast<int>(r.status_code);
  out.body = r.text;
  if (r.error) {
    out.error = r.error.message;
  }
  return out;
}
}  // namespace valhalla_wayfarer