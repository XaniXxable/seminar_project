#include "valhalla_wayfarer/filters.hpp"

namespace valhalla_wayfarer
{
AttributeFilter::AttributeFilter(std::vector<std::string> enabled_groups)
: ordered_(std::move(enabled_groups))
{
  for (const auto& g : ordered_) enabled_.insert(g);
}

bool AttributeFilter::enabled(const std::string& group) const
{
  return enabled_.find(group) != enabled_.end();
}

std::vector<std::string> AttributeFilter::enabled_groups() const
{
  return ordered_;
}
}  // namespace valhalla_wayfarer