#pragma once

#include <string>
#include <unordered_set>
#include <vector>

namespace valhalla_wayfarer
{
class AttributeFilter
{
public:
  // YAML-driven enabled groups (server capability)
  explicit AttributeFilter(std::vector<std::string> enabled_groups);

  bool enabled(const std::string& group) const;
  std::vector<std::string> enabled_groups() const;

private:
  std::unordered_set<std::string> enabled_;
  std::vector<std::string> ordered_;
};
}  // namespace valhalla_wayfarer