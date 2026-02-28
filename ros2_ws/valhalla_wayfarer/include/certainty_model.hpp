#pragma once

#include <cstdint>

namespace valhalla_wayfarer
{
class CertaintyModel
{
public:
  struct Config
  {
    // TODO: add parameters from YAML
  };

  explicit CertaintyModel(Config cfg);

  // TODO: replace signature
  double compute_confidence(double distance_from_input_m, bool is_valid) const;

private:
  Config cfg_;
};
}  // namespace valhalla_wayfarer