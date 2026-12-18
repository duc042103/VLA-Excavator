#pragma once

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

namespace rds_hardware
{
using Names = std::vector<std::string>;
using Values = std::vector<double>;

// Validate the entire sample before modifying any ros2_control state handles.
inline bool bind_state(const Names &required, const Names &names, const Values &positions,
                       const Values &velocities, Values &q, Values &dq)
{
  if (positions.size() != names.size() || velocities.size() != names.size() ||
      q.size() != required.size() || dq.size() != required.size() ||
      std::set<std::string>(names.begin(), names.end()).size() != names.size()) return false;
  std::vector<size_t> indices;
  for (const auto &name : required) {
    auto it = std::find(names.begin(), names.end(), name);
    if (it == names.end()) return false;
    size_t idx = it - names.begin();
    if (!std::isfinite(positions[idx]) || !std::isfinite(velocities[idx])) return false;
    indices.push_back(idx);
  }
  for (size_t i = 0; i < required.size(); ++i) {
    q[i] = positions[indices[i]];
    dq[i] = velocities[indices[i]];
  }
  return true;
}
}  // namespace rds_hardware
