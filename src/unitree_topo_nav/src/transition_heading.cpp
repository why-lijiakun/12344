#include "unitree_topo_nav/transition_heading.hpp"

#include <cmath>

namespace unitree_topo_nav
{

std::optional<double> headingToNextNode(
  const TopologyNode & intermediate,
  const TopologyNode & next)
{
  constexpr double kEpsilon = 1e-9;
  const double dx = next.pose.x - intermediate.pose.x;
  const double dy = next.pose.y - intermediate.pose.y;
  if (std::hypot(dx, dy) <= kEpsilon) {
    return std::nullopt;
  }
  return std::atan2(dy, dx);
}

}  // namespace unitree_topo_nav
