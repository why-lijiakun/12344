#pragma once

#include <optional>

#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

// 计算中间节点离开时朝向下一节点的方位；重合节点没有可用出边方位。
std::optional<double> headingToNextNode(
  const TopologyNode & intermediate,
  const TopologyNode & next);

}  // namespace unitree_topo_nav
