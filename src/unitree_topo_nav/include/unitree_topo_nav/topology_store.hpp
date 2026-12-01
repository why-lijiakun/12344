#pragma once

#include <filesystem>

#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

class TopologyStore
{
 public:
  TopologyMap load(const std::filesystem::path & path) const;
};

double euclideanDistance(const TopologyNode & a, const TopologyNode & b);

}  // namespace unitree_topo_nav
