#pragma once

#include <string>

#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

class GraphPlanner
{
 public:
  explicit GraphPlanner(TopologyMap topology);

  PlannedPath plan(const std::string & start_node, const std::string & target_node) const;

 private:
  TopologyMap topology_;
};

}  // namespace unitree_topo_nav
