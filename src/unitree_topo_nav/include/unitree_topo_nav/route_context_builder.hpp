#pragma once

#include <cstdint>
#include <optional>

#include "unitree_navigation_msgs/msg/route_context.hpp"
#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

struct RouteContextBuilderConfig
{
  double corridor_half_width{1.0};
  double absolute_max_deviation{2.0};
};

class RouteContextBuilder
{
public:
  explicit RouteContextBuilder(RouteContextBuilderConfig config);

  unitree_navigation_msgs::msg::RouteContext buildFollowEdge(
    std::uint64_t route_id,
    std::uint32_t segment_index,
    const TopologyNode & segment_start,
    const TopologyNode & segment_target,
    const std::optional<TopologyNode> & next_node,
    bool final_segment) const;

private:
  RouteContextBuilderConfig config_;
};

}  // namespace unitree_topo_nav
