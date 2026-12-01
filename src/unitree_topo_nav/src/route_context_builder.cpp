#include "unitree_topo_nav/route_context_builder.hpp"

#include <cmath>
#include <stdexcept>

#include "unitree_topo_nav/transition_heading.hpp"

namespace unitree_topo_nav
{
namespace
{

bool finitePose(const Pose2D & pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

geometry_msgs::msg::Pose2D toPoseMsg(const Pose2D & pose)
{
  geometry_msgs::msg::Pose2D msg;
  msg.x = pose.x;
  msg.y = pose.y;
  msg.theta = pose.yaw;
  return msg;
}

}  // namespace

RouteContextBuilder::RouteContextBuilder(RouteContextBuilderConfig config)
: config_(config)
{
}

unitree_navigation_msgs::msg::RouteContext RouteContextBuilder::buildFollowEdge(
  std::uint64_t route_id,
  std::uint32_t segment_index,
  const TopologyNode & segment_start,
  const TopologyNode & segment_target,
  const std::optional<TopologyNode> & next_node,
  bool final_segment) const
{
  if (route_id == 0U || segment_index == 0U) {
    throw std::invalid_argument("route_id and segment_index must be non-zero");
  }
  if (!std::isfinite(config_.corridor_half_width) || config_.corridor_half_width <= 0.0 ||
    !std::isfinite(config_.absolute_max_deviation) || config_.absolute_max_deviation <= 0.0)
  {
    throw std::invalid_argument("route context corridor and deviation must be positive");
  }
  if (!finitePose(segment_start.pose) || !finitePose(segment_target.pose) ||
    (next_node && !finitePose(next_node->pose)))
  {
    throw std::invalid_argument("route context segment poses must be finite");
  }

  auto local_goal = segment_target.pose;
  if (!final_segment && next_node) {
    const auto transit_heading = headingToNextNode(segment_target, *next_node);
    if (transit_heading) {
      local_goal.yaw = *transit_heading;
    }
  }

  unitree_navigation_msgs::msg::RouteContext msg;
  msg.route_id = route_id;
  msg.segment_index = segment_index;
  msg.navigation_mode = unitree_navigation_msgs::msg::RouteContext::FOLLOW_TOPO_EDGE;
  msg.segment_start = toPoseMsg(segment_start.pose);
  msg.segment_target = toPoseMsg(segment_target.pose);
  msg.local_goal = toPoseMsg(local_goal);
  msg.corridor_half_width = config_.corridor_half_width;
  msg.absolute_max_deviation = config_.absolute_max_deviation;
  msg.final_segment = final_segment;
  return msg;
}

}  // namespace unitree_topo_nav
