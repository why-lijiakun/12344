#pragma once

#include <cstddef>
#include <string>

#include "unitree_topo_nav/topology_types.hpp"

namespace unitree_topo_nav
{

struct NearestNodeResult
{
  bool found{false};
  std::string node_name;
  double distance{0.0};
};

struct NearestEdgeResult
{
  bool found{false};
  std::string edge_name;
  std::string start_node;
  std::string end_node;
  Pose2D projection;
  double projection_ratio{0.0};
  double distance{0.0};
  std::size_t edge_index{0U};
};

struct ProjectedStartGraph
{
  bool valid{false};
  TopologyMap topology;
  std::string start_node;
  bool temporary_start_node{false};
  std::string message;
};

struct RouteAwareStartPlan
{
  bool success{false};
  NearestEdgeResult nearest_edge;
  NearestEdgeResult selected_edge;
  ProjectedStartGraph projected_start;
  PlannedPath path;
  std::size_t candidate_count{0U};
  std::size_t reachable_candidate_count{0U};
  double selection_cost{0.0};
  double heading_error{0.0};
  std::string message;
};

struct WaypointSpacingResult
{
  bool valid{true};
  std::string nearest_node;
  double distance{0.0};
  double min_distance{1.0};
};

NearestNodeResult findNearestNode(const TopologyMap & topology, const Pose2D & pose);

NearestEdgeResult findNearestEdge(const TopologyMap & topology, const Pose2D & pose);

bool isStartEdgeDistanceAllowed(const NearestEdgeResult & nearest, double max_start_edge_distance);

ProjectedStartGraph buildProjectedStartGraph(
  const TopologyMap & topology,
  const NearestEdgeResult & nearest);

RouteAwareStartPlan selectRouteAwareStartPlan(
  const TopologyMap & topology,
  const Pose2D & current_pose,
  const std::string & target_node,
  double max_start_edge_distance,
  double max_vx,
  double max_wz);

WaypointSpacingResult validateWaypointSpacing(
  const TopologyMap & topology,
  const Pose2D & candidate,
  double min_waypoint_distance);

}  // namespace unitree_topo_nav
