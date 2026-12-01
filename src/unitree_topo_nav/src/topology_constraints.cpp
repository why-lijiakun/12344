#include "unitree_topo_nav/topology_constraints.hpp"

#include "unitree_topo_nav/graph_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace unitree_topo_nav
{

namespace
{

double distance3d(const Pose2D & a, const Pose2D & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double normalizeAngle(double angle)
{
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

using NodeLookup = std::unordered_map<std::string, const TopologyNode *>;

NodeLookup makeNodeLookup(const TopologyMap & topology)
{
  NodeLookup nodes_by_name;
  for (const auto & node : topology.nodes) {
    nodes_by_name[node.name] = &node;
  }
  return nodes_by_name;
}

std::optional<NearestEdgeResult> projectPoseOntoEdge(
  const TopologyEdge & edge,
  std::size_t edge_index,
  const NodeLookup & nodes_by_name,
  const Pose2D & pose)
{
  const auto start_it = nodes_by_name.find(edge.start_node);
  const auto end_it = nodes_by_name.find(edge.end_node);
  if (start_it == nodes_by_name.end() || end_it == nodes_by_name.end()) {
    return std::nullopt;
  }

  const auto & start = start_it->second->pose;
  const auto & end = end_it->second->pose;
  const double edge_x = end.x - start.x;
  const double edge_y = end.y - start.y;
  const double edge_z = end.z - start.z;
  const double length_squared =
    edge_x * edge_x + edge_y * edge_y + edge_z * edge_z;

  double projection_ratio = 0.0;
  if (length_squared > std::numeric_limits<double>::epsilon()) {
    projection_ratio = std::clamp(
      ((pose.x - start.x) * edge_x +
      (pose.y - start.y) * edge_y +
      (pose.z - start.z) * edge_z) / length_squared,
      0.0, 1.0);
  }

  NearestEdgeResult result;
  result.found = true;
  result.edge_name = edge.name;
  result.start_node = edge.start_node;
  result.end_node = edge.end_node;
  result.projection.x = start.x + projection_ratio * edge_x;
  result.projection.y = start.y + projection_ratio * edge_y;
  result.projection.z = start.z + projection_ratio * edge_z;
  result.projection_ratio = projection_ratio;
  result.distance = distance3d(pose, result.projection);
  result.edge_index = edge_index;
  return result;
}

const TopologyNode * findNodeInTopology(
  const TopologyMap & topology,
  const std::string & name)
{
  const auto it = std::find_if(
    topology.nodes.begin(), topology.nodes.end(),
    [&](const TopologyNode & node) {return node.name == name;});
  return it == topology.nodes.end() ? nullptr : &(*it);
}

double candidateHeadingError(
  const Pose2D & current_pose,
  const NearestEdgeResult & edge,
  const ProjectedStartGraph & projected_start,
  const PlannedPath & path,
  const std::string & target_node)
{
  const TopologyNode * route_target = nullptr;
  if (path.node_names.size() > 1U) {
    route_target = findNodeInTopology(projected_start.topology, path.node_names[1U]);
  } else {
    route_target = findNodeInTopology(projected_start.topology, target_node);
  }
  if (route_target == nullptr) {
    return std::numeric_limits<double>::infinity();
  }

  const double route_dx = route_target->pose.x - edge.projection.x;
  const double route_dy = route_target->pose.y - edge.projection.y;
  const double route_heading = std::hypot(route_dx, route_dy) > 1e-9 ?
    std::atan2(route_dy, route_dx) : route_target->pose.yaw;

  const double entry_dx = edge.projection.x - current_pose.x;
  const double entry_dy = edge.projection.y - current_pose.y;
  const double entry_heading = std::hypot(entry_dx, entry_dy) > 1e-9 ?
    std::atan2(entry_dy, entry_dx) : route_heading;
  return std::fabs(normalizeAngle(entry_heading - current_pose.yaw)) +
         std::fabs(normalizeAngle(route_heading - entry_heading));
}

}  // namespace

NearestNodeResult findNearestNode(const TopologyMap & topology, const Pose2D & pose)
{
  NearestNodeResult result;
  result.distance = std::numeric_limits<double>::infinity();

  for (const auto & node : topology.nodes) {
    const double distance = distance3d(node.pose, pose);
    if (!result.found || distance < result.distance) {
      result.found = true;
      result.node_name = node.name;
      result.distance = distance;
    }
  }

  if (!result.found) {
    result.distance = 0.0;
  }
  return result;
}

NearestEdgeResult findNearestEdge(const TopologyMap & topology, const Pose2D & pose)
{
  NearestEdgeResult result;
  result.distance = std::numeric_limits<double>::infinity();

  const auto nodes_by_name = makeNodeLookup(topology);

  for (std::size_t edge_index = 0; edge_index < topology.edges.size(); ++edge_index) {
    const auto & edge = topology.edges[edge_index];
    const auto candidate = projectPoseOntoEdge(edge, edge_index, nodes_by_name, pose);
    if (!candidate) {
      continue;
    }
    if (result.found && candidate->distance >= result.distance) {
      continue;
    }
    result = *candidate;
  }

  if (!result.found) {
    result.distance = 0.0;
  }
  return result;
}

RouteAwareStartPlan selectRouteAwareStartPlan(
  const TopologyMap & topology,
  const Pose2D & current_pose,
  const std::string & target_node,
  double max_start_edge_distance,
  double max_vx,
  double max_wz)
{
  RouteAwareStartPlan result;
  if (findNodeInTopology(topology, target_node) == nullptr) {
    result.message = "target node not found: " + target_node;
    return result;
  }

  const auto nodes_by_name = makeNodeLookup(topology);
  result.nearest_edge.distance = std::numeric_limits<double>::infinity();
  result.selection_cost = std::numeric_limits<double>::infinity();
  const double linear_speed = std::max(std::fabs(max_vx), 1e-6);
  const double angular_speed = std::max(std::fabs(max_wz), 1e-6);

  for (std::size_t edge_index = 0; edge_index < topology.edges.size(); ++edge_index) {
    const auto edge = projectPoseOntoEdge(
      topology.edges[edge_index], edge_index, nodes_by_name, current_pose);
    if (!edge) {
      continue;
    }
    if (!result.nearest_edge.found || edge->distance < result.nearest_edge.distance) {
      result.nearest_edge = *edge;
    }
    if (max_start_edge_distance > 0.0 && edge->distance > max_start_edge_distance) {
      continue;
    }
    ++result.candidate_count;

    const auto projected_start = buildProjectedStartGraph(topology, *edge);
    if (!projected_start.valid) {
      continue;
    }
    const GraphPlanner planner(projected_start.topology);
    const auto path = planner.plan(projected_start.start_node, target_node);
    if (!path.success) {
      continue;
    }
    const double heading_error = candidateHeadingError(
      current_pose, *edge, projected_start, path, target_node);
    if (!std::isfinite(heading_error)) {
      continue;
    }
    ++result.reachable_candidate_count;
    const double selection_cost =
      (edge->distance + path.total_weight) / linear_speed +
      heading_error / angular_speed;
    if (result.success && selection_cost >= result.selection_cost - 1e-12) {
      continue;
    }

    result.success = true;
    result.selected_edge = *edge;
    result.projected_start = projected_start;
    result.path = path;
    result.selection_cost = selection_cost;
    result.heading_error = heading_error;
  }

  if (!result.nearest_edge.found) {
    result.nearest_edge.distance = 0.0;
    result.selection_cost = 0.0;
    result.message = "cannot choose a valid topology edge";
    return result;
  }
  if (result.candidate_count == 0U) {
    result.selection_cost = 0.0;
    result.message =
      "nearest start edge '" + result.nearest_edge.edge_name + "' is too far: " +
      std::to_string(result.nearest_edge.distance) + "m > " +
      std::to_string(max_start_edge_distance) + "m";
    return result;
  }
  if (!result.success) {
    result.selection_cost = 0.0;
    result.message =
      "no topology path from any start edge within range to " + target_node;
    return result;
  }

  result.message = "route-aware start edge selected";
  return result;
}

bool isStartEdgeDistanceAllowed(
  const NearestEdgeResult & nearest,
  double max_start_edge_distance)
{
  if (!nearest.found) {
    return false;
  }
  if (max_start_edge_distance <= 0.0) {
    return true;
  }
  return nearest.distance <= max_start_edge_distance;
}

ProjectedStartGraph buildProjectedStartGraph(
  const TopologyMap & topology,
  const NearestEdgeResult & nearest)
{
  ProjectedStartGraph result;
  if (!nearest.found) {
    result.message = "nearest edge is not available";
    return result;
  }
  if (nearest.edge_index >= topology.edges.size()) {
    result.message = "nearest edge index is outside topology";
    return result;
  }

  const auto & selected_edge = topology.edges[nearest.edge_index];
  if (selected_edge.name != nearest.edge_name ||
    selected_edge.start_node != nearest.start_node ||
    selected_edge.end_node != nearest.end_node)
  {
    result.message = "nearest edge no longer matches topology";
    return result;
  }

  const auto start_it = std::find_if(
    topology.nodes.begin(), topology.nodes.end(),
    [&](const TopologyNode & node) {return node.name == selected_edge.start_node;});
  const auto end_it = std::find_if(
    topology.nodes.begin(), topology.nodes.end(),
    [&](const TopologyNode & node) {return node.name == selected_edge.end_node;});
  if (start_it == topology.nodes.end() || end_it == topology.nodes.end()) {
    result.message = "nearest edge references a missing endpoint";
    return result;
  }

  result.topology = topology;
  constexpr double kEndpointRatioTolerance = 1e-9;
  if (nearest.projection_ratio <= kEndpointRatioTolerance) {
    result.valid = true;
    result.start_node = selected_edge.start_node;
    result.message = "projection uses start endpoint";
    return result;
  }
  if (nearest.projection_ratio >= 1.0 - kEndpointRatioTolerance) {
    result.valid = true;
    result.start_node = selected_edge.end_node;
    result.message = "projection uses end endpoint";
    return result;
  }

  std::string projection_name =
    "__start_edge_projection__" + std::to_string(nearest.edge_index);
  std::size_t suffix = 0U;
  while (std::any_of(
      result.topology.nodes.begin(), result.topology.nodes.end(),
      [&](const TopologyNode & node) {return node.name == projection_name;}))
  {
    ++suffix;
    projection_name = "__start_edge_projection__" +
      std::to_string(nearest.edge_index) + "_" + std::to_string(suffix);
  }

  TopologyNode projection_node;
  projection_node.name = projection_name;
  projection_node.pose = nearest.projection;
  result.topology.nodes.push_back(projection_node);

  TopologyEdge start_part = selected_edge;
  start_part.name = selected_edge.name + "__start_projection_a";
  start_part.end_node = projection_name;
  start_part.weight = selected_edge.weight * nearest.projection_ratio;

  TopologyEdge end_part = selected_edge;
  end_part.name = selected_edge.name + "__start_projection_b";
  end_part.start_node = projection_name;
  end_part.weight = selected_edge.weight * (1.0 - nearest.projection_ratio);

  std::vector<TopologyEdge> split_edges;
  split_edges.reserve(topology.edges.size() + 1U);
  for (std::size_t edge_index = 0; edge_index < topology.edges.size(); ++edge_index) {
    if (edge_index == nearest.edge_index) {
      split_edges.push_back(start_part);
      split_edges.push_back(end_part);
    } else {
      split_edges.push_back(topology.edges[edge_index]);
    }
  }
  result.topology.edges = std::move(split_edges);
  result.valid = true;
  result.start_node = projection_name;
  result.temporary_start_node = true;
  result.message = "projection inserted into selected edge";
  return result;
}

WaypointSpacingResult validateWaypointSpacing(
  const TopologyMap & topology,
  const Pose2D & candidate,
  double min_waypoint_distance)
{
  const auto nearest = findNearestNode(topology, candidate);
  WaypointSpacingResult result;
  result.valid = true;
  result.min_distance = min_waypoint_distance;

  if (!nearest.found) {
    return result;
  }

  result.nearest_node = nearest.node_name;
  result.distance = nearest.distance;
  result.valid = nearest.distance >= min_waypoint_distance;
  return result;
}

}  // namespace unitree_topo_nav
