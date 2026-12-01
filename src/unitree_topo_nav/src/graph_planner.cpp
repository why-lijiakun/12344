#include "unitree_topo_nav/graph_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace unitree_topo_nav
{

namespace
{

bool hasNode(const TopologyMap & topology, const std::string & node_name)
{
  return std::any_of(
    topology.nodes.begin(),
    topology.nodes.end(),
    [&](const TopologyNode & node) {return node.name == node_name;});
}

}  // namespace

GraphPlanner::GraphPlanner(TopologyMap topology)
: topology_(std::move(topology))
{
}

PlannedPath GraphPlanner::plan(
  const std::string & start_node,
  const std::string & target_node) const
{
  PlannedPath result;
  if (!hasNode(topology_, start_node)) {
    result.message = "start node not found: " + start_node;
    return result;
  }
  if (!hasNode(topology_, target_node)) {
    result.message = "target node not found: " + target_node;
    return result;
  }
  if (start_node == target_node) {
    result.success = true;
    result.node_names = {start_node};
    result.total_weight = 0.0;
    return result;
  }

  std::unordered_map<std::string, std::vector<std::pair<std::string, double>>> adjacency;
  for (const auto & node : topology_.nodes) {
    adjacency[node.name] = {};
  }
  for (const auto & edge : topology_.edges) {
    if (!hasNode(topology_, edge.start_node) || !hasNode(topology_, edge.end_node)) {
      continue;
    }
    adjacency[edge.start_node].push_back({edge.end_node, edge.weight});
    if (edge.bidirectional) {
      adjacency[edge.end_node].push_back({edge.start_node, edge.weight});
    }
  }

  using QueueItem = std::pair<double, std::string>;
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> queue;
  std::unordered_map<std::string, double> distance;
  std::unordered_map<std::string, std::string> previous;
  std::unordered_set<std::string> visited;

  for (const auto & node : topology_.nodes) {
    distance[node.name] = std::numeric_limits<double>::infinity();
  }
  distance[start_node] = 0.0;
  queue.push({0.0, start_node});

  while (!queue.empty()) {
    const auto [current_distance, current] = queue.top();
    queue.pop();
    if (visited.count(current) != 0U) {
      continue;
    }
    visited.insert(current);
    if (current == target_node) {
      break;
    }
    for (const auto & [next, weight] : adjacency[current]) {
      const double candidate = current_distance + weight;
      if (candidate < distance[next]) {
        distance[next] = candidate;
        previous[next] = current;
        queue.push({candidate, next});
      }
    }
  }

  if (!std::isfinite(distance[target_node])) {
    result.message = "no topology path from " + start_node + " to " + target_node;
    return result;
  }

  std::vector<std::string> reversed;
  std::string cursor = target_node;
  reversed.push_back(cursor);
  while (cursor != start_node) {
    cursor = previous[cursor];
    reversed.push_back(cursor);
  }
  std::reverse(reversed.begin(), reversed.end());

  result.success = true;
  result.message = "planned";
  result.node_names = std::move(reversed);
  result.total_weight = distance[target_node];
  return result;
}

}  // namespace unitree_topo_nav
