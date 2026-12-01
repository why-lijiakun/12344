#include "unitree_topo_nav/topology_store.hpp"

#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include <yaml-cpp/yaml.h>

namespace unitree_topo_nav
{

namespace
{

double readDouble(const YAML::Node & node, const char * key, double default_value)
{
  if (!node[key]) {
    return default_value;
  }
  return node[key].as<double>();
}

std::string readString(const YAML::Node & node, const char * key, const std::string & default_value)
{
  if (!node[key]) {
    return default_value;
  }
  return node[key].as<std::string>();
}

TopologyNode parseNode(const YAML::Node & raw)
{
  TopologyNode node;
  node.name = readString(raw, "name", readString(raw, "id", ""));
  if (node.name.empty()) {
    throw std::runtime_error("topology node missing name");
  }

  const YAML::Node pose = raw["pose"] ? raw["pose"] : raw;
  node.pose.x = readDouble(pose, "x", 0.0);
  node.pose.y = readDouble(pose, "y", 0.0);
  node.pose.z = readDouble(pose, "z", 0.0);
  node.pose.roll = readDouble(pose, "roll", 0.0);
  node.pose.pitch = readDouble(pose, "pitch", 0.0);
  node.pose.yaw = readDouble(pose, "yaw", 0.0);

  if (raw["tolerance"]) {
    node.xy_tolerance = readDouble(raw["tolerance"], "xy", node.xy_tolerance);
    node.yaw_tolerance = readDouble(raw["tolerance"], "yaw", node.yaw_tolerance);
  }
  if (raw["turnable"]) {
    node.turnable = raw["turnable"].as<bool>();
  }
  return node;
}

TopologyEdge parseEdge(const YAML::Node & raw)
{
  TopologyEdge edge;
  edge.name = readString(raw, "name", readString(raw, "id", ""));
  edge.start_node = readString(raw, "start_node", readString(raw, "from", ""));
  edge.end_node = readString(raw, "end_node", readString(raw, "to", ""));
  if (edge.start_node.empty() || edge.end_node.empty()) {
    throw std::runtime_error("topology edge missing start/end node");
  }
  if (edge.name.empty()) {
    edge.name = edge.start_node + "_to_" + edge.end_node;
  }
  edge.weight = readDouble(raw, "weight", readDouble(raw, "length", 0.0));
  edge.speed = readDouble(raw, "speed", readDouble(raw, "v", edge.speed));
  if (raw["bidirectional"]) {
    edge.bidirectional = raw["bidirectional"].as<bool>();
  }
  edge.obstacle_policy = readString(raw, "obstacle_policy", edge.obstacle_policy);
  edge.gait = readString(raw, "gait", edge.gait);
  return edge;
}

}  // namespace

double euclideanDistance(const TopologyNode & a, const TopologyNode & b)
{
  const double dx = a.pose.x - b.pose.x;
  const double dy = a.pose.y - b.pose.y;
  const double dz = a.pose.z - b.pose.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

TopologyMap TopologyStore::load(const std::filesystem::path & path) const
{
  YAML::Node root = YAML::LoadFile(path.string());
  TopologyMap topology;
  topology.map_name = readString(root, "map_name", "");

  if (!root["nodes"] || !root["nodes"].IsSequence()) {
    throw std::runtime_error("topology file missing nodes array");
  }
  for (const auto & raw_node : root["nodes"]) {
    topology.nodes.push_back(parseNode(raw_node));
  }

  std::unordered_map<std::string, TopologyNode> nodes_by_name;
  for (const auto & node : topology.nodes) {
    nodes_by_name[node.name] = node;
  }

  if (root["edges"]) {
    if (!root["edges"].IsSequence()) {
      throw std::runtime_error("topology edges must be an array");
    }
    for (const auto & raw_edge : root["edges"]) {
      auto edge = parseEdge(raw_edge);
      if (edge.weight <= 0.0) {
        const auto start_it = nodes_by_name.find(edge.start_node);
        const auto end_it = nodes_by_name.find(edge.end_node);
        if (start_it == nodes_by_name.end() || end_it == nodes_by_name.end()) {
          throw std::runtime_error("topology edge references missing node");
        }
        edge.weight = euclideanDistance(start_it->second, end_it->second);
      }
      topology.edges.push_back(edge);
    }
  }

  return topology;
}

}  // namespace unitree_topo_nav
