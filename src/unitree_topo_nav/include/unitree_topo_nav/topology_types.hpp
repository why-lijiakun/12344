#pragma once

#include <string>
#include <vector>

namespace unitree_topo_nav
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

struct TopologyNode
{
  std::string name;
  Pose2D pose;
  double xy_tolerance{0.2};
  double yaw_tolerance{0.15};
  bool turnable{true};
};

struct TopologyEdge
{
  std::string name;
  std::string start_node;
  std::string end_node;
  double weight{0.0};
  double speed{0.4};
  bool bidirectional{true};
  std::string obstacle_policy{"stop_wait"};
  std::string gait{"normal"};
};

struct TopologyMap
{
  std::string map_name;
  std::vector<TopologyNode> nodes;
  std::vector<TopologyEdge> edges;
};

struct PlannedPath
{
  bool success{false};
  std::string message;
  std::vector<std::string> node_names;
  double total_weight{0.0};
};

}  // namespace unitree_topo_nav
