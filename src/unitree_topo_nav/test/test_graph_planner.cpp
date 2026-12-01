#include <gtest/gtest.h>

#include "unitree_topo_nav/graph_planner.hpp"

namespace
{

unitree_topo_nav::TopologyNode makeNode(const std::string & name, double x, double y)
{
  unitree_topo_nav::TopologyNode node;
  node.name = name;
  node.pose.x = x;
  node.pose.y = y;
  return node;
}

unitree_topo_nav::TopologyEdge makeEdge(
  const std::string & name,
  const std::string & start,
  const std::string & end,
  double weight)
{
  unitree_topo_nav::TopologyEdge edge;
  edge.name = name;
  edge.start_node = start;
  edge.end_node = end;
  edge.weight = weight;
  edge.bidirectional = true;
  return edge;
}

TEST(GraphPlanner, PlansShortestPathAcrossTopologyEdges)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("p1", 0.0, 0.0),
    makeNode("p2", 1.0, 0.0),
    makeNode("p3", 2.0, 0.0),
    makeNode("p5", 3.0, 0.0),
  };
  topology.edges = {
    makeEdge("p1_to_p5", "p1", "p5", 10.0),
    makeEdge("p1_to_p2", "p1", "p2", 1.0),
    makeEdge("p2_to_p3", "p2", "p3", 1.0),
    makeEdge("p3_to_p5", "p3", "p5", 1.0),
  };

  const unitree_topo_nav::GraphPlanner planner(topology);
  const auto path = planner.plan("p1", "p5");

  ASSERT_TRUE(path.success) << path.message;
  EXPECT_EQ(path.node_names, (std::vector<std::string>{"p1", "p2", "p3", "p5"}));
  EXPECT_NEAR(path.total_weight, 3.0, 1e-9);
}

TEST(GraphPlanner, RejectsUnknownTarget)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("p1", 0.0, 0.0)};

  const unitree_topo_nav::GraphPlanner planner(topology);
  const auto path = planner.plan("p1", "missing");

  EXPECT_FALSE(path.success);
  EXPECT_TRUE(path.node_names.empty());
}

}  // namespace
