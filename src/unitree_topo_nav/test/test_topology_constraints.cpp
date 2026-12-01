#include <gtest/gtest.h>

#include <cmath>

#include "unitree_topo_nav/graph_planner.hpp"
#include "unitree_topo_nav/topology_constraints.hpp"

namespace
{

unitree_topo_nav::TopologyNode makeNode(
  const std::string & name, double x, double y, double z = 0.0)
{
  unitree_topo_nav::TopologyNode node;
  node.name = name;
  node.pose.x = x;
  node.pose.y = y;
  node.pose.z = z;
  return node;
}

unitree_topo_nav::TopologyEdge makeEdge(
  const std::string & name, const std::string & start, const std::string & end,
  bool bidirectional = true)
{
  unitree_topo_nav::TopologyEdge edge;
  edge.name = name;
  edge.start_node = start;
  edge.end_node = end;
  edge.bidirectional = bidirectional;
  edge.weight = 1.0;
  return edge;
}

TEST(TopologyConstraints, ProjectsStartPoseOntoNearestEdgeInterior)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("a", 0.0, 0.0, 0.0),
    makeNode("b", 4.0, 0.0, 2.0),
  };
  topology.edges = {makeEdge("a_b", "a", "b")};

  unitree_topo_nav::Pose2D current;
  current.x = 2.0;
  current.y = 1.0;
  current.z = 1.0;

  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);

  ASSERT_TRUE(nearest.found);
  EXPECT_EQ(nearest.edge_name, "a_b");
  EXPECT_EQ(nearest.start_node, "a");
  EXPECT_EQ(nearest.end_node, "b");
  EXPECT_NEAR(nearest.projection_ratio, 0.5, 1e-12);
  EXPECT_NEAR(nearest.projection.x, 2.0, 1e-12);
  EXPECT_NEAR(nearest.projection.y, 0.0, 1e-12);
  EXPECT_NEAR(nearest.projection.z, 1.0, 1e-12);
  EXPECT_NEAR(nearest.distance, 1.0, 1e-12);
  EXPECT_TRUE(unitree_topo_nav::isStartEdgeDistanceAllowed(nearest, 1.0));
}

TEST(TopologyConstraints, ClampsProjectionToFiniteEdgeEndpoint)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("a", 0.0, 0.0),
    makeNode("b", 2.0, 0.0),
  };
  topology.edges = {makeEdge("a_b", "a", "b")};

  unitree_topo_nav::Pose2D current;
  current.x = 3.0;
  current.y = 0.5;

  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);

  ASSERT_TRUE(nearest.found);
  EXPECT_DOUBLE_EQ(nearest.projection_ratio, 1.0);
  EXPECT_DOUBLE_EQ(nearest.projection.x, 2.0);
  EXPECT_DOUBLE_EQ(nearest.projection.y, 0.0);
  EXPECT_NEAR(nearest.distance, std::sqrt(1.25), 1e-12);
}

TEST(TopologyConstraints, NearestEdgeDistanceKeepsFloorHeightDifference)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("low_a", 0.0, 0.0, 0.0),
    makeNode("low_b", 2.0, 0.0, 0.0),
    makeNode("high_a", 0.0, 0.0, 4.0),
    makeNode("high_b", 2.0, 0.0, 4.0),
  };
  topology.edges = {
    makeEdge("low", "low_a", "low_b"),
    makeEdge("high", "high_a", "high_b"),
  };

  unitree_topo_nav::Pose2D current;
  current.x = 1.0;
  current.y = 0.3;
  current.z = 4.0;

  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);

  ASSERT_TRUE(nearest.found);
  EXPECT_EQ(nearest.edge_name, "high");
  EXPECT_NEAR(nearest.distance, 0.3, 1e-12);
}

TEST(TopologyConstraints, RejectsStartWhenNearestEdgeIsTooFar)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("a", 0.0, 0.0), makeNode("b", 2.0, 0.0)};
  topology.edges = {makeEdge("a_b", "a", "b")};

  unitree_topo_nav::Pose2D current;
  current.x = 1.0;
  current.y = 1.1;

  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);

  ASSERT_TRUE(nearest.found);
  EXPECT_FALSE(unitree_topo_nav::isStartEdgeDistanceAllowed(nearest, 1.0));
  EXPECT_TRUE(unitree_topo_nav::isStartEdgeDistanceAllowed(nearest, 0.0));
}

TEST(TopologyConstraints, SkipsEdgesWhoseEndpointIsMissing)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("a", 0.0, 0.0), makeNode("b", 2.0, 0.0)};
  topology.edges = {
    makeEdge("invalid", "a", "missing"),
    makeEdge("valid", "a", "b"),
  };

  const auto nearest = unitree_topo_nav::findNearestEdge(topology, {});

  ASSERT_TRUE(nearest.found);
  EXPECT_EQ(nearest.edge_name, "valid");
}

TEST(TopologyConstraints, ProjectedStartChoosesLowerTotalCostInsteadOfNearestEndpoint)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("a", 0.0, 0.0),
    makeNode("b", 10.0, 0.0),
    makeNode("goal", 0.0, 100.0),
  };
  auto selected_edge = makeEdge("a_b", "a", "b");
  selected_edge.weight = 10.0;
  auto cheap_goal_edge = makeEdge("a_goal", "a", "goal");
  cheap_goal_edge.weight = 1.0;
  auto expensive_goal_edge = makeEdge("b_goal", "b", "goal");
  expensive_goal_edge.weight = 100.0;
  topology.edges = {selected_edge, cheap_goal_edge, expensive_goal_edge};

  unitree_topo_nav::Pose2D current;
  current.x = 8.0;
  current.y = 0.1;
  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);
  ASSERT_TRUE(nearest.found);
  const auto projected = unitree_topo_nav::buildProjectedStartGraph(topology, nearest);
  ASSERT_TRUE(projected.valid) << projected.message;
  ASSERT_TRUE(projected.temporary_start_node);
  const unitree_topo_nav::GraphPlanner planner(projected.topology);
  const auto planned = planner.plan(projected.start_node, "goal");

  ASSERT_TRUE(planned.success) << planned.message;
  EXPECT_EQ(
    planned.node_names,
    (std::vector<std::string>{projected.start_node, "a", "goal"}));
  EXPECT_NEAR(planned.total_weight, 9.0, 1e-12);
}

TEST(TopologyConstraints, ProjectedStartGoesDirectlyTowardTargetOnSameEdge)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("a", 0.0, 0.0), makeNode("b", 10.0, 0.0)};
  auto edge = makeEdge("a_b", "a", "b");
  edge.weight = 10.0;
  topology.edges = {edge};

  unitree_topo_nav::Pose2D current;
  current.x = 2.0;
  current.y = 0.1;
  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);
  const auto projected = unitree_topo_nav::buildProjectedStartGraph(topology, nearest);
  ASSERT_TRUE(projected.valid) << projected.message;
  const unitree_topo_nav::GraphPlanner planner(projected.topology);
  const auto planned = planner.plan(projected.start_node, "b");

  ASSERT_TRUE(planned.success) << planned.message;
  EXPECT_EQ(
    planned.node_names,
    (std::vector<std::string>{projected.start_node, "b"}));
  EXPECT_NEAR(planned.total_weight, 8.0, 1e-12);
}

TEST(TopologyConstraints, ProjectedStartPreservesDirectedEdgeDirection)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("a", 0.0, 0.0), makeNode("b", 10.0, 0.0)};
  auto edge = makeEdge("a_b", "a", "b", false);
  edge.weight = 10.0;
  topology.edges = {edge};

  unitree_topo_nav::Pose2D current;
  current.x = 4.0;
  current.y = 0.1;
  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);
  const auto projected = unitree_topo_nav::buildProjectedStartGraph(topology, nearest);
  ASSERT_TRUE(projected.valid) << projected.message;
  const unitree_topo_nav::GraphPlanner planner(projected.topology);

  EXPECT_FALSE(planner.plan(projected.start_node, "a").success);
  const auto toward_b = planner.plan(projected.start_node, "b");
  ASSERT_TRUE(toward_b.success) << toward_b.message;
  EXPECT_NEAR(toward_b.total_weight, 6.0, 1e-12);
}

TEST(TopologyConstraints, EndpointProjectionUsesExistingTopologyNode)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("a", 0.0, 0.0), makeNode("b", 10.0, 0.0)};
  topology.edges = {makeEdge("a_b", "a", "b")};

  unitree_topo_nav::Pose2D current;
  current.x = -0.5;
  const auto nearest = unitree_topo_nav::findNearestEdge(topology, current);
  ASSERT_DOUBLE_EQ(nearest.projection_ratio, 0.0);

  const auto projected = unitree_topo_nav::buildProjectedStartGraph(topology, nearest);

  ASSERT_TRUE(projected.valid) << projected.message;
  EXPECT_FALSE(projected.temporary_start_node);
  EXPECT_EQ(projected.start_node, "a");
  EXPECT_EQ(projected.topology.nodes.size(), topology.nodes.size());
  EXPECT_EQ(projected.topology.edges.size(), topology.edges.size());
}

TEST(TopologyConstraints, RouteAwareSelectionSkipsCloserDisconnectedEdge)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("near_a", 0.0, 0.0),
    makeNode("near_b", 2.0, 0.0),
    makeNode("route_a", 0.0, 0.5),
    makeNode("target", 2.0, 0.5),
  };
  auto near_edge = makeEdge("near_disconnected", "near_a", "near_b");
  near_edge.weight = 2.0;
  auto route_edge = makeEdge("route_to_target", "route_a", "target");
  route_edge.weight = 2.0;
  topology.edges = {near_edge, route_edge};

  unitree_topo_nav::Pose2D current;
  current.x = 1.0;
  current.y = 0.1;
  current.yaw = 0.0;

  const auto selected = unitree_topo_nav::selectRouteAwareStartPlan(
    topology, current, "target", 1.0, 0.5, 0.5);

  ASSERT_TRUE(selected.success) << selected.message;
  EXPECT_EQ(selected.nearest_edge.edge_name, "near_disconnected");
  EXPECT_EQ(selected.selected_edge.edge_name, "route_to_target");
  EXPECT_EQ(selected.candidate_count, 2U);
  EXPECT_EQ(selected.reachable_candidate_count, 1U);
}

TEST(TopologyConstraints, RouteAwareSelectionUsesHeadingWhenTravelCostIsEqual)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {
    makeNode("left", -2.0, 0.0),
    makeNode("right", 2.0, 0.0),
    makeNode("down", 0.0, -2.0),
    makeNode("up", 0.0, 2.0),
    makeNode("target", 10.0, 10.0),
  };
  auto horizontal = makeEdge("horizontal", "left", "right");
  horizontal.weight = 4.0;
  auto vertical = makeEdge("vertical", "down", "up");
  vertical.weight = 4.0;
  auto horizontal_goal = makeEdge("horizontal_goal", "right", "target", false);
  horizontal_goal.weight = 5.0;
  auto vertical_goal = makeEdge("vertical_goal", "up", "target", false);
  vertical_goal.weight = 5.0;
  topology.edges = {horizontal, vertical, horizontal_goal, vertical_goal};

  unitree_topo_nav::Pose2D current;
  current.yaw = 0.0;

  const auto selected = unitree_topo_nav::selectRouteAwareStartPlan(
    topology, current, "target", 1.0, 0.5, 0.5);

  ASSERT_TRUE(selected.success) << selected.message;
  EXPECT_EQ(selected.selected_edge.edge_name, "horizontal");
  EXPECT_NEAR(selected.heading_error, 0.0, 1e-12);
}

TEST(TopologyConstraints, RejectsWaypointSpacingBelowMinimum)
{
  unitree_topo_nav::TopologyMap topology;
  topology.nodes = {makeNode("p1", 0.0, 0.0)};

  unitree_topo_nav::Pose2D candidate;
  candidate.x = 0.8;
  candidate.y = 0.0;

  const auto spacing = unitree_topo_nav::validateWaypointSpacing(topology, candidate, 1.0);

  EXPECT_FALSE(spacing.valid);
  EXPECT_EQ(spacing.nearest_node, "p1");
  EXPECT_DOUBLE_EQ(spacing.distance, 0.8);
}

}  // namespace
