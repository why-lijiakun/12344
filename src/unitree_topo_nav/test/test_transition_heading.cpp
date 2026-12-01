#include <gtest/gtest.h>

#include <cmath>

#include "unitree_topo_nav/topology_types.hpp"
#include "unitree_topo_nav/transition_heading.hpp"

namespace
{

unitree_topo_nav::TopologyNode makeNode(
  const std::string & name,
  double x,
  double y,
  double yaw)
{
  unitree_topo_nav::TopologyNode node;
  node.name = name;
  node.pose.x = x;
  node.pose.y = y;
  node.pose.yaw = yaw;
  return node;
}

}  // namespace

TEST(TransitionHeading, UsesOutgoingEdgeBearingInsteadOfStoredNodeYaw)
{
  const auto intermediate = makeNode("p2", 1.0, 2.0, M_PI);
  const auto next = makeNode("p1", 2.0, 2.0, -0.5);

  const auto heading = unitree_topo_nav::headingToNextNode(intermediate, next);

  ASSERT_TRUE(heading.has_value());
  EXPECT_NEAR(*heading, 0.0, 1e-9);
  EXPECT_NE(*heading, intermediate.pose.yaw);
}

TEST(TransitionHeading, HasNoOutgoingHeadingForCoincidentNodes)
{
  const auto intermediate = makeNode("p2", 1.0, 2.0, 0.3);
  const auto next = makeNode("p1", 1.0, 2.0, -0.5);

  EXPECT_FALSE(unitree_topo_nav::headingToNextNode(intermediate, next).has_value());
}
