#include <gtest/gtest.h>

#include <limits>
#include <optional>
#include <stdexcept>

#include "unitree_topo_nav/route_context_builder.hpp"

namespace unitree_topo_nav
{
namespace
{

TopologyNode makeNode(
  const std::string & name,
  double x,
  double y,
  double yaw)
{
  TopologyNode node;
  node.name = name;
  node.pose.x = x;
  node.pose.y = y;
  node.pose.yaw = yaw;
  return node;
}

TEST(RouteContextBuilder, BuildsFollowEdgeContextForFinalSegment)
{
  const auto start = makeNode("A", 1.0, 2.0, 0.25);
  const auto target = makeNode("B", 4.0, 6.0, 1.20);
  RouteContextBuilder builder({0.75, 1.80});

  const auto context = builder.buildFollowEdge(
    42U,
    3U,
    start,
    target,
    std::nullopt,
    true);

  EXPECT_EQ(42U, context.route_id);
  EXPECT_EQ(3U, context.segment_index);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::RouteContext::FOLLOW_TOPO_EDGE,
    context.navigation_mode);
  EXPECT_DOUBLE_EQ(1.0, context.segment_start.x);
  EXPECT_DOUBLE_EQ(2.0, context.segment_start.y);
  EXPECT_DOUBLE_EQ(0.25, context.segment_start.theta);
  EXPECT_DOUBLE_EQ(4.0, context.segment_target.x);
  EXPECT_DOUBLE_EQ(6.0, context.segment_target.y);
  EXPECT_DOUBLE_EQ(1.20, context.segment_target.theta);
  EXPECT_DOUBLE_EQ(4.0, context.local_goal.x);
  EXPECT_DOUBLE_EQ(6.0, context.local_goal.y);
  EXPECT_DOUBLE_EQ(1.20, context.local_goal.theta);
  EXPECT_DOUBLE_EQ(0.75, context.corridor_half_width);
  EXPECT_DOUBLE_EQ(1.80, context.absolute_max_deviation);
  EXPECT_TRUE(context.final_segment);
}

TEST(RouteContextBuilder, UsesNextSegmentHeadingForTransitLocalGoal)
{
  const auto start = makeNode("A", 0.0, 0.0, 0.0);
  const auto target = makeNode("B", 2.0, 0.0, 0.0);
  const auto next = makeNode("C", 2.0, 2.0, 0.0);
  RouteContextBuilder builder({0.60, 1.50});

  const auto context = builder.buildFollowEdge(7U, 1U, start, target, next, false);

  EXPECT_FALSE(context.final_segment);
  EXPECT_DOUBLE_EQ(2.0, context.local_goal.x);
  EXPECT_DOUBLE_EQ(0.0, context.local_goal.y);
  EXPECT_NEAR(1.5707963267948966, context.local_goal.theta, 1e-12);
}

TEST(RouteContextBuilder, RejectsInvalidRouteAndSegmentIdentifiers)
{
  const auto start = makeNode("A", 0.0, 0.0, 0.0);
  const auto target = makeNode("B", 1.0, 0.0, 0.0);
  RouteContextBuilder builder({0.50, 1.00});

  EXPECT_THROW(
    builder.buildFollowEdge(0U, 1U, start, target, std::nullopt, true),
    std::invalid_argument);
  EXPECT_THROW(
    builder.buildFollowEdge(1U, 0U, start, target, std::nullopt, true),
    std::invalid_argument);
}

TEST(RouteContextBuilder, RejectsInvalidCorridorConfiguration)
{
  const auto start = makeNode("A", 0.0, 0.0, 0.0);
  const auto target = makeNode("B", 1.0, 0.0, 0.0);

  RouteContextBuilder zero_corridor({0.0, 1.00});
  EXPECT_THROW(
    zero_corridor.buildFollowEdge(1U, 1U, start, target, std::nullopt, true),
    std::invalid_argument);

  RouteContextBuilder negative_deviation({0.50, -1.00});
  EXPECT_THROW(
    negative_deviation.buildFollowEdge(1U, 1U, start, target, std::nullopt, true),
    std::invalid_argument);
}

TEST(RouteContextBuilder, RejectsInvalidNextNodePoseWhenUsedForTransitHeading)
{
  const auto start = makeNode("A", 0.0, 0.0, 0.0);
  const auto target = makeNode("B", 1.0, 0.0, 0.0);
  auto next = makeNode("C", std::numeric_limits<double>::quiet_NaN(), 2.0, 0.0);
  RouteContextBuilder builder({0.50, 1.00});

  EXPECT_THROW(
    builder.buildFollowEdge(1U, 1U, start, target, next, false),
    std::invalid_argument);
}

}  // namespace
}  // namespace unitree_topo_nav
