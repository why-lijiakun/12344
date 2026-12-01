#include <gtest/gtest.h>

#include "unitree_topo_nav/obstacle_wait_policy.hpp"

TEST(ObstacleWaitPolicy, WaitsWhileBlockedAndFailsAfterLimit)
{
  unitree_topo_nav::ObstacleWaitPolicy policy(6);

  for (unsigned int i = 1; i <= 6; ++i) {
    EXPECT_EQ(policy.update(true), unitree_topo_nav::ObstacleDecision::kWaiting);
    EXPECT_EQ(policy.waitCount(), i);
  }

  EXPECT_EQ(policy.update(true), unitree_topo_nav::ObstacleDecision::kFailed);
  EXPECT_EQ(policy.waitCount(), 7U);
}

TEST(ObstacleWaitPolicy, ClearsWaitCountWhenObstacleMovesAway)
{
  unitree_topo_nav::ObstacleWaitPolicy policy(6);

  EXPECT_EQ(policy.update(true), unitree_topo_nav::ObstacleDecision::kWaiting);
  EXPECT_EQ(policy.update(false), unitree_topo_nav::ObstacleDecision::kClear);
  EXPECT_EQ(policy.waitCount(), 0U);
}
