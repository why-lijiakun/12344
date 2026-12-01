#include <gtest/gtest.h>

#include "fastlio2/qos_profiles.h"

TEST(FastLioQosProfiles, VisualizationCloudPublisherIsReliable)
{
  const auto qos = fastlio2::makeVisualizationCloudQos();
  EXPECT_EQ(qos.get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(qos.get_rmw_qos_profile().depth, 1u);
}
