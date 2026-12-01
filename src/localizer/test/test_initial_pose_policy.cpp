#include <gtest/gtest.h>

#include "localizer/initial_pose_policy.h"

TEST(LocalizerInitialPosePolicy, PreservesLiveHeightAndAttitudeForWebService)
{
  const localizer::InitialPoseRequest web_request{
    1.0, 2.0, 0.0, 0.0, 0.0, 0.3};
  const localizer::LiveLocalPose live_pose{0.42, -0.08, 0.11};

  const auto result = localizer::normalizeInitialPose(web_request, live_pose, true);

  EXPECT_DOUBLE_EQ(result.x, 1.0);
  EXPECT_DOUBLE_EQ(result.y, 2.0);
  EXPECT_DOUBLE_EQ(result.yaw, 0.3);
  EXPECT_DOUBLE_EQ(result.z, 0.42);
  EXPECT_DOUBLE_EQ(result.roll, -0.08);
  EXPECT_DOUBLE_EQ(result.pitch, 0.11);
}

TEST(LocalizerInitialPosePolicy, KeepsExplicitSixDegreePoseWhenPreservationDisabled)
{
  const localizer::InitialPoseRequest request{
    1.0, 2.0, 0.7, 0.2, -0.1, 0.3};
  const localizer::LiveLocalPose live_pose{0.42, -0.08, 0.11};

  const auto result = localizer::normalizeInitialPose(request, live_pose, false, true);

  EXPECT_DOUBLE_EQ(result.z, 0.7);
  EXPECT_DOUBLE_EQ(result.roll, 0.2);
  EXPECT_DOUBLE_EQ(result.pitch, -0.1);
}

TEST(LocalizerInitialPosePolicy, UsesExplicitHeightWhilePreservingLiveAttitude)
{
  const localizer::InitialPoseRequest web_request{
    1.0, 2.0, 4.2, 0.0, 0.0, 0.3};
  const localizer::LiveLocalPose live_pose{0.42, -0.08, 0.11};

  const auto result = localizer::normalizeInitialPose(
    web_request, live_pose, true, true);

  EXPECT_DOUBLE_EQ(result.z, 4.2);
  EXPECT_DOUBLE_EQ(result.roll, -0.08);
  EXPECT_DOUBLE_EQ(result.pitch, 0.11);
}

TEST(LocalizerInitialPosePolicy, OmittedHeightUsesLiveValueWhenAttitudePreservationIsDisabled)
{
  const localizer::InitialPoseRequest web_request{
    1.0, 2.0, 0.0, 0.2, -0.1, 0.3};
  const localizer::LiveLocalPose live_pose{4.2, -0.08, 0.11};

  const auto result = localizer::normalizeInitialPose(
    web_request, live_pose, false, false);

  EXPECT_DOUBLE_EQ(result.z, 4.2);
  EXPECT_DOUBLE_EQ(result.roll, 0.2);
  EXPECT_DOUBLE_EQ(result.pitch, -0.1);
}

TEST(LocalizerInitialPosePolicy, CompositeSwitchCanUseExplicitRollPitch)
{
  const localizer::InitialPoseRequest request{
    1.0, 2.0, 4.2, 0.2, -0.1, 0.3};
  const localizer::LiveLocalPose live_pose{0.42, -0.08, 0.11};

  const auto result = localizer::normalizeInitialPose(
    request, live_pose, true, true, true);

  EXPECT_DOUBLE_EQ(result.z, 4.2);
  EXPECT_DOUBLE_EQ(result.roll, 0.2);
  EXPECT_DOUBLE_EQ(result.pitch, -0.1);
}
