#include <gtest/gtest.h>

#include "localizer/startup_policy.h"

TEST(LocalizerStartupPolicy, RunsAlignmentWhenInitialPoseIsNotRequired)
{
  EXPECT_TRUE(localizer::shouldRunAlignment(false, false, false));
}

TEST(LocalizerStartupPolicy, HoldsAlignmentUntilInitialPoseRequest)
{
  EXPECT_FALSE(localizer::shouldRunAlignment(true, false, false));
}

TEST(LocalizerStartupPolicy, RunsAlignmentWhileRelocalizationIsPending)
{
  EXPECT_TRUE(localizer::shouldRunAlignment(true, true, false));
}

TEST(LocalizerStartupPolicy, HoldsTfUntilLocalizationSucceeds)
{
  EXPECT_FALSE(localizer::shouldPublishLocalizationTf(true, false));
}

TEST(LocalizerStartupPolicy, PublishesTfAfterLocalizationSucceeds)
{
  EXPECT_TRUE(localizer::shouldPublishLocalizationTf(true, true));
}

TEST(LocalizerStartupPolicy, PublishesTfWhenInitialPoseIsNotRequired)
{
  EXPECT_TRUE(localizer::shouldPublishLocalizationTf(false, false));
}

TEST(LocalizerStartupPolicy, PublishesPreviewTfBeforeLocalization)
{
  EXPECT_TRUE(localizer::shouldPublishPreviewTf(true, true, false));
}

TEST(LocalizerStartupPolicy, DoesNotPublishPreviewTfAfterLocalization)
{
  EXPECT_FALSE(localizer::shouldPublishPreviewTf(true, true, true));
}

TEST(LocalizerStartupPolicy, DoesNotPublishPreviewTfWhenDisabled)
{
  EXPECT_FALSE(localizer::shouldPublishPreviewTf(true, false, false));
}
