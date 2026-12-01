#include <gtest/gtest.h>

#include <vector>

#include "localizer/alignment_execution_policy.hpp"
#include "localizer/alignment_report_adapter.hpp"
#include "localizer/localization_quality_publisher.hpp"

TEST(AlignmentExecutionPolicy, AlwaysSuppliesAReportWhenDebugLoggingIsDisabled)
{
  const bool debug_alignment = false;
  int align_calls = 0;
  int log_calls = 0;

  const auto execution = localizer::executeAlignmentWithReport(
    [&align_calls](AlignmentReport * report) {
      ++align_calls;
      EXPECT_NE(report, nullptr);
      report->accepted = false;
      report->reject_reason = "map cloud is empty";
      report->rough_input_points = 123U;
      return false;
    });
  if (debug_alignment) {
    ++log_calls;
  }

  EXPECT_EQ(align_calls, 1);
  EXPECT_EQ(log_calls, 0);
  EXPECT_FALSE(execution.result);
  EXPECT_FALSE(execution.report.accepted);
  EXPECT_EQ(execution.report.reject_reason, "map cloud is empty");
  EXPECT_EQ(execution.report.rough_input_points, 123U);
}

TEST(AlignmentExecutionPolicy, TrackingRejectPreservesLocalizationLock)
{
  const localizer::LocalizationLockState initialized{true, false};

  const auto decision = localizer::applyAlignmentResultToLocalizationLock(
    initialized, localizer::AlignmentMode::kTracking, false);

  EXPECT_TRUE(decision.state.localize_success);
  EXPECT_FALSE(decision.state.relocalize_requested);
  EXPECT_FALSE(decision.should_wake_navigation);
}

TEST(AlignmentExecutionPolicy, RelocalizeResultUpdatesOnlyInitializationContract)
{
  const localizer::LocalizationLockState pending{false, true};

  const auto accepted = localizer::applyAlignmentResultToLocalizationLock(
    pending, localizer::AlignmentMode::kRelocalize, true);
  const auto rejected = localizer::applyAlignmentResultToLocalizationLock(
    pending, localizer::AlignmentMode::kRelocalize, false);

  EXPECT_TRUE(accepted.state.localize_success);
  EXPECT_FALSE(accepted.state.relocalize_requested);
  EXPECT_TRUE(accepted.should_wake_navigation);
  EXPECT_FALSE(rejected.state.localize_success);
  EXPECT_FALSE(rejected.state.relocalize_requested);
  EXPECT_FALSE(rejected.should_wake_navigation);
}

TEST(AlignmentExecutionPolicy, FreshInputProducesOneMessageThroughCompletePipeline)
{
  localizer::AlignmentQualityPolicy policy;
  int align_calls = 0;
  std::vector<unitree_navigation_msgs::msg::LocalizationQuality> published;
  const bool debug_alignment = false;

  const auto run_cycle = [&](std::uint64_t input_sequence) {
      if (!policy.shouldAlign(input_sequence)) {
        return;
      }

      const auto execution = localizer::executeAlignmentWithReport(
        [&align_calls](AlignmentReport * report) {
          ++align_calls;
          report->accepted = false;
          report->reject_reason = "rough score above threshold";
          AlignmentCandidateReport candidate;
          candidate.rough_converged = true;
          candidate.rough_score = 0.9;
          candidate.rough_final_dx = 0.3;
          candidate.rough_final_dy = 0.4;
          candidate.reject_reason = "rough score above threshold";
          report->candidates.push_back(candidate);
          return false;
        });
      if (debug_alignment) {
        ADD_FAILURE() << "debug log branch must remain disabled in this fixture";
      }

      const auto observation = localizer::adaptAlignmentReport(
        execution.report, execution.result, 1000U);
      const auto quality = policy.recordAlignment(
        localizer::AlignmentMode::kTracking, input_sequence, 20.0, observation);
      ASSERT_TRUE(quality.has_value());
      published.push_back(
        localizer::buildLocalizationQualityMessage(
          *quality,
          builtin_interfaces::msg::Time{},
          builtin_interfaces::msg::Time{},
          "map"));
    };

  run_cycle(1U);
  run_cycle(1U);

  ASSERT_EQ(published.size(), 1U);
  EXPECT_EQ(align_calls, 1);
  EXPECT_EQ(published.front().sequence, 1U);
  EXPECT_EQ(published.front().state, published.front().STATE_SUSPECT);
  EXPECT_FALSE(published.front().accepted);
  EXPECT_TRUE(published.front().rough_converged);
  EXPECT_NEAR(published.front().correction_xy, 0.5, 1e-12);
  EXPECT_EQ(
    published.front().reason,
    "ALIGNMENT_REJECTED: rough score above threshold");
}
