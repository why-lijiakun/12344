#include <gtest/gtest.h>

#include "localizer/tracking_health.hpp"

namespace
{

void expectSnapshotsEqual(
  const localizer::TrackingHealthSnapshot & actual,
  const localizer::TrackingHealthSnapshot & expected)
{
  EXPECT_EQ(actual.state, expected.state);
  EXPECT_EQ(actual.last_alignment_accepted, expected.last_alignment_accepted);
  EXPECT_EQ(actual.consecutive_failures, expected.consecutive_failures);
  EXPECT_EQ(actual.consecutive_successes, expected.consecutive_successes);
  EXPECT_EQ(actual.input_sequence, expected.input_sequence);
  EXPECT_EQ(actual.last_aligned_sequence, expected.last_aligned_sequence);
  EXPECT_DOUBLE_EQ(actual.last_alignment_stamp_sec, expected.last_alignment_stamp_sec);
  EXPECT_DOUBLE_EQ(actual.last_accepted_stamp_sec, expected.last_accepted_stamp_sec);
}

}  // namespace

TEST(TrackingHealthTracker, StartsUnknown)
{
  const localizer::TrackingHealthTracker tracker;
  const auto snapshot = tracker.snapshot();

  EXPECT_EQ(snapshot.state, localizer::TrackingState::kUnknown);
  EXPECT_FALSE(snapshot.last_alignment_accepted);
  EXPECT_EQ(snapshot.consecutive_failures, 0u);
  EXPECT_EQ(snapshot.consecutive_successes, 0u);
  EXPECT_EQ(snapshot.input_sequence, 0u);
  EXPECT_EQ(snapshot.last_aligned_sequence, 0u);
  EXPECT_DOUBLE_EQ(snapshot.last_alignment_stamp_sec, 0.0);
  EXPECT_DOUBLE_EQ(snapshot.last_accepted_stamp_sec, 0.0);
}

TEST(TrackingHealthTracker, FirstAcceptedResultBecomesHealthy)
{
  localizer::TrackingHealthTracker tracker;

  const auto snapshot = tracker.observe(true, 1u, 10.0);

  EXPECT_EQ(snapshot.state, localizer::TrackingState::kHealthy);
  EXPECT_TRUE(snapshot.last_alignment_accepted);
  EXPECT_EQ(snapshot.consecutive_failures, 0u);
  EXPECT_EQ(snapshot.consecutive_successes, 1u);
  EXPECT_EQ(snapshot.input_sequence, 1u);
  EXPECT_EQ(snapshot.last_aligned_sequence, 1u);
  EXPECT_DOUBLE_EQ(snapshot.last_alignment_stamp_sec, 10.0);
  EXPECT_DOUBLE_EQ(snapshot.last_accepted_stamp_sec, 10.0);
  expectSnapshotsEqual(tracker.snapshot(), snapshot);
}

TEST(TrackingHealthTracker, AcceptedResultKeepsHealthyState)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(true, 1u, 10.0);

  const auto snapshot = tracker.observe(true, 2u, 11.0);

  EXPECT_EQ(snapshot.state, localizer::TrackingState::kHealthy);
  EXPECT_EQ(snapshot.consecutive_failures, 0u);
  EXPECT_EQ(snapshot.consecutive_successes, 2u);
  EXPECT_DOUBLE_EQ(snapshot.last_alignment_stamp_sec, 11.0);
  EXPECT_DOUBLE_EQ(snapshot.last_accepted_stamp_sec, 11.0);
}

TEST(TrackingHealthTracker, AcceptedResultKeepsHealthyAndClearsFailures)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(false, 1u, 10.0);

  const auto first_accepted = tracker.observe(true, 2u, 11.0);
  const auto second_accepted = tracker.observe(true, 3u, 12.0);

  EXPECT_EQ(first_accepted.state, localizer::TrackingState::kSuspect);
  EXPECT_EQ(first_accepted.consecutive_failures, 0u);
  EXPECT_EQ(first_accepted.consecutive_successes, 1u);
  EXPECT_EQ(second_accepted.state, localizer::TrackingState::kHealthy);
  EXPECT_EQ(second_accepted.consecutive_failures, 0u);
  EXPECT_EQ(second_accepted.consecutive_successes, 2u);
}

TEST(TrackingHealthTracker, FirstRejectedResultBecomesSuspectAndClearsSuccesses)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(true, 1u, 10.0);

  const auto snapshot = tracker.observe(false, 2u, 11.0);

  EXPECT_EQ(snapshot.state, localizer::TrackingState::kSuspect);
  EXPECT_FALSE(snapshot.last_alignment_accepted);
  EXPECT_EQ(snapshot.consecutive_failures, 1u);
  EXPECT_EQ(snapshot.consecutive_successes, 0u);
  EXPECT_EQ(snapshot.input_sequence, 2u);
  EXPECT_EQ(snapshot.last_aligned_sequence, 2u);
  EXPECT_DOUBLE_EQ(snapshot.last_alignment_stamp_sec, 11.0);
  EXPECT_DOUBLE_EQ(snapshot.last_accepted_stamp_sec, 10.0);
}

TEST(TrackingHealthTracker, SecondConsecutiveRejectedResultBecomesLost)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(true, 1u, 10.0);
  tracker.observe(false, 2u, 11.0);

  const auto snapshot = tracker.observe(false, 3u, 12.0);

  EXPECT_EQ(snapshot.state, localizer::TrackingState::kLost);
  EXPECT_FALSE(snapshot.last_alignment_accepted);
  EXPECT_EQ(snapshot.consecutive_failures, 2u);
  EXPECT_EQ(snapshot.consecutive_successes, 0u);
}

TEST(TrackingHealthTracker, TwoAcceptedResultsRecoverFromLost)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(false, 1u, 10.0);
  tracker.observe(false, 2u, 11.0);

  const auto first_accepted = tracker.observe(true, 3u, 12.0);
  const auto second_accepted = tracker.observe(true, 4u, 13.0);

  EXPECT_EQ(first_accepted.state, localizer::TrackingState::kSuspect);
  EXPECT_EQ(first_accepted.consecutive_failures, 0u);
  EXPECT_EQ(first_accepted.consecutive_successes, 1u);
  EXPECT_EQ(second_accepted.state, localizer::TrackingState::kHealthy);
  EXPECT_EQ(second_accepted.consecutive_successes, 2u);
}

TEST(TrackingHealthTracker, DuplicateInputSequenceIsACompleteNoOp)
{
  localizer::TrackingHealthTracker tracker;
  const auto before_duplicate = tracker.observe(true, 7u, 10.0);

  const auto after_rejected_duplicate = tracker.observe(false, 7u, 99.0);
  const auto after_accepted_duplicate = tracker.observe(true, 7u, 100.0);

  expectSnapshotsEqual(after_rejected_duplicate, before_duplicate);
  expectSnapshotsEqual(after_accepted_duplicate, before_duplicate);
  expectSnapshotsEqual(tracker.snapshot(), before_duplicate);
}

TEST(TrackingHealthTracker, InputSequenceRollbackFailsSafeWithoutAdvancingEvidence)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(true, 10u, 10.0);

  const auto rolled_back = tracker.observe(true, 9u, 99.0);

  EXPECT_EQ(rolled_back.state, localizer::TrackingState::kLost);
  EXPECT_FALSE(rolled_back.last_alignment_accepted);
  EXPECT_EQ(rolled_back.consecutive_failures, 0u);
  EXPECT_EQ(rolled_back.consecutive_successes, 0u);
  EXPECT_EQ(rolled_back.input_sequence, 10u);
  EXPECT_EQ(rolled_back.last_aligned_sequence, 10u);
  EXPECT_DOUBLE_EQ(rolled_back.last_alignment_stamp_sec, 10.0);
  EXPECT_DOUBLE_EQ(rolled_back.last_accepted_stamp_sec, 10.0);

  const auto first_new_accepted = tracker.observe(true, 11u, 11.0);
  const auto second_new_accepted = tracker.observe(true, 12u, 12.0);
  EXPECT_EQ(first_new_accepted.state, localizer::TrackingState::kSuspect);
  EXPECT_EQ(first_new_accepted.consecutive_successes, 1u);
  EXPECT_EQ(second_new_accepted.state, localizer::TrackingState::kHealthy);
  EXPECT_EQ(second_new_accepted.consecutive_successes, 2u);
}

TEST(TrackingHealthTracker, RejectedResultAfterRollbackRemainsLost)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(true, 10u, 10.0);
  tracker.observe(true, 9u, 99.0);

  const auto rejected = tracker.observe(false, 11u, 11.0);

  EXPECT_EQ(rejected.state, localizer::TrackingState::kLost);
  EXPECT_EQ(rejected.consecutive_failures, 1u);
  EXPECT_EQ(rejected.consecutive_successes, 0u);
}

TEST(TrackingHealthTracker, ResetRestoresDefaultUnknownSnapshot)
{
  localizer::TrackingHealthTracker tracker;
  tracker.observe(true, 4u, 8.0);
  tracker.observe(false, 5u, 9.0);

  tracker.resetForRelocalization();

  const localizer::TrackingHealthSnapshot default_snapshot;
  expectSnapshotsEqual(tracker.snapshot(), default_snapshot);
}

TEST(TrackingHealthTracker, SequenceZeroIsValidBeforeAndAfterReset)
{
  localizer::TrackingHealthTracker tracker;

  const auto first = tracker.observe(true, 0u, 1.0);
  const auto duplicate = tracker.observe(false, 0u, 99.0);

  EXPECT_EQ(first.state, localizer::TrackingState::kHealthy);
  expectSnapshotsEqual(duplicate, first);

  tracker.resetForRelocalization();
  const auto after_reset = tracker.observe(false, 0u, 2.0);

  EXPECT_EQ(after_reset.state, localizer::TrackingState::kSuspect);
  EXPECT_FALSE(after_reset.last_alignment_accepted);
  EXPECT_EQ(after_reset.consecutive_failures, 1u);
  EXPECT_EQ(after_reset.input_sequence, 0u);
  EXPECT_EQ(after_reset.last_aligned_sequence, 0u);
  EXPECT_DOUBLE_EQ(after_reset.last_alignment_stamp_sec, 2.0);
}

TEST(TrackingHealthTracker, ConfigurableLostAndRecoveryThresholdsSupportTestProfile)
{
  localizer::TrackingHealthConfig config;
  config.lost_after_failures = 5U;
  config.recover_after_successes = 1U;
  localizer::TrackingHealthTracker tracker(config);

  tracker.observe(true, 1U, 1.0);
  for (std::uint64_t sequence = 2U; sequence < 6U; ++sequence) {
    const auto snapshot = tracker.observe(false, sequence, static_cast<double>(sequence));
    EXPECT_EQ(snapshot.state, localizer::TrackingState::kSuspect);
  }

  const auto lost = tracker.observe(false, 6U, 6.0);
  EXPECT_EQ(lost.state, localizer::TrackingState::kLost);
  EXPECT_EQ(lost.consecutive_failures, 5U);

  const auto recovered = tracker.observe(true, 7U, 7.0);
  EXPECT_EQ(recovered.state, localizer::TrackingState::kHealthy);
  EXPECT_EQ(recovered.consecutive_successes, 1U);
}
