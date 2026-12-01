#pragma once

#include <cstdint>

namespace localizer
{

enum class TrackingState
{
  kUnknown,
  kHealthy,
  kSuspect,
  kLost,
};

struct TrackingHealthConfig
{
  std::uint32_t lost_after_failures{2U};
  std::uint32_t recover_after_successes{2U};
};

struct TrackingHealthSnapshot
{
  TrackingState state{TrackingState::kUnknown};
  bool last_alignment_accepted{false};
  std::uint32_t consecutive_failures{0};
  std::uint32_t consecutive_successes{0};
  std::uint64_t input_sequence{0};
  std::uint64_t last_aligned_sequence{0};
  double last_alignment_stamp_sec{0.0};
  double last_accepted_stamp_sec{0.0};
};

class TrackingHealthTracker
{
public:
  explicit TrackingHealthTracker(TrackingHealthConfig config = {});

  TrackingHealthSnapshot observe(
    bool accepted,
    std::uint64_t input_sequence,
    double alignment_stamp_sec);

  TrackingHealthSnapshot snapshot() const;

  void resetForRelocalization();

private:
  TrackingHealthConfig config_;
  TrackingHealthSnapshot snapshot_{};
  bool has_observation_{false};
};

}  // namespace localizer
