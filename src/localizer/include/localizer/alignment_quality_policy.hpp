#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "localizer/tracking_health.hpp"

namespace localizer
{

enum class AlignmentMode
{
  kRelocalize,
  kTracking,
};

struct AlignmentObservation
{
  bool accepted{false};
  bool rough_converged{false};
  bool refine_converged{false};
  double rough_score{0.0};
  double refine_score{0.0};
  std::uint32_t input_points{0};
  double correction_xy{0.0};
  double correction_yaw{0.0};
  std::string reason;
};

struct AlignmentCandidateObservation
{
  bool rough_converged{false};
  bool refine_converged{false};
  bool refine_passed{false};
  double rough_score{0.0};
  double refine_score{0.0};
  double correction_x{0.0};
  double correction_y{0.0};
  double correction_yaw{0.0};
  std::string reject_reason;
};

AlignmentObservation summarizeAlignmentReport(
  bool alignment_result,
  bool report_accepted,
  const std::string & reject_reason,
  std::size_t raw_input_points,
  const std::vector<AlignmentCandidateObservation> & candidates);

struct AlignmentQualitySnapshot
{
  std::uint64_t sequence{0};
  AlignmentMode mode{AlignmentMode::kTracking};
  TrackingHealthSnapshot health;
  AlignmentObservation observation;
};

class AlignmentQualityPolicy
{
public:
  explicit AlignmentQualityPolicy(TrackingHealthConfig tracking_config = {});

  void configureTracking(TrackingHealthConfig tracking_config);

  bool shouldAlign(std::uint64_t input_sequence) const;

  std::optional<AlignmentQualitySnapshot> recordAlignment(
    AlignmentMode mode,
    std::uint64_t input_sequence,
    double alignment_stamp_sec,
    const AlignmentObservation & observation);

  void resetForRelocalization();

private:
  TrackingHealthTracker tracking_tracker_;
  TrackingHealthTracker relocalize_tracker_;
  std::uint64_t quality_sequence_{0};
  std::uint64_t last_aligned_input_sequence_{0};
  bool has_aligned_input_{false};
};

}  // namespace localizer
