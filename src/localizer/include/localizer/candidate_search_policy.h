#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace localizer
{

enum class FinalCorrectionMode
{
  kRelocalize,
  kTracking,
};

struct CandidateSearchConfig
{
  bool enabled{false};
  double xy_radius{0.0};
  double xy_step{0.2};
  double yaw_radius{0.0};
  double yaw_step{0.08726646259971647};
  int top_k{1};
  double max_final_correction_xy{std::numeric_limits<double>::infinity()};
  double max_final_correction_yaw{std::numeric_limits<double>::infinity()};
  double tracking_max_final_correction_xy{std::numeric_limits<double>::infinity()};
  double tracking_max_final_correction_yaw{std::numeric_limits<double>::infinity()};
};

struct CandidateOffset
{
  int index{0};
  double dx{0.0};
  double dy{0.0};
  double dyaw{0.0};
};

struct RoughCandidateScore
{
  int candidate_index{0};
  bool converged{false};
  double score{std::numeric_limits<double>::infinity()};
};

inline double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

inline std::vector<double> symmetricOffsets(double radius, double step)
{
  if (radius <= 0.0 || step <= 0.0) {
    return {0.0};
  }

  std::vector<double> values{0.0};
  for (double value = step; value <= radius + 1e-9; value += step) {
    values.push_back(value);
    values.push_back(-value);
  }
  return values;
}

inline std::vector<CandidateOffset> generateCandidateOffsets(
  const CandidateSearchConfig & config)
{
  if (!config.enabled) {
    return {CandidateOffset{}};
  }

  const auto x_values = symmetricOffsets(config.xy_radius, config.xy_step);
  const auto y_values = symmetricOffsets(config.xy_radius, config.xy_step);
  const auto yaw_values = symmetricOffsets(config.yaw_radius, config.yaw_step);

  std::vector<CandidateOffset> offsets;
  offsets.reserve(x_values.size() * y_values.size() * yaw_values.size());
  int index = 0;
  for (const double dyaw : yaw_values) {
    for (const double dx : x_values) {
      for (const double dy : y_values) {
        offsets.push_back(CandidateOffset{index++, dx, dy, dyaw});
      }
    }
  }
  return offsets;
}

inline int candidateSearchLevel(
  const CandidateOffset & candidate,
  const CandidateSearchConfig & config)
{
  const auto axis_level = [](double value, double step) {
      if (step <= 0.0) {
        return 0;
      }
      return static_cast<int>(std::lround(std::abs(value) / step));
    };
  return std::max(
    {axis_level(candidate.dx, config.xy_step),
      axis_level(candidate.dy, config.xy_step),
      axis_level(candidate.dyaw, config.yaw_step)});
}

inline std::vector<CandidateOffset> orderedCandidateOffsets(
  const CandidateSearchConfig & config)
{
  auto offsets = generateCandidateOffsets(config);
  std::stable_sort(
    offsets.begin(), offsets.end(),
    [&config](const CandidateOffset & lhs, const CandidateOffset & rhs) {
      const int lhs_level = candidateSearchLevel(lhs, config);
      const int rhs_level = candidateSearchLevel(rhs, config);
      if (lhs_level != rhs_level) {
        return lhs_level < rhs_level;
      }
      const double xy_step = config.xy_step > 0.0 ? config.xy_step : 1.0;
      const double yaw_step = config.yaw_step > 0.0 ? config.yaw_step : 1.0;
      const double lhs_cost = std::hypot(lhs.dx, lhs.dy) / xy_step +
        std::abs(lhs.dyaw) / yaw_step;
      const double rhs_cost = std::hypot(rhs.dx, rhs.dy) / xy_step +
        std::abs(rhs.dyaw) / yaw_step;
      if (lhs_cost != rhs_cost) {
        return lhs_cost < rhs_cost;
      }
      return lhs.index < rhs.index;
    });
  return offsets;
}

inline std::vector<RoughCandidateScore> selectTopRoughCandidates(
  std::vector<RoughCandidateScore> candidates,
  int top_k,
  double rough_score_thresh)
{
  candidates.erase(
    std::remove_if(
      candidates.begin(), candidates.end(),
      [rough_score_thresh](const RoughCandidateScore & candidate) {
        return !candidate.converged || candidate.score > rough_score_thresh;
      }),
    candidates.end());
  std::sort(
    candidates.begin(), candidates.end(),
    [](const RoughCandidateScore & lhs, const RoughCandidateScore & rhs) {
      if (lhs.score == rhs.score) {
        return lhs.candidate_index < rhs.candidate_index;
      }
      return lhs.score < rhs.score;
    });
  const auto limit = static_cast<std::size_t>(std::max(1, top_k));
  if (candidates.size() > limit) {
    candidates.resize(limit);
  }
  return candidates;
}

inline bool isFinalCorrectionAccepted(
  double dx,
  double dy,
  double dyaw,
  const CandidateSearchConfig & config,
  FinalCorrectionMode mode = FinalCorrectionMode::kRelocalize)
{
  const double xy = std::hypot(dx, dy);
  const double yaw = std::abs(normalizeAngle(dyaw));
  const double max_xy = mode == FinalCorrectionMode::kTracking ?
    config.tracking_max_final_correction_xy : config.max_final_correction_xy;
  const double max_yaw = mode == FinalCorrectionMode::kTracking ?
    config.tracking_max_final_correction_yaw : config.max_final_correction_yaw;
  return xy <= max_xy && yaw <= max_yaw;
}

}  // namespace localizer
