#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

struct AlignmentCandidateReport
{
  int candidate_index{0};
  double seed_dx{0.0};
  double seed_dy{0.0};
  double seed_dyaw{0.0};
  bool rough_converged{false};
  double rough_score{std::numeric_limits<double>::infinity()};
  double rough_final_dx{0.0};
  double rough_final_dy{0.0};
  double rough_final_dyaw{0.0};
  bool rough_passed{false};
  bool refine_converged{false};
  double refine_score{std::numeric_limits<double>::infinity()};
  double final_dx{0.0};
  double final_dy{0.0};
  double final_dyaw{0.0};
  bool final_correction_accepted{true};
  bool refine_passed{false};
  std::string reject_reason;
};

struct AlignmentReport
{
  bool candidate_search_used{false};
  bool accepted{false};
  bool obsolete{false};
  std::string reject_reason;
  std::uint64_t map_generation{0U};
  std::uint64_t submap_id{0U};
  std::size_t rough_input_points{0};
  std::size_t refine_input_points{0};
  std::size_t rough_map_points{0};
  std::size_t refine_map_points{0};
  std::vector<AlignmentCandidateReport> candidates;
};
