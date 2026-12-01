#pragma once

#include "commons.h"

#include <cstdint>
#include <memory>
#include <mutex>

#include <pcl/kdtree/kdtree_flann.h>

namespace localizer
{

struct SubmapCenter
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct SlidingSubmapConfig
{
  double radius_m{50.0};
  double refresh_distance_m{10.0};
  double hard_validity_distance_m{20.0};
  double refresh_check_period_sec{5.0};
};

enum class SubmapUpdateAction
{
  kReused,
  kRebuilt,
  kFallbackToPrevious,
  kUnavailable,
};

enum class SubmapUpdateReason
{
  kNone,
  kForced,
  kDistanceThreshold,
  kHardValidity,
  kCheckPeriodNotElapsed,
  kBelowRefreshDistance,
  kInvalidInput,
  kMapUnavailable,
  kQueryFailed,
};

struct SubmapUpdateInfo
{
  SubmapUpdateAction action{SubmapUpdateAction::kUnavailable};
  SubmapUpdateReason reason{SubmapUpdateReason::kNone};
  std::uint64_t previous_submap_id{0U};
  std::uint64_t active_submap_id{0U};
  SubmapCenter previous_center;
  SubmapCenter requested_center;
  double center_distance_m{0.0};
  double seconds_since_check{0.0};
  double build_duration_sec{0.0};
  std::size_t rough_points{0U};
  std::size_t refine_points{0U};
};

struct SlidingSubmapSnapshot
{
  std::uint64_t submap_id{0U};
  std::uint64_t map_generation{0U};
  SubmapCenter center;
  double radius_m{0.0};
  double built_steady_sec{0.0};
  CloudType::ConstPtr rough_cloud;
  CloudType::ConstPtr refine_cloud;
};

class SlidingSubmapManager
{
public:
  explicit SlidingSubmapManager(SlidingSubmapConfig config = {});

  bool setFullMaps(
    const CloudType::Ptr & rough_map,
    const CloudType::Ptr & refine_map);

  std::shared_ptr<const SlidingSubmapSnapshot> ensureSubmap(
    const SubmapCenter & center,
    double steady_now_sec,
    bool force_refresh,
    SubmapUpdateInfo * update_info = nullptr);

  std::shared_ptr<const SlidingSubmapSnapshot> activeSnapshot() const;
  bool activeValidFor(const SubmapCenter & center) const;
  std::uint64_t mapGeneration() const;

private:
  static double planarDistance(
    const SubmapCenter & lhs,
    const SubmapCenter & rhs);
  CloudType::Ptr radiusQuery(
    pcl::KdTreeFLANN<PointType> & tree,
    const CloudType::Ptr & map,
    const SubmapCenter & center) const;

  SlidingSubmapConfig config_;
  mutable std::mutex mutex_;
  CloudType::Ptr rough_map_;
  CloudType::Ptr refine_map_;
  pcl::KdTreeFLANN<PointType> rough_tree_;
  pcl::KdTreeFLANN<PointType> refine_tree_;
  std::shared_ptr<const SlidingSubmapSnapshot> active_;
  double last_refresh_check_steady_sec_{0.0};
  std::uint64_t map_generation_{0U};
  std::uint64_t next_submap_id_{1U};
};

}  // namespace localizer
