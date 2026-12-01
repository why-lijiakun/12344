#include "sliding_submap_manager.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace localizer
{

SlidingSubmapManager::SlidingSubmapManager(SlidingSubmapConfig config)
: config_(config)
{
  config_.radius_m = std::max(0.01, config_.radius_m);
  config_.refresh_distance_m = std::max(0.0, config_.refresh_distance_m);
  config_.hard_validity_distance_m = std::max(
    config_.refresh_distance_m, config_.hard_validity_distance_m);
  config_.refresh_check_period_sec = std::max(0.0, config_.refresh_check_period_sec);
}

bool SlidingSubmapManager::setFullMaps(
  const CloudType::Ptr & rough_map,
  const CloudType::Ptr & refine_map)
{
  if (!rough_map || !refine_map || rough_map->empty() || refine_map->empty()) {
    return false;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  rough_map_ = rough_map;
  refine_map_ = refine_map;
  rough_tree_.setInputCloud(rough_map_);
  refine_tree_.setInputCloud(refine_map_);
  active_.reset();
  last_refresh_check_steady_sec_ = 0.0;
  if (map_generation_ < std::numeric_limits<std::uint64_t>::max()) {
    ++map_generation_;
  }
  return true;
}

std::shared_ptr<const SlidingSubmapSnapshot>
SlidingSubmapManager::ensureSubmap(
  const SubmapCenter & center,
  double steady_now_sec,
  bool force_refresh,
  SubmapUpdateInfo * update_info)
{
  SubmapUpdateInfo info;
  info.requested_center = center;
  if (!std::isfinite(center.x) || !std::isfinite(center.y) ||
    !std::isfinite(center.z) || !std::isfinite(steady_now_sec) || steady_now_sec < 0.0)
  {
    info.reason = SubmapUpdateReason::kInvalidInput;
    if (update_info) {
      *update_info = info;
    }
    return nullptr;
  }

  const std::lock_guard<std::mutex> lock(mutex_);
  if (!rough_map_ || !refine_map_) {
    info.reason = SubmapUpdateReason::kMapUnavailable;
    if (update_info) {
      *update_info = info;
    }
    return nullptr;
  }

  bool hard_invalid = false;
  bool refresh_due = force_refresh || !active_;
  info.reason = force_refresh ? SubmapUpdateReason::kForced : SubmapUpdateReason::kNone;
  if (active_ && !force_refresh) {
    const double distance = planarDistance(active_->center, center);
    const double seconds_since_check = steady_now_sec - last_refresh_check_steady_sec_;
    info.previous_submap_id = active_->submap_id;
    info.active_submap_id = active_->submap_id;
    info.previous_center = active_->center;
    info.center_distance_m = distance;
    info.seconds_since_check = seconds_since_check;
    info.rough_points = active_->rough_cloud->size();
    info.refine_points = active_->refine_cloud->size();

    hard_invalid = distance >= config_.hard_validity_distance_m;
    if (hard_invalid) {
      refresh_due = true;
      info.reason = SubmapUpdateReason::kHardValidity;
    } else if (seconds_since_check < config_.refresh_check_period_sec) {
      info.action = SubmapUpdateAction::kReused;
      info.reason = SubmapUpdateReason::kCheckPeriodNotElapsed;
      if (update_info) {
        *update_info = info;
      }
      return active_;
    } else {
      last_refresh_check_steady_sec_ = steady_now_sec;
      if (distance < config_.refresh_distance_m) {
        info.action = SubmapUpdateAction::kReused;
        info.reason = SubmapUpdateReason::kBelowRefreshDistance;
        if (update_info) {
          *update_info = info;
        }
        return active_;
      }
      refresh_due = true;
      info.reason = SubmapUpdateReason::kDistanceThreshold;
    }
  }

  if (!refresh_due) {
    info.action = SubmapUpdateAction::kReused;
    if (update_info) {
      *update_info = info;
    }
    return active_;
  }

  const auto build_start = std::chrono::steady_clock::now();
  auto rough = radiusQuery(rough_tree_, rough_map_, center);
  auto refine = radiusQuery(refine_tree_, refine_map_, center);
  info.build_duration_sec = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - build_start).count();
  if (!rough || !refine || rough->empty() || refine->empty()) {
    info.reason = SubmapUpdateReason::kQueryFailed;
    if (active_ && !force_refresh && !hard_invalid) {
      info.action = SubmapUpdateAction::kFallbackToPrevious;
      info.active_submap_id = active_->submap_id;
      info.rough_points = active_->rough_cloud->size();
      info.refine_points = active_->refine_cloud->size();
      if (update_info) {
        *update_info = info;
      }
      return active_;
    }
    info.action = SubmapUpdateAction::kUnavailable;
    if (update_info) {
      *update_info = info;
    }
    return nullptr;
  }

  auto snapshot = std::make_shared<SlidingSubmapSnapshot>();
  snapshot->submap_id = next_submap_id_;
  snapshot->map_generation = map_generation_;
  snapshot->center = center;
  snapshot->radius_m = config_.radius_m;
  snapshot->built_steady_sec = steady_now_sec;
  snapshot->rough_cloud = rough;
  snapshot->refine_cloud = refine;
  active_ = snapshot;
  last_refresh_check_steady_sec_ = steady_now_sec;
  info.action = SubmapUpdateAction::kRebuilt;
  info.active_submap_id = snapshot->submap_id;
  info.rough_points = rough->size();
  info.refine_points = refine->size();
  if (next_submap_id_ < std::numeric_limits<std::uint64_t>::max()) {
    ++next_submap_id_;
  }
  if (update_info) {
    *update_info = info;
  }
  return active_;
}

std::shared_ptr<const SlidingSubmapSnapshot>
SlidingSubmapManager::activeSnapshot() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return active_;
}

bool SlidingSubmapManager::activeValidFor(const SubmapCenter & center) const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return active_ && planarDistance(active_->center, center) <
         config_.hard_validity_distance_m;
}

std::uint64_t SlidingSubmapManager::mapGeneration() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return map_generation_;
}

double SlidingSubmapManager::planarDistance(
  const SubmapCenter & lhs,
  const SubmapCenter & rhs)
{
  return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
}

CloudType::Ptr SlidingSubmapManager::radiusQuery(
  pcl::KdTreeFLANN<PointType> & tree,
  const CloudType::Ptr & map,
  const SubmapCenter & center) const
{
  PointType query;
  query.x = static_cast<float>(center.x);
  query.y = static_cast<float>(center.y);
  query.z = static_cast<float>(center.z);
  std::vector<int> indices;
  std::vector<float> distances;
  if (tree.radiusSearch(query, config_.radius_m, indices, distances) <= 0) {
    return nullptr;
  }
  CloudType::Ptr result(new CloudType);
  result->reserve(indices.size());
  for (const int index : indices) {
    if (index >= 0 && static_cast<std::size_t>(index) < map->size()) {
      result->push_back((*map)[static_cast<std::size_t>(index)]);
    }
  }
  result->width = result->size();
  result->height = 1U;
  result->is_dense = map->is_dense;
  return result;
}

}  // namespace localizer
