#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

struct ScanContextMatch
{
    size_t id = 0;
    float distance = std::numeric_limits<float>::infinity();
    float yaw_hint_rad = 0.0F;
};

struct LoopCandidate
{
    size_t id = 0;
    bool from_position = false;
    bool from_scan_context = false;
    float scan_context_distance = std::numeric_limits<float>::infinity();
    float yaw_hint_rad = 0.0F;
};

enum class LoopCandidateSource
{
    kPosition,
    kScanContext,
    kNdtMapCode,
};

enum class LoopDecision
{
    kNone,
    kPositionOnly,
    kPositionCrossSupported,
    kScanContextOnly,
    kHybridAgree,
    kSourceDisagreement,
    kModeTwoConfirmed,
};

inline bool isLoopDetectionModeValid(int mode)
{
    return mode >= 0 && mode <= 3;
}

inline bool usesPositionLoopCandidates(int mode)
{
    return mode == 1 || mode == 3;
}

inline bool usesScanContextLoopCandidates(int mode)
{
    return mode == 3;
}

inline bool usesNdtMapCodeLoopCandidates(int mode)
{
    return mode == 2;
}

inline bool usesHybridLoopCandidates(int mode)
{
    return mode == 3;
}

inline bool usesModeTwoRobustLoopPipeline(int mode)
{
    return mode == 2;
}

inline bool shouldRunLoopDetection(int mode, size_t key_pose_count)
{
    return isLoopDetectionModeValid(mode) && mode != 0 && key_pose_count >= 10;
}

inline bool isTemporallySeparated(double current_time, double historical_time, double threshold)
{
    return std::abs(current_time - historical_time) > threshold;
}

inline bool isKeyframeSeparated(size_t current_id, size_t historical_id, size_t minimum_id_gap)
{
    return current_id > historical_id && current_id - historical_id > minimum_id_gap;
}

inline bool areLoopTargetsNear(size_t first_id,
                               size_t second_id,
                               size_t maximum_id_gap,
                               double target_pose_distance,
                               double maximum_pose_distance)
{
    const size_t id_gap = first_id > second_id
                              ? first_id - second_id
                              : second_id - first_id;
    return id_gap <= maximum_id_gap ||
           (std::isfinite(target_pose_distance) &&
            target_pose_distance <= maximum_pose_distance);
}

inline std::vector<LoopCandidate> mergeLoopCandidates(
    const std::vector<size_t> &position_candidates,
    const std::vector<ScanContextMatch> &scan_context_candidates)
{
    std::vector<LoopCandidate> merged;
    std::unordered_map<size_t, size_t> candidate_index;

    for (size_t id : position_candidates)
    {
        candidate_index[id] = merged.size();
        LoopCandidate candidate;
        candidate.id = id;
        candidate.from_position = true;
        merged.push_back(candidate);
    }

    for (const ScanContextMatch &match : scan_context_candidates)
    {
        const auto existing = candidate_index.find(match.id);
        if (existing != candidate_index.end())
        {
            LoopCandidate &candidate = merged[existing->second];
            candidate.from_scan_context = true;
            candidate.scan_context_distance = match.distance;
            candidate.yaw_hint_rad = match.yaw_hint_rad;
            continue;
        }

        candidate_index[match.id] = merged.size();
        LoopCandidate candidate;
        candidate.id = match.id;
        candidate.from_scan_context = true;
        candidate.scan_context_distance = match.distance;
        candidate.yaw_hint_rad = match.yaw_hint_rad;
        merged.push_back(candidate);
    }

    return merged;
}

inline std::vector<LoopCandidateSource> loopCandidateAttemptSources(
    const LoopCandidate &candidate)
{
    std::vector<LoopCandidateSource> sources;
    if (candidate.from_position)
        sources.push_back(LoopCandidateSource::kPosition);
    if (candidate.from_scan_context)
        sources.push_back(LoopCandidateSource::kScanContext);
    return sources;
}

inline Eigen::Matrix4f makeScanContextInitialGuess(
    const Eigen::Matrix3d &source_rotation,
    const Eigen::Vector3d &source_translation,
    const Eigen::Matrix3d &target_rotation,
    const Eigen::Vector3d &target_translation,
    float yaw_hint_rad)
{
    const Eigen::Matrix3d yaw_rotation =
        Eigen::AngleAxisd(static_cast<double>(yaw_hint_rad), Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const Eigen::Matrix3d refined_source_rotation = target_rotation * yaw_rotation;
    const Eigen::Vector3d refined_source_translation = target_translation;

    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) =
        (refined_source_rotation * source_rotation.transpose()).cast<float>();
    transform.block<3, 1>(0, 3) =
        (refined_source_translation -
         refined_source_rotation * source_rotation.transpose() * source_translation)
            .cast<float>();
    return transform;
}

inline bool passesPathGatedCylindricalSearch(
    const Eigen::Vector3d &current_pos,
    const Eigen::Vector3d &target_pos,
    double path_distance_between,
    double max_xy_radius,
    double z_base,
    double z_drift_rate)
{
    const double xy_dist = (current_pos.head<2>() - target_pos.head<2>()).norm();
    if (!std::isfinite(xy_dist) || xy_dist > max_xy_radius)
        return false;
    const double dz = std::abs(current_pos.z() - target_pos.z());
    const double allowed_z = std::max(0.0, z_base) +
                             std::max(0.0, z_drift_rate) * std::max(0.0, path_distance_between);
    return std::isfinite(dz) && dz <= allowed_z;
}

inline Eigen::Matrix4f makePositionHeightAlignedGuess(
    const Eigen::Vector3d &source_translation,
    const Eigen::Vector3d &target_translation)
{
    Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
    guess(2, 3) = static_cast<float>(target_translation.z() - source_translation.z());
    return guess;
}
