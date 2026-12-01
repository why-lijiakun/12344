#include "loop_region_confirmation.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
constexpr size_t kCandidateRegionIdRadius = 16;
// 6 维马氏距离的 99% 卡方界。这是统计置信度，不是场景的
// 绝对平移/旋转限制。
constexpr double kChiSquareSixDof99 = 16.8118938298;
constexpr double kHalfNdtMapCodeYawBinRad = 3.14159265358979323846 / 60.0;

bool isValidUncertainty(const LoopTransformUncertainty &uncertainty)
{
    return std::isfinite(uncertainty.translation_sigma) &&
           uncertainty.translation_sigma > 0.0 &&
           std::isfinite(uncertainty.rotation_sigma) &&
           uncertainty.rotation_sigma > 0.0;
}
}

LoopTransformUncertainty estimateLoopTransformUncertainty(
    double ndt_fitness, double finest_ndt_resolution,
    double effective_cloud_radius)
{
    LoopTransformUncertainty result;
    if (!std::isfinite(ndt_fitness) || ndt_fitness < 0.0 ||
        !std::isfinite(finest_ndt_resolution) ||
        finest_ndt_resolution <= 0.0 ||
        !std::isfinite(effective_cloud_radius) ||
        effective_cloud_radius <= 0.0)
    {
        return result;
    }

    // PCL fitness 是均方距离；sqrt 后是当前配准的米制噪声尺度。
    // 1/4 最细 NDT 分辨率作为离散化噪声下限。
    result.translation_sigma = std::max(
        0.25 * finest_ndt_resolution, std::sqrt(ndt_fitness));
    result.rotation_sigma = std::max(
        kHalfNdtMapCodeYawBinRad,
        std::atan2(result.translation_sigma, effective_cloud_radius));
    return result;
}

LoopTransformConsistencyResult evaluateLoopTransformConsistency(
    const Eigen::Isometry3d &first,
    const LoopTransformUncertainty &first_uncertainty,
    const Eigen::Isometry3d &second,
    const LoopTransformUncertainty &second_uncertainty)
{
    LoopTransformConsistencyResult result;
    if (!first.matrix().allFinite() || !second.matrix().allFinite() ||
        !isValidUncertainty(first_uncertainty) ||
        !isValidUncertainty(second_uncertainty))
    {
        return result;
    }

    const Eigen::Isometry3d residual = first.inverse() * second;
    result.translation_error = residual.translation().norm();
    const Eigen::AngleAxisd rotation_residual(residual.rotation());
    result.rotation_error = std::abs(rotation_residual.angle());

    const double translation_sigma = std::hypot(
        first_uncertainty.translation_sigma,
        second_uncertainty.translation_sigma);
    const double rotation_sigma = std::hypot(
        first_uncertainty.rotation_sigma,
        second_uncertainty.rotation_sigma);
    const double normalized_translation =
        result.translation_error / translation_sigma;
    const double normalized_rotation = result.rotation_error / rotation_sigma;
    result.normalized_error = normalized_translation * normalized_translation +
                              normalized_rotation * normalized_rotation;
    result.valid = std::isfinite(result.normalized_error);
    result.consistent = result.valid &&
                        result.normalized_error <= kChiSquareSixDof99;
    return result;
}

LoopRegionConfirmation::LoopRegionConfirmation(size_t required_keyframes)
    : required_keyframes_(required_keyframes)
{
    if (required_keyframes_ == 0)
        throw std::invalid_argument("loop_confirm_keyframes must be positive");
}

LoopRegionConfirmationResult LoopRegionConfirmation::observe(
    size_t target_id,
    const Eigen::Isometry3d &global_correction,
    const LoopTransformUncertainty &uncertainty)
{
    LoopRegionConfirmationResult result;
    const size_t target_gap = target_id > last_target_id_
                                  ? target_id - last_target_id_
                                  : last_target_id_ - target_id;
    result.same_region = has_last_ &&
                         target_gap <= kCandidateRegionIdRadius;
    if (result.same_region)
    {
        result.transform_consistency = evaluateLoopTransformConsistency(
            last_global_correction_, last_uncertainty_,
            global_correction, uncertainty);
    }

    const bool continues_consensus = result.same_region &&
                                     result.transform_consistency.consistent;
    count_ = continues_consensus ? count_ + 1 : 1;
    last_target_id_ = target_id;
    last_global_correction_ = global_correction;
    last_uncertainty_ = uncertainty;
    has_last_ = true;
    result.count = count_;
    result.confirmed = count_ >= required_keyframes_;
    return result;
}

void LoopRegionConfirmation::reset()
{
    count_ = 0;
    has_last_ = false;
    last_global_correction_ = Eigen::Isometry3d::Identity();
    last_uncertainty_ = LoopTransformUncertainty{};
}
