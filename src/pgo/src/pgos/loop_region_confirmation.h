#pragma once

#include <cstddef>
#include <limits>

#include <Eigen/Core>
#include <Eigen/Geometry>

struct LoopTransformUncertainty
{
    double translation_sigma = std::numeric_limits<double>::infinity();
    double rotation_sigma = std::numeric_limits<double>::infinity();
};

struct LoopTransformConsistencyResult
{
    bool valid = false;
    bool consistent = false;
    double translation_error = std::numeric_limits<double>::infinity();
    double rotation_error = std::numeric_limits<double>::infinity();
    double normalized_error = std::numeric_limits<double>::infinity();
};

LoopTransformUncertainty estimateLoopTransformUncertainty(
    double ndt_fitness, double finest_ndt_resolution,
    double effective_cloud_radius);

LoopTransformConsistencyResult evaluateLoopTransformConsistency(
    const Eigen::Isometry3d &first,
    const LoopTransformUncertainty &first_uncertainty,
    const Eigen::Isometry3d &second,
    const LoopTransformUncertainty &second_uncertainty);

struct LoopRegionConfirmationResult
{
    size_t count = 0;
    bool confirmed = false;
    bool same_region = false;
    LoopTransformConsistencyResult transform_consistency;
};

// 确认“连续成功检测命中同一历史区域，且全局 SE(3) 修正相互一致”。
// 比较的是相邻修正的循环残差，而不是限制累计漂移的绝对大小。
class LoopRegionConfirmation
{
public:
    explicit LoopRegionConfirmation(size_t required_keyframes);

    /// @brief 用本次目标帧、全局修正和不确定度更新连续确认计数。结果的 confirmed 字段告诉上层是否进入试优化（第4、10章）。
    LoopRegionConfirmationResult observe(
        size_t target_id,
        const Eigen::Isometry3d &global_correction,
        const LoopTransformUncertainty &uncertainty);
    void reset();

private:
    size_t required_keyframes_;
    size_t count_ = 0;
    size_t last_target_id_ = 0;
    bool has_last_ = false;
    Eigen::Isometry3d last_global_correction_ = Eigen::Isometry3d::Identity();
    LoopTransformUncertainty last_uncertainty_;
};
