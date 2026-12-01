#include "multi_resolution_ndt.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <tuple>

#include <pcl/registration/ndt.h>

namespace
{
bool hasUsableTargetCell(const CloudType::Ptr &cloud, double resolution)
{
    if (!cloud)
        return false;
    std::map<std::tuple<int, int, int>, size_t> counts;
    for (const PointType &point : cloud->points)
    {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z))
        {
            continue;
        }
        const auto key = std::make_tuple(
            static_cast<int>(std::floor(point.x / resolution)),
            static_cast<int>(std::floor(point.y / resolution)),
            static_cast<int>(std::floor(point.z / resolution)));
        if (++counts[key] >= 6U)
            return true;
    }
    return false;
}
} // namespace

MultiResolutionNdt::MultiResolutionNdt(std::vector<double> resolutions)
    : resolutions_(std::move(resolutions))
{
    if (resolutions_.empty())
        throw std::invalid_argument("NDT resolutions must not be empty");
    for (size_t index = 0; index < resolutions_.size(); ++index)
    {
        if (!std::isfinite(resolutions_[index]) || resolutions_[index] <= 0.0)
            throw std::invalid_argument("NDT resolutions must be positive");
        if (index > 0 && resolutions_[index] >= resolutions_[index - 1])
            throw std::invalid_argument(
                "NDT resolutions must be strictly coarse-to-fine");
    }
}

MultiResolutionNdt::Result MultiResolutionNdt::align(
    const CloudType::Ptr &source,
    const CloudType::Ptr &target,
    const M4F &initial_guess) const
{
    Result result;
    result.final_transform = initial_guess;
    if (!source || !target || source->empty() || target->empty() ||
        !initial_guess.allFinite())
    {
        return result;
    }

    M4F guess = initial_guess;
    for (double resolution : resolutions_)
    {
        // PCL NDT 的目标体素需要足够点数估计协方差。总点数足够但每个
        // 体素都过稀时，部分 PCL 版本不会安全返回未收敛，因此先 fail-closed。
        if (!hasUsableTargetCell(target, resolution))
            return result;
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setResolution(static_cast<float>(resolution));
        ndt.setMaximumIterations(50);
        ndt.setStepSize(std::max(0.1, 0.25 * resolution));
        ndt.setTransformationEpsilon(
            std::max(1e-4, 0.01 * resolution));
        ndt.setInputSource(source);
        ndt.setInputTarget(target);
        CloudType aligned;
        ndt.align(aligned, guess);
        const double score = ndt.getFitnessScore();
        result.level_scores.push_back(score);
        if (!ndt.hasConverged() || !std::isfinite(score) ||
            !ndt.getFinalTransformation().allFinite())
        {
            return result;
        }
        guess = ndt.getFinalTransformation();
        result.final_transform = guess;
        ++result.completed_levels;
    }
    result.converged = result.completed_levels == resolutions_.size();
    return result;
}
