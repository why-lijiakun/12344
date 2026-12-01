#pragma once

#include "commons.h"

#include <vector>

class MultiResolutionNdt
{
public:
    struct Result
    {
        bool converged = false;
        M4F final_transform = M4F::Identity();
        std::vector<double> level_scores;
        size_t completed_levels = 0;
    };

    explicit MultiResolutionNdt(std::vector<double> resolutions);

    /// @brief 以 initial_guess 为起点，逐分辨率配准 source 和 target；调用方查看 Result 的收敛标志、各层分数和最终变换。Result 是类内定义的结构（第15章嵌套类型）。
    Result align(const CloudType::Ptr &source,
                 const CloudType::Ptr &target,
                 const M4F &initial_guess) const;

    const std::vector<double> &resolutions() const { return resolutions_; }

private:
    std::vector<double> resolutions_;
};
