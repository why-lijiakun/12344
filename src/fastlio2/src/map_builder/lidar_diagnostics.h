#pragma once

#include <Eigen/Core>
#include <limits>

struct LidarDiagnostics
{
    static constexpr double missing = std::numeric_limits<double>::quiet_NaN();
    int iterations = 0, down = 0, near = 0, plane = 0, inliers = 0;
    double first_rms = missing, last_rms = missing, p95 = missing;
    double correction_m = missing, correction_rad = missing;
    Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Constant(missing);
    Eigen::Matrix<double, 21, 1> prior_variance = Eigen::Matrix<double, 21, 1>::Constant(missing);
};
