#pragma once

#include "commons.h"
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <vector>

struct GroundConstraintConfig
{
    bool enable_ground_normal = true;
    bool enable_ground_z_prior = false;
    double normal_sigma_rad = 0.025;
    double normal_huber_k = 1.5;
    double z_prior_sigma_m = 0.30;
    double z_prior_cauchy_k = 0.50;
    double min_range_m = 1.5;
    double max_range_m = 12.0;
    double min_height_m = -1.6;
    double max_height_m = -0.15;
    double max_ground_tilt_deg = 6.0;
    double max_plane_rms_m = 0.045;
    int min_inliers = 40;
    double min_inlier_ratio = 0.45;
    int every_n_keyframes = 2;
};

struct GroundPlaneObservation
{
    bool valid = false;
    V3D normal_body = V3D(0.0, 0.0, 1.0);
    double d_body = 0.0;
    double height_under_sensor = 0.0;
    double rms_m = 0.0;
    double tilt_from_up_deg = 0.0;
    size_t inlier_count = 0;
    double inlier_ratio = 0.0;
};

inline Eigen::Matrix3d skewSymmetric(const V3D &v)
{
    Eigen::Matrix3d S;
    S << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return S;
}

inline GroundPlaneObservation extractLocalGroundPlane(
    const CloudType::Ptr &body_cloud,
    const M3D &r_local,
    const GroundConstraintConfig &cfg)
{
    GroundPlaneObservation obs;
    if (!body_cloud || body_cloud->empty())
        return obs;

    const V3D up_in_body = (r_local.transpose() * V3D(0.0, 0.0, 1.0)).normalized();
    const double min_r2 = cfg.min_range_m * cfg.min_range_m;
    const double max_r2 = cfg.max_range_m * cfg.max_range_m;

    std::vector<V3D> candidates;
    candidates.reserve(1024);
    for (const auto &pt : body_cloud->points)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
            continue;
        const V3D p(pt.x, pt.y, pt.z);
        const double h = p.dot(up_in_body);
        if (h < cfg.min_height_m || h > cfg.max_height_m)
            continue;
        const double r2 = p.squaredNorm() - h * h;
        if (r2 < min_r2 || r2 > max_r2)
            continue;
        candidates.push_back(p);
    }

    if (static_cast<int>(candidates.size()) < cfg.min_inliers)
        return obs;

    // 均匀抽样到最多 400 点，确保每关键帧耗时 < 0.15ms
    std::vector<V3D> sample;
    const size_t max_sample = 400;
    if (candidates.size() <= max_sample)
    {
        sample = std::move(candidates);
    }
    else
    {
        sample.reserve(max_sample);
        const double step = static_cast<double>(candidates.size()) / static_cast<double>(max_sample);
        for (size_t i = 0; i < max_sample; ++i)
        {
            sample.push_back(candidates[static_cast<size_t>(i * step)]);
        }
    }

    const size_t n = sample.size();
    const double ransac_thresh = 0.06;
    const double min_cos_tilt = std::cos(cfg.max_ground_tilt_deg * M_PI / 180.0);

    V3D best_normal = V3D::Zero();
    double best_d = 0.0;
    size_t best_inliers = 0;

    // 确定性步长 3 点 RANSAC（无随机抖动、结果可复现）
    const size_t trials = 30;
    for (size_t t = 0; t < trials; ++t)
    {
        const size_t i0 = (t * 37) % n;
        const size_t i1 = (t * 37 + n / 3 + 11) % n;
        const size_t i2 = (t * 37 + (2 * n) / 3 + 23) % n;
        if (i0 == i1 || i1 == i2 || i0 == i2)
            continue;
        V3D normal = (sample[i1] - sample[i0]).cross(sample[i2] - sample[i0]);
        const double norm = normal.norm();
        if (norm < 1e-3)
            continue;
        normal /= norm;
        if (normal.dot(up_in_body) < 0.0)
            normal = -normal;
        if (normal.dot(up_in_body) < min_cos_tilt)
            continue;
        const double d = -normal.dot(sample[i0]);

        size_t count = 0;
        for (const V3D &p : sample)
        {
            if (std::abs(normal.dot(p) + d) <= ransac_thresh)
                ++count;
        }
        if (count > best_inliers)
        {
            best_inliers = count;
            best_normal = normal;
            best_d = d;
        }
    }

    const double ratio = static_cast<double>(best_inliers) / static_cast<double>(n);
    if (static_cast<int>(best_inliers) < cfg.min_inliers || ratio < cfg.min_inlier_ratio)
        return obs;

    // 对内点做 3x3 PCA 精化平面
    V3D mean = V3D::Zero();
    std::vector<V3D> inliers;
    inliers.reserve(best_inliers);
    for (const V3D &p : sample)
    {
        if (std::abs(best_normal.dot(p) + best_d) <= ransac_thresh)
        {
            inliers.push_back(p);
            mean += p;
        }
    }
    if (static_cast<int>(inliers.size()) < cfg.min_inliers)
        return obs;
    mean /= static_cast<double>(inliers.size());

    M3D cov = M3D::Zero();
    for (const V3D &p : inliers)
    {
        const V3D q = p - mean;
        cov += q * q.transpose();
    }
    cov /= static_cast<double>(inliers.size());

    Eigen::SelfAdjointEigenSolver<M3D> solver(cov);
    if (solver.info() != Eigen::Success)
        return obs;
    const V3D evals = solver.eigenvalues(); // lambda0 <= lambda1 <= lambda2
    if (evals(1) < 1e-4 || evals(2) < 1e-4)
        return obs;
    // 反共线 + 平面度门控（剔除窄马路牙子和楼梯台阶）
    if ((evals(0) / evals(1)) > 0.02 || (evals(1) / evals(2)) < 0.05)
        return obs;

    V3D refined_normal = solver.eigenvectors().col(0).normalized();
    if (refined_normal.dot(up_in_body) < 0.0)
        refined_normal = -refined_normal;

    const double cos_tilt = std::clamp(refined_normal.dot(up_in_body), -1.0, 1.0);
    const double tilt_deg = std::acos(cos_tilt) * 180.0 / M_PI;
    if (tilt_deg > cfg.max_ground_tilt_deg)
        return obs;

    const double refined_d = -refined_normal.dot(mean);
    double sum_sq = 0.0;
    for (const V3D &p : inliers)
    {
        const double e = refined_normal.dot(p) + refined_d;
        sum_sq += e * e;
    }
    const double rms = std::sqrt(sum_sq / static_cast<double>(inliers.size()));
    if (rms > cfg.max_plane_rms_m)
        return obs;

    const double height_under = -refined_d / std::max(0.5, refined_normal.dot(up_in_body));
    if (height_under < -1.35 || height_under > -0.25)
        return obs;

    obs.valid = true;
    obs.normal_body = refined_normal;
    obs.d_body = refined_d;
    obs.height_under_sensor = height_under;
    obs.rms_m = rms;
    obs.tilt_from_up_deg = tilt_deg;
    obs.inlier_count = inliers.size();
    obs.inlier_ratio = static_cast<double>(inliers.size()) / static_cast<double>(n);
    return obs;
}

/// @brief 2自由度局部地面法向竖直约束因子：强制 R_world * n_body 对齐世界 +Z (0,0,1)。
///        只约束 Roll/Pitch，不约束 Yaw 也不压扁真实楼梯/多楼层 Z 高度。
class GroundNormalFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3>
{
public:
    GroundNormalFactor(gtsam::Key key,
                       const V3D &normal_body,
                       const gtsam::SharedNoiseModel &model)
        : gtsam::NoiseModelFactor1<gtsam::Pose3>(model, key),
          m_normal_body(normal_body.normalized())
    {
    }

    gtsam::Vector evaluateError(
        const gtsam::Pose3 &pose,
        boost::optional<gtsam::Matrix &> H = boost::none) const override
    {
        const M3D R = pose.rotation().matrix();
        const V3D n_world = R * m_normal_body;
        if (H)
        {
            gtsam::Matrix J = gtsam::Matrix::Zero(2, 6);
            const M3D d_rot = -R * skewSymmetric(m_normal_body);
            J.block<2, 3>(0, 0) = d_rot.block<2, 3>(0, 0);
            *H = J;
        }
        gtsam::Vector2 err;
        err << n_world.x(), n_world.y();
        return err;
    }

private:
    V3D m_normal_body;
};

/// @brief 1自由度鲁棒地面高程先验因子：配合 Cauchy 核把大平地锁在参考高程，遇到楼梯跃变自动退让。
class GroundElevationFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3>
{
public:
    GroundElevationFactor(gtsam::Key key,
                          const V3D &ground_point_body,
                          double reference_ground_z,
                          const gtsam::SharedNoiseModel &model)
        : gtsam::NoiseModelFactor1<gtsam::Pose3>(model, key),
          m_ground_point_body(ground_point_body),
          m_reference_ground_z(reference_ground_z)
    {
    }

    gtsam::Vector evaluateError(
        const gtsam::Pose3 &pose,
        boost::optional<gtsam::Matrix &> H = boost::none) const override
    {
        const M3D R = pose.rotation().matrix();
        const V3D t = pose.translation();
        const V3D p_world = R * m_ground_point_body + t;
        if (H)
        {
            gtsam::Matrix J = gtsam::Matrix::Zero(1, 6);
            const M3D d_rot = -R * skewSymmetric(m_ground_point_body);
            J.block<1, 3>(0, 0) = d_rot.row(2);
            J.block<1, 3>(0, 3) = R.row(2);
            *H = J;
        }
        gtsam::Vector1 err;
        err << (p_world.z() - m_reference_ground_z);
        return err;
    }

private:
    V3D m_ground_point_body;
    double m_reference_ground_z;
};
