#include "simple_pgo.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <unordered_map>

#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

namespace
{
constexpr size_t kModeTwoMaxDescriptorCandidates = 5;
constexpr size_t kModeTwoMaxGeometryAttempts = 4;
constexpr size_t kModeTwoCandidateRegionRadius = 16;
constexpr int kModeTwoSourceTrailingKeyframes = 4;
constexpr size_t kModeTwoMinimumCloudPoints = 50;
constexpr double kChiSquareSixDof99 = 16.8118938298;
constexpr double kModeTwoLoopNoiseSigmaScale = 3.0;

NdtMapCodeDescriptor::Config makeNdtMapCodeConfig(const Config &config)
{
    NdtMapCodeDescriptor::Config ndtmc_config;
    ndtmc_config.max_radius = config.scan_context_max_radius;
    ndtmc_config.voxel_resolution = config.ndtmc_voxel_resolution;
    return ndtmc_config;
}

double effectiveCloudRadius(const CloudType::Ptr &cloud)
{
    if (!cloud || cloud->empty())
        return 0.0;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    size_t finite_points = 0;
    for (const PointType &point : cloud->points)
    {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z))
            continue;
        centroid += Eigen::Vector3d(point.x, point.y, point.z);
        ++finite_points;
    }
    if (finite_points == 0)
        return 0.0;
    centroid /= static_cast<double>(finite_points);
    double squared_radius_sum = 0.0;
    for (const PointType &point : cloud->points)
    {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.z))
            continue;
        squared_radius_sum +=
            (Eigen::Vector3d(point.x, point.y, point.z) - centroid)
                .squaredNorm();
    }
    return std::sqrt(squared_radius_sum /
                     static_cast<double>(finite_points));
}

Eigen::Isometry3d toIsometry(const M4F &transform)
{
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.matrix() = transform.cast<double>();
    return result;
}

gtsam::SharedNoiseModel loopNoise(const LoopPair &pair, bool robust)
{
    const double fallback_variance = std::max(pair.score, 1e-4);
    const double rotation_variance =
        std::isfinite(pair.rotation_variance) && pair.rotation_variance > 0.0
            ? pair.rotation_variance
            : fallback_variance;
    const double translation_variance =
        std::isfinite(pair.translation_variance) &&
                pair.translation_variance > 0.0
            ? pair.translation_variance
            : fallback_variance;
    const auto base = gtsam::noiseModel::Diagonal::Variances(
        (gtsam::Vector(6) << rotation_variance, rotation_variance,
         rotation_variance, translation_variance, translation_variance,
         translation_variance)
            .finished());
    if (!robust)
        return base;
    return gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(1.345), base);
}
} // namespace

SimplePGO::SimplePGO(const Config &config)
    : m_config(config),
      m_scan_context(static_cast<float>(config.scan_context_max_radius)),
      m_ndtmc_descriptor(makeNdtMapCodeConfig(config)),
      m_multi_resolution_ndt(config.ndt_resolutions),
      m_loop_confirmation(static_cast<size_t>(std::max(1, config.loop_confirm_keyframes))),
      m_coarse_ndt(std::vector<double>{2.0, 1.0})
{
    if (usesModeTwoRobustLoopPipeline(config.loop_detection_mode))
    {
        if (config.loop_confirm_keyframes <= 0)
            throw std::invalid_argument("loop_confirm_keyframes must be positive");
        if (!std::isfinite(config.ndtmc_distance_threshold) ||
            config.ndtmc_distance_threshold < 0.0 ||
            config.ndtmc_distance_threshold > 2.0)
            throw std::invalid_argument(
                "ndtmc_distance_threshold must be in [0, 2]");
        if (!std::isfinite(config.ndt_fitness_threshold) ||
            config.ndt_fitness_threshold < 0.0)
            throw std::invalid_argument(
                "ndt_fitness_threshold must be non-negative");
    }
    gtsam::ISAM2Params isam2_params;
    isam2_params.relinearizeThreshold = 0.01;
    isam2_params.relinearizeSkip = 1;
    m_isam2 = std::make_shared<gtsam::ISAM2>(isam2_params);
    m_initial_values.clear();
    m_graph.resize(0);
    m_r_offset.setIdentity();
    m_t_offset.setZero();

    m_icp.setMaximumIterations(50);
    m_icp.setMaxCorrespondenceDistance(10);
    m_icp.setTransformationEpsilon(1e-6);
    m_icp.setEuclideanFitnessEpsilon(1e-6);
    m_icp.setRANSACIterations(0);

    m_gicp.setMaximumIterations(25);
    m_gicp.setMaxCorrespondenceDistance(2.0);
    m_gicp.setTransformationEpsilon(1e-5);
    m_gicp.setEuclideanFitnessEpsilon(1e-5);
}

gtsam::SharedNoiseModel SimplePGO::makeOdomBetweenNoise(double step_distance) const
{
    const double base_step = std::max(0.15, m_config.key_pose_delta_trans);
    const double scale = std::clamp(step_distance / base_step, 0.5, 4.0);
    const double var_rp = std::pow(std::max(1e-4, m_config.odom_rot_rp_sigma), 2.0) * scale;
    const double var_yaw = std::pow(std::max(1e-4, m_config.odom_rot_yaw_sigma), 2.0) * scale;
    const double var_xy = std::pow(std::max(1e-4, m_config.odom_trans_xy_sigma), 2.0) * scale;
    const double var_z = std::pow(std::max(1e-4, m_config.odom_trans_z_sigma), 2.0) * scale;
    return gtsam::noiseModel::Diagonal::Variances(
        (gtsam::Vector(6) << var_rp, var_rp, var_yaw, var_xy, var_xy, var_z).finished());
}

bool SimplePGO::isKeyPose(const PoseWithTime &pose)
{
    if (m_key_poses.size() == 0)
        return true;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    double delta_trans = (pose.t - last_item.t_local).norm();
    double delta_deg = Eigen::Quaterniond(pose.r).angularDistance(Eigen::Quaterniond(last_item.r_local)) * 57.324;
    if (delta_trans > m_config.key_pose_delta_trans || delta_deg > m_config.key_pose_delta_deg)
        return true;
    return false;
}
bool SimplePGO::addKeyPose(const CloudWithPose &cloud_with_pose)
{
    if (!isKeyPose(cloud_with_pose.pose))
        return false;
    return insertKeyPoseInternal(cloud_with_pose);
}

bool SimplePGO::addTailKeyPoseIfNeeded(
    const CloudWithPose &cloud_with_pose, double min_trans, double min_time_gap)
{
    if (!cloud_with_pose.cloud || cloud_with_pose.cloud->size() < 50)
        return false;
    if (m_key_poses.empty())
        return insertKeyPoseInternal(cloud_with_pose);
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    const double delta_trans = (cloud_with_pose.pose.t - last_item.t_local).norm();
    const double delta_time = cloud_with_pose.pose.second - last_item.time;
    if (delta_trans < min_trans && delta_time < min_time_gap)
        return false;
    return insertKeyPoseInternal(cloud_with_pose);
}

bool SimplePGO::insertKeyPoseInternal(const CloudWithPose &cloud_with_pose)
{
    size_t idx = m_key_poses.size();
    M3D init_r = m_r_offset * cloud_with_pose.pose.r;
    V3D init_t = m_r_offset * cloud_with_pose.pose.t + m_t_offset;
    m_initial_values.insert(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)));
    double cum_dist = 0.0;
    if (idx == 0)
    {
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * 1e-12);
        m_graph.add(gtsam::PriorFactor<gtsam::Pose3>(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)), noise));
    }
    else
    {
        const KeyPoseWithCloud &last_item = m_key_poses.back();
        const double step_dist = (cloud_with_pose.pose.t - last_item.t_local).norm();
        cum_dist = last_item.cumulative_distance + step_dist;
        M3D r_between = last_item.r_local.transpose() * cloud_with_pose.pose.r;
        V3D t_between = last_item.r_local.transpose() * (cloud_with_pose.pose.t - last_item.t_local);
        m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
            idx - 1, idx,
            gtsam::Pose3(gtsam::Rot3(r_between), gtsam::Point3(t_between)),
            makeOdomBetweenNoise(step_dist)));
    }
    KeyPoseWithCloud item;
    item.time = cloud_with_pose.pose.second;
    item.cumulative_distance = cum_dist;
    item.r_local = cloud_with_pose.pose.r;
    item.t_local = cloud_with_pose.pose.t;
    item.body_cloud = cloud_with_pose.cloud;
    item.cloud_frame = cloud_with_pose.cloud_frame;
    item.r_global = init_r;
    item.t_global = init_t;
    m_key_poses.push_back(item);

    // 局部地面法向竖直约束 + 可选鲁棒地面高程先验（扳直长距离锅底弯折，同时自动跳过楼梯/陡坡）
    if ((m_config.ground_normal_enable || m_config.ground_z_prior_enable) &&
        (idx % static_cast<size_t>(std::max(1, m_config.ground_constraint_every_n)) == 0))
    {
        GroundConstraintConfig gcfg;
        gcfg.enable_ground_normal = m_config.ground_normal_enable;
        gcfg.enable_ground_z_prior = m_config.ground_z_prior_enable;
        gcfg.normal_sigma_rad = std::max(0.005, m_config.ground_normal_sigma_rad);
        gcfg.z_prior_sigma_m = std::max(0.05, m_config.ground_z_prior_sigma_m);
        gcfg.z_prior_cauchy_k = std::max(0.10, m_config.ground_z_prior_cauchy_k);

        const GroundPlaneObservation gobs =
            extractLocalGroundPlane(item.body_cloud, item.r_local, gcfg);
        if (gobs.valid)
        {
            if (m_config.ground_normal_enable)
            {
                auto base_noise = gtsam::noiseModel::Isotropic::Sigma(2, gcfg.normal_sigma_rad);
                auto robust_noise = gtsam::noiseModel::Robust::Create(
                    gtsam::noiseModel::mEstimator::Huber::Create(gcfg.normal_huber_k),
                    base_noise);
                m_graph.add(GroundNormalFactor(idx, gobs.normal_body, robust_noise));
                ++m_ground_normal_factors_added;
            }
            if (m_config.ground_z_prior_enable)
            {
                const V3D ground_pt_body = -gobs.d_body * gobs.normal_body;
                if (!m_has_reference_ground_z)
                {
                    m_reference_ground_z = (item.r_global * ground_pt_body + item.t_global).z();
                    m_has_reference_ground_z = true;
                }
                else
                {
                    auto z_base = gtsam::noiseModel::Isotropic::Sigma(1, gcfg.z_prior_sigma_m);
                    auto z_robust = gtsam::noiseModel::Robust::Create(
                        gtsam::noiseModel::mEstimator::Cauchy::Create(gcfg.z_prior_cauchy_k),
                        z_base);
                    m_graph.add(GroundElevationFactor(idx, ground_pt_body, m_reference_ground_z, z_robust));
                    ++m_ground_z_factors_added;
                }
            }
        }
    }

    if (usesScanContextLoopCandidates(m_config.loop_detection_mode))
    {
        CloudType::Ptr sc_cloud = m_key_poses.back().body_cloud;
        if (m_config.scan_context_submap_keyframes > 0)
        {
            sc_cloud = getLocalDescriptorSubMap(
                static_cast<int>(idx),
                m_config.scan_context_submap_keyframes,
                std::max(0.12, m_config.submap_resolution));
        }
        m_key_poses.back().scan_context_descriptor = m_scan_context.makeDescriptor(sc_cloud);
        m_scan_context.addDescriptor(idx, m_key_poses.back().scan_context_descriptor);
    }
    if (usesNdtMapCodeLoopCandidates(m_config.loop_detection_mode))
    {
        const auto descriptor_begin = std::chrono::steady_clock::now();
        CloudType::Ptr descriptor_cloud = getLocalDescriptorSubMap(
            static_cast<int>(idx), kModeTwoSourceTrailingKeyframes,
            std::max(0.10, m_config.submap_resolution));
        m_key_poses.back().ndtmc_descriptor =
            m_ndtmc_descriptor.makeDescriptor(descriptor_cloud);
        m_ndtmc_descriptor.addDescriptor(
            idx, m_key_poses.back().ndtmc_descriptor);
        m_key_poses.back().ndtmc_descriptor_time_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - descriptor_begin)
                .count();
    }
    return true;
}

CloudType::Ptr SimplePGO::getSubMap(int idx, int half_range, double resolution)
{
    assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
    int min_idx = std::max(0, idx - half_range);
    int max_idx = std::min(static_cast<int>(m_key_poses.size()) - 1, idx + half_range);

    CloudType::Ptr ret(new CloudType);
    for (int i = min_idx; i <= max_idx; i++)
    {
        CloudType::Ptr body_cloud = m_key_poses[i].body_cloud;
        CloudType::Ptr global_cloud(new CloudType);
        pcl::transformPointCloud(*body_cloud, *global_cloud, m_key_poses[i].t_global, Eigen::Quaterniond(m_key_poses[i].r_global));
        *ret += *global_cloud;
    }
    if (resolution > 0)
    {
        ret = voxelDownsample64(ret, resolution);
    }
    return ret;
}

LoopDetectionReport SimplePGO::searchForLoopPairs(bool bypass_cooldown)
{
    if (usesModeTwoRobustLoopPipeline(m_config.loop_detection_mode))
        return searchForModeTwoLoopPairs();

    LoopDetectionReport report;
    if (!shouldRunLoopDetection(m_config.loop_detection_mode, m_key_poses.size()))
        return report;
    const size_t cur_idx = m_key_poses.size() - 1;
    report.current_id = cur_idx;
    if (!bypass_cooldown && m_history_pairs.size() > 0)
    {
        const KeyPoseWithCloud &last_accept = m_key_poses[m_history_pairs.back().second];
        const double elapsed = m_key_poses.back().time - last_accept.time;
        const double min_dur = std::max(m_config.min_loop_detect_duration, m_config.min_loop_accept_duration);
        const double travel = m_key_poses.back().cumulative_distance - last_accept.cumulative_distance;
        report.cooldown_elapsed = elapsed;
        if ((min_dur > 0.0 && elapsed < min_dur) ||
            (m_config.min_loop_accept_distance > 0.0 && travel < m_config.min_loop_accept_distance))
        {
            report.cooldown_skipped = true;
            return report;
        }
    }

    const KeyPoseWithCloud &last_item = m_key_poses.back();
    const size_t minimum_id_gap = static_cast<size_t>(
        std::max(0, m_config.loop_submap_half_range));
    report.searched = true;

    const double min_loop_travel = m_config.cylindrical_position_search
                                       ? std::max(25.0, 2.2 * m_config.loop_search_radius)
                                       : 0.0;
    std::vector<size_t> eligible_ids;
    eligible_ids.reserve(cur_idx);
    for (size_t i = 0; i < cur_idx; ++i)
    {
        if (m_config.cylindrical_position_search &&
            (last_item.cumulative_distance - m_key_poses[i].cumulative_distance) < min_loop_travel)
        {
            continue;
        }
        if (isTemporallySeparated(last_item.time, m_key_poses[i].time,
                                  m_config.loop_time_tresh) &&
            isKeyframeSeparated(cur_idx, i, minimum_id_gap))
            eligible_ids.push_back(i);
    }

    std::vector<size_t> position_candidates;
    if (usesPositionLoopCandidates(m_config.loop_detection_mode))
    {
        if (m_config.cylindrical_position_search)
        {
            std::vector<std::pair<double, size_t>> sorted_xy_candidates;
            for (size_t id : eligible_ids)
            {
                const double path_dist =
                    std::max(0.0, last_item.cumulative_distance - m_key_poses[id].cumulative_distance);
                if (passesPathGatedCylindricalSearch(
                        last_item.t_global,
                        m_key_poses[id].t_global,
                        path_dist,
                        m_config.loop_search_radius,
                        m_config.loop_z_base,
                        m_config.loop_z_drift_rate))
                {
                    const double xy_sq =
                        (last_item.t_global.head<2>() - m_key_poses[id].t_global.head<2>()).squaredNorm();
                    sorted_xy_candidates.emplace_back(xy_sq, id);
                }
            }
            std::sort(sorted_xy_candidates.begin(), sorted_xy_candidates.end());
            const size_t cluster_gap = std::max<size_t>(4U, minimum_id_gap);
            for (const auto &cand : sorted_xy_candidates)
            {
                const bool near_existing = std::any_of(
                    position_candidates.begin(), position_candidates.end(),
                    [&](size_t chosen) {
                        const size_t gap = cand.second > chosen ? cand.second - chosen : chosen - cand.second;
                        return gap <= cluster_gap;
                    });
                if (near_existing)
                    continue;
                position_candidates.push_back(cand.second);
                if (position_candidates.size() >= 3U)
                    break;
            }
        }
        else
        {
            pcl::PointXYZ last_pose_pt;
            last_pose_pt.x = last_item.t_global(0);
            last_pose_pt.y = last_item.t_global(1);
            last_pose_pt.z = last_item.t_global(2);

            pcl::PointCloud<pcl::PointXYZ>::Ptr key_poses_cloud(
                new pcl::PointCloud<pcl::PointXYZ>);
            key_poses_cloud->reserve(cur_idx);
            for (size_t i = 0; i < cur_idx; ++i)
            {
                pcl::PointXYZ point;
                point.x = m_key_poses[i].t_global(0);
                point.y = m_key_poses[i].t_global(1);
                point.z = m_key_poses[i].t_global(2);
                key_poses_cloud->push_back(point);
            }

            pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
            kdtree.setInputCloud(key_poses_cloud);
            std::vector<int> ids;
            std::vector<float> squared_distances;
            kdtree.radiusSearch(last_pose_pt, m_config.loop_search_radius,
                                ids, squared_distances);
            std::vector<std::pair<float, size_t>> sorted_position_candidates;
            sorted_position_candidates.reserve(ids.size());
            for (size_t candidate_index = 0; candidate_index < ids.size(); ++candidate_index)
            {
                const int id = ids[candidate_index];
                if (isTemporallySeparated(last_item.time, m_key_poses[id].time,
                                          m_config.loop_time_tresh) &&
                    isKeyframeSeparated(cur_idx, static_cast<size_t>(id), minimum_id_gap))
                {
                    sorted_position_candidates.emplace_back(
                        squared_distances[candidate_index], static_cast<size_t>(id));
                }
            }
            std::sort(sorted_position_candidates.begin(), sorted_position_candidates.end());
            position_candidates.reserve(sorted_position_candidates.size());
            for (const auto &candidate : sorted_position_candidates)
                position_candidates.push_back(candidate.second);
        }
    }
    report.position_candidates = position_candidates.size();

    std::vector<ScanContextMatch> scan_context_candidates;
    if (usesScanContextLoopCandidates(m_config.loop_detection_mode))
    {
        constexpr size_t kDefaultMaxScanContextCandidates = 5;
        const size_t max_sc_candidates =
            m_config.loop_coarse_to_fine_ndt_icp ? 2U : kDefaultMaxScanContextCandidates;
        constexpr size_t kExhaustiveSearchInterval = 25;
        const bool exhaustive_search =
            cur_idx > 0 && cur_idx % kExhaustiveSearchInterval == 0;
        ScanContextMatch best_match;
        ScanContextSearchDiagnostics scan_diagnostics;
        scan_context_candidates = m_scan_context.detectCandidates(
            last_item.scan_context_descriptor,
            eligible_ids,
            static_cast<float>(m_config.scan_context_distance_threshold),
            max_sc_candidates,
            &report.best_scan_context_distance,
            &best_match,
            exhaustive_search,
            &scan_diagnostics);
        report.scan_context_eligible_entries = scan_diagnostics.eligible_entries;
        report.scan_context_compared_entries = scan_diagnostics.compared_entries;
        report.scan_context_threshold_matches = scan_diagnostics.threshold_matches;
        report.scan_context_clustered_matches = scan_diagnostics.clustered_matches;
        report.scan_context_exhaustive = scan_diagnostics.exhaustive;
        if (std::isfinite(best_match.distance))
        {
            report.has_best_scan_context_match = true;
            report.best_scan_context_id = best_match.id;
            report.best_scan_context_yaw_rad = best_match.yaw_hint_rad;
        }
    }
    report.scan_context_candidates = scan_context_candidates.size();

    const std::vector<LoopCandidate> candidates =
        mergeLoopCandidates(position_candidates, scan_context_candidates);
    report.merged_candidates = candidates.size();
    if (candidates.empty())
        return report;

    const double single_src_res = m_config.loop_coarse_to_fine_ndt_icp
                                      ? std::max(0.28, m_config.submap_resolution)
                                      : m_config.submap_resolution;
    CloudType::Ptr source_cloud = getSubMap(
        static_cast<int>(cur_idx), 0, single_src_res);
    constexpr int kSourceTrailingKeyframes = 4;
    CloudType::Ptr aggregate_source_cloud;
    struct AcceptedAttempt
    {
        LoopDetectionReport::IcpAttempt diagnostics;
        LoopPair pair;
        bool has_position_target_scan_match = false;
        ScanContextMatch position_target_scan_match;
    };

    std::vector<AcceptedAttempt> accepted_position_attempts;
    std::vector<AcceptedAttempt> accepted_scan_attempts;

    const auto attempt_candidate = [&](LoopCandidateSource source,
                                       size_t rank,
                                       size_t loop_idx,
                                       float scan_context_distance,
                                       float yaw_hint_rad) {
        LoopDetectionReport::IcpAttempt diagnostics;
        diagnostics.source = source;
        diagnostics.rank = rank;
        diagnostics.target_id = loop_idx;
        diagnostics.id_gap = cur_idx - loop_idx;
        diagnostics.time_gap = std::abs(last_item.time - m_key_poses[loop_idx].time);
        diagnostics.pose_distance =
            (last_item.t_global - m_key_poses[loop_idx].t_global).norm();
        diagnostics.scan_context_distance = scan_context_distance;
        diagnostics.yaw_hint_rad = yaw_hint_rad;

        const double target_res = m_config.loop_coarse_to_fine_ndt_icp
                                      ? std::max(0.25, m_config.submap_resolution)
                                      : m_config.submap_resolution;
        CloudType::Ptr target_cloud = getSubMap(
            static_cast<int>(loop_idx),
            m_config.loop_submap_half_range,
            target_res);
        CloudType::Ptr align_cloud(new CloudType);

        M4F selected_transform = M4F::Identity();
        if (m_config.loop_coarse_to_fine_ndt_icp)
        {
            if (!aggregate_source_cloud)
            {
                aggregate_source_cloud = getSubMap(
                    static_cast<int>(cur_idx),
                    kSourceTrailingKeyframes,
                    std::max(0.28, m_config.submap_resolution));
            }
            CloudType::Ptr use_src =
                (aggregate_source_cloud && aggregate_source_cloud->size() > source_cloud->size())
                    ? aggregate_source_cloud
                    : source_cloud;
            diagnostics.used_aggregate_source = (use_src == aggregate_source_cloud);

            M4F guess = (source == LoopCandidateSource::kScanContext)
                            ? makeScanContextInitialGuess(
                                  m_key_poses[cur_idx].r_global,
                                  m_key_poses[cur_idx].t_global,
                                  m_key_poses[loop_idx].r_global,
                                  m_key_poses[loop_idx].t_global,
                                  yaw_hint_rad)
                            : (m_config.cylindrical_position_search
                                   ? makePositionHeightAlignedGuess(
                                         m_key_poses[cur_idx].t_global,
                                         m_key_poses[loop_idx].t_global)
                                   : M4F::Identity());

            CloudType::Ptr coarse_src = voxelDownsample64(use_src, 0.45);
            CloudType::Ptr coarse_tgt = voxelDownsample64(target_cloud, 0.35);
            const MultiResolutionNdt::Result coarse_res =
                m_coarse_ndt.align(coarse_src, coarse_tgt, guess);
            report.icp_alignments += coarse_res.level_scores.size();
            bool coarse_gate_ok = false;
            if (coarse_res.converged && coarse_res.final_transform.allFinite())
            {
                guess = coarse_res.final_transform;
                // 4ms 快速粗重叠门控：剔除林荫直道等 Scan Context 视觉相似但几何不重合的候选，避免昂贵 GICP 协方差构建
                CloudType::Ptr coarse_src_aligned(new CloudType);
                pcl::transformPointCloud(*coarse_src, *coarse_src_aligned, guess);
                if (!coarse_src_aligned->empty() && !coarse_tgt->empty())
                {
                    pcl::KdTreeFLANN<PointType> c_tree;
                    c_tree.setInputCloud(coarse_tgt);
                    std::vector<int> idx1(1);
                    std::vector<float> sq1(1);
                    size_t hit = 0;
                    for (const auto &pt : coarse_src_aligned->points)
                    {
                        if (c_tree.nearestKSearch(pt, 1, idx1, sq1) > 0 && sq1[0] <= 1.44f)
                            ++hit;
                    }
                    const double coarse_overlap =
                        static_cast<double>(hit) / static_cast<double>(coarse_src_aligned->size());
                    coarse_gate_ok = (coarse_overlap >= 0.30);
                }
            }

            bool reg_converged = false;
            if (!coarse_gate_ok)
            {
                diagnostics.converged = false;
                diagnostics.single_converged = false;
                diagnostics.passed = false;
                ++report.icp_attempts;
                report.attempts.push_back(diagnostics);
                return false;
            }
            if (use_src->size() >= 40U && target_cloud->size() >= 40U)
            {
                m_gicp.setInputTarget(target_cloud);
                m_gicp.setInputSource(use_src);
                m_gicp.align(*align_cloud, guess);
                reg_converged = m_gicp.hasConverged() && m_gicp.getFinalTransformation().allFinite();
                selected_transform = m_gicp.getFinalTransformation();
                if (reg_converged && use_src != source_cloud && source_cloud->size() >= 100U)
                {
                    CloudType::Ptr single_aligned(new CloudType);
                    m_gicp.setInputSource(source_cloud);
                    m_gicp.align(*single_aligned, selected_transform);
                    if (m_gicp.hasConverged() && m_gicp.getFinalTransformation().allFinite())
                    {
                        selected_transform = m_gicp.getFinalTransformation();
                        align_cloud = single_aligned;
                    }
                }
            }
            else
            {
                m_icp.setInputTarget(target_cloud);
                m_icp.setInputSource(use_src);
                m_icp.align(*align_cloud, guess);
                reg_converged = m_icp.hasConverged() && m_icp.getFinalTransformation().allFinite();
                selected_transform = m_icp.getFinalTransformation();
            }
            ++report.icp_alignments;

            double inlier_mse = std::numeric_limits<double>::infinity();
            double overlap_ratio = 0.0;
            if (reg_converged && !align_cloud->empty() && !target_cloud->empty())
            {
                pcl::KdTreeFLANN<PointType> target_tree;
                target_tree.setInputCloud(target_cloud);
                std::vector<int> nn_idx(1);
                std::vector<float> nn_sq(1);
                size_t valid_pts = 0;
                size_t overlap_pts = 0;
                size_t inlier_pts = 0;
                double sq_sum = 0.0;
                for (const PointType &pt : align_cloud->points)
                {
                    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                        continue;
                    ++valid_pts;
                    if (target_tree.nearestKSearch(pt, 1, nn_idx, nn_sq) > 0)
                    {
                        if (nn_sq[0] <= 0.64f) // 0.8m 重叠近邻判定
                            ++overlap_pts;
                        if (nn_sq[0] <= 2.25f) // 1.5m 内点均方误差统计
                        {
                            sq_sum += static_cast<double>(nn_sq[0]);
                            ++inlier_pts;
                        }
                    }
                }
                if (valid_pts > 0 && inlier_pts > 0)
                {
                    overlap_ratio = static_cast<double>(overlap_pts) / static_cast<double>(valid_pts);
                    inlier_mse = sq_sum / static_cast<double>(inlier_pts);
                }
            }
            diagnostics.converged = reg_converged;
            diagnostics.single_converged = reg_converged;
            diagnostics.icp_score = inlier_mse;
            diagnostics.single_icp_score = inlier_mse;
            diagnostics.passed = reg_converged &&
                                 overlap_ratio >= 0.35 &&
                                 std::isfinite(inlier_mse) &&
                                 inlier_mse <= m_config.loop_score_tresh;
        }
        else
        {
            m_icp.setInputTarget(target_cloud);
            const auto align = [&](const CloudType::Ptr &candidate_source) {
                align_cloud->clear();
                m_icp.setInputSource(candidate_source);
                if (source == LoopCandidateSource::kScanContext)
                {
                    const M4F initial_guess = makeScanContextInitialGuess(
                        m_key_poses[cur_idx].r_global,
                        m_key_poses[cur_idx].t_global,
                        m_key_poses[loop_idx].r_global,
                        m_key_poses[loop_idx].t_global,
                        yaw_hint_rad);
                    m_icp.align(*align_cloud, initial_guess);
                }
                else
                {
                    m_icp.align(*align_cloud);
                }
                ++report.icp_alignments;
            };

            align(source_cloud);
            diagnostics.single_icp_score = m_icp.getFitnessScore();
            diagnostics.single_converged = m_icp.hasConverged();
            diagnostics.icp_score = diagnostics.single_icp_score;
            diagnostics.converged = diagnostics.single_converged;
            diagnostics.passed = diagnostics.converged &&
                                 std::isfinite(diagnostics.icp_score) &&
                                 diagnostics.icp_score <= m_config.loop_score_tresh;
            selected_transform = m_icp.getFinalTransformation();

            if (!diagnostics.passed)
            {
                if (!aggregate_source_cloud)
                {
                    aggregate_source_cloud = getSubMap(
                        static_cast<int>(cur_idx),
                        kSourceTrailingKeyframes,
                        m_config.submap_resolution);
                }
                if (aggregate_source_cloud->size() > source_cloud->size())
                {
                    diagnostics.aggregate_retry = true;
                    align(aggregate_source_cloud);
                    const double aggregate_score = m_icp.getFitnessScore();
                    const bool aggregate_converged = m_icp.hasConverged();
                    const bool aggregate_passed = aggregate_converged &&
                                                  std::isfinite(aggregate_score) &&
                                                  aggregate_score <= m_config.loop_score_tresh;
                    const bool aggregate_is_better =
                        aggregate_passed ||
                        (aggregate_converged && std::isfinite(aggregate_score) &&
                         (!std::isfinite(diagnostics.icp_score) ||
                          aggregate_score < diagnostics.icp_score));
                    if (aggregate_is_better)
                    {
                        diagnostics.used_aggregate_source = true;
                        diagnostics.icp_score = aggregate_score;
                        diagnostics.converged = aggregate_converged;
                        diagnostics.passed = aggregate_passed;
                        selected_transform = m_icp.getFinalTransformation();
                    }
                }
            }
        }

        ++report.icp_attempts;
        if (diagnostics.converged && std::isfinite(diagnostics.icp_score))
        {
            report.best_icp_score =
                std::min(report.best_icp_score, diagnostics.icp_score);
        }
        report.attempts.push_back(diagnostics);
        if (!diagnostics.passed)
            return false;

        const M4F loop_transform = selected_transform;
        AcceptedAttempt accepted;
        accepted.diagnostics = diagnostics;
        accepted.pair.source_id = cur_idx;
        accepted.pair.target_id = loop_idx;
        accepted.pair.score = diagnostics.icp_score;
        if (m_config.loop_coarse_to_fine_ndt_icp || m_config.cylindrical_position_search)
        {
            // 经全图试优化验证后的内点回环使用高斯物理方差，避免 Huber(1.345) 在米级累计漂移下进入 L1 饱和区拉不动 Z 轴
            accepted.pair.robust = false;
            const double sigma_t = std::clamp(
                0.5 * std::sqrt(std::max(1e-4, accepted.pair.score)), 0.02, 0.08);
            accepted.pair.translation_variance = sigma_t * sigma_t;
            accepted.pair.rotation_variance = std::pow(std::max(0.008, sigma_t / 5.0), 2.0);
        }
        const M3D r_refined =
            loop_transform.block<3, 3>(0, 0).cast<double>() *
            m_key_poses[cur_idx].r_global;
        const V3D t_refined =
            loop_transform.block<3, 3>(0, 0).cast<double>() *
                m_key_poses[cur_idx].t_global +
            loop_transform.block<3, 1>(0, 3).cast<double>();
        accepted.pair.r_offset =
            m_key_poses[loop_idx].r_global.transpose() * r_refined;
        accepted.pair.t_offset = m_key_poses[loop_idx].r_global.transpose() *
                                 (t_refined - m_key_poses[loop_idx].t_global);

        if (source == LoopCandidateSource::kPosition &&
            usesHybridLoopCandidates(m_config.loop_detection_mode))
        {
            ScanContextMatch cross_match;
            accepted.has_position_target_scan_match =
                m_scan_context.compareKeyframe(
                    loop_idx, last_item.scan_context_descriptor, &cross_match);
            if (accepted.has_position_target_scan_match)
                accepted.position_target_scan_match = cross_match;
        }

        if (source == LoopCandidateSource::kPosition)
            accepted_position_attempts.push_back(accepted);
        else
            accepted_scan_attempts.push_back(accepted);
        return true;
    };

    const auto targets_near = [&](const AcceptedAttempt &position_attempt,
                                  const AcceptedAttempt &scan_attempt,
                                  double *target_pose_distance) {
        const V3D diff =
            m_key_poses[position_attempt.pair.target_id].t_global -
            m_key_poses[scan_attempt.pair.target_id].t_global;
        const double pose_distance =
            m_config.cylindrical_position_search ? diff.head<2>().norm() : diff.norm();
        if (target_pose_distance)
            *target_pose_distance = pose_distance;
        return areLoopTargetsNear(
            position_attempt.pair.target_id,
            scan_attempt.pair.target_id,
            minimum_id_gap,
            pose_distance,
            m_config.loop_search_radius);
    };

    size_t next_position_rank = 0;
    for (; next_position_rank < position_candidates.size(); ++next_position_rank)
    {
        if (attempt_candidate(LoopCandidateSource::kPosition,
                              next_position_rank,
                              position_candidates[next_position_rank],
                              std::numeric_limits<float>::infinity(),
                              0.0F))
        {
            ++next_position_rank;
            break;
        }
    }

    for (size_t rank = 0; rank < scan_context_candidates.size(); ++rank)
    {
        const ScanContextMatch &candidate = scan_context_candidates[rank];
        if (!attempt_candidate(LoopCandidateSource::kScanContext,
                               rank,
                               candidate.id,
                               candidate.distance,
                               candidate.yaw_hint_rad))
        {
            continue;
        }

        if (accepted_position_attempts.empty())
            break;

        bool found_agreement = false;
        for (const AcceptedAttempt &position_attempt : accepted_position_attempts)
        {
            if (targets_near(position_attempt, accepted_scan_attempts.back(), nullptr))
            {
                found_agreement = true;
                break;
            }
        }
        if (found_agreement)
            break;
    }

    bool has_agreement = false;
    size_t agreed_position_index = 0;
    size_t agreed_scan_index = 0;
    double agreed_target_pose_distance = std::numeric_limits<double>::infinity();
    const auto find_agreement = [&]() {
        for (size_t position_index = 0;
             position_index < accepted_position_attempts.size();
             ++position_index)
        {
            for (size_t scan_index = 0;
                 scan_index < accepted_scan_attempts.size();
                 ++scan_index)
            {
                double target_pose_distance = std::numeric_limits<double>::infinity();
                if (targets_near(accepted_position_attempts[position_index],
                                 accepted_scan_attempts[scan_index],
                                 &target_pose_distance))
                {
                    has_agreement = true;
                    agreed_position_index = position_index;
                    agreed_scan_index = scan_index;
                    agreed_target_pose_distance = target_pose_distance;
                    return;
                }
            }
        }
    };
    find_agreement();

    if (usesHybridLoopCandidates(m_config.loop_detection_mode) &&
        !accepted_position_attempts.empty() &&
        !accepted_scan_attempts.empty() &&
        !has_agreement)
    {
        for (; next_position_rank < position_candidates.size(); ++next_position_rank)
        {
            if (!attempt_candidate(LoopCandidateSource::kPosition,
                                   next_position_rank,
                                   position_candidates[next_position_rank],
                                   std::numeric_limits<float>::infinity(),
                                   0.0F))
            {
                continue;
            }
            find_agreement();
            if (has_agreement)
                break;
        }
    }

    const auto set_position_report = [&](const AcceptedAttempt &attempt) {
        report.position_path_accepted = true;
        report.position_target_id = attempt.pair.target_id;
        report.position_icp_score = attempt.pair.score;
        report.position_scan_compared = attempt.has_position_target_scan_match;
        if (attempt.has_position_target_scan_match)
        {
            report.position_target_scan_distance =
                attempt.position_target_scan_match.distance;
            report.position_target_scan_yaw_rad =
                attempt.position_target_scan_match.yaw_hint_rad;
            const float cross_threshold = std::min(
                1.0F,
                static_cast<float>(2.0 * m_config.scan_context_distance_threshold));
            report.position_target_scan_supported =
                attempt.position_target_scan_match.distance <= cross_threshold;
        }
    };

    const auto set_scan_report = [&](const AcceptedAttempt &attempt) {
        report.scan_context_path_accepted = true;
        report.scan_context_target_id = attempt.pair.target_id;
        report.scan_context_icp_score = attempt.pair.score;
        report.scan_context_target_distance =
            attempt.diagnostics.scan_context_distance;
        report.scan_context_target_yaw_rad = attempt.diagnostics.yaw_hint_rad;
        report.scan_target_position_distance = attempt.diagnostics.pose_distance;
        for (size_t position_target_id : position_candidates)
        {
            const double target_pose_distance =
                (m_key_poses[position_target_id].t_global -
                 m_key_poses[attempt.pair.target_id].t_global)
                    .norm();
            if (areLoopTargetsNear(position_target_id,
                                   attempt.pair.target_id,
                                   minimum_id_gap,
                                   target_pose_distance,
                                   m_config.loop_search_radius))
            {
                report.scan_target_position_supported = true;
                break;
            }
        }
    };

    AcceptedAttempt selected_attempt;
    bool has_selected_attempt = false;
    if (usesHybridLoopCandidates(m_config.loop_detection_mode) &&
        !accepted_position_attempts.empty() &&
        !accepted_scan_attempts.empty())
    {
        if (!has_agreement)
        {
            set_position_report(accepted_position_attempts.front());
            set_scan_report(accepted_scan_attempts.front());
            report.accepted_sources_compared = true;
            report.accepted_target_id_gap =
                report.position_target_id > report.scan_context_target_id
                    ? report.position_target_id - report.scan_context_target_id
                    : report.scan_context_target_id - report.position_target_id;
            report.accepted_target_pose_distance =
                (m_key_poses[report.position_target_id].t_global -
                 m_key_poses[report.scan_context_target_id].t_global)
                    .norm();
            report.decision = LoopDecision::kSourceDisagreement;
            return report;
        }

        const AcceptedAttempt &position_attempt =
            accepted_position_attempts[agreed_position_index];
        const AcceptedAttempt &scan_attempt = accepted_scan_attempts[agreed_scan_index];
        set_position_report(position_attempt);
        set_scan_report(scan_attempt);
        report.accepted_sources_compared = true;
        report.accepted_target_id_gap =
            position_attempt.pair.target_id > scan_attempt.pair.target_id
                ? position_attempt.pair.target_id - scan_attempt.pair.target_id
                : scan_attempt.pair.target_id - position_attempt.pair.target_id;
        report.accepted_target_pose_distance = agreed_target_pose_distance;
        report.accepted_targets_near = true;
        selected_attempt = position_attempt.pair.score <= scan_attempt.pair.score
                               ? position_attempt
                               : scan_attempt;
        has_selected_attempt = true;
        report.accepted_from_position = true;
        report.accepted_from_scan_context = true;
        report.decision = LoopDecision::kHybridAgree;
    }
    else if (!accepted_position_attempts.empty())
    {
        selected_attempt = accepted_position_attempts.front();
        has_selected_attempt = true;
        set_position_report(selected_attempt);
        report.accepted_from_position = true;
        report.decision = report.position_target_scan_supported
                              ? LoopDecision::kPositionCrossSupported
                              : LoopDecision::kPositionOnly;
    }
    else if (!accepted_scan_attempts.empty())
    {
        selected_attempt = accepted_scan_attempts.front();
        has_selected_attempt = true;
        set_scan_report(selected_attempt);
        report.accepted_from_scan_context = true;
        report.decision = LoopDecision::kScanContextOnly;
    }

    if (has_selected_attempt)
    {
        if (m_config.loop_enable_trial_check)
        {
            const auto trial_begin = std::chrono::steady_clock::now();
            const TrialOptimizationResult trial =
                evaluateModeTwoTrialOptimization(selected_attempt.pair);
            report.trial_optimization_passed = trial.passed;
            report.trial_max_translation_error = trial.max_translation_error;
            report.trial_max_rotation_error = trial.max_rotation_error;
            report.trial_max_normalized_error = trial.max_normalized_error;
            report.trial_optimization_time_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - trial_begin)
                    .count();
            if (!trial.passed)
            {
                report.rejection_reason = "trial_graph_deformation";
                report.decision = LoopDecision::kNone;
                return report;
            }
        }
        m_cache_pairs.push_back(selected_attempt.pair);
        m_committed_loop_pairs.push_back(selected_attempt.pair);
        m_history_pairs.emplace_back(selected_attempt.pair.target_id,
                                     selected_attempt.pair.source_id);
        report.accepted = true;
        report.target_id = selected_attempt.pair.target_id;
        report.score = selected_attempt.pair.score;
    }

    return report;
}

CloudType::Ptr SimplePGO::getLocalDescriptorSubMap(
    int idx, int trailing_range, double resolution) const
{
    assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
    const int min_idx = std::max(0, idx - trailing_range);
    const KeyPoseWithCloud &anchor = m_key_poses[static_cast<size_t>(idx)];
    CloudType::Ptr result(new CloudType);
    for (int frame = min_idx; frame <= idx; ++frame)
    {
        const KeyPoseWithCloud &pose = m_key_poses[static_cast<size_t>(frame)];
        if (!pose.body_cloud)
            continue;
        const Eigen::Matrix3d rotation =
            anchor.r_local.transpose() * pose.r_local;
        const Eigen::Vector3d translation =
            anchor.r_local.transpose() * (pose.t_local - anchor.t_local);
        CloudType transformed;
        pcl::transformPointCloud(*pose.body_cloud, transformed,
                                 translation,
                                 Eigen::Quaterniond(rotation));
        *result += transformed;
    }
    if (resolution > 0.0 && !result->empty())
    {
        return voxelDownsample64(result, resolution);
    }
    return result;
}

LoopDetectionReport SimplePGO::searchForModeTwoLoopPairs()
{
    LoopDetectionReport report;
    report.mode_two_pipeline = true;

    if (!shouldRunLoopDetection(m_config.loop_detection_mode, m_key_poses.size()))
        return report;

    const size_t current_id = m_key_poses.size() - 1;
    const KeyPoseWithCloud &current = m_key_poses.back();
    report.current_id = current_id;
    report.searched = true;

    // source 使用 [current-4, current]，target 使用
    // [target-half_range, target+half_range]。两者必须完全不重叠，
    // 否则 NDT 会用共享关键帧制造虚假低分。
    const size_t minimum_id_gap = static_cast<size_t>(
        std::max(0, m_config.loop_submap_half_range) +
        kModeTwoSourceTrailingKeyframes);
    std::vector<size_t> eligible_ids;
    eligible_ids.reserve(current_id);
    for (size_t id = 0; id < current_id; ++id)
    {
        const KeyPoseWithCloud &historical = m_key_poses[id];
        if (!isTemporallySeparated(current.time, historical.time,
                                   m_config.loop_time_tresh))
            continue;
        if (!isKeyframeSeparated(current_id, id, minimum_id_gap))
        {
            ++report.ndtmc_overlap_rejected_entries;
            continue;
        }
        eligible_ids.push_back(id);
    }
    report.ndtmc_eligible_entries = eligible_ids.size();
    report.ndtmc_descriptor_cells = current.ndtmc_descriptor
                                        ? current.ndtmc_descriptor->cell_count
                                        : 0U;
    report.ndtmc_descriptor_time_ms = current.ndtmc_descriptor_time_ms;
    if (eligible_ids.empty())
    {
        report.rejection_reason = "no_eligible_history";
        m_loop_confirmation.reset();
        return report;
    }

    const auto descriptor_search_begin = std::chrono::steady_clock::now();
    NdtMapCodeDescriptor::SearchDiagnostics search_diagnostics;
    const std::vector<NdtMapCodeDescriptor::Match> candidates =
        m_ndtmc_descriptor.detectCandidates(
        current.ndtmc_descriptor, eligible_ids,
        static_cast<float>(m_config.ndtmc_distance_threshold),
        kModeTwoMaxDescriptorCandidates, &search_diagnostics);
    report.ndtmc_search_time_ms = std::chrono::duration<double, std::milli>(
                                      std::chrono::steady_clock::now() -
                                      descriptor_search_begin)
                                      .count();
    report.ndtmc_indexed_entries = search_diagnostics.indexed_entries;
    report.ndtmc_compared_entries = search_diagnostics.compared_entries;
    if (search_diagnostics.has_raw_best)
    {
        report.raw_best_ndtmc_distance = search_diagnostics.raw_best_distance;
        report.raw_best_ndtmc_id = search_diagnostics.raw_best_id;
        report.raw_best_ndtmc_geometric_rank =
            search_diagnostics.raw_best_geometric_rank;
    }
    report.ndtmc_candidates = candidates.size();
    report.merged_candidates = candidates.size();
    if (!candidates.empty())
    {
        report.best_ndtmc_distance = candidates.front().distance;
        report.ndtmc_yaw_rad = candidates.front().yaw_hint_rad;
    }
    if (candidates.empty())
    {
        report.rejection_reason = !current.ndtmc_descriptor ||
                                          current.ndtmc_descriptor->empty()
                                      ? "ndtmc_descriptor_empty"
                                      : "ndtmc_distance_threshold";
        m_loop_confirmation.reset();
        return report;
    }

    const double cloud_resolution = std::max(0.05, m_config.submap_resolution);
    CloudType::Ptr source = getSubMap(
        static_cast<int>(current_id), kModeTwoSourceTrailingKeyframes,
        cloud_resolution);

    struct PassedCandidate
    {
        LoopPair pair;
        Eigen::Isometry3d global_correction = Eigen::Isometry3d::Identity();
        LoopTransformUncertainty uncertainty;
    };
    std::vector<PassedCandidate> passed;
    const auto geometry_begin = std::chrono::steady_clock::now();
    const size_t attempt_count = std::min(kModeTwoMaxGeometryAttempts,
                                          candidates.size());
    for (size_t rank = 0; rank < attempt_count; ++rank)
    {
        const NdtMapCodeDescriptor::Match &candidate = candidates[rank];

        CloudType::Ptr target = getSubMap(
            static_cast<int>(candidate.id), m_config.loop_submap_half_range,
            cloud_resolution);

        LoopDetectionReport::IcpAttempt diagnostics;
        diagnostics.source = LoopCandidateSource::kNdtMapCode;
        diagnostics.rank = rank;
        diagnostics.target_id = candidate.id;
        diagnostics.id_gap = current_id - candidate.id;
        diagnostics.time_gap = std::abs(current.time - m_key_poses[candidate.id].time);
        diagnostics.pose_distance =
            (current.t_global - m_key_poses[candidate.id].t_global).norm();
        diagnostics.ndtmc_distance = candidate.distance;
        diagnostics.ndtmc_yaw_rad = candidate.yaw_hint_rad;

        if (source->size() < kModeTwoMinimumCloudPoints ||
            target->size() < kModeTwoMinimumCloudPoints)
        {
            report.attempts.push_back(diagnostics);
            ++report.icp_attempts;
            continue;
        }

        Eigen::Matrix4d global_current = Eigen::Matrix4d::Identity();
        global_current.block<3, 3>(0, 0) = current.r_global;
        global_current.block<3, 1>(0, 3) = current.t_global;
        Eigen::Matrix4d global_target = Eigen::Matrix4d::Identity();
        global_target.block<3, 3>(0, 0) =
            m_key_poses[candidate.id].r_global;
        global_target.block<3, 1>(0, 3) =
            m_key_poses[candidate.id].t_global;
        Eigen::Matrix4d target_from_current = Eigen::Matrix4d::Identity();
        target_from_current.block<3, 3>(0, 0) =
            Eigen::AngleAxisd(candidate.yaw_hint_rad,
                              Eigen::Vector3d::UnitZ())
                .toRotationMatrix();
        const M4F initial_guess =
            (global_target * target_from_current * global_current.inverse())
                .cast<float>();

        const MultiResolutionNdt::Result ndt_result =
            m_multi_resolution_ndt.align(source, target, initial_guess);
        report.icp_alignments += ndt_result.level_scores.size();
        diagnostics.ndt_level_scores = ndt_result.level_scores;
        diagnostics.converged = ndt_result.converged;
        diagnostics.single_converged = diagnostics.converged;
        diagnostics.icp_score = ndt_result.level_scores.empty()
                                    ? std::numeric_limits<double>::infinity()
                                    : ndt_result.level_scores.back();
        diagnostics.single_icp_score = diagnostics.icp_score;
        const M4F final_transform = ndt_result.final_transform;
        const Eigen::Matrix3d correction_rotation =
            final_transform.block<3, 3>(0, 0).cast<double>();
        const bool forward_passed = diagnostics.converged &&
                                    std::isfinite(diagnostics.icp_score) &&
                                    diagnostics.icp_score <=
                                        m_config.ndt_fitness_threshold;
        ++report.icp_attempts;
        if (diagnostics.converged && std::isfinite(diagnostics.icp_score))
            report.best_icp_score =
                std::min(report.best_icp_score, diagnostics.icp_score);
        if (!forward_passed)
        {
            report.attempts.push_back(diagnostics);
            continue;
        }

        const MultiResolutionNdt::Result reverse_result =
            m_multi_resolution_ndt.align(
                target, source, initial_guess.inverse());
        report.icp_alignments += reverse_result.level_scores.size();
        diagnostics.reverse_ndt_level_scores = reverse_result.level_scores;
        diagnostics.reverse_converged = reverse_result.converged;
        diagnostics.reverse_icp_score = reverse_result.level_scores.empty()
                                            ? std::numeric_limits<double>::infinity()
                                            : reverse_result.level_scores.back();

        const double finest_resolution =
            m_multi_resolution_ndt.resolutions().back();
        const double lever_arm = std::max(
            finest_resolution,
            std::min(effectiveCloudRadius(source),
                     effectiveCloudRadius(target)));
        const LoopTransformUncertainty forward_uncertainty =
            estimateLoopTransformUncertainty(
                diagnostics.icp_score, finest_resolution, lever_arm);
        const LoopTransformUncertainty reverse_uncertainty =
            estimateLoopTransformUncertainty(
                std::min(diagnostics.reverse_icp_score,
                         m_config.ndt_fitness_threshold),
                finest_resolution, lever_arm);
        LoopTransformConsistencyResult bidirectional_consistency;
        if (diagnostics.reverse_converged &&
            std::isfinite(diagnostics.reverse_icp_score))
        {
            bidirectional_consistency = evaluateLoopTransformConsistency(
                toIsometry(final_transform).inverse(), forward_uncertainty,
                toIsometry(reverse_result.final_transform),
                reverse_uncertainty);
        }
        diagnostics.bidirectional_consistent =
            bidirectional_consistency.consistent;
        diagnostics.bidirectional_translation_error =
            bidirectional_consistency.translation_error;
        diagnostics.bidirectional_rotation_error =
            bidirectional_consistency.rotation_error;
        diagnostics.bidirectional_normalized_error =
            bidirectional_consistency.normalized_error;
        diagnostics.passed = diagnostics.reverse_converged &&
                             std::isfinite(diagnostics.reverse_icp_score) &&
                             diagnostics.bidirectional_consistent;
        report.attempts.push_back(diagnostics);
        if (!diagnostics.passed)
            continue;

        PassedCandidate accepted;
        accepted.pair.source_id = current_id;
        accepted.pair.target_id = candidate.id;
        accepted.pair.score = diagnostics.icp_score;
        accepted.pair.robust = true;
        accepted.pair.translation_variance = std::pow(
            kModeTwoLoopNoiseSigmaScale *
                forward_uncertainty.translation_sigma,
            2.0);
        accepted.pair.rotation_variance = std::pow(
            kModeTwoLoopNoiseSigmaScale *
                forward_uncertainty.rotation_sigma,
            2.0);
        accepted.global_correction = toIsometry(final_transform);
        accepted.uncertainty = forward_uncertainty;
        const M3D refined_rotation = correction_rotation * current.r_global;
        const V3D refined_translation = correction_rotation * current.t_global +
            final_transform.block<3, 1>(0, 3).cast<double>();
        accepted.pair.r_offset =
            m_key_poses[candidate.id].r_global.transpose() * refined_rotation;
        accepted.pair.t_offset =
            m_key_poses[candidate.id].r_global.transpose() *
            (refined_translation - m_key_poses[candidate.id].t_global);
        passed.push_back(accepted);
    }
    report.geometry_time_ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - geometry_begin)
                                  .count();

    if (passed.empty())
    {
        const bool forward_geometry_passed = std::any_of(
            report.attempts.begin(), report.attempts.end(),
            [this](const LoopDetectionReport::IcpAttempt &attempt) {
                return attempt.converged &&
                       std::isfinite(attempt.icp_score) &&
                       attempt.icp_score <= m_config.ndt_fitness_threshold;
            });
        report.rejection_reason = forward_geometry_passed
                                      ? "ndt_bidirectional_inconsistent"
                                      : "ndt_not_converged_or_fitness";
        m_loop_confirmation.reset();
        return report;
    }
    std::sort(passed.begin(), passed.end(), [](const auto &lhs, const auto &rhs) {
        return lhs.pair.score < rhs.pair.score;
    });

    const PassedCandidate &selected = passed.front();
    if (m_has_mode_two_cooldown_region)
    {
        const size_t region_gap = selected.pair.target_id > m_mode_two_cooldown_target
                                      ? selected.pair.target_id - m_mode_two_cooldown_target
                                      : m_mode_two_cooldown_target - selected.pair.target_id;
        report.cooldown_elapsed = current.time - m_mode_two_cooldown_time;
        if (region_gap <= kModeTwoCandidateRegionRadius &&
            report.cooldown_elapsed < m_config.min_loop_detect_duration)
        {
            report.cooldown_skipped = true;
            report.rejection_reason = "candidate_region_cooldown";
            m_loop_confirmation.reset();
            return report;
        }
    }

    const LoopRegionConfirmationResult confirmation =
        m_loop_confirmation.observe(
            selected.pair.target_id,
            selected.global_correction,
            selected.uncertainty);
    report.confirmation_count = confirmation.count;
    report.confirmation_transform_consistent =
        confirmation.transform_consistency.consistent;
    report.confirmation_translation_error =
        confirmation.transform_consistency.translation_error;
    report.confirmation_rotation_error =
        confirmation.transform_consistency.rotation_error;
    report.confirmation_normalized_error =
        confirmation.transform_consistency.normalized_error;
    report.target_id = selected.pair.target_id;
    report.score = selected.pair.score;
    report.accepted_from_ndtmc = true;
    if (!confirmation.confirmed)
    {
        report.rejection_reason = confirmation.same_region &&
                                          !confirmation.transform_consistency.consistent
                                      ? "loop_transform_consistency_reset"
                                      : "waiting_consecutive_keyframes";
        return report;
    }

    const auto trial_begin = std::chrono::steady_clock::now();
    const TrialOptimizationResult trial =
        evaluateModeTwoTrialOptimization(selected.pair);
    report.trial_optimization_passed = trial.passed;
    report.trial_max_translation_error = trial.max_translation_error;
    report.trial_max_rotation_error = trial.max_rotation_error;
    report.trial_max_normalized_error = trial.max_normalized_error;
    report.trial_optimization_time_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - trial_begin)
            .count();
    if (!report.trial_optimization_passed)
    {
        report.rejection_reason = "trial_graph_deformation";
        m_loop_confirmation.reset();
        return report;
    }

    m_cache_pairs.push_back(selected.pair);
    m_committed_loop_pairs.push_back(selected.pair);
    m_history_pairs.emplace_back(selected.pair.target_id,
                                 selected.pair.source_id);
    m_has_mode_two_cooldown_region = true;
    m_mode_two_cooldown_target = selected.pair.target_id;
    m_mode_two_cooldown_time = current.time;
    m_loop_confirmation.reset();
    report.accepted = true;
    report.decision = LoopDecision::kModeTwoConfirmed;
    report.rejection_reason.clear();
    return report;
}

SimplePGO::TrialOptimizationResult
SimplePGO::evaluateModeTwoTrialOptimization(const LoopPair &candidate) const
{
    TrialOptimizationResult result;
    if (m_key_poses.empty())
        return result;
    try
    {
        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initial;
        for (size_t id = 0; id < m_key_poses.size(); ++id)
        {
            const KeyPoseWithCloud &pose = m_key_poses[id];
            initial.insert(id, gtsam::Pose3(gtsam::Rot3(pose.r_global),
                                             gtsam::Point3(pose.t_global)));
            if (id == 0)
            {
                graph.add(gtsam::PriorFactor<gtsam::Pose3>(
                    0, gtsam::Pose3(gtsam::Rot3(pose.r_global),
                                    gtsam::Point3(pose.t_global)),
                    gtsam::noiseModel::Diagonal::Variances(
                        gtsam::Vector6::Ones() * 1e-12)));
                continue;
            }
            const KeyPoseWithCloud &previous = m_key_poses[id - 1];
            const double step_dist = (pose.t_local - previous.t_local).norm();
            const M3D rotation = previous.r_local.transpose() * pose.r_local;
            const V3D translation = previous.r_local.transpose() *
                                    (pose.t_local - previous.t_local);
            graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
                id - 1, id,
                gtsam::Pose3(gtsam::Rot3(rotation), gtsam::Point3(translation)),
                makeOdomBetweenNoise(step_dist)));
        }

        const auto add_loop = [&](const LoopPair &pair) {
            graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
                pair.target_id, pair.source_id,
                gtsam::Pose3(gtsam::Rot3(pair.r_offset),
                             gtsam::Point3(pair.t_offset)),
                loopNoise(pair, pair.robust)));
        };
        for (const LoopPair &pair : m_committed_loop_pairs)
            add_loop(pair);
        add_loop(candidate);

        gtsam::LevenbergMarquardtParams params;
        params.setMaxIterations(15);
        params.setVerbosityLM("SILENT");
        const gtsam::Values optimized =
            gtsam::LevenbergMarquardtOptimizer(graph, initial, params).optimize();
        result.max_translation_error = 0.0;
        result.max_rotation_error = 0.0;
        result.max_normalized_error = 0.0;
        for (size_t id = 1; id < m_key_poses.size(); ++id)
        {
            const gtsam::Pose3 previous = optimized.at<gtsam::Pose3>(id - 1);
            const gtsam::Pose3 current = optimized.at<gtsam::Pose3>(id);
            const double optimized_distance =
                previous.between(current).translation().norm();
            const double odom_distance =
                (m_key_poses[id].t_local - m_key_poses[id - 1].t_local).norm();
            if (!std::isfinite(optimized_distance))
                return result;
            if (odom_distance > 0.10 &&
                (optimized_distance < 0.5 * odom_distance ||
                 optimized_distance > 1.5 * odom_distance))
                return result;

            const M3D odom_rotation =
                m_key_poses[id - 1].r_local.transpose() *
                m_key_poses[id].r_local;
            const V3D odom_translation =
                m_key_poses[id - 1].r_local.transpose() *
                (m_key_poses[id].t_local -
                 m_key_poses[id - 1].t_local);
            const gtsam::Pose3 expected{
                gtsam::Rot3(odom_rotation), gtsam::Point3(odom_translation)};
            const gtsam::Pose3 actual = previous.between(current);
            const gtsam::Pose3 residual = expected.between(actual);
            const double translation_error = residual.translation().norm();
            const double rotation_error =
                gtsam::Rot3::Logmap(residual.rotation()).norm();

            // 试优化检查相邻里程计约束的相对形变，而不限制
            // 全局累计修正。噪声尺度由已有关键帧/NDT 分辨率推导。
            const double translation_sigma = std::max(
                0.25 * std::max(0.05, m_config.submap_resolution),
                0.05 * std::max(odom_distance,
                                m_config.key_pose_delta_trans));
            const double rotation_sigma = std::max(
                3.14159265358979323846 / 180.0,
                0.25 * m_config.key_pose_delta_deg *
                    3.14159265358979323846 / 180.0);
            const double normalized_error =
                std::pow(translation_error / translation_sigma, 2.0) +
                std::pow(rotation_error / rotation_sigma, 2.0);
            if (!std::isfinite(normalized_error))
                return result;
            result.max_translation_error = std::max(
                result.max_translation_error, translation_error);
            result.max_rotation_error = std::max(
                result.max_rotation_error, rotation_error);
            result.max_normalized_error = std::max(
                result.max_normalized_error, normalized_error);
            if (normalized_error > kChiSquareSixDof99)
                return result;
        }
        result.passed = true;
        return result;
    }
    catch (const std::exception &)
    {
        return result;
    }
}

void SimplePGO::smoothAndUpdate()
{
    bool has_loop = !m_cache_pairs.empty();
    // 添加回环因子
    if (has_loop)
    {
        for (LoopPair &pair : m_cache_pairs)
        {
            const bool has_calibrated_var =
                std::isfinite(pair.translation_variance) && pair.translation_variance > 0.0;
            const gtsam::SharedNoiseModel noise =
                (pair.robust || has_calibrated_var)
                    ? loopNoise(pair, pair.robust)
                    : gtsam::noiseModel::Diagonal::Variances(
                          gtsam::Vector6::Ones() * pair.score);
            m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(pair.target_id, pair.source_id,
                                                           gtsam::Pose3(gtsam::Rot3(pair.r_offset),
                                                                        gtsam::Point3(pair.t_offset)),
                                                           noise));
        }
        std::vector<LoopPair>().swap(m_cache_pairs);
    }
    // smooth and mapping
    m_isam2->update(m_graph, m_initial_values);
    m_isam2->update();
    if (has_loop)
    {
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
    }
    m_graph.resize(0);
    m_initial_values.clear();

    // update key poses
    gtsam::Values estimate_values = m_isam2->calculateBestEstimate();
    for (size_t i = 0; i < m_key_poses.size(); i++)
    {
        gtsam::Pose3 pose = estimate_values.at<gtsam::Pose3>(i);
        m_key_poses[i].r_global = pose.rotation().matrix().cast<double>();
        m_key_poses[i].t_global = pose.translation().matrix().cast<double>();
    }
    // update offset
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    m_r_offset = last_item.r_global * last_item.r_local.transpose();
    m_t_offset = last_item.t_global - m_r_offset * last_item.t_local;
}
