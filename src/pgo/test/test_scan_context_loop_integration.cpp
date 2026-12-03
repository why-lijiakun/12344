#include <array>
#include <cmath>

#include <gtest/gtest.h>

#include "pgos/simple_pgo.h"

namespace
{
constexpr float kPi = 3.14159265358979323846F;

CloudType::Ptr makePlaceCloud(int sector_offset)
{
    CloudType::Ptr cloud(new CloudType);
    for (int ring = 2; ring <= 18; ++ring)
    {
        for (int base_sector : {1, 5, 13, 24, 38, 51})
        {
            const int sector = (base_sector + sector_offset) % 60;
            const float angle =
                2.0F * kPi * (static_cast<float>(sector) + 0.2F) / 60.0F;
            for (int sample = 0; sample < 3; ++sample)
            {
                const float radius = 1.8F * static_cast<float>(ring) +
                                     0.03F * static_cast<float>(sample);
                PointType point;
                point.x = radius * std::cos(angle);
                point.y = radius * std::sin(angle);
                point.z = -1.0F + 0.07F * static_cast<float>(ring) +
                          0.05F * static_cast<float>(base_sector % 5);
                cloud->push_back(point);
            }
        }
    }
    return cloud;
}

CloudType::Ptr makePartialPlaceCloud()
{
    const CloudType::Ptr full_cloud = makePlaceCloud(0);
    CloudType::Ptr partial_cloud(new CloudType);
    partial_cloud->reserve(full_cloud->size());
    for (const PointType &point : full_cloud->points)
    {
        if (point.y >= 0.0F)
            partial_cloud->push_back(point);
    }
    return partial_cloud;
}

CloudType::Ptr makeNdtPlaceCloud(int place_id)
{
    CloudType::Ptr cloud(new CloudType);
    for (int x = -40; x <= 40; ++x)
    {
        for (int y = -40; y <= 40; ++y)
        {
            PointType floor_point;
            floor_point.x = 0.1F * static_cast<float>(x);
            floor_point.y = 0.1F * static_cast<float>(y);
            floor_point.z = 0.0F;
            cloud->push_back(floor_point);
        }
    }
    const std::array<Eigen::Vector2f, 10> columns{{
        {-3.2F, -2.8F}, {-1.8F, -0.8F}, {-3.0F, 1.4F},
        {-0.8F, 3.0F}, {1.0F, -3.2F}, {2.8F, -1.8F},
        {1.8F, 0.8F}, {3.2F, 2.6F}, {0.2F, 1.8F},
        {-1.6F, -3.4F}}};
    for (size_t column = 0; column < columns.size(); ++column)
    {
        const int height_bins = 14 +
            (place_id * 3 + static_cast<int>(column) * 5) % 24;
        for (int height = 0; height <= height_bins; ++height)
        {
            PointType point;
            point.x = columns[column].x();
            point.y = columns[column].y();
            point.z = 0.1F * static_cast<float>(height);
            cloud->push_back(point);
        }
    }
    return cloud;
}

CloudType::Ptr translateCloud(const CloudType::Ptr &cloud,
                              const Eigen::Vector3f &translation)
{
    CloudType::Ptr translated(new CloudType);
    translated->reserve(cloud->size());
    for (const PointType &point : cloud->points)
    {
        PointType shifted = point;
        shifted.x += translation.x();
        shifted.y += translation.y();
        shifted.z += translation.z();
        translated->push_back(shifted);
    }
    return translated;
}

CloudType::Ptr makeFarOutlierCloud()
{
    CloudType::Ptr cloud(new CloudType);
    for (int index = 0; index < 10; ++index)
    {
        PointType point;
        point.x = 100.0F + static_cast<float>(index);
        point.y = 100.0F - static_cast<float>(index);
        point.z = 20.0F;
        cloud->push_back(point);
    }
    return cloud;
}

CloudWithPose makeKeyframe(size_t index, const CloudType::Ptr &cloud)
{
    CloudWithPose keyframe;
    keyframe.cloud = cloud;
    keyframe.cloud_frame = "body";
    keyframe.pose.r = Eigen::Matrix3d::Identity();
    keyframe.pose.t = Eigen::Vector3d(2.5 * static_cast<double>(index), 0.0, 0.0);
    keyframe.pose.setTime(static_cast<int32_t>(index * 10), 0);
    return keyframe;
}

SimplePGO makePgo(int mode,
                  double loop_score_threshold = 0.05,
                  double min_loop_detect_duration = 10.0,
                  int mode_two_submap_half_range = 4)
{
    Config config;
    config.loop_detection_mode = mode;
    config.key_pose_delta_trans = 0.5;
    config.loop_search_radius = 2.0;
    config.loop_time_tresh = 60.0;
    config.loop_score_tresh = loop_score_threshold;
    config.loop_submap_half_range =
        mode == 2 ? mode_two_submap_half_range : 0;
    config.submap_resolution = mode == 2 ? 0.2 : 0.0;
    config.scan_context_max_radius = 40.0;
    config.scan_context_distance_threshold = 0.05;
    config.ndtmc_voxel_resolution = 1.0;
    config.ndtmc_distance_threshold = 2.0;
    config.ndt_resolutions = {2.0, 1.0, 0.5};
    config.ndt_fitness_threshold = 0.20;
    config.min_loop_detect_duration = min_loop_detect_duration;
    config.loop_confirm_keyframes = 4;
    return SimplePGO(config);
}

void addDriftedReturnTrajectory(SimplePGO &pgo)
{
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePlaceCloud(static_cast<int>(index)))));
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(9, makePlaceCloud(0))));
}
} // namespace

TEST(ScanContextLoopIntegration, ModeTwoRequiresFourConsecutiveReturnKeyframes)
{
    SimplePGO pgo = makePgo(2);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makeNdtPlaceCloud(0))));
    ASSERT_TRUE(pgo.keyPoses().back().ndtmc_descriptor);
    ASSERT_FALSE(pgo.keyPoses().back().ndtmc_descriptor->empty());
    EXPECT_EQ(pgo.keyPoses().back().scan_context_descriptor.size(), 0);
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(
            makeKeyframe(index, makeNdtPlaceCloud(static_cast<int>(index)))));

    LoopDetectionReport report;
    bool saw_pending_confirmation = false;
    for (size_t index = 9; index < 18 && !report.accepted; ++index)
    {
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(
            index, makeNdtPlaceCloud(static_cast<int>(index - 9)))));
        report = pgo.searchForLoopPairs();
        saw_pending_confirmation = saw_pending_confirmation ||
                                   report.confirmation_count > 0;
    }

    EXPECT_TRUE(report.mode_two_pipeline);
    EXPECT_TRUE(saw_pending_confirmation);
    EXPECT_TRUE(report.accepted)
        << report.rejection_reason
        << " candidates=" << report.ndtmc_candidates
        << " best_distance=" << report.best_ndtmc_distance
        << " confirm=" << report.confirmation_count
        << " confirm_dt=" << report.confirmation_translation_error
        << " confirm_dr=" << report.confirmation_rotation_error
        << " confirm_chi2=" << report.confirmation_normalized_error
        << " attempts=" << report.attempts.size()
        << (report.attempts.empty()
                ? std::string()
                : " first_target=" +
                      std::to_string(report.attempts.front().target_id) +
                      " forward=" +
                      std::to_string(report.attempts.front().icp_score) +
                      " reverse=" +
                      std::to_string(report.attempts.front().reverse_icp_score) +
                      " bidir_dt=" +
                      std::to_string(
                          report.attempts.front()
                              .bidirectional_translation_error) +
                      " bidir_dr=" +
                      std::to_string(
                          report.attempts.front()
                              .bidirectional_rotation_error) +
                      " bidir_chi2=" +
                      std::to_string(
                          report.attempts.front()
                              .bidirectional_normalized_error));
    EXPECT_EQ(report.decision, LoopDecision::kModeTwoConfirmed);
    EXPECT_TRUE(report.accepted_from_ndtmc);
    EXPECT_FALSE(report.accepted_from_scan_context);
    EXPECT_TRUE(report.trial_optimization_passed);
    EXPECT_TRUE(pgo.hasLoop());
    for (const KeyPoseWithCloud &pose : pgo.keyPoses())
    {
        ASSERT_TRUE(pose.ndtmc_descriptor);
        EXPECT_FALSE(pose.ndtmc_descriptor->empty());
        EXPECT_EQ(pose.scan_context_descriptor.size(), 0);
    }
}

TEST(ScanContextLoopIntegration, ModeTwoDoesNotUsePositionCandidates)
{
    SimplePGO pgo = makePgo(2);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePlaceCloud(static_cast<int>(index)))));

    CloudWithPose returned = makeKeyframe(9, makePlaceCloud(17));
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_FALSE(report.accepted_from_position);
}

TEST(ScanContextLoopIntegration, ModeTwoRejectsOverlappingSubmaps)
{
    SimplePGO pgo = makePgo(2, 0.05, 10.0, 8);
    for (size_t index = 0; index < 10; ++index)
    {
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(
            index, makeNdtPlaceCloud(static_cast<int>(index)))));
    }

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_TRUE(report.mode_two_pipeline);
    EXPECT_TRUE(report.searched);
    EXPECT_EQ(report.ndtmc_eligible_entries, 0U);
    EXPECT_GT(report.ndtmc_overlap_rejected_entries, 0U);
    EXPECT_EQ(report.rejection_reason, "no_eligible_history");
    EXPECT_EQ(report.icp_attempts, 0U);
}

TEST(ScanContextLoopIntegration, ModeTwoRejectsInvalidNdtParameters)
{
    Config config;
    config.loop_detection_mode = 2;

    config.scan_context_max_radius = 0.0;
    EXPECT_THROW(SimplePGO invalid_shared_radius(config),
                 std::invalid_argument);

    config.scan_context_max_radius = 40.0;
    config.ndtmc_distance_threshold = -0.1;
    EXPECT_THROW(SimplePGO invalid_descriptor_distance(config),
                 std::invalid_argument);

    config.ndtmc_distance_threshold = 0.2;
    config.ndt_fitness_threshold = -0.1;
    EXPECT_THROW(SimplePGO invalid_fitness(config), std::invalid_argument);

    config.ndt_fitness_threshold = 0.2;
    config.ndt_resolutions = {1.0, 2.0};
    EXPECT_THROW(SimplePGO invalid_resolution_order(config),
                 std::invalid_argument);
}

TEST(ScanContextLoopIntegration, ModeThreeAgreesOnSameHistoricalTarget)
{
    SimplePGO pgo = makePgo(3);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePlaceCloud(static_cast<int>(index)))));

    CloudWithPose returned = makeKeyframe(9, makePlaceCloud(0));
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_GT(report.position_candidates, 0U);
    EXPECT_GT(report.scan_context_candidates, 0U);
    EXPECT_TRUE(report.accepted);
    EXPECT_EQ(report.decision, LoopDecision::kHybridAgree);
    EXPECT_TRUE(report.accepted_from_position);
    EXPECT_TRUE(report.accepted_from_scan_context);
    EXPECT_EQ(report.position_target_id, 0U);
    EXPECT_EQ(report.scan_context_target_id, 0U);
    EXPECT_TRUE(report.position_target_scan_supported);
    EXPECT_TRUE(report.scan_target_position_supported);
    EXPECT_TRUE(report.accepted_targets_near);
    ASSERT_EQ(pgo.historyPairs().size(), 1U);
    EXPECT_EQ(pgo.historyPairs().front().first, 0U);
}

TEST(ScanContextLoopIntegration, ModeThreeRejectsConflictingAcceptedTargets)
{
    SimplePGO pgo = makePgo(3, 1000.0);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePartialPlaceCloud())));

    CloudWithPose returned = makeKeyframe(9, makePlaceCloud(0));
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    pgo.keyPoses()[0].t_global = Eigen::Vector3d(10.0, 0.0, 0.0);
    pgo.keyPoses()[1].t_global = Eigen::Vector3d::Zero();

    const LoopDetectionReport first_report = pgo.searchForLoopPairs();

    ASSERT_TRUE(first_report.position_path_accepted);
    ASSERT_TRUE(first_report.scan_context_path_accepted);
    EXPECT_EQ(first_report.position_target_id, 1U);
    EXPECT_EQ(first_report.scan_context_target_id, 0U);
    EXPECT_FALSE(first_report.accepted_targets_near);
    EXPECT_EQ(first_report.decision, LoopDecision::kSourceDisagreement);
    EXPECT_FALSE(first_report.accepted);
    EXPECT_FALSE(pgo.hasLoop());
    EXPECT_TRUE(pgo.historyPairs().empty());

    const LoopDetectionReport second_report = pgo.searchForLoopPairs();
    EXPECT_TRUE(second_report.searched);
    EXPECT_EQ(second_report.decision, LoopDecision::kSourceDisagreement);
    EXPECT_FALSE(second_report.accepted);
    EXPECT_TRUE(pgo.historyPairs().empty());
}

TEST(ScanContextLoopIntegration, ModeOneCannotFindSameDriftedReturn)
{
    SimplePGO pgo = makePgo(1);
    addDriftedReturnTrajectory(pgo);

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_EQ(report.position_candidates, 0U);
    EXPECT_EQ(report.scan_context_candidates, 0U);
    EXPECT_FALSE(report.accepted);
    EXPECT_FALSE(pgo.hasLoop());
}

TEST(ScanContextLoopIntegration, RejectedLoopReportsBestConvergedIcpScore)
{
    SimplePGO pgo = makePgo(3, -1.0);
    addDriftedReturnTrajectory(pgo);

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_GT(report.scan_context_candidates, 0U);
    EXPECT_GT(report.icp_attempts, 0U);
    EXPECT_GT(report.icp_alignments, report.icp_attempts);
    ASSERT_FALSE(report.attempts.empty());
    EXPECT_TRUE(report.attempts.front().aggregate_retry);
    EXPECT_FALSE(report.accepted);
    EXPECT_TRUE(std::isfinite(report.best_icp_score));
    EXPECT_GE(report.best_icp_score, 0.0);
    EXPECT_FALSE(pgo.hasLoop());
}

TEST(ScanContextLoopIntegration, EveryTwentyFifthKeyframeUsesExhaustiveSearch)
{
    SimplePGO before_interval = makePgo(3);
    for (size_t index = 0; index < 25; ++index)
        ASSERT_TRUE(before_interval.addKeyPose(makeKeyframe(index, makePlaceCloud(17))));
    const LoopDetectionReport regular_report = before_interval.searchForLoopPairs();
    EXPECT_EQ(regular_report.current_id, 24U);
    EXPECT_FALSE(regular_report.scan_context_exhaustive);

    SimplePGO on_interval = makePgo(3);
    for (size_t index = 0; index < 26; ++index)
        ASSERT_TRUE(on_interval.addKeyPose(makeKeyframe(index, makePlaceCloud(17))));
    const LoopDetectionReport exhaustive_report = on_interval.searchForLoopPairs();
    EXPECT_EQ(exhaustive_report.current_id, 25U);
    EXPECT_TRUE(exhaustive_report.scan_context_exhaustive);
    EXPECT_GT(exhaustive_report.scan_context_eligible_entries, 0U);
    EXPECT_EQ(exhaustive_report.scan_context_compared_entries,
              exhaustive_report.scan_context_eligible_entries);
}

TEST(ScanContextLoopIntegration, CooldownSkipReportsCurrentFrameAndElapsedTime)
{
    SimplePGO pgo = makePgo(3, 0.05, 30.0);
    addDriftedReturnTrajectory(pgo);
    const LoopDetectionReport accepted_report = pgo.searchForLoopPairs();
    ASSERT_TRUE(accepted_report.accepted);

    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(10, makePlaceCloud(1))));
    const LoopDetectionReport cooldown_report = pgo.searchForLoopPairs();

    EXPECT_EQ(cooldown_report.current_id, 10U);
    EXPECT_TRUE(cooldown_report.cooldown_skipped);
    EXPECT_FALSE(cooldown_report.searched);
    EXPECT_DOUBLE_EQ(cooldown_report.cooldown_elapsed, 10.0);
    EXPECT_EQ(cooldown_report.icp_attempts, 0U);
    EXPECT_EQ(cooldown_report.icp_alignments, 0U);
}

TEST(ScanContextLoopIntegration, AggregateSourceRecoversRejectedSingleFrame)
{
    SimplePGO pgo = makePgo(1, 500.0);
    const CloudType::Ptr historical_cloud = makePlaceCloud(0);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, historical_cloud)));

    for (size_t index = 1; index < 9; ++index)
    {
        CloudWithPose keyframe = makeKeyframe(index, makePlaceCloud(static_cast<int>(index)));
        if (index >= 5)
        {
            keyframe.cloud = translateCloud(
                historical_cloud,
                -keyframe.pose.t.cast<float>());
        }
        ASSERT_TRUE(pgo.addKeyPose(keyframe));
    }

    CloudWithPose returned = makeKeyframe(9, makeFarOutlierCloud());
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    ASSERT_TRUE(report.accepted);
    EXPECT_TRUE(report.accepted_from_position);
    EXPECT_EQ(report.target_id, 0U);
    EXPECT_EQ(report.icp_attempts, 1U);
    EXPECT_EQ(report.icp_alignments, 2U);
    ASSERT_EQ(report.attempts.size(), 1U);
    EXPECT_FALSE(report.attempts.front().single_converged);
    EXPECT_TRUE(report.attempts.front().aggregate_retry);
    EXPECT_TRUE(report.attempts.front().used_aggregate_source);
    EXPECT_TRUE(report.attempts.front().converged);
    EXPECT_TRUE(report.attempts.front().passed);
}

TEST(ScanContextLoopIntegration, PathGatedCylindricalLoopFlattensLargeCampusZDriftAndBlocksMultiFloorStairs)
{
    // 1. 验证短距离楼梯爬升 (25m 路径, 3.8m 层高) 被路径门控自动拦截，不发生跨楼层伪回环
    EXPECT_FALSE(passesPathGatedCylindricalSearch(
        Eigen::Vector3d(0.1, -0.1, 3.8),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        25.0,
        6.0,
        1.2,
        0.015));

    // 2. 验证大尺度校园闭环 (600m 路径, -2.4m 累计 Z 漂移) 成功召回，且物理方差释放后 GTSAM 将 Z 高差拉平至厘米级
    EXPECT_TRUE(passesPathGatedCylindricalSearch(
        Eigen::Vector3d(0.4, -0.3, -2.4),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        600.0,
        6.0,
        1.2,
        0.015));

    Config cfg;
    cfg.loop_detection_mode = 3;
    cfg.key_pose_delta_trans = 0.5;
    cfg.loop_search_radius = 6.0;
    cfg.cylindrical_position_search = true;
    cfg.loop_z_base = 1.2;
    cfg.loop_z_drift_rate = 0.015;
    cfg.loop_coarse_to_fine_ndt_icp = true;
    cfg.loop_enable_trial_check = true;
    cfg.loop_time_tresh = 20.0;
    cfg.loop_score_tresh = 0.20;
    cfg.loop_submap_half_range = 2;
    cfg.submap_resolution = 0.2;
    cfg.scan_context_max_radius = 40.0;
    cfg.scan_context_distance_threshold = 0.20;

    SimplePGO pgo(cfg);
    const CloudType::Ptr start_scene = makeNdtPlaceCloud(0);
    constexpr size_t kSteps = 100;
    for (size_t i = 0; i <= kSteps; ++i)
    {
        const double angle = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(kSteps);
        const double radius = 50.0; // 周长约 314m
        const Eigen::Vector3d true_pos(radius * (1.0 - std::cos(angle)),
                                       radius * std::sin(angle),
                                       0.0);
        const double z_drift = -2.0 * static_cast<double>(i) / static_cast<double>(kSteps);
        CloudWithPose kf;
        kf.cloud_frame = "body";
        if (i <= 2 || i >= kSteps - 4)
        {
            // 起终点邻域观测同一世界静态结构（机体系下补偿真实水平位移，不含 Z 漂移）
            kf.cloud = translateCloud(start_scene, -true_pos.cast<float>());
        }
        else
        {
            kf.cloud = makeNdtPlaceCloud(static_cast<int>(i + 3));
        }
        kf.pose.r = Eigen::Matrix3d::Identity();
        kf.pose.t = Eigen::Vector3d(true_pos.x(), true_pos.y(), z_drift);
        kf.pose.setTime(static_cast<int32_t>(i), 0);
        ASSERT_TRUE(pgo.addKeyPose(kf));
        if (i < kSteps)
            pgo.smoothAndUpdate();
    }

    const LoopDetectionReport report = pgo.searchForLoopPairs();
    ASSERT_TRUE(report.accepted) << "reason=" << report.rejection_reason
                                 << " pos_cand=" << report.position_candidates
                                 << " sc_cand=" << report.scan_context_candidates
                                 << " best_icp=" << report.best_icp_score;
    pgo.smoothAndUpdate();

    const double raw_dz = pgo.keyPoses().back().t_local.z() - pgo.keyPoses().front().t_local.z();
    const double opt_dz = pgo.keyPoses().back().t_global.z() - pgo.keyPoses().front().t_global.z();
    EXPECT_NEAR(raw_dz, -2.0, 1e-6);
    EXPECT_LT(std::abs(opt_dz), 0.05);
}

TEST(ScanContextLoopIntegrationTest, GroundNormalFactorJacobianAndBowlFlatteningPreservesStairs)
{
    // 1. 解析雅可比与数值有限差分核验（< 1e-6）
    const gtsam::Pose3 pose(
        gtsam::Rot3::Ypr(0.35, -0.18, 0.12),
        gtsam::Point3(12.3, -4.5, -2.1));
    const V3D n_b = V3D(0.15, -0.08, 0.985).normalized();
    const V3D p_g = -0.68 * n_b;
    auto m2 = gtsam::noiseModel::Isotropic::Sigma(2, 0.025);
    auto m1 = gtsam::noiseModel::Isotropic::Sigma(1, 0.30);
    GroundNormalFactor nf(0, n_b, m2);
    GroundElevationFactor zf(0, p_g, -0.68, m1);

    gtsam::Matrix H_nf, H_zf;
    const gtsam::Vector e_nf = nf.evaluateError(pose, H_nf);
    const gtsam::Vector e_zf = zf.evaluateError(pose, H_zf);
    const double eps = 1e-6;
    for (int col = 0; col < 6; ++col)
    {
        gtsam::Vector6 d = gtsam::Vector6::Zero();
        d(col) = eps;
        const gtsam::Pose3 p_plus = pose.retract(d);
        const gtsam::Pose3 p_minus = pose.retract(-d);
        const gtsam::Vector num_nf = (nf.evaluateError(p_plus) - nf.evaluateError(p_minus)) / (2.0 * eps);
        const gtsam::Vector num_zf = (zf.evaluateError(p_plus) - zf.evaluateError(p_minus)) / (2.0 * eps);
        EXPECT_LT((H_nf.col(col) - num_nf).norm(), 1e-6) << "GroundNormalFactor col=" << col;
        EXPECT_LT((H_zf.col(col) - num_zf).norm(), 1e-6) << "GroundElevationFactor col=" << col;
    }
    (void)e_nf;
    (void)e_zf;

    // 2. 楼梯点云（25°斜坡 + 台阶粗糙度）应被 extractLocalGroundPlane 自动拒绝
    GroundConstraintConfig gcfg;
    CloudType::Ptr stair_cloud(new CloudType);
    for (int ix = 20; ix <= 80; ++ix)
    {
        for (int iy = -20; iy <= 20; iy += 4)
        {
            PointType pt;
            pt.x = static_cast<float>(ix * 0.1);
            pt.y = static_cast<float>(iy * 0.1);
            // 25° 楼梯 + 15cm 阶梯起伏
            pt.z = -0.7f + 0.45f * (pt.x - 2.0f) + 0.12f * std::sin(pt.x * 8.0f);
            pt.intensity = 10.0f;
            stair_cloud->points.push_back(pt);
        }
    }
    const GroundPlaneObservation stair_obs =
        extractLocalGroundPlane(stair_cloud, M3D::Identity(), gcfg);
    EXPECT_FALSE(stair_obs.valid);

    // 3. 200m 无回环弯锅底轨迹（Pitch 持续漂移弯下去 ~7m）：启用 GroundNormalFactor 后自动扳直
    Config cfg;
    cfg.loop_detection_mode = 0; // 无任何回环，纯靠地面法向约束
    cfg.key_pose_delta_trans = 0.4;
    cfg.ground_normal_enable = true;
    cfg.ground_normal_sigma_rad = 0.015;
    cfg.ground_constraint_every_n = 1;
    cfg.odom_rot_rp_sigma = 0.005;
    cfg.odom_trans_z_sigma = 0.05;
    SimplePGO pgo(cfg);

    CloudType::Ptr flat_ground(new CloudType);
    for (int ix = 20; ix <= 100; ix += 4)
    {
        for (int iy = -40; iy <= 40; iy += 4)
        {
            PointType pt;
            pt.x = static_cast<float>(ix * 0.1);
            pt.y = static_cast<float>(iy * 0.1);
            pt.z = -0.68f;
            pt.intensity = 10.0f;
            flat_ground->points.push_back(pt);
        }
    }

    Eigen::Matrix3d r_cur = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_cur = Eigen::Vector3d::Zero();
    const double step_pitch = 0.0005; // 每米约弯 0.029°，200m 累计弯 5.7° 并下沉 ~10m
    for (int i = 0; i <= 200; ++i)
    {
        if (i > 0)
        {
            const Eigen::AngleAxisd dp(step_pitch, Eigen::Vector3d::UnitY());
            r_cur = r_cur * dp.toRotationMatrix();
            t_cur += r_cur * Eigen::Vector3d(1.0, 0.0, 0.0);
        }
        CloudWithPose kf;
        kf.cloud_frame = "body";
        kf.cloud = flat_ground; // 机体系下始终观测水平路面 (0,0,1)
        kf.pose.r = r_cur;
        kf.pose.t = t_cur;
        kf.pose.setTime(i, 0);
        ASSERT_TRUE(pgo.addKeyPose(kf));
        pgo.smoothAndUpdate();
    }

    EXPECT_GT(pgo.groundNormalFactorsAdded(), 150U);
    const double raw_end_z = pgo.keyPoses().back().t_local.z();
    const double opt_end_z = pgo.keyPoses().back().t_global.z();
    EXPECT_LT(raw_end_z, -8.0);          // 原始弯锅底掉下去超过 8m
    EXPECT_LT(std::abs(opt_end_z), 0.8); // 纯靠地面法向约束自动扳直回 ~0m
}
