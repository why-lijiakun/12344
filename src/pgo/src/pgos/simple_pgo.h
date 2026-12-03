#pragma once
#include "commons.h"
#include "ground_constraint.h"
#include "loop_region_confirmation.h"
#include "loop_closure_policy.h"
#include "multi_resolution_ndt.h"
#include "ndt_map_code_descriptor.h"
#include "scan_context.h"
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

/// @brief 一帧同时保留前端局部位姿、后端全局位姿和机体系点云。优化写回 r_global、t_global，保存全局图时再用它们变换点（第4章结构）。
struct KeyPoseWithCloud
{
    M3D r_local;
    V3D t_local;
    M3D r_global;
    V3D t_global;
    double time;
    double cumulative_distance = 0.0;
    CloudType::Ptr body_cloud;
    std::string cloud_frame;
    ScanContext::Descriptor scan_context_descriptor;
    NdtMapCodeDescriptor::Descriptor ndtmc_descriptor;
    double ndtmc_descriptor_time_ms = 0.0;
};
struct LoopPair
{
    size_t source_id;
    size_t target_id;
    M3D r_offset;
    V3D t_offset;
    double score;
    bool robust = false;
    double rotation_variance = std::numeric_limits<double>::quiet_NaN();
    double translation_variance = std::numeric_limits<double>::quiet_NaN();
};

struct Config
{
    int loop_detection_mode = 1;
    double key_pose_delta_deg = 10;
    double key_pose_delta_trans = 1.0;
    double loop_search_radius = 1.0;
    double loop_time_tresh = 60.0;
    double loop_score_tresh = 0.15;
    int loop_submap_half_range = 5;
    double submap_resolution = 0.1;
    double min_loop_detect_duration = 10.0;
    double scan_context_max_radius = 40.0;
    double scan_context_distance_threshold = 0.15;
    double ndtmc_voxel_resolution = 1.0;
    double ndtmc_distance_threshold = 0.20;
    std::vector<double> ndt_resolutions{2.0, 1.0, 0.5};
    double ndt_fitness_threshold = 0.20;
    int loop_confirm_keyframes = 4;

    // 里程计相邻因子物理标准差（释放被焊死的 Z 轴自由度）
    double odom_rot_rp_sigma = 0.005;
    double odom_rot_yaw_sigma = 0.006;
    double odom_trans_xy_sigma = 0.02;
    double odom_trans_z_sigma = 0.05;

    // 跨场景回环增强：路径门控柱面搜索 + 子图对称描述子 + 粗NDT/精GICP + 试优化门控
    bool cylindrical_position_search = false;
    double loop_z_base = 1.2;
    double loop_z_drift_rate = 0.015;
    int scan_context_submap_keyframes = 0;
    bool loop_coarse_to_fine_ndt_icp = false;
    bool loop_enable_trial_check = false;
    double min_loop_accept_distance = 0.0;
    double min_loop_accept_duration = 0.0;

    // 地面法向竖直约束（扳平锅底弯曲且保留楼梯）与可选鲁棒地面高程先验
    bool ground_normal_enable = false;
    double ground_normal_sigma_rad = 0.025;
    bool ground_z_prior_enable = false;
    double ground_z_prior_sigma_m = 0.30;
    double ground_z_prior_cauchy_k = 0.50;
    int ground_constraint_every_n = 2;
};

/// @brief 一次回环搜索的返回值。读 accepted 判断是否接受，读候选数、配准和确认字段定位在哪一步停止（第4章、第7章）。
struct LoopDetectionReport
{
    bool searched = false;
    bool cooldown_skipped = false;
    double cooldown_elapsed = std::numeric_limits<double>::infinity();
    size_t current_id = 0;
    size_t position_candidates = 0;
    size_t scan_context_candidates = 0;
    size_t merged_candidates = 0;
    size_t icp_attempts = 0;
    size_t icp_alignments = 0;
    float best_scan_context_distance = std::numeric_limits<float>::infinity();
    size_t best_scan_context_id = 0;
    float best_scan_context_yaw_rad = 0.0F;
    bool has_best_scan_context_match = false;
    size_t scan_context_eligible_entries = 0;
    size_t scan_context_compared_entries = 0;
    size_t scan_context_threshold_matches = 0;
    size_t scan_context_clustered_matches = 0;
    bool scan_context_exhaustive = false;
    double best_icp_score = std::numeric_limits<double>::infinity();
    bool accepted = false;
    size_t target_id = 0;
    double score = std::numeric_limits<double>::infinity();
    bool accepted_from_position = false;
    bool accepted_from_scan_context = false;
    bool accepted_from_ndtmc = false;
    LoopDecision decision = LoopDecision::kNone;

    bool mode_two_pipeline = false;
    size_t ndtmc_descriptor_cells = 0;
    size_t ndtmc_eligible_entries = 0;
    size_t ndtmc_overlap_rejected_entries = 0;
    size_t ndtmc_indexed_entries = 0;
    size_t ndtmc_compared_entries = 0;
    size_t ndtmc_candidates = 0;
    float best_ndtmc_distance = std::numeric_limits<float>::infinity();
    float raw_best_ndtmc_distance = std::numeric_limits<float>::infinity();
    size_t raw_best_ndtmc_id = 0;
    size_t raw_best_ndtmc_geometric_rank = 0;
    float ndtmc_yaw_rad = 0.0F;
    double ndtmc_descriptor_time_ms = 0.0;
    double ndtmc_search_time_ms = 0.0;
    double geometry_time_ms = 0.0;
    double trial_optimization_time_ms = 0.0;
    size_t confirmation_count = 0;
    bool confirmation_transform_consistent = false;
    double confirmation_translation_error =
        std::numeric_limits<double>::infinity();
    double confirmation_rotation_error =
        std::numeric_limits<double>::infinity();
    double confirmation_normalized_error =
        std::numeric_limits<double>::infinity();
    bool trial_optimization_passed = false;
    double trial_max_translation_error =
        std::numeric_limits<double>::infinity();
    double trial_max_rotation_error =
        std::numeric_limits<double>::infinity();
    double trial_max_normalized_error =
        std::numeric_limits<double>::infinity();
    bool ambiguity_diagnostic = false;
    std::string rejection_reason;

    bool position_path_accepted = false;
    size_t position_target_id = 0;
    double position_icp_score = std::numeric_limits<double>::infinity();
    bool position_scan_compared = false;
    float position_target_scan_distance = std::numeric_limits<float>::infinity();
    float position_target_scan_yaw_rad = 0.0F;
    bool position_target_scan_supported = false;

    bool scan_context_path_accepted = false;
    size_t scan_context_target_id = 0;
    double scan_context_icp_score = std::numeric_limits<double>::infinity();
    float scan_context_target_distance = std::numeric_limits<float>::infinity();
    float scan_context_target_yaw_rad = 0.0F;
    double scan_target_position_distance = std::numeric_limits<double>::infinity();
    bool scan_target_position_supported = false;

    bool accepted_sources_compared = false;
    size_t accepted_target_id_gap = 0;
    double accepted_target_pose_distance = std::numeric_limits<double>::infinity();
    bool accepted_targets_near = false;

    struct IcpAttempt
    {
        LoopCandidateSource source = LoopCandidateSource::kPosition;
        size_t rank = 0;
        size_t target_id = 0;
        size_t id_gap = 0;
        double time_gap = 0.0;
        double pose_distance = std::numeric_limits<double>::infinity();
        float scan_context_distance = std::numeric_limits<float>::infinity();
        float yaw_hint_rad = 0.0F;
        float ndtmc_distance = std::numeric_limits<float>::infinity();
        float ndtmc_yaw_rad = 0.0F;
        std::vector<double> ndt_level_scores;
        std::vector<double> reverse_ndt_level_scores;
        bool converged = false;
        double icp_score = std::numeric_limits<double>::infinity();
        bool aggregate_retry = false;
        bool used_aggregate_source = false;
        bool single_converged = false;
        double single_icp_score = std::numeric_limits<double>::infinity();
        bool reverse_converged = false;
        double reverse_icp_score = std::numeric_limits<double>::infinity();
        bool bidirectional_consistent = false;
        double bidirectional_translation_error =
            std::numeric_limits<double>::infinity();
        double bidirectional_rotation_error =
            std::numeric_limits<double>::infinity();
        double bidirectional_normalized_error =
            std::numeric_limits<double>::infinity();
        bool passed = false;
    };
    std::vector<IcpAttempt> attempts;
};

class SimplePGO
{
public:
    SimplePGO(const Config &config);

    /// @brief 第一帧直接接受；之后相对上一关键帧的平移或转角须严格超过阈值。|| 表示满足其一即可（第6章逻辑运算）。
    bool isKeyPose(const PoseWithTime &pose);

    /// @brief 先用 isKeyPose 筛选。首帧加先验，后续帧加相邻里程计约束，保存点云与位姿；参数 const & 避免复制整份输入（8.2、第14章因子模板）。
    bool addKeyPose(const CloudWithPose &cloud_with_pose);

    /// @brief 存图或收尾时补充末段停留关键帧（解决距上一关键帧不足 0.5m 导致终点未触发回环的问题）。
    bool addTailKeyPoseIfNeeded(const CloudWithPose &cloud_with_pose, double min_trans = 0.05, double min_time_gap = 2.0);

    bool hasLoop(){return m_cache_pairs.size() > 0;}

    /// @brief 按配置选择回环搜索分支并返回报告。bypass_cooldown=true 仅用于收尾尾帧强制闭环。
    LoopDetectionReport searchForLoopPairs(bool bypass_cooldown = false);

    /// @brief 把待提交的回环约束及本轮图数据交给 iSAM2，写回各关键帧全局位姿并计算 map 到 odom 的修正。at<gtsam::Pose3>(i) 按类型取结果（第14章模板）。
    void smoothAndUpdate();

    CloudType::Ptr getSubMap(int idx, int half_range, double resolution);
    std::vector<std::pair<size_t, size_t>> &historyPairs() { return m_history_pairs; }
    std::vector<KeyPoseWithCloud> &keyPoses() { return m_key_poses; }

    M3D offsetR() { return m_r_offset; }
    V3D offsetT() { return m_t_offset; }
    size_t groundNormalFactorsAdded() const { return m_ground_normal_factors_added; }
    size_t groundZFactorsAdded() const { return m_ground_z_factors_added; }

private:
    struct TrialOptimizationResult
    {
        bool passed = false;
        double max_translation_error =
            std::numeric_limits<double>::infinity();
        double max_rotation_error =
            std::numeric_limits<double>::infinity();
        double max_normalized_error =
            std::numeric_limits<double>::infinity();
    };

    /// @brief 按描述子提名旧区域，验证双向 NDT、连续关键帧一致性和试优化；通过后才缓存回环。跟踪 report 的各次提前返回（第6章、第10章）。
    LoopDetectionReport searchForModeTwoLoopPairs();
    CloudType::Ptr getLocalDescriptorSubMap(int idx, int trailing_range,
                                            double resolution) const;
    /// @brief 试算加入候选回环后的误差，返回诊断结构。函数末尾 const 约束对当前 SimplePGO 对象的修改（第10章 const 成员函数）。
    TrialOptimizationResult evaluateModeTwoTrialOptimization(
        const LoopPair &candidate) const;
    gtsam::SharedNoiseModel makeOdomBetweenNoise(double step_distance) const;
    bool insertKeyPoseInternal(const CloudWithPose &cloud_with_pose);

    Config m_config;
    std::vector<KeyPoseWithCloud> m_key_poses;
    std::vector<std::pair<size_t, size_t>> m_history_pairs;
    std::vector<LoopPair> m_cache_pairs;
    std::vector<LoopPair> m_committed_loop_pairs;
    M3D m_r_offset;
    V3D m_t_offset;
    std::shared_ptr<gtsam::ISAM2> m_isam2;
    gtsam::Values m_initial_values;
    gtsam::NonlinearFactorGraph m_graph;
    pcl::IterativeClosestPoint<PointType, PointType> m_icp;
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> m_gicp;
    ScanContext m_scan_context;
    NdtMapCodeDescriptor m_ndtmc_descriptor;
    MultiResolutionNdt m_multi_resolution_ndt;
    LoopRegionConfirmation m_loop_confirmation;
    MultiResolutionNdt m_coarse_ndt;
    bool m_has_mode_two_cooldown_region = false;
    size_t m_mode_two_cooldown_target = 0;
    double m_mode_two_cooldown_time = 0.0;
    bool m_has_reference_ground_z = false;
    double m_reference_ground_z = 0.0;
    size_t m_ground_normal_factors_added = 0;
    size_t m_ground_z_factors_added = 0;
};
