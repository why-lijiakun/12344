// 引入ROS2的C++核心客户端库，用于节点创建、日志、参数等
#include <rclcpp/rclcpp.hpp>
// 引入导航消息类型中的里程计(Odometry)消息，通常来自LIO前端
#include <nav_msgs/msg/odometry.hpp>
// 引入传感器消息类型中的点云(PointCloud2)消息
#include <sensor_msgs/msg/point_cloud2.hpp>
// 引入几何消息类型中的带时间戳的位姿消息和点消息
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
// 引入TF2的坐标变换广播器，用于发布 map -> lidar 的TF树
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
// 引入消息过滤器中的订阅者和同步器
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
// 引入PCL与ROS消息转换的工具
#include <pcl_conversions/pcl_conversions.h>
// 引入可视化标记数组消息，用于在RViz中显示闭环的连线和节点
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
// 引入标准库队列，用于缓存点云和位姿数据
#include <queue>
// 引入C++17的文件系统库，方便进行目录创建、文件检查等IO操作
#include <filesystem>
#include <limits>
#include <cmath>
#include <fstream>
#include <array>
#include <iomanip>
#include <sstream>
#include <stdexcept>

// ==========================================
// 【新增】：PCL 滤波库，用于 3D 转 2D 切片
// ==========================================
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>

// 引入我们自己封装的PGO公共头文件和算法
#include "pgos/commons.h"
#include "pgos/simple_pgo.h"
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

// 引入自定义的服务接口
#include "interface/srv/save_maps.hpp"
#include "interface/srv/generate_map.hpp" // 【新增】：你的万能 2D 地图生成接口

using namespace std::chrono_literals;

namespace
{
template <typename T>
T yamlValue(const YAML::Node &config, const std::string &key, const T &default_value)
{
    const YAML::Node node = config[key];
    return node ? node.as<T>() : default_value;
}

std::array<double, 3> yamlArray3(const YAML::Node &config,
                                 const std::string &key,
                                 const std::array<double, 3> &default_value,
                                 const rclcpp::Logger &logger)
{
    const YAML::Node node = config[key];
    if (!node)
        return default_value;

    auto values = node.as<std::vector<double>>();
    if (values.size() != 3)
    {
        RCLCPP_WARN(logger, "%s must contain 3 values. Keeping defaults.", key.c_str());
        return default_value;
    }
    return {values[0], values[1], values[2]};
}

const char *loopDecisionName(LoopDecision decision)
{
    switch (decision)
    {
    case LoopDecision::kPositionOnly:
        return "position_only";
    case LoopDecision::kPositionCrossSupported:
        return "position_cross_supported";
    case LoopDecision::kScanContextOnly:
        return "scan_context_only";
    case LoopDecision::kHybridAgree:
        return "hybrid_agree";
    case LoopDecision::kSourceDisagreement:
        return "source_disagreement";
    case LoopDecision::kModeTwoConfirmed:
        return "mode_two_confirmed";
    case LoopDecision::kNone:
    default:
        return "none";
    }
}

std::string loopAttemptSummary(const LoopDetectionReport &report)
{
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4) << '[';
    bool first = true;
    for (const LoopDetectionReport::IcpAttempt &attempt : report.attempts)
    {
        if (!first)
            stream << ',';
        first = false;
        const char source = attempt.source == LoopCandidateSource::kPosition
                                ? 'p'
                                : (attempt.source == LoopCandidateSource::kNdtMapCode
                                       ? 'n'
                                       : 's');
        stream << source
               << "r" << attempt.rank
               << ":id" << attempt.target_id
               << ":gap" << attempt.id_gap
               << ":dt" << attempt.time_gap
               << ":pose" << attempt.pose_distance;
        if (attempt.source == LoopCandidateSource::kScanContext)
        {
            stream << ":sc" << attempt.scan_context_distance
                   << ":yaw" << attempt.yaw_hint_rad * 180.0 / M_PI;
        }
        else if (attempt.source == LoopCandidateSource::kNdtMapCode)
        {
            stream << ":ndtmc" << attempt.ndtmc_distance
                   << ":yaw" << attempt.ndtmc_yaw_rad * 180.0 / M_PI
                   << ":levels";
            for (size_t index = 0; index < attempt.ndt_level_scores.size(); ++index)
            {
                if (index > 0)
                    stream << '/';
                stream << attempt.ndt_level_scores[index];
            }
            stream << ":reverse_levels";
            for (size_t index = 0;
                 index < attempt.reverse_ndt_level_scores.size(); ++index)
            {
                if (index > 0)
                    stream << '/';
                stream << attempt.reverse_ndt_level_scores[index];
            }
            stream << ":reverse_conv"
                   << (attempt.reverse_converged ? '1' : '0')
                   << ":reverse_ndt";
            if (std::isfinite(attempt.reverse_icp_score))
                stream << attempt.reverse_icp_score;
            else
                stream << "nan";
            stream << ":bidir"
                   << (attempt.bidirectional_consistent ? '1' : '0')
                   << ":bidir_dt";
            if (std::isfinite(attempt.bidirectional_translation_error))
                stream << attempt.bidirectional_translation_error;
            else
                stream << "nan";
            stream << ":bidir_dr_deg";
            if (std::isfinite(attempt.bidirectional_rotation_error))
                stream << attempt.bidirectional_rotation_error * 180.0 / M_PI;
            else
                stream << "nan";
            stream << ":bidir_chi2";
            if (std::isfinite(attempt.bidirectional_normalized_error))
                stream << attempt.bidirectional_normalized_error;
            else
                stream << "nan";
        }
        stream << ":single_conv" << (attempt.single_converged ? '1' : '0')
               << ":single_icp";
        if (std::isfinite(attempt.single_icp_score))
            stream << attempt.single_icp_score;
        else
            stream << "nan";
        stream << ":aggregate_retry" << (attempt.aggregate_retry ? '1' : '0')
               << ":aggregate_used" << (attempt.used_aggregate_source ? '1' : '0')
               << ":conv" << (attempt.converged ? '1' : '0')
               << ":icp";
        if (std::isfinite(attempt.icp_score))
            stream << attempt.icp_score;
        else
            stream << "nan";
        stream << ':' << (attempt.passed ? "pass" : "reject");
    }
    stream << ']';
    return stream.str();
}

const char *loopRejectionReason(const LoopDetectionReport &report,
                                int loop_detection_mode)
{
    if (usesScanContextLoopCandidates(loop_detection_mode) &&
        report.scan_context_eligible_entries == 0 &&
        report.position_candidates == 0)
    {
        return "no_eligible_history";
    }
    if (usesScanContextLoopCandidates(loop_detection_mode) &&
        report.scan_context_eligible_entries > 0 &&
        report.scan_context_threshold_matches == 0 &&
        report.position_candidates == 0)
    {
        return report.scan_context_exhaustive ||
                       report.scan_context_compared_entries ==
                           report.scan_context_eligible_entries
                   ? "descriptor_threshold"
                   : "prefilter_or_descriptor_threshold";
    }
    if (report.merged_candidates == 0)
        return "no_candidates";
    if (report.icp_attempts == 0)
        return "candidate_not_attempted";

    bool any_converged = false;
    bool any_passed = false;
    for (const LoopDetectionReport::IcpAttempt &attempt : report.attempts)
    {
        any_converged = any_converged || attempt.converged;
        any_passed = any_passed || attempt.passed;
    }
    if (!any_converged)
        return "icp_not_converged";
    if (!any_passed)
        return "icp_score";
    return "arbitration_no_accept";
}

Eigen::Vector3d transformPoint(const PointType &point,
                               const geometry_msgs::msg::TransformStamped &transform)
{
    const auto &translation = transform.transform.translation;
    const auto &rotation = transform.transform.rotation;
    Eigen::Quaterniond q(rotation.w, rotation.x, rotation.y, rotation.z);
    return q * Eigen::Vector3d(point.x, point.y, point.z) +
           Eigen::Vector3d(translation.x, translation.y, translation.z);
}

bool pointInBox(const Eigen::Vector3d &point,
                const std::array<double, 3> &box_min,
                const std::array<double, 3> &box_max)
{
    return point.x() >= box_min[0] && point.x() <= box_max[0] &&
           point.y() >= box_min[1] && point.y() <= box_max[1] &&
           point.z() >= box_min[2] && point.z() <= box_max[2];
}
} // namespace

struct NodeConfig
{
    std::string cloud_topic = "/lio/body_cloud";
    std::string odom_topic = "/lio/odom";
    std::string map_frame = "map";
    std::string local_frame = "lidar";
    
    bool auto_save_on_exit = false;
    bool save_patches = true;
    bool save_global_map = true;
    std::string save_dir = "";
    std::string global_map_name = "map.pcd";
    double global_map_voxel_size = 0.0;

    // ==========================================
    // 【新增】：2D PGM 生成配置参数
    // ==========================================
    bool generate_pgm = false;        // 核心开关：是否在保存 3D 后立刻在内存中生成 2D
    double map_resolution = 0.05;     // 2D 地图分辨率
    double thre_z_min = 0.15;         // 滤除地面噪点
    double thre_z_max = 0.60;         // 滤除天花板
    double thre_radius = 0.1;         // 离群点滤波半径
    int thres_point_count = 10;       // 离群点滤波最小邻居数
    bool body_filter_enabled = true;
    std::string body_filter_frame = "body";
    std::array<double, 3> body_filter_min = {-2.0, -0.6, -1.5};
    std::array<double, 3> body_filter_max = {-0.2, 0.6, 0.8};
    bool pgm_use_body_height = true;
};

struct NodeState
{
    std::mutex message_mutex;
    std::queue<CloudWithPose> cloud_buffer;
    CloudWithPose latest_valid_frame;
    bool has_latest_frame = false;
    double last_message_time = 0.0;

    Eigen::Matrix3d cached_offset_r = Eigen::Matrix3d::Identity();
    Eigen::Vector3d cached_offset_t = Eigen::Vector3d::Zero();
};

class PGONode : public rclcpp::Node
{
public:
    PGONode() : Node("pgo_node")
    {
        RCLCPP_INFO(this->get_logger(), "PGO node initialized. Memory-level 2D map engine is ready.");
        loadParameters();
        m_pgo = std::make_shared<SimplePGO>(m_pgo_config);
        RCLCPP_INFO(
            this->get_logger(),
            "[Config] loop_detection_mode=%d "
            "(0=off, 1=position, 2=indoor_robust, 3=hybrid).",
            m_pgo_config.loop_detection_mode);
        if (usesScanContextLoopCandidates(m_pgo_config.loop_detection_mode))
        {
            RCLCPP_INFO(
                this->get_logger(),
                "[Config] Scan Context uses existing keyframe body_cloud: "
                "max_radius=%.1fm, primary_threshold=%.3f, "
                "hybrid_cross_threshold=%.3f, icp_threshold=%.3f.",
                m_pgo_config.scan_context_max_radius,
                m_pgo_config.scan_context_distance_threshold,
                std::min(1.0, 2.0 * m_pgo_config.scan_context_distance_threshold),
                m_pgo_config.loop_score_tresh);
        }
        if (usesModeTwoRobustLoopPipeline(m_pgo_config.loop_detection_mode))
        {
            std::ostringstream resolutions;
            for (size_t index = 0;
                 index < m_pgo_config.ndt_resolutions.size(); ++index)
            {
                if (index > 0)
                    resolutions << '/';
                resolutions << m_pgo_config.ndt_resolutions[index];
            }
            RCLCPP_INFO(
                this->get_logger(),
                "[Config] mode2 NDT-Map-Code max_radius=%.1fm "
                "voxel=%.2fm distance<=%.3f NDT_resolutions=%s "
                "fitness<=%.3f confirm_keyframes=%d "
                "(non-overlap, bidirectional NDT, SE3 consensus/trial; "
                "no floor/absolute-pose gate).",
                m_pgo_config.scan_context_max_radius,
                m_pgo_config.ndtmc_voxel_resolution,
                m_pgo_config.ndtmc_distance_threshold,
                resolutions.str().c_str(),
                m_pgo_config.ndt_fitness_threshold,
                m_pgo_config.loop_confirm_keyframes);
        }
        
        rclcpp::QoS qos = rclcpp::QoS(10);
        m_cloud_sub.subscribe(this, m_node_config.cloud_topic, qos.get_rmw_qos_profile());
        m_odom_sub.subscribe(this, m_node_config.odom_topic, qos.get_rmw_qos_profile());
        rclcpp::QoS marker_qos(rclcpp::KeepLast(1));
        marker_qos.best_effort();
        marker_qos.durability_volatile();
        m_loop_marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("/pgo/loop_markers", marker_qos);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        m_tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        m_tf_listener = std::make_shared<tf2_ros::TransformListener>(*m_tf_buffer);
        
        m_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>(message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>(10), m_cloud_sub, m_odom_sub);
        m_sync->setAgePenalty(0.1);
        m_sync->registerCallback(std::bind(&PGONode::syncCB, this, std::placeholders::_1, std::placeholders::_2));
        
        m_timer_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_timer = this->create_wall_timer(50ms, std::bind(&PGONode::timerCB, this), m_timer_cb_group);

        // 3D 地图保存服务
        m_save_map_srv = this->create_service<interface::srv::SaveMaps>("/pgo/save_maps", std::bind(&PGONode::saveMapsCB, this, std::placeholders::_1, std::placeholders::_2));
        
        // ==========================================
        // 【新增】：2D 地图独立生成服务（挂起唤醒接口）
        // ==========================================
        m_generate_pgm_srv = this->create_service<interface::srv::GenerateMap>("/pgo/generate_pgm", std::bind(&PGONode::generatePgmCB, this, std::placeholders::_1, std::placeholders::_2));

        if (!m_node_config.auto_save_on_exit) {
            std::string patch_flag = m_node_config.save_patches ? "true" : "false";
            RCLCPP_INFO(this->get_logger(), 
                "[Config] 'auto_save_on_exit' is DISABLED. To save manually, execute:\n"
                " ros2 service call /pgo/save_maps interface/srv/SaveMaps \"{file_path: '%s', save_patches: %s}\"",
                m_node_config.save_dir.c_str(), patch_flag.c_str());
        }

        // 【核心交互提示】：如果配置文件关闭了自动生成 PGM，打印黄色提示供调用
        if (!m_node_config.generate_pgm) {
            RCLCPP_WARN(this->get_logger(), "[Config] Automatic 2D PGM generation is DISABLED.");
            RCLCPP_INFO(this->get_logger(), "To generate a 2D PGM manually from a saved PCD, execute:");
            RCLCPP_INFO(this->get_logger(), "ros2 service call /pgo/generate_pgm interface/srv/GenerateMap \"{pcd_path: '%s/%s'}\"", 
                        m_node_config.save_dir.c_str(), m_node_config.global_map_name.c_str());
        }
    }

    ~PGONode() {
        if (m_node_config.auto_save_on_exit) {
            RCLCPP_WARN(this->get_logger(), "Shutdown signal received. Initiating auto-save sequence...");
            std::string msg;
            performSave(m_node_config.save_dir, m_node_config.global_map_name, 
                        m_node_config.save_patches, m_node_config.save_global_map, msg);
        }
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);
        YAML::Node config = YAML::LoadFile(config_path);
        if (!config) { RCLCPP_ERROR(this->get_logger(), "Failed to load YAML configuration file!"); return; }

        m_node_config.cloud_topic = config["cloud_topic"].as<std::string>();
        m_node_config.odom_topic = config["odom_topic"].as<std::string>();
        m_node_config.map_frame = config["map_frame"].as<std::string>();
        m_node_config.local_frame = config["local_frame"].as<std::string>();

        if (config["auto_save_on_exit"]) m_node_config.auto_save_on_exit = config["auto_save_on_exit"].as<bool>();
        if (config["save_patches"]) m_node_config.save_patches = config["save_patches"].as<bool>();
        if (config["save_global_map"]) m_node_config.save_global_map = config["save_global_map"].as<bool>();
        if (config["save_dir"]) m_node_config.save_dir = config["save_dir"].as<std::string>();
        if (config["global_map_name"]) m_node_config.global_map_name = config["global_map_name"].as<std::string>();
        m_node_config.global_map_voxel_size = yamlValue<double>(config, "global_map_voxel_size", m_node_config.global_map_voxel_size);

        if (config["loop_detection_mode"])
        {
            m_pgo_config.loop_detection_mode = config["loop_detection_mode"].as<int>();
        }
        else if (config["enable_loop_closure"])
        {
            m_pgo_config.loop_detection_mode =
                config["enable_loop_closure"].as<bool>() ? 1 : 0;
            RCLCPP_WARN(
                this->get_logger(),
                "Deprecated 'enable_loop_closure' was mapped to loop_detection_mode=%d.",
                m_pgo_config.loop_detection_mode);
        }
        if (!isLoopDetectionModeValid(m_pgo_config.loop_detection_mode))
        {
            throw std::runtime_error("loop_detection_mode must be 0, 1, 2, or 3");
        }
        m_pgo_config.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
        m_pgo_config.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
        m_pgo_config.loop_search_radius = config["loop_search_radius"].as<double>();
        m_pgo_config.loop_time_tresh = config["loop_time_tresh"].as<double>();
        m_pgo_config.loop_score_tresh = config["loop_score_tresh"].as<double>();
        m_pgo_config.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
        m_pgo_config.submap_resolution = config["submap_resolution"].as<double>();
        m_pgo_config.min_loop_detect_duration = config["min_loop_detect_duration"].as<double>();
        m_pgo_config.scan_context_max_radius = yamlValue<double>(
            config, "scan_context_max_radius", m_pgo_config.scan_context_max_radius);
        m_pgo_config.scan_context_distance_threshold = yamlValue<double>(
            config,
            "scan_context_distance_threshold",
            m_pgo_config.scan_context_distance_threshold);
        m_pgo_config.odom_rot_rp_sigma = yamlValue<double>(
            config, "odom_rot_rp_sigma", m_pgo_config.odom_rot_rp_sigma);
        m_pgo_config.odom_rot_yaw_sigma = yamlValue<double>(
            config, "odom_rot_yaw_sigma", m_pgo_config.odom_rot_yaw_sigma);
        m_pgo_config.odom_trans_xy_sigma = yamlValue<double>(
            config, "odom_trans_xy_sigma", m_pgo_config.odom_trans_xy_sigma);
        m_pgo_config.odom_trans_z_sigma = yamlValue<double>(
            config, "odom_trans_z_sigma", m_pgo_config.odom_trans_z_sigma);
        m_pgo_config.cylindrical_position_search = yamlValue<bool>(
            config, "cylindrical_position_search", m_pgo_config.cylindrical_position_search);
        m_pgo_config.loop_z_base = yamlValue<double>(
            config, "loop_z_base", m_pgo_config.loop_z_base);
        m_pgo_config.loop_z_drift_rate = yamlValue<double>(
            config, "loop_z_drift_rate", m_pgo_config.loop_z_drift_rate);
        m_pgo_config.scan_context_submap_keyframes = yamlValue<int>(
            config, "scan_context_submap_keyframes", m_pgo_config.scan_context_submap_keyframes);
        m_pgo_config.loop_coarse_to_fine_ndt_icp = yamlValue<bool>(
            config, "loop_coarse_to_fine_ndt_icp", m_pgo_config.loop_coarse_to_fine_ndt_icp);
        m_pgo_config.loop_enable_trial_check = yamlValue<bool>(
            config, "loop_enable_trial_check", m_pgo_config.loop_enable_trial_check);
        m_pgo_config.min_loop_accept_distance = yamlValue<double>(
            config, "min_loop_accept_distance", m_pgo_config.min_loop_accept_distance);
        m_pgo_config.min_loop_accept_duration = yamlValue<double>(
            config, "min_loop_accept_duration", m_pgo_config.min_loop_accept_duration);
        m_pgo_config.ground_normal_enable = yamlValue<bool>(
            config, "ground_normal_enable", m_pgo_config.ground_normal_enable);
        m_pgo_config.ground_normal_sigma_rad = yamlValue<double>(
            config, "ground_normal_sigma_rad", m_pgo_config.ground_normal_sigma_rad);
        m_pgo_config.ground_z_prior_enable = yamlValue<bool>(
            config, "ground_z_prior_enable", m_pgo_config.ground_z_prior_enable);
        m_pgo_config.ground_z_prior_sigma_m = yamlValue<double>(
            config, "ground_z_prior_sigma_m", m_pgo_config.ground_z_prior_sigma_m);
        m_pgo_config.ground_z_prior_cauchy_k = yamlValue<double>(
            config, "ground_z_prior_cauchy_k", m_pgo_config.ground_z_prior_cauchy_k);
        m_pgo_config.ground_constraint_every_n = yamlValue<int>(
            config, "ground_constraint_every_n", m_pgo_config.ground_constraint_every_n);
        if (usesModeTwoRobustLoopPipeline(m_pgo_config.loop_detection_mode))
        {
            m_pgo_config.loop_confirm_keyframes = yamlValue<int>(
                config, "loop_confirm_keyframes",
                m_pgo_config.loop_confirm_keyframes);
            m_pgo_config.ndtmc_voxel_resolution = yamlValue<double>(
                config, "ndtmc_voxel_resolution",
                m_pgo_config.ndtmc_voxel_resolution);
            m_pgo_config.ndtmc_distance_threshold = yamlValue<double>(
                config, "ndtmc_distance_threshold",
                m_pgo_config.ndtmc_distance_threshold);
            m_pgo_config.ndt_fitness_threshold = yamlValue<double>(
                config, "ndt_fitness_threshold",
                m_pgo_config.ndt_fitness_threshold);
            if (config["ndt_resolutions"])
            {
                m_pgo_config.ndt_resolutions =
                    config["ndt_resolutions"].as<std::vector<double>>();
            }
        }
        if ((usesScanContextLoopCandidates(m_pgo_config.loop_detection_mode) ||
             usesNdtMapCodeLoopCandidates(m_pgo_config.loop_detection_mode)) &&
            (!std::isfinite(m_pgo_config.scan_context_max_radius) ||
             m_pgo_config.scan_context_max_radius <= 0.0))
        {
            throw std::runtime_error(
                "Scan Context and NDT-Map-Code require shared "
                "scan_context_max_radius > 0");
        }
        if (usesScanContextLoopCandidates(m_pgo_config.loop_detection_mode) &&
            (m_pgo_config.scan_context_distance_threshold < 0.0 ||
             m_pgo_config.scan_context_distance_threshold > 2.0))
        {
            throw std::runtime_error(
                "Scan Context requires scan_context_distance_threshold "
                "in [0, 2]");
        }
        if (usesModeTwoRobustLoopPipeline(m_pgo_config.loop_detection_mode) &&
            (m_pgo_config.ndtmc_voxel_resolution <= 0.0 ||
             m_pgo_config.ndtmc_distance_threshold < 0.0 ||
             m_pgo_config.ndtmc_distance_threshold > 2.0 ||
             m_pgo_config.ndt_fitness_threshold < 0.0 ||
             m_pgo_config.ndt_resolutions.empty() ||
             m_pgo_config.loop_confirm_keyframes <= 0))
        {
            throw std::runtime_error(
                "Mode 2 requires positive NDT-Map-Code voxel, descriptor "
                "distance in [0,2], non-negative NDT fitness, non-empty NDT "
                "resolutions, and positive loop_confirm_keyframes");
        }

        // 【新增】：加载 PGM 转换参数
        if (config["generate_pgm"]) m_node_config.generate_pgm = config["generate_pgm"].as<bool>();
        if (config["map_resolution"]) m_node_config.map_resolution = config["map_resolution"].as<double>();
        if (config["thre_z_min"]) m_node_config.thre_z_min = config["thre_z_min"].as<double>();
        if (config["thre_z_max"]) m_node_config.thre_z_max = config["thre_z_max"].as<double>();
        if (config["thre_radius"]) m_node_config.thre_radius = config["thre_radius"].as<double>();
        if (config["thres_point_count"]) m_node_config.thres_point_count = config["thres_point_count"].as<int>();
        m_node_config.body_filter_enabled = yamlValue<bool>(config, "body_filter_enabled", m_node_config.body_filter_enabled);
        m_node_config.body_filter_frame = yamlValue<std::string>(config, "body_filter_frame", m_node_config.body_filter_frame);
        m_node_config.body_filter_min = yamlArray3(config, "body_filter_min", m_node_config.body_filter_min, this->get_logger());
        m_node_config.body_filter_max = yamlArray3(config, "body_filter_max", m_node_config.body_filter_max, this->get_logger());
        m_node_config.pgm_use_body_height = yamlValue<bool>(config, "pgm_use_body_height", m_node_config.pgm_use_body_height);
    }

    bool lookupCloudToBodyTF(const std::string &cloud_frame, geometry_msgs::msg::TransformStamped &transform)
    {
        if (cloud_frame.empty())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "Input cloud has empty frame_id; body-frame filtering is skipped.");
            return false;
        }

        if (cloud_frame == m_node_config.body_filter_frame)
        {
            transform.header.frame_id = m_node_config.body_filter_frame;
            transform.child_frame_id = cloud_frame;
            transform.transform.rotation.w = 1.0;
            return true;
        }

        try
        {
            transform = m_tf_buffer->lookupTransform(
                m_node_config.body_filter_frame,
                cloud_frame,
                tf2::TimePointZero,
                tf2::durationFromSec(0.05));
            return true;
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "Cannot lookup TF %s -> %s for body-frame filtering: %s",
                                 cloud_frame.c_str(), m_node_config.body_filter_frame.c_str(), ex.what());
            return false;
        }
    }

    /// @brief 接收时间匹配的点云和里程计，构造 CloudWithPose，过滤并检查后入队。ConstSharedPtr 指向只读消息，外层 & 避免复制智能指针（8.2、16.2）。
    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        CloudWithPose cp;
        cp.pose.setTime(cloud_msg->header.stamp.sec, cloud_msg->header.stamp.nanosec);
        cp.cloud_frame = cloud_msg->header.frame_id;
        
        cp.pose.r = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
                                       odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z).toRotationMatrix();
        cp.pose.t = V3D(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z);
        
        CloudType::Ptr raw_cloud(new CloudType);
        pcl::fromROSMsg(*cloud_msg, *raw_cloud);

        CloudType::Ptr filtered_cloud(new CloudType);
        filtered_cloud->reserve(raw_cloud->size());

        geometry_msgs::msg::TransformStamped cloud_to_body_tf;
        const bool can_filter_in_body = m_node_config.body_filter_enabled &&
                                        lookupCloudToBodyTF(cloud_msg->header.frame_id, cloud_to_body_tf);
        for (const auto& p : raw_cloud->points) {
            bool should_drop = false;
            if (can_filter_in_body)
            {
                const Eigen::Vector3d p_body = transformPoint(p, cloud_to_body_tf);
                should_drop = pointInBox(p_body, m_node_config.body_filter_min, m_node_config.body_filter_max);
            }
            if (should_drop) {
                continue;
            }
            filtered_cloud->points.push_back(p);
        }

        filtered_cloud->width = filtered_cloud->points.size();
        filtered_cloud->height = 1;
        filtered_cloud->is_dense = raw_cloud->is_dense;
        filtered_cloud->header = raw_cloud->header; 

        if (filtered_cloud->points.size() < 100) return;
        cp.cloud = filtered_cloud;

        Eigen::Matrix3d current_r;
        Eigen::Vector3d current_t;
        
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            if (cp.pose.second < m_state.last_message_time) return;
            m_state.last_message_time = cp.pose.second;
            while (m_state.cloud_buffer.size() >= 250)
                m_state.cloud_buffer.pop();
            m_state.cloud_buffer.push(cp);
            m_state.latest_valid_frame = cp;
            m_state.has_latest_frame = true;
            
            current_r = m_state.cached_offset_r;
            current_t = m_state.cached_offset_t;
        }
        
        builtin_interfaces::msg::Time cur_time;
        cur_time.sec = cp.pose.sec; cur_time.nanosec = cp.pose.nsec;
        sendBroadCastTF(cur_time, current_r, current_t);
    }

    void sendBroadCastTF(builtin_interfaces::msg::Time &time, const Eigen::Matrix3d& r, const Eigen::Vector3d& t)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = m_node_config.map_frame;
        transformStamped.child_frame_id = m_node_config.local_frame;
        transformStamped.header.stamp = time;
        
        Eigen::Quaterniond q(r);
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    void publishLoopMarkers(builtin_interfaces::msg::Time &time)
    {
        if (m_loop_marker_pub->get_subscription_count() == 0) return;
        if (m_pgo->historyPairs().size() == 0) return;

        visualization_msgs::msg::MarkerArray marker_array;
        visualization_msgs::msg::Marker nodes_marker, edges_marker;
        
        nodes_marker.header.frame_id = m_node_config.map_frame;
        nodes_marker.header.stamp = time;
        nodes_marker.ns = "pgo_nodes"; nodes_marker.id = 0;
        nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes_marker.action = visualization_msgs::msg::Marker::ADD;
        nodes_marker.pose.orientation.w = 1.0;
        nodes_marker.scale.x = 0.2; nodes_marker.scale.y = 0.2; nodes_marker.scale.z = 0.2;
        nodes_marker.color.r = 1.0; nodes_marker.color.g = 0.8; nodes_marker.color.b = 0.0; nodes_marker.color.a = 1.0;

        edges_marker.header.frame_id = m_node_config.map_frame;
        edges_marker.header.stamp = time;
        edges_marker.ns = "pgo_edges"; edges_marker.id = 1;
        edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        edges_marker.action = visualization_msgs::msg::Marker::ADD;
        edges_marker.pose.orientation.w = 1.0;
        edges_marker.scale.x = 0.1;
        edges_marker.color.r = 0.0; edges_marker.color.g = 0.8; edges_marker.color.b = 0.0; edges_marker.color.a = 1.0;

        std::vector<KeyPoseWithCloud> &poses = m_pgo->keyPoses();
        std::vector<std::pair<size_t, size_t>> &pairs = m_pgo->historyPairs();
        
        for (size_t i = 0; i < pairs.size(); i++)
        {
            size_t i1 = pairs[i].first, i2 = pairs[i].second;
            geometry_msgs::msg::Point p1, p2;
            p1.x = poses[i1].t_global.x(); p1.y = poses[i1].t_global.y(); p1.z = poses[i1].t_global.z();
            p2.x = poses[i2].t_global.x(); p2.y = poses[i2].t_global.y(); p2.z = poses[i2].t_global.z();
            
            nodes_marker.points.push_back(p1); nodes_marker.points.push_back(p2);
            edges_marker.points.push_back(p1); edges_marker.points.push_back(p2);
        }

        marker_array.markers.push_back(nodes_marker);
        marker_array.markers.push_back(edges_marker);
        m_loop_marker_pub->publish(marker_array);
    }

    /// @brief 按 FIFO 顺序筛选并处理缓存中的关键帧，避免高耗时周期清空队列漏掉拐角与重访窗口（第6章、16.4.5）。
    void timerCB()
    {
        CloudWithPose cp;
        bool found_candidate = false;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            while (!m_state.cloud_buffer.empty())
            {
                CloudWithPose front = m_state.cloud_buffer.front();
                m_state.cloud_buffer.pop();
                if (m_pgo->isKeyPose(front.pose))
                {
                    cp = std::move(front);
                    found_candidate = true;
                    break;
                }
            }
        }
        if (!found_candidate) return;

        builtin_interfaces::msg::Time cur_time;
        cur_time.sec = cp.pose.sec; cur_time.nanosec = cp.pose.nsec;
        
        if (!m_pgo->addKeyPose(cp)) { return; }

        const LoopDetectionReport loop_report = m_pgo->searchForLoopPairs();
        if (loop_report.mode_two_pipeline)
        {
            const bool should_log = loop_report.accepted ||
                                    loop_report.icp_attempts > 0 ||
                                    loop_report.current_id % 25 == 0;
            if (should_log)
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "[Mode2Loop] %s current=%zu target=%zu ndtmc_cells=%zu "
                    "ndtmc_eligible=%zu overlap_rejected=%zu "
                    "ndtmc_indexed=%zu ndtmc_compared=%zu "
                    "ndtmc_candidates=%zu ndtmc_best_distance=%.3f "
                    "ndtmc_raw_best=%.3f raw_best_id=%zu raw_best_rank=%zu "
                    "ndtmc_yaw=%.1fdeg "
                    "timing_ms(desc/search/geometry/trial)=%.1f/%.1f/%.1f/%.1f "
                    "attempts=%zu alignments=%zu best_ndt=%.5f "
                    "confirm=%zu/%d confirm_consistent=%s "
                    "confirm_dt=%.4f confirm_dr_deg=%.2f confirm_chi2=%.3f "
                    "trial=%s trial_max_dt=%.4f trial_max_dr_deg=%.2f "
                    "trial_max_chi2=%.3f reason=%s attempts=%s.",
                    loop_report.accepted ? "ACCEPT" : "HOLD",
                    loop_report.current_id,
                    loop_report.target_id,
                    loop_report.ndtmc_descriptor_cells,
                    loop_report.ndtmc_eligible_entries,
                    loop_report.ndtmc_overlap_rejected_entries,
                    loop_report.ndtmc_indexed_entries,
                    loop_report.ndtmc_compared_entries,
                    loop_report.ndtmc_candidates,
                    loop_report.best_ndtmc_distance,
                    loop_report.raw_best_ndtmc_distance,
                    loop_report.raw_best_ndtmc_id,
                    loop_report.raw_best_ndtmc_geometric_rank,
                    loop_report.ndtmc_yaw_rad * 180.0 / M_PI,
                    loop_report.ndtmc_descriptor_time_ms,
                    loop_report.ndtmc_search_time_ms,
                    loop_report.geometry_time_ms,
                    loop_report.trial_optimization_time_ms,
                    loop_report.icp_attempts,
                    loop_report.icp_alignments,
                    std::isfinite(loop_report.best_icp_score)
                        ? loop_report.best_icp_score : -1.0,
                    loop_report.confirmation_count,
                    m_pgo_config.loop_confirm_keyframes,
                    loop_report.confirmation_transform_consistent
                        ? "true" : "false",
                    std::isfinite(loop_report.confirmation_translation_error)
                        ? loop_report.confirmation_translation_error : -1.0,
                    std::isfinite(loop_report.confirmation_rotation_error)
                        ? loop_report.confirmation_rotation_error * 180.0 / M_PI
                        : -1.0,
                    std::isfinite(loop_report.confirmation_normalized_error)
                        ? loop_report.confirmation_normalized_error : -1.0,
                    loop_report.trial_optimization_passed ? "pass" : "not_run_or_fail",
                    std::isfinite(loop_report.trial_max_translation_error)
                        ? loop_report.trial_max_translation_error : -1.0,
                    std::isfinite(loop_report.trial_max_rotation_error)
                        ? loop_report.trial_max_rotation_error * 180.0 / M_PI
                        : -1.0,
                    std::isfinite(loop_report.trial_max_normalized_error)
                        ? loop_report.trial_max_normalized_error : -1.0,
                    loop_report.rejection_reason.empty()
                        ? "none" : loop_report.rejection_reason.c_str(),
                    loopAttemptSummary(loop_report).c_str());
            }
        }
        else if (loop_report.accepted)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "[Loop] ACCEPT decision=%s current=%zu target=%zu icp_score=%.5f "
                "position_pass=%s position_target=%zu position_icp=%.5f "
                "position_scan_compared=%s position_scan_distance=%.5f "
                "position_scan_supported=%s scan_pass=%s scan_target=%zu "
                "scan_distance=%.5f scan_icp=%.5f scan_position_supported=%s targets_near=%s "
                "target_id_gap=%zu target_pose_distance=%.3f position_candidates=%zu "
                "scan_candidates=%zu scan_eligible=%zu scan_compared=%zu "
                "scan_threshold_matches=%zu scan_clustered=%zu exhaustive=%s "
                "icp_attempts=%zu icp_alignments=%zu attempts=%s.",
                loopDecisionName(loop_report.decision),
                loop_report.current_id,
                loop_report.target_id,
                loop_report.score,
                loop_report.position_path_accepted ? "true" : "false",
                loop_report.position_target_id,
                std::isfinite(loop_report.position_icp_score)
                    ? loop_report.position_icp_score
                    : -1.0,
                loop_report.position_scan_compared ? "true" : "false",
                std::isfinite(loop_report.position_target_scan_distance)
                    ? loop_report.position_target_scan_distance
                    : -1.0,
                loop_report.position_target_scan_supported ? "true" : "false",
                loop_report.scan_context_path_accepted ? "true" : "false",
                loop_report.scan_context_target_id,
                std::isfinite(loop_report.scan_context_target_distance)
                    ? loop_report.scan_context_target_distance
                    : -1.0,
                std::isfinite(loop_report.scan_context_icp_score)
                    ? loop_report.scan_context_icp_score
                    : -1.0,
                loop_report.scan_target_position_supported ? "true" : "false",
                loop_report.accepted_targets_near ? "true" : "false",
                loop_report.accepted_target_id_gap,
                std::isfinite(loop_report.accepted_target_pose_distance)
                    ? loop_report.accepted_target_pose_distance
                    : -1.0,
                loop_report.position_candidates,
                loop_report.scan_context_candidates,
                loop_report.scan_context_eligible_entries,
                loop_report.scan_context_compared_entries,
                loop_report.scan_context_threshold_matches,
                loop_report.scan_context_clustered_matches,
                loop_report.scan_context_exhaustive ? "true" : "false",
                loop_report.icp_attempts,
                loop_report.icp_alignments,
                loopAttemptSummary(loop_report).c_str());
        }
        else if (loop_report.decision == LoopDecision::kSourceDisagreement)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "[Loop] REJECT reason=source_disagreement current=%zu "
                "position_target=%zu position_icp=%.5f position_scan_distance=%.5f "
                "scan_target=%zu scan_distance=%.5f scan_icp=%.5f "
                "target_id_gap=%zu target_pose_distance=%.3f "
                "scan_eligible=%zu scan_compared=%zu scan_threshold_matches=%zu "
                "scan_clustered=%zu exhaustive=%s icp_attempts=%zu "
                "icp_alignments=%zu attempts=%s; cooldown_not_started=true.",
                loop_report.current_id,
                loop_report.position_target_id,
                loop_report.position_icp_score,
                std::isfinite(loop_report.position_target_scan_distance)
                    ? loop_report.position_target_scan_distance
                    : -1.0,
                loop_report.scan_context_target_id,
                loop_report.scan_context_target_distance,
                loop_report.scan_context_icp_score,
                loop_report.accepted_target_id_gap,
                loop_report.accepted_target_pose_distance,
                loop_report.scan_context_eligible_entries,
                loop_report.scan_context_compared_entries,
                loop_report.scan_context_threshold_matches,
                loop_report.scan_context_clustered_matches,
                loop_report.scan_context_exhaustive ? "true" : "false",
                loop_report.icp_attempts,
                loop_report.icp_alignments,
                loopAttemptSummary(loop_report).c_str());
        }
        else if (loop_report.cooldown_skipped)
        {
            if (loop_report.current_id % 25 == 0)
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "[Loop] SKIP reason=cooldown current=%zu elapsed=%.3f required=%.3f.",
                    loop_report.current_id,
                    loop_report.cooldown_elapsed,
                    m_pgo_config.min_loop_detect_duration);
            }
        }
        else if (loop_report.searched)
        {
            const double best_scan_distance =
                std::isfinite(loop_report.best_scan_context_distance)
                    ? loop_report.best_scan_context_distance
                    : -1.0;
            const double best_icp_score =
                std::isfinite(loop_report.best_icp_score)
                    ? loop_report.best_icp_score
                    : -1.0;
            const bool periodic_summary = loop_report.current_id % 25 == 0;
            if (periodic_summary || loop_report.icp_attempts > 0)
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "[Loop] REJECT reason=%s current=%zu position_candidates=%zu "
                    "scan_candidates=%zu merged=%zu scan_eligible=%zu "
                    "scan_compared=%zu scan_threshold_matches=%zu scan_clustered=%zu "
                    "exhaustive=%s icp_attempts=%zu icp_alignments=%zu "
                    "best_scan_id=%zu best_scan_distance=%.5f best_scan_yaw_deg=%.2f "
                    "best_icp_score=%.5f attempts=%s.",
                    loopRejectionReason(loop_report, m_pgo_config.loop_detection_mode),
                    loop_report.current_id,
                    loop_report.position_candidates,
                    loop_report.scan_context_candidates,
                    loop_report.merged_candidates,
                    loop_report.scan_context_eligible_entries,
                    loop_report.scan_context_compared_entries,
                    loop_report.scan_context_threshold_matches,
                    loop_report.scan_context_clustered_matches,
                    loop_report.scan_context_exhaustive ? "true" : "false",
                    loop_report.icp_attempts,
                    loop_report.icp_alignments,
                    loop_report.has_best_scan_context_match
                        ? loop_report.best_scan_context_id
                        : 0,
                    best_scan_distance,
                    loop_report.has_best_scan_context_match
                        ? loop_report.best_scan_context_yaw_rad * 180.0 / M_PI
                        : 0.0,
                    best_icp_score,
                    loopAttemptSummary(loop_report).c_str());
            }
        }
        m_pgo->smoothAndUpdate();

        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            m_state.cached_offset_r = m_pgo->offsetR();
            m_state.cached_offset_t = m_pgo->offsetT();
        }

        publishLoopMarkers(cur_time);
    }

    // ==========================================
    // 【全新植入】：大厂级内存融合 3D 转 2D 渲染引擎
    // ==========================================
    bool generate2DPGM(CloudType::Ptr cloud, const std::string& dir_path, const std::string& map_name, 
                       double res, double z_min, double z_max)
    {
        if (!cloud || cloud->points.empty()) return false;
        RCLCPP_INFO(this->get_logger(), "Starting 2D grid map projection...");

        // 1. Z 轴高度切片
        CloudType::Ptr z_cloud(new CloudType);
        pcl::PassThrough<PointType> pass;
        pass.setInputCloud(cloud);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(z_min, z_max);
        pass.filter(*z_cloud);

        // 2. 噪点过滤
        CloudType::Ptr final_cloud(new CloudType);
        pcl::RadiusOutlierRemoval<PointType> ror;
        ror.setInputCloud(z_cloud);
        ror.setRadiusSearch(m_node_config.thre_radius);
        ror.setMinNeighborsInRadius(m_node_config.thres_point_count);
        ror.filter(*final_cloud);

        if (final_cloud->points.empty()) {
            RCLCPP_WARN(this->get_logger(), "Filtered point cloud is empty. Please verify Z-axis thresholds.");
            return false;
        }

        // 3. 计算边界
        double x_min = std::numeric_limits<double>::max();
        double x_max = std::numeric_limits<double>::lowest();
        double y_min = std::numeric_limits<double>::max();
        double y_max = std::numeric_limits<double>::lowest();

        for (const auto & p : final_cloud->points) {
            x_min = std::min(x_min, static_cast<double>(p.x)); x_max = std::max(x_max, static_cast<double>(p.x));
            y_min = std::min(y_min, static_cast<double>(p.y)); y_max = std::max(y_max, static_cast<double>(p.y));
        }

        int width = std::ceil((x_max - x_min) / res);
        int height = std::ceil((y_max - y_min) / res);
        std::vector<int8_t> grid_data(width * height, 0); // 0 = Free

        for (const auto & p : final_cloud->points) {
            int i = std::floor((p.x - x_min) / res);
            int j = std::floor((p.y - y_min) / res);
            if (i >= 0 && i < width && j >= 0 && j < height) {
                grid_data[i + j * width] = 100; // 100 = Occupied
            }
        }

        // 4. 落盘
        if (!std::filesystem::exists(dir_path)) std::filesystem::create_directories(dir_path);
        
        std::string pgm_path = dir_path + "/" + map_name + ".pgm";
        std::ofstream pgm_file(pgm_path, std::ios::out | std::ios::binary);
        if (!pgm_file.is_open()) return false;

        pgm_file << "P5\n" << width << " " << height << "\n255\n";
        for (int y = height - 1; y >= 0; y--) { 
            for (int x = 0; x < width; x++) {
                uint8_t pixel = (grid_data[x + y * width] == 100) ? 0 : 254; 
                pgm_file.write(reinterpret_cast<char*>(&pixel), 1);
            }
        }
        pgm_file.close();

        std::string yaml_path = dir_path + "/" + map_name + ".yaml";
        std::ofstream yaml_file(yaml_path);
        if (!yaml_file.is_open()) return false;

        yaml_file << "image: " << map_name << ".pgm\n";
        yaml_file << "resolution: " << res << "\n";
        yaml_file << "origin: [" << x_min << ", " << y_min << ", 0.0]\n";
        yaml_file << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
        yaml_file.close();

        RCLCPP_INFO(this->get_logger(), "2D PGM static map generated successfully: %s", pgm_path.c_str());
        return true;
    }

    /// @brief 按各关键帧在机体系中的高度筛点，再变换到地图系生成二维栅格。读循环时区分单帧的点和累计的点集（第5章、第16章）。
    bool generate2DPGMFromBodyHeight(const std::string& dir_path, const std::string& map_name,
                                     double res, double z_min, double z_max)
    {
        if (m_pgo->keyPoses().empty()) return false;
        RCLCPP_INFO(this->get_logger(), "Starting body-frame height projection for 2D grid map...");

        CloudType::Ptr z_cloud(new CloudType);
        for (const auto &key_pose : m_pgo->keyPoses())
        {
            geometry_msgs::msg::TransformStamped cloud_to_body_tf;
            if (!lookupCloudToBodyTF(key_pose.cloud_frame, cloud_to_body_tf))
            {
                RCLCPP_WARN(this->get_logger(),
                            "Body-height PGM projection skipped because TF from '%s' to '%s' is unavailable.",
                            key_pose.cloud_frame.c_str(), m_node_config.body_filter_frame.c_str());
                return false;
            }

            for (const auto &p : key_pose.body_cloud->points)
            {
                const Eigen::Vector3d p_body = transformPoint(p, cloud_to_body_tf);
                if (p_body.z() < z_min || p_body.z() > z_max)
                    continue;

                const Eigen::Vector3d p_global =
                    key_pose.r_global * Eigen::Vector3d(p.x, p.y, p.z) + key_pose.t_global;
                PointType projected = p;
                projected.x = static_cast<float>(p_global.x());
                projected.y = static_cast<float>(p_global.y());
                projected.z = static_cast<float>(p_global.z());
                z_cloud->points.push_back(projected);
            }
        }

        z_cloud->width = z_cloud->points.size();
        z_cloud->height = 1;
        z_cloud->is_dense = true;

        CloudType::Ptr final_cloud(new CloudType);
        pcl::RadiusOutlierRemoval<PointType> ror;
        ror.setInputCloud(z_cloud);
        ror.setRadiusSearch(m_node_config.thre_radius);
        ror.setMinNeighborsInRadius(m_node_config.thres_point_count);
        ror.filter(*final_cloud);

        if (final_cloud->points.empty()) {
            RCLCPP_WARN(this->get_logger(), "Body-height filtered point cloud is empty. Please verify body-frame Z thresholds.");
            return false;
        }

        double x_min = std::numeric_limits<double>::max();
        double x_max = std::numeric_limits<double>::lowest();
        double y_min = std::numeric_limits<double>::max();
        double y_max = std::numeric_limits<double>::lowest();

        for (const auto &p : final_cloud->points) {
            x_min = std::min(x_min, static_cast<double>(p.x)); x_max = std::max(x_max, static_cast<double>(p.x));
            y_min = std::min(y_min, static_cast<double>(p.y)); y_max = std::max(y_max, static_cast<double>(p.y));
        }

        int width = std::max(1, static_cast<int>(std::ceil((x_max - x_min) / res)));
        int height = std::max(1, static_cast<int>(std::ceil((y_max - y_min) / res)));
        std::vector<int8_t> grid_data(width * height, 0);

        for (const auto &p : final_cloud->points) {
            int i = std::floor((p.x - x_min) / res);
            int j = std::floor((p.y - y_min) / res);
            if (i >= 0 && i < width && j >= 0 && j < height) {
                grid_data[i + j * width] = 100;
            }
        }

        if (!std::filesystem::exists(dir_path)) std::filesystem::create_directories(dir_path);

        std::string pgm_path = dir_path + "/" + map_name + ".pgm";
        std::ofstream pgm_file(pgm_path, std::ios::out | std::ios::binary);
        if (!pgm_file.is_open()) return false;

        pgm_file << "P5\n" << width << " " << height << "\n255\n";
        for (int y = height - 1; y >= 0; y--) {
            for (int x = 0; x < width; x++) {
                uint8_t pixel = (grid_data[x + y * width] == 100) ? 0 : 254;
                pgm_file.write(reinterpret_cast<char*>(&pixel), 1);
            }
        }
        pgm_file.close();

        std::string yaml_path = dir_path + "/" + map_name + ".yaml";
        std::ofstream yaml_file(yaml_path);
        if (!yaml_file.is_open()) return false;

        yaml_file << "image: " << map_name << ".pgm\n";
        yaml_file << "resolution: " << res << "\n";
        yaml_file << "origin: [" << x_min << ", " << y_min << ", 0.0]\n";
        yaml_file << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
        yaml_file.close();

        RCLCPP_INFO(this->get_logger(), "Body-height 2D PGM map generated successfully: %s", pgm_path.c_str());
        return true;
    }

    // ==========================================
    // 3D 地图总控保存逻辑 (集成 2D 生成)
    // ==========================================
    /// @brief 按开关保存关键帧点云、poses.txt 和全局 PCD。全局云使用每帧优化后的位姿；bool 返回成功状态，message 引用带回说明（8.2、17.4）。
    bool performSave(const std::string& dir_path, const std::string& map_name, bool do_save_patches, bool do_save_global, std::string& message)
    {
        // 存图前冲刷残留关键帧并检查终点停留尾帧，确保回到起点静止时能触发最后一次回环闭合
        {
            std::vector<CloudWithPose> remaining;
            CloudWithPose tail_frame;
            bool has_tail = false;
            {
                std::lock_guard<std::mutex> lock(m_state.message_mutex);
                while (!m_state.cloud_buffer.empty())
                {
                    remaining.push_back(m_state.cloud_buffer.front());
                    m_state.cloud_buffer.pop();
                }
                if (m_state.has_latest_frame)
                {
                    tail_frame = m_state.latest_valid_frame;
                    has_tail = true;
                }
            }
            for (const auto &item : remaining)
            {
                if (m_pgo->addKeyPose(item))
                {
                    m_pgo->searchForLoopPairs();
                    m_pgo->smoothAndUpdate();
                }
            }
            if (has_tail && m_pgo->addTailKeyPoseIfNeeded(tail_frame, 0.05, 2.0))
            {
                m_pgo->searchForLoopPairs(true);
                m_pgo->smoothAndUpdate();
            }
            else if (!m_pgo->keyPoses().empty())
            {
                const LoopDetectionReport tail_rep = m_pgo->searchForLoopPairs(true);
                if (tail_rep.accepted)
                {
                    m_pgo->smoothAndUpdate();
                }
            }
        }

        if (m_pgo->keyPoses().size() == 0) {
            message = "Export failed: No keyframes in database.";
            return false;
        }

        if (!std::filesystem::exists(dir_path)) std::filesystem::create_directories(dir_path);

        std::filesystem::path p_dir(dir_path);
        std::filesystem::path patches_dir = p_dir / "patches"; 
        std::filesystem::path poses_txt_path = p_dir / "poses.txt"; 
        std::filesystem::path map_path = p_dir / map_name; 

        std::ofstream txt_file;
        if (do_save_patches) {
            if (std::filesystem::exists(patches_dir)) std::filesystem::remove_all(patches_dir);
            std::filesystem::create_directories(patches_dir);
            if (std::filesystem::exists(poses_txt_path)) std::filesystem::remove(poses_txt_path);
            txt_file.open(poses_txt_path);
        }

        CloudType::Ptr ret(new CloudType);
        const bool use_incremental_voxel = do_save_global && m_node_config.global_map_voxel_size > 0.0;
        VoxelGrid64Accumulator voxel_acc(
            m_node_config.global_map_voxel_size,
            use_incremental_voxel ? std::min<size_t>(m_pgo->keyPoses().size() * 600U, 8000000U) : 0U);
        size_t total_input_pts = 0;

        for (size_t i = 0; i < m_pgo->keyPoses().size(); i++)
        {
            CloudType::Ptr body_cloud = m_pgo->keyPoses()[i].body_cloud;
            if (do_save_patches) {
                std::string patch_name = std::to_string(i) + ".pcd";
                std::filesystem::path patch_path = patches_dir / patch_name;
                pcl::io::savePCDFileBinary(patch_path.string(), *body_cloud);
                Eigen::Quaterniond q(m_pgo->keyPoses()[i].r_global);
                V3D t = m_pgo->keyPoses()[i].t_global;
                txt_file << patch_name << " " << t.x() << " " << t.y() << " " << t.z() << " " 
                         << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << std::endl;
            }
            if (do_save_global) {
                total_input_pts += body_cloud->points.size();
                if (use_incremental_voxel) {
                    voxel_acc.addTransformedCloud(*body_cloud, m_pgo->keyPoses()[i].r_global, m_pgo->keyPoses()[i].t_global);
                } else {
                    CloudType::Ptr world_cloud(new CloudType);
                    pcl::transformPointCloud(*body_cloud, *world_cloud, m_pgo->keyPoses()[i].t_global, Eigen::Quaterniond(m_pgo->keyPoses()[i].r_global));
                    *ret += *world_cloud;
                }
                if ((i + 1) % 1000 == 0 || (i + 1) == m_pgo->keyPoses().size()) {
                    RCLCPP_INFO(this->get_logger(),
                                "Global map fusion progress: %zu/%zu keyframes (voxels=%zu)",
                                i + 1, m_pgo->keyPoses().size(),
                                use_incremental_voxel ? voxel_acc.voxelCount() : ret->points.size());
                }
            }
        }
        if (do_save_patches) txt_file.close();

        if (use_incremental_voxel) {
            ret = voxel_acc.extractCloud();
            RCLCPP_INFO(this->get_logger(),
                        "Global 3D map fused incrementally with 64-bit spatial hash (%.2fm): %zu -> %zu points",
                        m_node_config.global_map_voxel_size, total_input_pts, ret->points.size());
        }

        if (do_save_global && !ret->points.empty()) {
            pcl::io::savePCDFileBinary(map_path.string(), *ret);
            RCLCPP_INFO(this->get_logger(), "Global 3D map saved to: %s", map_path.string().c_str());

            // 【核心联动】：如果配置要求生成，则直接利用内存中的 ret 点云渲染 2D！
            if (m_node_config.generate_pgm) {
                std::string base_name = map_name;
                size_t ext_pos = base_name.find(".pcd");
                if (ext_pos != std::string::npos) base_name.erase(ext_pos);

                bool pgm_success = false;
                if (m_node_config.pgm_use_body_height) {
                    pgm_success = generate2DPGMFromBodyHeight(dir_path, base_name,
                                                              m_node_config.map_resolution,
                                                              m_node_config.thre_z_min,
                                                              m_node_config.thre_z_max);
                    if (!pgm_success) {
                        RCLCPP_WARN(this->get_logger(),
                                    "Falling back to map-frame Z slicing for PGM generation.");
                    }
                }
                if (!pgm_success) {
                    generate2DPGM(ret, dir_path, base_name,
                                  m_node_config.map_resolution, m_node_config.thre_z_min, m_node_config.thre_z_max);
                }
            } else {
                // 如果关闭了自动生成，在保存完毕后再次提醒用户如何手工生成
                RCLCPP_WARN(this->get_logger(), "Automatic 2D PGM generation skipped per YAML configuration.");
                RCLCPP_INFO(this->get_logger(), "Manual generation is available via /pgo/generate_pgm service.");
            }
        }

        message = "Map export completed successfully.";
        return true;
    }

    /// @brief 保存服务回调，将请求中的路径和开关传给 performSave，再把结果写入 response->success 和 response->message（第7章、16.2）。
    void saveMapsCB(const std::shared_ptr<interface::srv::SaveMaps::Request> request, std::shared_ptr<interface::srv::SaveMaps::Response> response)
    {
        std::string msg;
        bool is_success = performSave(request->file_path, m_node_config.global_map_name, 
                                      request->save_patches, m_node_config.save_global_map, msg);
        response->success = is_success;
        response->message = msg;
    }

    // ==========================================
    // 【万能脱机调用】：离线生成 2D PGM 专属接口
    // ==========================================
    void generatePgmCB(const std::shared_ptr<interface::srv::GenerateMap::Request> request, 
                       std::shared_ptr<interface::srv::GenerateMap::Response> response)
    {
        // 1. 智能补全路径参数
        std::string pcd_path = request->pcd_path.empty() ? (m_node_config.save_dir + "/" + m_node_config.global_map_name) : request->pcd_path;
        std::string save_dir = request->save_dir.empty() ? m_node_config.save_dir : request->save_dir;
        
        std::string map_name = request->map_name;
        if (map_name.empty()) {
            map_name = m_node_config.global_map_name;
            size_t ext_pos = map_name.find(".pcd");
            if (ext_pos != std::string::npos) map_name.erase(ext_pos);
        }

        // 2. 智能回退数值参数
        // ROS 2 未传入数值时默认为 0.0。
        // 如果输入值的绝对值小于 1e-5 (即 0.0)，或者等于约定的空值 -999.0，则一律退回使用 yaml 默认值
        double res = (std::abs(request->resolution) < 1e-5) ? m_node_config.map_resolution : request->resolution;
        
        double z_min = (std::abs(request->thre_z_min) < 1e-5 || std::abs(request->thre_z_min - (-999.0)) < 1e-5) 
                        ? m_node_config.thre_z_min : request->thre_z_min;
                        
        double z_max = (std::abs(request->thre_z_max) < 1e-5 || std::abs(request->thre_z_max - (-999.0)) < 1e-5) 
                        ? m_node_config.thre_z_max : request->thre_z_max;

        RCLCPP_INFO(this->get_logger(), "Received offline 2D map request for: %s", pcd_path.c_str());
        if (m_node_config.pgm_use_body_height) {
            RCLCPP_WARN(this->get_logger(),
                        "Offline /pgo/generate_pgm receives only a fused PCD, so body-frame height cannot be reconstructed. "
                        "This service will use the PCD/map Z axis. Use /pgo/save_maps for body-height PGM generation from keyframes.");
        }

        // 3. 读取并处理点云
        CloudType::Ptr cloud(new CloudType);
        if (pcl::io::loadPCDFile<PointType>(pcd_path, *cloud) == -1) {
            response->success = false;
            response->message = "Failed to load source PCD file: " + pcd_path;
            return;
        }

        bool success = generate2DPGM(cloud, save_dir, map_name, res, z_min, z_max);
        
        response->success = success;
        response->message = success ? "2D PGM export successful." : "2D PGM export failed.";
    }

private:
    NodeConfig m_node_config;
    Config m_pgo_config;
    NodeState m_state;
    std::shared_ptr<SimplePGO> m_pgo;
    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
    
    rclcpp::Service<interface::srv::SaveMaps>::SharedPtr m_save_map_srv;
    // 【新增】：挂载动态服务
    rclcpp::Service<interface::srv::GenerateMap>::SharedPtr m_generate_pgm_srv; 
    
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    std::unique_ptr<tf2_ros::Buffer> m_tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>> m_sync;
    
    rclcpp::CallbackGroup::SharedPtr m_timer_cb_group; 
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PGONode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin(); 
    rclcpp::shutdown();
    return 0;
}
