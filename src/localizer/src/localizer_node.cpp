#include <queue>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <system_error>
#include <thread>
#include <limits>
#include <string>
// 【本工程的 SLAM 与导航怎样通过 TF 连接】
// 阅读顺序：syncCB 接收 LIO -> alignmentLoop 对地图配准 -> sendBroadCastTF 发布校正。
// body 是随机器人运动的坐标系；odom 是本次 LIO 建立的局部参考系；map 是已保存 PCD 的参考系。
// FAST-LIO2 用雷达和 IMU 持续估计机器人在 odom 中的位姿，配置决定它发布 odom->body。
// localizer 用 body 点云和 PCD 配准，估计同一个机器人在 map 中的位姿，再计算 map->odom。
// 因而 TF 树是 map -> odom -> body，导航查询 map->body 时 TF 会自动把两段组合起来。
//
// 【箭头与矩阵的含义】TF 树的 A->B 表示父坐标系 A、子坐标系 B。
// 记 T_A_B 为“B 在 A 中的位姿”，它把 B 坐标中的点变到 A 中：p_A = T_A_B * p_B。
// 所以 map->odom 这条 TF 存的矩阵把 odom 坐标转换到 map，不能把箭头读成点变换的方向。
// 已知 T_odom_body（FAST-LIO2）和 T_map_body（ICP），同一个 body 把两种参考系联系起来：
//   T_map_body = T_map_odom * T_odom_body
//   T_map_odom = T_map_body * inverse(T_odom_body)
// 代码中的 last_offset_r/last_offset_t 就是这个 T_map_odom 的旋转 R 和平移 t。
//
// 【为什么分成两段】odom 方便表示局部连续运动，但会随时间漂移，重启后参考原点也可能变化。
// map 把机器人放回已有地图；ICP 可以纠正漂移，因此地图位姿在更新时可能发生修正。
// 将全局修正放在 map->odom，FAST-LIO2 可继续维护自己的局部里程计，导航则组合两段取全局位姿。
// TF 树中每个子坐标系只有一个父系，body 已挂在 odom 下，localizer 负责补上其上方的 map->odom。
//
// 【只看一维平移的例子，假设两个坐标系的轴方向相同】
// FAST-LIO2 说 body 在 odom 中 x=5m；ICP 说同一时刻 body 在 map 中 x=105m。
// 则 odom 原点在 map 中 x=100m。机器人走到 odom 的 x=6m，组合后 map 的 x=106m。
// 有旋转时还要用 R 旋转坐标，下面的矩阵公式就是同时处理平移与旋转的版本。
//
// “重发 TF”与“新的 ICP 配准成功”是两件事；运动质量还要看 /localizer/quality 的新鲜证据。
// 这里按本工程 body 点云和 LIO 位姿描述同一参考点的输入约定解释，安装外参仍需实际标定。
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rmw/qos_profiles.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

// === Nav2 生命周期控制服务头文件 ===
#include <nav2_msgs/srv/manage_lifecycle_nodes.hpp>

#include "localizers/commons.h"
#include "localizers/icp_localizer.h"
#include "localizer/alignment_execution_policy.hpp"
#include "localizer/alignment_report_adapter.hpp"
#include "localizer/initial_pose_policy.h"
#include "localizer/lio_readiness.hpp"
#include "localizer/localization_quality_publisher.hpp"
#include "localizer/relocalization_request_state.hpp"
#include "localizer/startup_policy.h"
#include "interface/srv/relocalize.hpp"
#include "interface/srv/preload_map.hpp"
#include "interface/srv/is_valid.hpp"
#include "unitree_navigation_msgs/msg/localization_quality.hpp"
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

namespace
{
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr const char *kIcpInputTargetFrame = "body";

double stampSeconds(const builtin_interfaces::msg::Time & stamp)
{
    return static_cast<double>(stamp.sec) +
           static_cast<double>(stamp.nanosec) * 1e-9;
}

double steadySeconds()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string normalizeFrameId(const std::string &frame)
{
    std::string result = frame;
    while (!result.empty() && result.front() == '/')
    {
        result.erase(0, 1);
    }
    return result;
}

std::string comparablePath(const std::string &path)
{
    if (path.empty())
    {
        return "";
    }
    std::error_code error;
    const auto canonical = std::filesystem::weakly_canonical(path, error);
    if (!error)
    {
        return canonical.lexically_normal().string();
    }
    return std::filesystem::path(path).lexically_normal().string();
}

double clampUnit(double value)
{
    return std::max(-1.0, std::min(1.0, value));
}

void rotationToRPY(const M3D &rotation, double &roll, double &pitch, double &yaw)
{
    roll = std::atan2(rotation(2, 1), rotation(2, 2));
    pitch = std::asin(clampUnit(-rotation(2, 0)));
    yaw = std::atan2(rotation(1, 0), rotation(0, 0));
}

M4F makeInitialGuess(const localizer::InitialPoseRequest & pose)
{
    Eigen::AngleAxisd yaw_angle(pose.yaw, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd pitch_angle(pose.pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd roll_angle(pose.roll, Eigen::Vector3d::UnitX());
    M4F initial_guess = M4F::Identity();
    initial_guess.block<3, 3>(0, 0) =
        (yaw_angle * pitch_angle * roll_angle).toRotationMatrix().cast<float>();
    initial_guess.block<3, 1>(0, 3) = V3F(pose.x, pose.y, pose.z);
    return initial_guess;
}

const char *submapUpdateReasonName(localizer::SubmapUpdateReason reason)
{
    switch (reason)
    {
        case localizer::SubmapUpdateReason::kForced:
            return "forced";
        case localizer::SubmapUpdateReason::kDistanceThreshold:
            return "distance_threshold";
        case localizer::SubmapUpdateReason::kHardValidity:
            return "hard_validity";
        case localizer::SubmapUpdateReason::kCheckPeriodNotElapsed:
            return "check_period_not_elapsed";
        case localizer::SubmapUpdateReason::kBelowRefreshDistance:
            return "below_refresh_distance";
        case localizer::SubmapUpdateReason::kInvalidInput:
            return "invalid_input";
        case localizer::SubmapUpdateReason::kMapUnavailable:
            return "map_unavailable";
        case localizer::SubmapUpdateReason::kQueryFailed:
            return "query_failed";
        case localizer::SubmapUpdateReason::kNone:
        default:
            return "none";
    }
}

} // namespace

Eigen::Isometry3d transformToEigen(const geometry_msgs::msg::Transform &transform)
{
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation() = V3D(
        transform.translation.x,
        transform.translation.y,
        transform.translation.z);
    Eigen::Quaterniond q(
        transform.rotation.w,
        transform.rotation.x,
        transform.rotation.y,
        transform.rotation.z);
    q.normalize();
    result.linear() = q.toRotationMatrix();
    return result;
}

geometry_msgs::msg::TransformStamped identityTransform(
    const std::string &target_frame,
    const std::string &source_frame)
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = target_frame;
    transform.child_frame_id = source_frame;
    transform.transform.rotation.w = 1.0;
    return transform;
}

struct NodeConfig
{
    std::string cloud_topic = "/fastlio2/body_cloud";
    std::string odom_topic = "/fastlio2/lio_odom";
    std::string quality_topic = "/localizer/quality";
    std::string map_frame = "map";
    // 这是类内缺省值；loadParameters 会从 YAML 读取，当前 A2 local_frame 为 odom。
    // 名字 local_frame 在这里表示 LIO 的世界参考系，不能因看到缺省字符串就把它当雷达机体系。
    std::string local_frame = "lidar";
    
    bool auto_load_map = false;
    std::string map_path = ""; 
    double update_hz = 1.0;
    std::uint32_t relocalize_min_ready_inputs = 5U;
    double relocalize_input_stale_timeout_sec = 1.5;
    std::uint32_t provisional_tracking_successes = 1U;
    bool preserve_initial_pose_roll_pitch = false;
    bool require_initial_pose = false;
    bool publish_unlocalized_preview_tf = false;
};

struct InputSnapshot
{
    CloudType::ConstPtr cloud;
    // local_* 来自同组 LIO Odometry，按输入约定是 T_odom_body 的 R 和 t。
    // R 是 3x3 旋转矩阵，t 是三维平移向量，组合满足 p_odom = R * p_body + t。
    M3D local_r{M3D::Identity()};
    V3D local_t{V3D::Zero()};
    builtin_interfaces::msg::Time source_stamp;
    std::uint64_t input_sequence{0U};
};

struct NodeState
{
    std::mutex message_mutex;
    std::mutex service_mutex;

    bool message_received = false;
    bool service_received = false;
    bool localize_success = false;
    bool provisional_active = false;
    std::uint32_t provisional_successes = 0U;
    std::uint64_t current_request_id = 0U;
    std::uint64_t current_request_map_generation = 0U;
    std::string pending_map_path;
    bool pending_map_switch = false;
    builtin_interfaces::msg::Time last_message_time;
    std::uint64_t input_sequence = 0;
    CloudType::Ptr last_cloud = CloudType::Ptr(new CloudType());
    M3D last_r = M3D::Identity();
    V3D last_t = V3D::Zero();
    // 保存最近一次接受的地图校正 T_map_odom，和上面的 LIO 位姿是不同数据。
    // 初值单位旋转/零平移表示两个参考系暂时重合，能否正式发布还取决于初始化策略。
    M3D last_offset_r = M3D::Identity();         
    V3D last_offset_t = V3D::Zero();             
    M4F initial_guess = M4F::Identity();
};

class LocalizerNode : public rclcpp::Node
{
public:
    LocalizerNode() : Node("localizer_node")
    {
        RCLCPP_INFO(this->get_logger(), "Localizer Node Started. Waiting for data...");
        loadParameters();
        
        m_localizer = std::make_shared<ICPLocalizer>(m_localizer_config);

        // 初始化 Nav2 生命周期管理客户端
        m_nav_waker_client = this->create_client<nav2_msgs::srv::ManageLifecycleNodes>("/lifecycle_manager_navigation/manage_nodes");

        // 初始化 Transient Local 的全局静态地图发布器
        m_global_pcd_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "global_pcd_map", rclcpp::QoS(1).transient_local().reliable());

        m_quality_pub = this->create_publisher<unitree_navigation_msgs::msg::LocalizationQuality>(
            m_config.quality_topic, localizer::localizationQualityQos());

        if (m_config.auto_load_map) {
            if (!m_config.map_path.empty() && std::filesystem::exists(m_config.map_path)) {
                if (m_localizer->loadMap(m_config.map_path)) {
                    RCLCPP_INFO(this->get_logger(), "Global 3D map loaded successfully for ICP from: %s", m_config.map_path.c_str());
                    RCLCPP_INFO(this->get_logger(), "System Standby: Waiting for RViz '2D Pose Estimate' to initialize ICP alignment...");
                    publishGlobalPcdMap();
                } else {
                    RCLCPP_ERROR(this->get_logger(), "Failed to load the map for ICP. Please verify file integrity.");
                }
            } else {
                RCLCPP_WARN(this->get_logger(), "Map file not found! Please verify 'map_path' in YAML.");
            }
        } else {
            RCLCPP_INFO(this->get_logger(), "auto_load_map is DISABLED. Please load map manually via service call.");
        }

        rclcpp::QoS qos = rclcpp::QoS(10);
        // 输入一份 body 点云和一份 odom 系里程计，两者描述同一次扫描附近的机器人状态。
        m_cloud_sub.subscribe(this, m_config.cloud_topic, qos.get_rmw_qos_profile());
        m_odom_sub.subscribe(this, m_config.odom_topic, qos.get_rmw_qos_profile());

        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        m_tf_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        m_tf_listener = std::make_shared<tf2_ros::TransformListener>(*m_tf_buffer);

        // ApproximateTime 按接近的时间戳配对点云和里程计，随后交给 syncCB。
        // 配准出的地图位姿和用于求校正的 LIO 位姿必须对应同一份输入，时间误差会影响精度。
        m_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>(message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>(10), m_cloud_sub, m_odom_sub);
        m_sync->setAgePenalty(0.1);
        m_sync->registerCallback(std::bind(&LocalizerNode::syncCB, this, std::placeholders::_1, std::placeholders::_2));
        
        // 服务走独立 Reentrant 回调组，配合 main 里的 MultiThreadedExecutor，
        // 让 relocalize/relocalize_check 在大图 ICP 对齐阻塞时不被打断、不超时。
        m_service_group = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        m_reloc_srv = this->create_service<interface::srv::Relocalize>("relocalize", std::bind(&LocalizerNode::relocCB, this, std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, m_service_group);
        m_reloc_check_srv = this->create_service<interface::srv::IsValid>("relocalize_check", std::bind(&LocalizerNode::relocCheckCB, this, std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, m_service_group);
        m_preload_map_srv = this->create_service<interface::srv::PreloadMap>(
            "preload_map", std::bind(&LocalizerNode::preloadMapCB, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, m_service_group);

        m_initial_pose_sub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 10, std::bind(&LocalizerNode::initialPoseCB, this, std::placeholders::_1));

        rclcpp::QoS map_cloud_qos(rclcpp::KeepLast(1));
        map_cloud_qos.best_effort();
        map_cloud_qos.durability_volatile();
        m_map_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", map_cloud_qos);

        m_timer = this->create_wall_timer(10ms, std::bind(&LocalizerNode::timerCB, this));
        m_alignment_thread = std::thread(&LocalizerNode::alignmentLoop, this);
    }

    ~LocalizerNode() override
    {
        m_worker_stop.store(true);
        m_alignment_cv.notify_all();
        if (m_alignment_thread.joinable()) {
            m_alignment_thread.join();
        }
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        this->declare_parameter("map_path", "");
        std::string config_path;
        std::string map_path_override;
        this->get_parameter<std::string>("config_path", config_path);
        this->get_parameter<std::string>("map_path", map_path_override);
        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "Failed to load YAML configuration file!");
            return;
        }

        m_config.cloud_topic = config["cloud_topic"].as<std::string>();
        m_config.odom_topic = config["odom_topic"].as<std::string>();
        if (config["quality_topic"]) {
            m_config.quality_topic = config["quality_topic"].as<std::string>();
        }
        if (m_config.quality_topic.empty()) {
            RCLCPP_WARN(
                this->get_logger(),
                "quality_topic is empty; falling back to /localizer/quality");
            m_config.quality_topic = "/localizer/quality";
        }
        m_config.map_frame = config["map_frame"].as<std::string>();
        m_config.local_frame = config["local_frame"].as<std::string>();
        m_config.update_hz = config["update_hz"].as<double>();
        if (config["relocalize_min_ready_inputs"]) {
            m_config.relocalize_min_ready_inputs = static_cast<std::uint32_t>(
                std::max(1, config["relocalize_min_ready_inputs"].as<int>()));
        }
        if (config["relocalize_input_stale_timeout_sec"]) {
            m_config.relocalize_input_stale_timeout_sec = std::max(
                0.1, config["relocalize_input_stale_timeout_sec"].as<double>());
        }
        if (config["provisional_tracking_successes"]) {
            m_config.provisional_tracking_successes = static_cast<std::uint32_t>(
                std::max(1, config["provisional_tracking_successes"].as<int>()));
        }
        localizer::TrackingHealthConfig tracking_health_config;
        if (config["tracking_lost_after_failures"]) {
            tracking_health_config.lost_after_failures = static_cast<std::uint32_t>(
                std::max(1, config["tracking_lost_after_failures"].as<int>()));
        }
        if (config["tracking_recover_after_successes"]) {
            tracking_health_config.recover_after_successes = static_cast<std::uint32_t>(
                std::max(1, config["tracking_recover_after_successes"].as<int>()));
        }
        m_quality_policy.configureTracking(tracking_health_config);
        if (config["preserve_initial_pose_roll_pitch"]) {
            m_config.preserve_initial_pose_roll_pitch = config["preserve_initial_pose_roll_pitch"].as<bool>();
        }
        if (config["require_initial_pose"]) {
            m_config.require_initial_pose = config["require_initial_pose"].as<bool>();
        }
        if (config["publish_unlocalized_preview_tf"]) {
            m_config.publish_unlocalized_preview_tf = config["publish_unlocalized_preview_tf"].as<bool>();
        }
        
        if (config["auto_load_map"]) {
            m_config.auto_load_map = config["auto_load_map"].as<bool>();
        }
        if (config["map_path"]) {
            m_config.map_path = config["map_path"].as<std::string>();
        }
        if (!map_path_override.empty()) {
            m_config.map_path = map_path_override;
        }

        m_localizer_config.rough_scan_resolution = config["rough_scan_resolution"].as<double>();
        m_localizer_config.rough_map_resolution = config["rough_map_resolution"].as<double>();
        m_localizer_config.rough_max_iteration = config["rough_max_iteration"].as<int>();
        m_localizer_config.rough_score_thresh = config["rough_score_thresh"].as<double>();
        if (config["map_switch_rough_score_thresh"]) {
            const double map_switch_thresh = config["map_switch_rough_score_thresh"].as<double>();
            if (std::isfinite(map_switch_thresh) && map_switch_thresh > 0.0) {
                m_localizer_config.map_switch_rough_score_thresh = map_switch_thresh;
            } else {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Ignoring invalid map_switch_rough_score_thresh=%.3f; using rough_score_thresh for map switches.",
                    map_switch_thresh);
            }
        }

        m_localizer_config.refine_scan_resolution = config["refine_scan_resolution"].as<double>();
        m_localizer_config.refine_map_resolution = config["refine_map_resolution"].as<double>();
        m_localizer_config.refine_max_iteration = config["refine_max_iteration"].as<int>();
        m_localizer_config.refine_score_thresh = config["refine_score_thresh"].as<double>();
        if (config["map_switch_refine_score_thresh"]) {
            const double map_switch_thresh =
                config["map_switch_refine_score_thresh"].as<double>();
            if (std::isfinite(map_switch_thresh) && map_switch_thresh > 0.0) {
                m_localizer_config.map_switch_refine_score_thresh = map_switch_thresh;
            } else {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Ignoring invalid map_switch_refine_score_thresh=%.3f; using refine_score_thresh for map switches.",
                    map_switch_thresh);
            }
        }

        if (config["debug_alignment"]) {
            m_localizer_config.debug_alignment = config["debug_alignment"].as<bool>();
        }
        if (config["debug_log_candidates"]) {
            m_localizer_config.debug_log_candidates = config["debug_log_candidates"].as<bool>();
        }
        if (config["candidate_search_enabled"]) {
            m_localizer_config.candidate_search.enabled = config["candidate_search_enabled"].as<bool>();
        }
        if (config["candidate_xy_radius"]) {
            m_localizer_config.candidate_search.xy_radius = config["candidate_xy_radius"].as<double>();
        }
        if (config["candidate_xy_step"]) {
            m_localizer_config.candidate_search.xy_step = config["candidate_xy_step"].as<double>();
        }
        if (config["candidate_yaw_radius_deg"]) {
            m_localizer_config.candidate_search.yaw_radius =
                config["candidate_yaw_radius_deg"].as<double>() * kDegToRad;
        }
        if (config["candidate_yaw_step_deg"]) {
            m_localizer_config.candidate_search.yaw_step =
                config["candidate_yaw_step_deg"].as<double>() * kDegToRad;
        }
        if (config["candidate_top_k"]) {
            m_localizer_config.candidate_search.top_k = config["candidate_top_k"].as<int>();
        }
        if (config["max_final_correction_xy"]) {
            m_localizer_config.candidate_search.max_final_correction_xy =
                config["max_final_correction_xy"].as<double>();
        }
        if (config["max_final_correction_yaw_deg"]) {
            m_localizer_config.candidate_search.max_final_correction_yaw =
                config["max_final_correction_yaw_deg"].as<double>() * kDegToRad;
        }
        if (config["tracking_max_final_correction_xy"]) {
            m_localizer_config.candidate_search.tracking_max_final_correction_xy =
                config["tracking_max_final_correction_xy"].as<double>();
        }
        if (config["tracking_max_final_correction_yaw_deg"]) {
            m_localizer_config.candidate_search.tracking_max_final_correction_yaw =
                config["tracking_max_final_correction_yaw_deg"].as<double>() * kDegToRad;
        }
        if (config["submap_radius_m"]) {
            m_localizer_config.submap.radius_m = config["submap_radius_m"].as<double>();
        }
        if (config["submap_refresh_distance_m"]) {
            m_localizer_config.submap.refresh_distance_m =
                config["submap_refresh_distance_m"].as<double>();
        }
        if (config["submap_hard_validity_distance_m"]) {
            m_localizer_config.submap.hard_validity_distance_m =
                config["submap_hard_validity_distance_m"].as<double>();
        }
        if (config["submap_refresh_check_period_sec"]) {
            m_localizer_config.submap.refresh_check_period_sec =
                config["submap_refresh_check_period_sec"].as<double>();
        } else if (config["submap_max_refresh_period_sec"]) {
            m_localizer_config.submap.refresh_check_period_sec =
                config["submap_max_refresh_period_sec"].as<double>();
            RCLCPP_WARN(
                this->get_logger(),
                "submap_max_refresh_period_sec is deprecated; treating it as "
                "submap_refresh_check_period_sec without time-based forced rebuilding");
        }
        m_lio_readiness = localizer::LioReadinessTracker({
            m_config.relocalize_min_ready_inputs,
            m_config.relocalize_input_stale_timeout_sec});
    }

    void initialPoseCB(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
    {
        if (!lioReady()) {
            RCLCPP_WARN(
                this->get_logger(),
                "Ignoring initial pose because synchronized LIO input is not ready.");
            return;
        }
        float x = msg->pose.pose.position.x;
        float y = msg->pose.pose.position.y;
        std::shared_ptr<const InputSnapshot> input;
        {
            std::lock_guard<std::mutex> lock(m_alignment_mutex);
            input = m_latest_input;
        }
        if (!input) {
            return;
        }
        const float z = static_cast<float>(input->local_t.z());
        const M3D current_r = input->local_r;

        Eigen::Quaterniond q(
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z
        );

        double current_roll = 0.0;
        double current_pitch = 0.0;
        double current_yaw_unused = 0.0;
        rotationToRPY(current_r, current_roll, current_pitch, current_yaw_unused);

        double rviz_roll_unused = 0.0;
        double rviz_pitch_unused = 0.0;
        double rviz_yaw = 0.0;
        rotationToRPY(q.toRotationMatrix(), rviz_roll_unused, rviz_pitch_unused, rviz_yaw);

        localizer::InitialPoseRequest requested_pose;
        requested_pose.x = x;
        requested_pose.y = y;
        requested_pose.z = z;
        requested_pose.yaw = rviz_yaw;
        requested_pose.roll = rviz_roll_unused;
        requested_pose.pitch = rviz_pitch_unused;
        const localizer::LiveLocalPose live_pose{z, current_roll, current_pitch};
        const auto normalized_pose = localizer::normalizeInitialPose(
            requested_pose, live_pose, m_config.preserve_initial_pose_roll_pitch);
        queueRelocalization(makeInitialGuess(normalized_pose), "");

        if (m_config.preserve_initial_pose_roll_pitch)
        {
            RCLCPP_INFO(this->get_logger(), "Received 2D Pose Estimate: [X: %.2f, Y: %.2f, Yaw: %.2f deg]. Preserving current roll/pitch [%.2f, %.2f deg] for ICP alignment...",
                        x, y, rviz_yaw * kRadToDeg, current_roll * kRadToDeg, current_pitch * kRadToDeg);
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Received 2D Pose Estimate: [X: %.2f, Y: %.2f]. Initiating ICP alignment...", x, y);
        }
    }

    // 定时器负责广播当前保存的校正，真正的 ICP 计算由 alignmentLoop 工作线程完成。
    // 定时器每 10ms 唤醒不等于每 10ms 有新定位结果，TF 时间戳取最新有效输入时间。
    void timerCB()
    {
        bool message_received = false;
        M3D current_local_r;
        V3D current_local_t;
        builtin_interfaces::msg::Time current_time;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            message_received = m_state.message_received;
            current_local_r = m_state.last_r;
            current_local_t = m_state.last_t;
            current_time = m_state.last_message_time;
        }
        if (!message_received)
            return;

        tryStartNav2();

        bool localize_success = false;
        bool provisional_active = false;
        M4F preview_guess = M4F::Identity();
        {
            std::lock_guard<std::mutex> lock(m_state.service_mutex);
            localize_success = m_state.localize_success;
            provisional_active = m_state.provisional_active;
            preview_guess = m_state.initial_guess;
        }
        // 初始化策略允许时发布正式 map->odom；A2 require_initial_pose=true，先完成定位锁定。
        if (localizer::shouldPublishLocalizationTf(m_config.require_initial_pose, localize_success))
        {
            sendBroadCastTF(current_time);
        }
        else if (localizer::shouldPublishPreviewTf(
                     m_config.require_initial_pose,
                     m_config.publish_unlocalized_preview_tf,
                     localize_success))
        {
            M3D preview_map_r = M3D::Identity();
            V3D preview_map_t = V3D::Zero();
            if (provisional_active) {
                preview_map_r = preview_guess.block<3, 3>(0, 0).cast<double>();
                preview_map_t = preview_guess.block<3, 1>(0, 3).cast<double>();
            }
            sendPreviewTF(preview_map_r, preview_map_t, current_local_r, current_local_t, current_time);
        }
    }

    void alignmentLoop()
    {
        while (!m_worker_stop.load()) {
            std::unique_lock<std::mutex> lock(m_alignment_mutex);
            m_alignment_cv.wait_for(
                lock, 50ms,
                [this]() {return m_worker_stop.load() || m_alignment_notified;});
            if (m_worker_stop.load()) {
                return;
            }
            m_alignment_notified = false;
            const auto input = m_latest_input;
            lock.unlock();
            if (!input || !input->cloud || input->cloud->empty()) {
                continue;
            }

            const auto request = m_request_state.snapshot();
            bool localize_success = false;
            bool provisional_active = false;
            M4F request_guess = M4F::Identity();
            std::uint64_t state_request_id = 0U;
            std::string pending_map_path;
            bool pending_map_switch = false;
            {
                std::lock_guard<std::mutex> state_lock(m_state.service_mutex);
                localize_success = m_state.localize_success;
                provisional_active = m_state.provisional_active;
                request_guess = m_state.initial_guess;
                state_request_id = m_state.current_request_id;
                pending_map_path = m_state.pending_map_path;
                pending_map_switch = m_state.pending_map_switch;
            }
            if (request && request->request_id != state_request_id) {
                continue;
            }
            if (!request && !localize_success && !provisional_active && m_config.require_initial_pose) {
                continue;
            }

            const double now_steady = steadySeconds();
            if (!request && m_last_tracking_attempt_steady_sec > 0.0 &&
                now_steady - m_last_tracking_attempt_steady_sec < 1.0 / m_config.update_hz)
            {
                continue;
            }

            bool has_fresh_input = false;
            {
                std::lock_guard<std::mutex> quality_lock(m_quality_mutex);
                has_fresh_input = m_quality_policy.shouldAlign(input->input_sequence);
            }
            if (!has_fresh_input) {
                continue;
            }

            const bool relocalize_requested = request.has_value();
            if (relocalize_requested) {
                if (!pending_map_path.empty()) {
                    const bool map_preloaded = m_localizer->preloadMap(pending_map_path);
                    if (!m_request_state.isCurrent(request->request_id)) {
                        continue;
                    }
                    bool map_activated = map_preloaded;
                    if (map_preloaded) {
                        std::lock_guard<std::mutex> localizer_lock(m_localizer_mutex);
                        map_activated = m_localizer->activateMap(pending_map_path);
                    }
                    if (!m_request_state.isCurrent(request->request_id)) {
                        continue;
                    }
                    if (!map_activated)
                    {
                        if (m_request_state.isCurrent(request->request_id))
                        {
                            m_request_state.completeIfCurrent(request->request_id);
                            std::lock_guard<std::mutex> state_lock(m_state.service_mutex);
                            m_state.service_received = false;
                        }
                        RCLCPP_ERROR(
                            this->get_logger(),
                            "Failed to preload or activate map for request_id=%llu path=%s",
                            static_cast<unsigned long long>(request->request_id),
                            pending_map_path.c_str());
                        continue;
                    }
                    m_config.map_path = pending_map_path;
                    publishGlobalPcdMap();
                }
            }

            // initial_guess 是本次 ICP 的“body 在 map 中的位姿初猜”，是一个 4x4 齐次矩阵。
            // 重定位用请求给的初猜；连续跟踪用最近校正乘以本次 LIO 位姿来预测。
            M4F initial_guess = request_guess;
            if (!relocalize_requested) {
                M3D offset_r;
                V3D offset_t;
                {
                    std::lock_guard<std::mutex> message_lock(m_state.message_mutex);
                    offset_r = m_state.last_offset_r;
                    offset_t = m_state.last_offset_t;
                }
                // T_map_body_pred = T_map_odom_last * T_odom_body_current。
                // block<3,3>(0,0) 取左上角旋转；block<3,1>(0,3) 取最后一列平移。
                // cast<float>() 只转换数值精度类型，坐标系含义不变。
                initial_guess.block<3, 3>(0, 0) = (offset_r * input->local_r).cast<float>();
                initial_guess.block<3, 1>(0, 3) =
                    (offset_r * input->local_t + offset_t).cast<float>();
                m_last_tracking_attempt_steady_sec = now_steady;
            }

            std::optional<double> rough_score_thresh_override;
            if (relocalize_requested && pending_map_switch &&
                std::isfinite(m_localizer_config.map_switch_rough_score_thresh) &&
                m_localizer_config.map_switch_rough_score_thresh > 0.0)
            {
                rough_score_thresh_override = m_localizer_config.map_switch_rough_score_thresh;
            }
            std::optional<double> refine_score_thresh_override;
            if (relocalize_requested && pending_map_switch &&
                std::isfinite(m_localizer_config.map_switch_refine_score_thresh) &&
                m_localizer_config.map_switch_refine_score_thresh > 0.0)
            {
                refine_score_thresh_override =
                    m_localizer_config.map_switch_refine_score_thresh;
            }

            localizer::AlignmentExecution execution;
            localizer::SubmapUpdateInfo submap_update;
            const auto alignment_start = std::chrono::steady_clock::now();
            {
                std::lock_guard<std::mutex> localizer_lock(m_localizer_mutex);
                if (!m_localizer->prepareTarget(
                        initial_guess, now_steady, relocalize_requested, &submap_update))
                {
                    execution.report.reject_reason = "local submap unavailable";
                } else {
                    // source 是 body 点云，target 是 map 坐标中的 PCD 子图。
                    // 配准求“把 source 放到 target 中”的变换，因此结果就是 T_map_body。
                    m_localizer->setInput(input->cloud);
                    const auto canceled = [this, request]() {
                        return request && !m_request_state.isCurrent(request->request_id);
                    };
                    execution = localizer::executeAlignmentWithReport(
                        [this, &initial_guess, relocalize_requested, &canceled,
                         rough_score_thresh_override,
                         refine_score_thresh_override](
                            AlignmentReport * report) {
                            // initial_guess 以引用传入，成功时由 ICP 写回最终的 T_map_body。
                            // 具体写回可在 localizers/icp_localizer.cpp 的 guess = refine_transform 找到。
                            return m_localizer->alignWithReport(
                                initial_guess,
                                report,
                                relocalize_requested,
                                relocalize_requested ?
                                    localizer::FinalCorrectionMode::kRelocalize :
                                    localizer::FinalCorrectionMode::kTracking,
                                canceled,
                                rough_score_thresh_override,
                                refine_score_thresh_override);
                        });
                }
            }
            logSubmapUpdate(submap_update);
            const double alignment_duration_sec = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - alignment_start).count();

            const bool tracking_obsoleted_by_relocalization =
                !request && m_request_state.snapshot().has_value();
            if (execution.report.obsolete || tracking_obsoleted_by_relocalization ||
                (request && !m_request_state.isCurrent(request->request_id)))
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Discarding obsolete alignment result request_id=%llu mode=%s",
                    static_cast<unsigned long long>(request ? request->request_id : 0U),
                    request ? "relocalize" : "tracking");
                continue;
            }

            const rclcpp::Time report_time = this->now();
            if (m_localizer_config.debug_alignment) {
                const auto submap = m_localizer->activeSubmap();
                logAlignmentReport(
                    execution.report,
                    relocalize_requested,
                    request ? request->request_id : 0U,
                    input->input_sequence,
                    alignment_duration_sec,
                    submap.get());
            }
            const auto observation = localizer::adaptAlignmentReport(
                execution.report, execution.result, input->cloud->size());
            const auto alignment_mode = relocalize_requested ?
                localizer::AlignmentMode::kRelocalize : localizer::AlignmentMode::kTracking;
            std::optional<localizer::AlignmentQualitySnapshot> quality;
            {
                std::lock_guard<std::mutex> quality_lock(m_quality_mutex);
                quality = m_quality_policy.recordAlignment(
                    alignment_mode,
                    input->input_sequence,
                    report_time.seconds(),
                    observation);
            }
            if (quality) {
                publishLocalizationQuality(*quality, input->source_stamp, report_time);
            }

            // 只有本次配准被接受才更新校正；拒绝时继续保存旧 offset，质量报告仍记录本次失败。
            if (observation.accepted) {
                const M3D map_body_r = initial_guess.block<3, 3>(0, 0).cast<double>();
                const V3D map_body_t = initial_guess.block<3, 1>(0, 3).cast<double>();
                {
                    std::lock_guard<std::mutex> message_lock(m_state.message_mutex);
                    // 核心公式：T_map_odom = T_map_body_ICP * inverse(T_odom_body_LIO)。
                    // 对合法旋转矩阵，R 的逆等于转置 transpose()。
                    // R_map_odom = R_map_body * R_odom_body^T
                    // t_map_odom = t_map_body - R_map_odom * t_odom_body
                    // 旋转后再加平移，不能把两个坐标系的 x/y/z 简单相减。
                    m_state.last_offset_r = map_body_r * input->local_r.transpose();
                    m_state.last_offset_t =
                        -map_body_r * input->local_r.transpose() * input->local_t + map_body_t;
                }
            }

            if (relocalize_requested) {
                if (observation.accepted && request &&
                    m_request_state.completeIfCurrent(request->request_id))
                {
                    std::lock_guard<std::mutex> state_lock(m_state.service_mutex);
                    m_state.service_received = false;
                    m_state.provisional_active = true;
                    m_state.provisional_successes = 0U;
                    m_state.initial_guess = initial_guess;
                    RCLCPP_INFO(
                        this->get_logger(),
                        "ICP candidate accepted; entering provisional tracking request_id=%llu",
                        static_cast<unsigned long long>(request->request_id));
                } else if (!observation.accepted && request &&
                    m_request_state.completeIfCurrent(request->request_id))
                {
                    std::lock_guard<std::mutex> state_lock(m_state.service_mutex);
                    m_state.service_received = false;
                    m_state.provisional_active = false;
                    RCLCPP_ERROR(
                        this->get_logger(),
                        "ICP Alignment Failed after all ordered candidates.");
                }
                continue;
            }

            bool localization_locked_now = false;
            {
                std::lock_guard<std::mutex> state_lock(m_state.service_mutex);
                if (m_state.provisional_active) {
                    if (observation.accepted) {
                        ++m_state.provisional_successes;
                        if (m_state.provisional_successes >=
                            m_config.provisional_tracking_successes)
                        {
                            m_state.provisional_active = false;
                            m_state.localize_success = true;
                            localization_locked_now = true;
                        }
                    } else {
                        m_state.provisional_successes = 0U;
                    }
                }
            }
            if (localization_locked_now) {
                RCLCPP_INFO(
                    this->get_logger(),
                    "ICP provisional tracking verified. Relocalization locked.");
                scheduleNav2Startup();
            }
        }
    }

    bool lookupFrameTransform(
        const std::string &target_frame,
        const std::string &source_frame,
        geometry_msgs::msg::TransformStamped &transform)
    {
        const std::string target = normalizeFrameId(target_frame);
        const std::string source = normalizeFrameId(source_frame);
        if (target.empty() || source.empty())
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "Input frame conversion skipped because target='%s' source='%s'.",
                target.c_str(),
                source.c_str());
            return false;
        }
        if (target == source)
        {
            transform = identityTransform(target, source);
            return true;
        }
        try
        {
            transform = m_tf_buffer->lookupTransform(
                target,
                source,
                tf2::TimePointZero,
                tf2::durationFromSec(0.05));
            return true;
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "Cannot transform localizer input %s -> %s: %s",
                source.c_str(),
                target.c_str(),
                ex.what());
            return false;
        }
    }

    CloudType::Ptr transformCloud(const CloudType::Ptr &cloud, const Eigen::Isometry3d &transform)
    {
        CloudType::Ptr transformed(new CloudType);
        transformed->reserve(cloud->size());
        for (const auto &point : cloud->points)
        {
            const V3D p = transform * V3D(point.x, point.y, point.z);
            PointType out = point;
            out.x = static_cast<float>(p.x());
            out.y = static_cast<float>(p.y());
            out.z = static_cast<float>(p.z());
            transformed->points.push_back(out);
        }
        transformed->width = transformed->points.size();
        transformed->height = 1;
        transformed->is_dense = cloud->is_dense;
        return transformed;
    }

    // LIO 输入入口。Odometry 的 header.frame_id 表示位姿所在的父系，这里应为配置的 odom。
    // 当前输入约定 child 是 body，点云坐标也为 body；header 字符串与实际外参必须对应。
    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        CloudType::Ptr cloud(new CloudType);
        pcl::fromROSMsg(*cloud_msg, *cloud);
        Eigen::Quaterniond quaternion(
            odom_msg->pose.pose.orientation.w,
            odom_msg->pose.pose.orientation.x,
            odom_msg->pose.pose.orientation.y,
            odom_msg->pose.pose.orientation.z);
        const double quaternion_norm = quaternion.norm();
        const auto & position = odom_msg->pose.pose.position;
        const std::string cloud_frame = normalizeFrameId(cloud_msg->header.frame_id);
        const std::string odom_frame = normalizeFrameId(odom_msg->header.frame_id);
        const std::string expected_odom_frame = normalizeFrameId(m_config.local_frame);
        const bool input_valid = !cloud->empty() &&
            cloud_frame == kIcpInputTargetFrame &&
            odom_frame == expected_odom_frame &&
            std::isfinite(quaternion_norm) && quaternion_norm > 1e-12 &&
            std::isfinite(position.x) && std::isfinite(position.y) &&
            std::isfinite(position.z);
        if (input_valid) {
            quaternion.normalize();
        }

        std::uint64_t input_sequence = 0U;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            if (m_state.input_sequence == std::numeric_limits<std::uint64_t>::max())
            {
                RCLCPP_ERROR_THROTTLE(
                    this->get_logger(), *this->get_clock(), 3000,
                    "Localizer input sequence overflow; rejecting new input so quality freshness fails closed.");
                return;
            }

            ++m_state.input_sequence;
            input_sequence = m_state.input_sequence;
            if (input_valid) {
                m_state.last_cloud = cloud;
                m_state.last_r = quaternion.toRotationMatrix();
                m_state.last_t = V3D(position.x, position.y, position.z);
                m_state.last_message_time = cloud_msg->header.stamp;
                if (!m_state.message_received) {
                    m_state.message_received = true;
                }
            }
        }

        const double source_stamp_sec = stampSeconds(cloud_msg->header.stamp);
        const double steady_stamp_sec = steadySeconds();
        if (!input_valid) {
            std::string invalid_reason;
            const auto append_reason = [&invalid_reason](const std::string &reason) {
                if (!invalid_reason.empty()) {
                    invalid_reason += "; ";
                }
                invalid_reason += reason;
            };
            if (cloud->empty()) {
                append_reason("cloud is empty");
            }
            if (cloud_frame != kIcpInputTargetFrame) {
                append_reason(
                    "cloud frame is '" + cloud_frame + "', expected '" +
                    std::string(kIcpInputTargetFrame) + "'");
            }
            if (odom_frame != expected_odom_frame) {
                append_reason(
                    "odom frame is '" + odom_frame + "', expected '" +
                    expected_odom_frame + "'");
            }
            if (!std::isfinite(quaternion_norm) || quaternion_norm <= 1e-12) {
                append_reason("odom orientation quaternion is invalid");
            }
            if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
                !std::isfinite(position.z))
            {
                append_reason("odom position is not finite");
            }
            {
                std::lock_guard<std::mutex> readiness_lock(m_readiness_mutex);
                m_lio_readiness.observe(
                    input_sequence, source_stamp_sec, steady_stamp_sec, false, invalid_reason);
            }
            m_readiness_cv.notify_all();
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 3000,
                "Rejecting invalid localizer input: %s",
                invalid_reason.c_str());
            return;
        }

        auto snapshot = std::make_shared<InputSnapshot>();
        snapshot->cloud = cloud;
        // quaternion 是 LIO 的朝向，转为矩阵 R；position 是 LIO 的平移 t。
        // 与点云一起保存成快照，后续 ICP 使用它求出同一时刻的 map->odom。
        snapshot->local_r = quaternion.toRotationMatrix();
        snapshot->local_t = V3D(position.x, position.y, position.z);
        snapshot->source_stamp = cloud_msg->header.stamp;
        snapshot->input_sequence = input_sequence;
        {
            std::lock_guard<std::mutex> lock(m_alignment_mutex);
            m_latest_input = snapshot;
            m_alignment_notified = true;
        }
        {
            std::lock_guard<std::mutex> readiness_lock(m_readiness_mutex);
            m_lio_readiness.observe(
                input_sequence, source_stamp_sec, steady_stamp_sec, true);
        }
        m_readiness_cv.notify_all();
        m_alignment_cv.notify_one();
    }

    // TF 输出入口：这里发布的是地图对局部里程计的校正 T_map_odom。
    // 导航读取 map->body 时，TF 组合本节点校正和 FAST-LIO2 的 odom->body。
    void sendBroadCastTF(const builtin_interfaces::msg::Time &time)
    {
        M3D offset_r;
        V3D offset_t;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            offset_r = m_state.last_offset_r;
            offset_t = m_state.last_offset_t;
        }
        geometry_msgs::msg::TransformStamped transformStamped;
        // 父系 map，子系 odom；transform 中存的是 odom 原点/坐标轴在 map 中的位姿。
        transformStamped.header.frame_id = m_config.map_frame;
        transformStamped.child_frame_id = m_config.local_frame;
        transformStamped.header.stamp = time;
        Eigen::Quaterniond q(offset_r);
        transformStamped.transform.translation.x = offset_t.x();
        transformStamped.transform.translation.y = offset_t.y();
        transformStamped.transform.translation.z = offset_t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        // sendTransform 广播校正供 TF 缓存，TF 查询者可自行组合出 map->body。
        // 重复广播旧校正并不能证明 ICP 仍健康，导航还需检查 LocalizationQuality。
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    // 预览分支使用同样的求校正公式，但这里的 map 位姿可能仅是临时初猜。
    // 它用于初始化前的可视化，和 ICP 验证后的定位证据有不同含义。
    // 当前 A2 publish_unlocalized_preview_tf=false，不启用这条预览分支。
    void sendPreviewTF(const M3D &map_local_r,
                       const V3D &map_local_t,
                       const M3D &current_local_r,
                       const V3D &current_local_t,
                       builtin_interfaces::msg::Time &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = m_config.map_frame;
        transformStamped.child_frame_id = m_config.local_frame;
        transformStamped.header.stamp = time;

        M3D preview_offset_r = map_local_r * current_local_r.transpose();
        V3D preview_offset_t = -map_local_r * current_local_r.transpose() * current_local_t + map_local_t;
        Eigen::Quaterniond q(preview_offset_r);
        transformStamped.transform.translation.x = preview_offset_t.x();
        transformStamped.transform.translation.y = preview_offset_t.y();
        transformStamped.transform.translation.z = preview_offset_t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    void relocCB(const std::shared_ptr<interface::srv::Relocalize::Request> request, std::shared_ptr<interface::srv::Relocalize::Response> response)
    {
        std::string pcd_path = request->pcd_path;
        float x = request->x; float y = request->y; float z = request->z;
        float yaw = request->yaw; float roll = request->roll; float pitch = request->pitch;

        if (!std::filesystem::exists(pcd_path))
        {
            response->success = false;
            response->message = "PCD file not found.";
            return;
        }

        std::string lio_ready_reason;
        const double ready_wait_timeout_sec = relocalizeReadyWaitTimeoutSec();
        if (!waitForLioReady(ready_wait_timeout_sec, lio_ready_reason))
        {
            response->success = false;
            response->message = "LIO_NOT_READY: " + lio_ready_reason;
            RCLCPP_WARN(
                this->get_logger(),
                "Relocalization rejected after waiting %.2fs for LIO readiness: %s",
                ready_wait_timeout_sec,
                lio_ready_reason.c_str());
            return;
        }

        std::shared_ptr<const InputSnapshot> input;
        {
            std::lock_guard<std::mutex> lock(m_alignment_mutex);
            input = m_latest_input;
        }
        if (!input)
        {
            response->success = false;
            response->message = "LIO_NOT_READY: no coherent input snapshot.";
            return;
        }
        double current_roll = 0.0;
        double current_pitch = 0.0;
        double current_yaw_unused = 0.0;
        rotationToRPY(input->local_r, current_roll, current_pitch, current_yaw_unused);
        const localizer::InitialPoseRequest requested_pose{
            x, y, z, roll, pitch, yaw};
        const localizer::LiveLocalPose live_pose{
            input->local_t.z(), current_roll, current_pitch};
        const auto normalized_pose = localizer::normalizeInitialPose(
            requested_pose,
            live_pose,
            m_config.preserve_initial_pose_roll_pitch,
            request->use_z,
            request->use_roll_pitch);
        if (m_localizer_config.debug_alignment)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "[relocalize] request map=%s input=(x=%.3f y=%.3f z=%.3f roll=%.2fdeg pitch=%.2fdeg yaw=%.2fdeg) "
                "normalized=(x=%.3f y=%.3f z=%.3f roll=%.2fdeg pitch=%.2fdeg yaw=%.2fdeg)",
                pcd_path.c_str(),
                x, y, z, roll * kRadToDeg, pitch * kRadToDeg, yaw * kRadToDeg,
                normalized_pose.x, normalized_pose.y, normalized_pose.z,
                normalized_pose.roll * kRadToDeg,
                normalized_pose.pitch * kRadToDeg,
                normalized_pose.yaw * kRadToDeg);
        }
        const bool map_switch_relocalize =
            request->use_z && request->use_roll_pitch &&
            isMapSwitchRelocalization(pcd_path);
        if (map_switch_relocalize)
        {
            const double effective_rough_thresh =
                std::isfinite(m_localizer_config.map_switch_rough_score_thresh) &&
                m_localizer_config.map_switch_rough_score_thresh > 0.0 ?
                m_localizer_config.map_switch_rough_score_thresh :
                m_localizer_config.rough_score_thresh;
            const double effective_refine_thresh =
                std::isfinite(m_localizer_config.map_switch_refine_score_thresh) &&
                m_localizer_config.map_switch_refine_score_thresh > 0.0 ?
                m_localizer_config.map_switch_refine_score_thresh :
                m_localizer_config.refine_score_thresh;
            RCLCPP_INFO(
                this->get_logger(),
                "[relocalize] map switch detected; rough_score_thresh=%.3f refine_score_thresh=%.3f.",
                effective_rough_thresh,
                effective_refine_thresh);
        }
        const auto request_snapshot = queueRelocalization(
            makeInitialGuess(normalized_pose), pcd_path, map_switch_relocalize);
        response->success = true;
        if (request->use_roll_pitch)
        {
            response->message =
                "Relocalization request received; using explicit 6D map pose; request_id=" +
                std::to_string(request_snapshot.request_id);
        }
        else if (m_config.preserve_initial_pose_roll_pitch)
        {
            response->message = request->use_z ?
                "Relocalization request received; using explicit z and live LIO roll/pitch; request_id=" +
                std::to_string(request_snapshot.request_id) :
                "Relocalization request received; using live LIO z/roll/pitch; request_id=" +
                std::to_string(request_snapshot.request_id);
        }
        else
        {
            response->message = "Relocalization request received; using explicit 6D pose.";
        }
        return;
    }

    void preloadMapCB(
        const std::shared_ptr<interface::srv::PreloadMap::Request> request,
        std::shared_ptr<interface::srv::PreloadMap::Response> response)
    {
        if (request->pcd_path.empty() || !std::filesystem::exists(request->pcd_path))
        {
            response->success = false;
            response->message = "PCD file not found.";
            response->cached_map_count = 0U;
            return;
        }

        response->success = m_localizer->preloadMap(request->pcd_path);
        response->cached_map_count = static_cast<uint32_t>(m_localizer->cachedMapCount());
        response->message = response->success ? "Map preloaded." : "Failed to preload map.";
    }

    void relocCheckCB(const std::shared_ptr<interface::srv::IsValid::Request> request, std::shared_ptr<interface::srv::IsValid::Response> response)
    {
        std::lock_guard<std::mutex> lock(m_state.service_mutex);
        if (request->code == 1)
            response->valid = true;
        else
            response->valid = m_state.localize_success;
        return;
    }

    void resetQualityForRelocalization()
    {
        std::lock_guard<std::mutex> lock(m_quality_mutex);
        m_quality_policy.resetForRelocalization();
    }

    bool lioReady() const
    {
        std::lock_guard<std::mutex> lock(m_readiness_mutex);
        return m_lio_readiness.ready(steadySeconds());
    }

    double relocalizeReadyWaitTimeoutSec() const
    {
        const double estimate = m_config.relocalize_input_stale_timeout_sec *
            static_cast<double>(m_config.relocalize_min_ready_inputs);
        if (!std::isfinite(estimate) || estimate <= 0.0)
        {
            return 3.0;
        }
        return std::clamp(estimate, 3.0, 10.0);
    }

    bool waitForLioReady(double timeout_sec, std::string &reason)
    {
        const double bounded_timeout_sec = std::max(0.0, timeout_sec);
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(bounded_timeout_sec));
        bool logged_wait = false;
        std::unique_lock<std::mutex> lock(m_readiness_mutex);
        while (true)
        {
            const auto status = m_lio_readiness.status(steadySeconds());
            reason = status.reason;
            if (status.ready)
            {
                return true;
            }
            if (bounded_timeout_sec <= 0.0)
            {
                return false;
            }
            if (!logged_wait)
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Relocalization waiting up to %.2fs for LIO readiness: %s",
                    bounded_timeout_sec,
                    reason.c_str());
                logged_wait = true;
            }
            if (m_readiness_cv.wait_until(lock, deadline) == std::cv_status::timeout)
            {
                const auto timeout_status = m_lio_readiness.status(steadySeconds());
                reason = timeout_status.reason;
                return timeout_status.ready;
            }
        }
    }

    localizer::RelocalizationRequestSnapshot queueRelocalization(
        const M4F & initial_guess,
        const std::string & map_path,
        bool map_switch = false)
    {
        const std::uint64_t map_generation = m_localizer->mapGeneration();
        const auto request = m_request_state.submit(map_generation);
        {
            std::lock_guard<std::mutex> lock(m_state.service_mutex);
            m_state.initial_guess = initial_guess;
            m_state.service_received = true;
            m_state.localize_success = false;
            m_state.provisional_active = false;
            m_state.provisional_successes = 0U;
            m_state.current_request_id = request.request_id;
            m_state.current_request_map_generation = request.map_generation;
            m_state.pending_map_path = map_path;
            m_state.pending_map_switch = map_switch;
        }
        resetQualityForRelocalization();
        {
            std::lock_guard<std::mutex> lock(m_alignment_mutex);
            m_alignment_notified = true;
        }
        m_alignment_cv.notify_one();
        return request;
    }

    bool isMapSwitchRelocalization(const std::string &map_path)
    {
        if (map_path.empty())
        {
            return false;
        }
        std::string active_map_path;
        {
            std::lock_guard<std::mutex> lock(m_localizer_mutex);
            active_map_path = m_localizer->activeMapPath();
        }
        if (active_map_path.empty())
        {
            return false;
        }
        return comparablePath(active_map_path) != comparablePath(map_path);
    }

    void publishLocalizationQuality(
        const localizer::AlignmentQualitySnapshot & quality,
        const builtin_interfaces::msg::Time & input_stamp,
        const rclcpp::Time & report_time)
    {
        const auto message = localizer::buildLocalizationQualityMessage(
            quality,
            input_stamp,
            static_cast<builtin_interfaces::msg::Time>(report_time),
            m_config.map_frame);
        m_quality_pub->publish(message);
    }
    
    void publishMapCloud(const builtin_interfaces::msg::Time &time)
    {
        if (m_map_cloud_pub->get_subscription_count() < 1)
            return;
        CloudType::Ptr map_cloud;
        {
            std::lock_guard<std::mutex> lock(m_localizer_mutex);
            map_cloud = m_localizer->refineMap();
        }
        if (map_cloud->size() < 1)
            return;
        sensor_msgs::msg::PointCloud2 map_cloud_msg;
        pcl::toROSMsg(*map_cloud, map_cloud_msg);
        map_cloud_msg.header.frame_id = m_config.map_frame;
        map_cloud_msg.header.stamp = time;
        m_map_cloud_pub->publish(map_cloud_msg);
    }

    void publishGlobalPcdMap()
    {
        CloudType::Ptr map_cloud;
        std::string active_map_path;
        {
            std::lock_guard<std::mutex> lock(m_localizer_mutex);
            active_map_path = m_localizer->activeMapPath();
            map_cloud = m_localizer->refineMap();
        }
        if (active_map_path.empty() || !map_cloud || map_cloud->empty())
        {
            return;
        }
        std::lock_guard<std::mutex> publish_lock(m_global_map_publish_mutex);
        if (active_map_path == m_published_global_map_path)
        {
            return;
        }
        sensor_msgs::msg::PointCloud2 message;
        pcl::toROSMsg(*map_cloud, message);
        message.header.frame_id = m_config.map_frame;
        message.header.stamp.sec = 0;
        message.header.stamp.nanosec = 0U;
        m_global_pcd_pub->publish(message);
        m_published_global_map_path = active_map_path;
        RCLCPP_INFO(
            this->get_logger(),
            "Published active ICP map path=%s points=%zu.",
            active_map_path.c_str(), map_cloud->size());
    }

    void scheduleNav2Startup()
    {
        if (m_nav2_startup_done)
            return;

        m_nav2_startup_pending = true;
        m_nav2_startup_in_flight = false;
        m_has_nav2_startup_try = false;
        RCLCPP_INFO(this->get_logger(), "Nav2 startup scheduled. Waiting for lifecycle manager service if needed...");
    }

    void tryStartNav2()
    {
        if (!m_nav2_startup_pending || m_nav2_startup_in_flight || m_nav2_startup_done)
            return;

        rclcpp::Time now = this->now();
        if (m_has_nav2_startup_try && (now - m_last_nav2_startup_try).seconds() < 1.0)
            return;

        m_last_nav2_startup_try = now;
        m_has_nav2_startup_try = true;

        if (!m_nav_waker_client->service_is_ready())
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 3000,
                "Waiting for /lifecycle_manager_navigation/manage_nodes before waking Nav2...");
            return;
        }

        auto request = std::make_shared<nav2_msgs::srv::ManageLifecycleNodes::Request>();
        request->command = nav2_msgs::srv::ManageLifecycleNodes::Request::STARTUP;
        m_nav2_startup_in_flight = true;
        m_nav_waker_client->async_send_request(
            request,
            std::bind(&LocalizerNode::nav2StartupResponseCB, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "Nav2 STARTUP signal dispatched.");
    }

    void nav2StartupResponseCB(rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedFuture future)
    {
        m_nav2_startup_in_flight = false;
        if (future.get()->success)
        {
            m_nav2_startup_pending = false;
            m_nav2_startup_done = true;
            RCLCPP_INFO(this->get_logger(), "Nav2 lifecycle STARTUP completed.");
        }
        else
        {
            m_nav2_startup_pending = true;
            RCLCPP_WARN(this->get_logger(), "Nav2 lifecycle STARTUP failed. Will retry; check Nav2 logs if this repeats.");
        }
    }

    void logAlignmentReport(
        const AlignmentReport & report,
        bool relocalize_requested,
        std::uint64_t request_id,
        std::uint64_t input_sequence,
        double alignment_duration_sec,
        const localizer::SlidingSubmapSnapshot * submap)
    {
        const char *mode = relocalize_requested ? "relocalize" : "tracking";
        const char *result = report.accepted ? "accepted" : "rejected";
        if (report.accepted)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "[icp:%s] %s request_id=%llu input_sequence=%llu duration=%.3fs "
                "map_generation=%llu submap_id=%llu "
                "submap_center=(%.3f, %.3f, %.3f) submap_radius=%.3fm "
                "candidate_search=%s candidates=%zu points rough_in=%zu refine_in=%zu "
                "rough_map=%zu refine_map=%zu",
                mode,
                result,
                static_cast<unsigned long long>(request_id),
                static_cast<unsigned long long>(input_sequence),
                alignment_duration_sec,
                static_cast<unsigned long long>(report.map_generation),
                static_cast<unsigned long long>(report.submap_id),
                submap ? submap->center.x : 0.0,
                submap ? submap->center.y : 0.0,
                submap ? submap->center.z : 0.0,
                submap ? submap->radius_m : 0.0,
                report.candidate_search_used ? "true" : "false",
                report.candidates.size(),
                report.rough_input_points,
                report.refine_input_points,
                report.rough_map_points,
                report.refine_map_points);
        }
        else
        {
            RCLCPP_WARN(
                this->get_logger(),
                "[icp:%s] %s request_id=%llu input_sequence=%llu duration=%.3fs "
                "map_generation=%llu submap_id=%llu "
                "submap_center=(%.3f, %.3f, %.3f) submap_radius=%.3fm "
                "reason='%s' candidate_search=%s candidates=%zu points rough_in=%zu "
                "refine_in=%zu rough_map=%zu refine_map=%zu",
                mode,
                result,
                static_cast<unsigned long long>(request_id),
                static_cast<unsigned long long>(input_sequence),
                alignment_duration_sec,
                static_cast<unsigned long long>(report.map_generation),
                static_cast<unsigned long long>(report.submap_id),
                submap ? submap->center.x : 0.0,
                submap ? submap->center.y : 0.0,
                submap ? submap->center.z : 0.0,
                submap ? submap->radius_m : 0.0,
                report.reject_reason.c_str(),
                report.candidate_search_used ? "true" : "false",
                report.candidates.size(),
                report.rough_input_points,
                report.refine_input_points,
                report.rough_map_points,
                report.refine_map_points);
        }

        if (!m_localizer_config.debug_log_candidates)
            return;

        for (const auto &candidate : report.candidates)
        {
            const bool has_refine = candidate.refine_converged ||
                candidate.refine_score < std::numeric_limits<double>::infinity();
            RCLCPP_INFO(
                this->get_logger(),
                "[icp:%s:candidate] idx=%d seed=(dx=%.3f dy=%.3f dyaw=%.2fdeg) "
                "rough=(conv=%s score=%.6f pass=%s final_dx=%.3f final_dy=%.3f final_dyaw=%.2fdeg) "
                "refine=(ran=%s conv=%s score=%.6f pass=%s final_dx=%.3f final_dy=%.3f final_dyaw=%.2fdeg correction_ok=%s) reason='%s'",
                mode,
                candidate.candidate_index,
                candidate.seed_dx,
                candidate.seed_dy,
                candidate.seed_dyaw * kRadToDeg,
                candidate.rough_converged ? "true" : "false",
                candidate.rough_score,
                candidate.rough_passed ? "true" : "false",
                candidate.rough_final_dx,
                candidate.rough_final_dy,
                candidate.rough_final_dyaw * kRadToDeg,
                has_refine ? "true" : "false",
                candidate.refine_converged ? "true" : "false",
                candidate.refine_score,
                candidate.refine_passed ? "true" : "false",
                candidate.final_dx,
                candidate.final_dy,
                candidate.final_dyaw * kRadToDeg,
                candidate.final_correction_accepted ? "true" : "false",
                candidate.reject_reason.c_str());
        }
    }

    void logSubmapUpdate(const localizer::SubmapUpdateInfo & update)
    {
        if (update.action == localizer::SubmapUpdateAction::kRebuilt)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "[submap] rebuilt reason=%s previous_id=%llu active_id=%llu "
                "previous_center=(%.3f, %.3f, %.3f) new_center=(%.3f, %.3f, %.3f) "
                "distance=%.3fm since_check=%.3fs build=%.3fs rough_points=%zu refine_points=%zu",
                submapUpdateReasonName(update.reason),
                static_cast<unsigned long long>(update.previous_submap_id),
                static_cast<unsigned long long>(update.active_submap_id),
                update.previous_center.x,
                update.previous_center.y,
                update.previous_center.z,
                update.requested_center.x,
                update.requested_center.y,
                update.requested_center.z,
                update.center_distance_m,
                update.seconds_since_check,
                update.build_duration_sec,
                update.rough_points,
                update.refine_points);
        }
        else if (update.action == localizer::SubmapUpdateAction::kFallbackToPrevious)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "[submap] rebuild failed; reusing valid previous target previous_id=%llu "
                "previous_center=(%.3f, %.3f, %.3f) requested_center=(%.3f, %.3f, %.3f) "
                "distance=%.3fm since_check=%.3fs build=%.3fs",
                static_cast<unsigned long long>(update.previous_submap_id),
                update.previous_center.x,
                update.previous_center.y,
                update.previous_center.z,
                update.requested_center.x,
                update.requested_center.y,
                update.requested_center.z,
                update.center_distance_m,
                update.seconds_since_check,
                update.build_duration_sec);
        }
        else if (update.action == localizer::SubmapUpdateAction::kUnavailable)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "[submap] unavailable reason=%s previous_id=%llu requested_center=(%.3f, %.3f, %.3f) "
                "distance=%.3fm since_check=%.3fs build=%.3fs",
                submapUpdateReasonName(update.reason),
                static_cast<unsigned long long>(update.previous_submap_id),
                update.requested_center.x,
                update.requested_center.y,
                update.requested_center.z,
                update.center_distance_m,
                update.seconds_since_check,
                update.build_duration_sec);
        }
    }

private:
    NodeConfig m_config;
    NodeState m_state;
    std::mutex m_quality_mutex;
    std::mutex m_localizer_mutex;  // 串行化 loadMap/setInput/align/refineMap，允许服务线程与对齐线程并发但互不重叠访问 ICP 内部状态。
    std::mutex m_global_map_publish_mutex;
    std::string m_published_global_map_path;
    mutable std::mutex m_readiness_mutex;
    std::condition_variable m_readiness_cv;
    localizer::LioReadinessTracker m_lio_readiness;
    localizer::RelocalizationRequestState m_request_state;
    std::mutex m_alignment_mutex;
    std::condition_variable m_alignment_cv;
    std::shared_ptr<const InputSnapshot> m_latest_input;
    bool m_alignment_notified{false};
    std::atomic<bool> m_worker_stop{false};
    std::thread m_alignment_thread;
    double m_last_tracking_attempt_steady_sec{0.0};
    rclcpp::CallbackGroup::SharedPtr m_service_group;
    localizer::AlignmentQualityPolicy m_quality_policy;

    ICPConfig m_localizer_config;
    std::shared_ptr<ICPLocalizer> m_localizer;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_initial_pose_sub;
    
    rclcpp::TimerBase::SharedPtr m_timer;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>> m_sync;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    std::shared_ptr<tf2_ros::Buffer> m_tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;
    rclcpp::Service<interface::srv::Relocalize>::SharedPtr m_reloc_srv;
    rclcpp::Service<interface::srv::IsValid>::SharedPtr m_reloc_check_srv;
    rclcpp::Service<interface::srv::PreloadMap>::SharedPtr m_preload_map_srv;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_map_cloud_pub;
    rclcpp::Publisher<unitree_navigation_msgs::msg::LocalizationQuality>::SharedPtr m_quality_pub;

    bool m_nav2_startup_pending = false;
    bool m_nav2_startup_in_flight = false;
    bool m_nav2_startup_done = false;
    bool m_has_nav2_startup_try = false;
    rclcpp::Time m_last_nav2_startup_try;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_global_pcd_pub;
    rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr m_nav_waker_client;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LocalizerNode>();
    // 多线程 executor：默认互斥组串行跑 sync/timer 回调，服务回调组可并发响应。
    // 否则大图 ICP 对齐会长时间占用唯一线程，relocalize_check 等服务无法及时应答。
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
