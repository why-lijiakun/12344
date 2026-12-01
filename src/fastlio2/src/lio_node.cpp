#include "mapping_trace.h"
#include <mutex>
#include <vector>
#include <queue>
#include <memory>
#include <array>
#include <iostream>
#include <chrono>
#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <thread>               // 新增：C++ 线程支持
#include <condition_variable>   // 新增：条件变量
#include <atomic>               // 新增：原子操作
#include <Eigen/SVD>
// #include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "utils.h"
#include "map_builder/adaptive_voxel_grid.h"
#include "map_builder/commons.h"
#include "map_builder/map_builder.h"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>

#include "fastlio2/qos_profiles.h"

using namespace std::chrono_literals;

namespace
{
template <typename T>
T yamlValue(const YAML::Node &config, const std::string &key, const T &default_value)
{
    const YAML::Node node = config[key];
    return node ? node.as<T>() : default_value;
}

std::string toLower(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

M3D projectToSO3(const M3D &rotation)
{
    Eigen::JacobiSVD<M3D> svd(rotation, Eigen::ComputeFullU | Eigen::ComputeFullV);
    M3D u = svd.matrixU();
    const M3D v = svd.matrixV();
    M3D normalized = u * v.transpose();
    if (normalized.determinant() < 0.0)
    {
        u.col(2) *= -1.0;
        normalized = u * v.transpose();
    }
    return normalized;
}

M3D rotationFromRpy(const std::array<double, 3> &rpy)
{
    const Eigen::AngleAxisd roll(rpy[0], V3D::UnitX());
    const Eigen::AngleAxisd pitch(rpy[1], V3D::UnitY());
    const Eigen::AngleAxisd yaw(rpy[2], V3D::UnitZ());
    return (yaw * pitch * roll).toRotationMatrix();
}

V3D vectorFromArray(const std::array<double, 3> &values)
{
    return V3D(values[0], values[1], values[2]);
}
} // namespace

struct NodeConfig
{
    std::string imu_topic = "/livox/imu";
    std::string lidar_topic = "/livox/lidar";
    std::string lidar_msg_type = "livox_custom";
    std::string lidar_model = "mid360";
    std::string lidar_frame = "lidar";
    std::string body_frame = "body";
    std::string world_frame = "lidar";
    double imu_acc_scale = State::gravity;
    double imu_gyro_scale = 1.0;
    int imu_queue_depth = 200;
    int lidar_queue_depth = 5;
    double visual_publish_period = 0.2;
    double visual_cloud_resolution = 0.2;
    double body_cloud_resolution = 0.0;
    double path_publish_period = 0.1;
    int path_max_size = 3000;
    bool publish_body_cloud = true;
    bool publish_world_cloud = true;
    bool publish_viz_body_cloud = true;
    bool publish_viz_world_cloud = true;
    bool publish_stamp_as_ros_time = false;
    bool publish_lidar_to_body_tf = false;
    std::array<double, 3> lidar_to_body_xyz = {0.0, 0.0, 0.0};
    std::array<double, 3> lidar_to_body_rpy = {0.0, 0.0, 0.0};
    bool print_time_cost = false;
    PointCloud2ConvertConfig pointcloud2_config;
};

struct StateData
{
    bool lidar_pushed = false;
    std::mutex imu_mutex;
    std::mutex lidar_mutex;
    double last_lidar_time = -1.0;
    double last_imu_time = -1.0;
    std::deque<IMUData> imu_buffer;
    std::deque<std::pair<double, pcl::PointCloud<pcl::PointXYZINormal>::Ptr>> lidar_buffer;
    nav_msgs::msg::Path path;
};

// --- 新增：专门用于传递给发图线程的数据结构 ---
struct PublishData 
{
    CloudType::Ptr lidar_cloud;
    M3D r_body = M3D::Identity();
    V3D t_body = V3D::Zero();
    M3D r_world = M3D::Identity();
    V3D t_world = V3D::Zero();
    builtin_interfaces::msg::Time stamp;
    bool publish_body = false;
    bool publish_world = false;
    bool publish_viz_body = false;
    bool publish_viz_world = false;
};

/// @brief ROS 2 前端节点，构造时连接订阅、定时器和发布器。public rclcpp::Node 表示公开继承，可使用父类的 create_subscription（第13章）。
class LIONode : public rclcpp::Node
{
public:
    LIONode() : Node("lio_node")
    {
        RCLCPP_INFO(this->get_logger(), "LIO Node Started (Multi-threaded Publisher Version)");
        loadParameters();

        rclcpp::QoS imu_qos(rclcpp::KeepLast(m_node_config.imu_queue_depth));
        imu_qos.best_effort();
        imu_qos.durability_volatile();
        rclcpp::QoS lidar_qos(rclcpp::KeepLast(m_node_config.lidar_queue_depth));
        lidar_qos.best_effort();
        lidar_qos.durability_volatile();
        rclcpp::QoS tracking_cloud_qos(rclcpp::KeepLast(5));
        tracking_cloud_qos.reliable();
        tracking_cloud_qos.durability_volatile();
        rclcpp::QoS viz_cloud_qos = fastlio2::makeVisualizationCloudQos();
        rclcpp::QoS status_qos(rclcpp::KeepLast(1));

        m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(m_node_config.imu_topic, imu_qos, std::bind(&LIONode::imuCB, this, std::placeholders::_1));
        if (m_node_config.lidar_msg_type == "pointcloud2")
        {
            m_pointcloud_lidar_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(m_node_config.lidar_topic, lidar_qos, std::bind(&LIONode::pointCloud2CB, this, std::placeholders::_1));
            RCLCPP_INFO(this->get_logger(), "Lidar input: sensor_msgs/msg/PointCloud2, topic: %s, model: %s", m_node_config.lidar_topic.c_str(), m_node_config.lidar_model.c_str());
        }
        else
        {
            m_livox_lidar_sub = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(m_node_config.lidar_topic, lidar_qos, std::bind(&LIONode::livoxLidarCB, this, std::placeholders::_1));
            RCLCPP_INFO(this->get_logger(), "Lidar input: livox_ros_driver2/msg/CustomMsg, topic: %s, model: %s", m_node_config.lidar_topic.c_str(), m_node_config.lidar_model.c_str());
        }

        m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", tracking_cloud_qos);
        m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", tracking_cloud_qos);
        m_viz_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("viz_body_cloud", viz_cloud_qos);
        m_viz_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("viz_world_cloud", viz_cloud_qos);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("lio_path", status_qos);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", status_qos);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        m_static_tf_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this);
        publishLidarToBodyStaticTF();

        m_state_data.path.poses.clear();
        m_state_data.path.header.frame_id = m_node_config.world_frame;

        m_kf = std::make_shared<IESKF>();
        m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);
        const auto trace_dir = declare_parameter<std::string>("diagnostics_directory", "");
        if (!trace_dir.empty())
        {
            trace_ = std::make_unique<MappingTrace>(trace_dir);
            m_builder->lidar_processor()->setDiagnostics(&trace_->measurement);
            health_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("mapping_health", 1);
        }
        m_timer = this->create_wall_timer(20ms, std::bind(&LIONode::timerCB, this));

        // --- 新增：启动后台专属的点云发布线程 ---
        m_is_running = true;
        m_pub_thread = std::thread(&LIONode::publishThreadFunc, this);
    }

    // --- 新增：析构函数，保证 ROS 2 退出时线程安全销毁 ---
    ~LIONode()
    {
        m_is_running = false;
        m_pub_cv.notify_all(); // 唤醒沉睡的线程让它下班
        if (m_pub_thread.joinable()) {
            m_pub_thread.join();
        }
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);

        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_node_config.imu_topic = config["imu_topic"].as<std::string>();
        m_node_config.lidar_topic = config["lidar_topic"].as<std::string>();
        m_node_config.lidar_msg_type = toLower(yamlValue<std::string>(config, "lidar_msg_type", m_node_config.lidar_msg_type));
        m_node_config.lidar_model = yamlValue<std::string>(config, "lidar_model", m_node_config.lidar_model);
        m_node_config.lidar_frame = config["lidar_frame"].as<std::string>();
        m_node_config.body_frame = config["body_frame"].as<std::string>();
        m_node_config.world_frame = config["world_frame"].as<std::string>();
        m_node_config.imu_acc_scale = yamlValue<double>(config, "imu_acc_scale", m_node_config.imu_acc_scale);
        m_node_config.imu_gyro_scale = yamlValue<double>(config, "imu_gyro_scale", m_node_config.imu_gyro_scale);
        m_node_config.imu_queue_depth = yamlValue<int>(config, "imu_queue_depth", m_node_config.imu_queue_depth);
        m_node_config.lidar_queue_depth = yamlValue<int>(config, "lidar_queue_depth", m_node_config.lidar_queue_depth);
        m_node_config.visual_publish_period = yamlValue<double>(config, "visual_publish_period", m_node_config.visual_publish_period);
        m_node_config.visual_cloud_resolution = yamlValue<double>(config, "visual_cloud_resolution", m_node_config.visual_cloud_resolution);
        m_node_config.body_cloud_resolution = yamlValue<double>(config, "body_cloud_resolution", m_node_config.body_cloud_resolution);
        m_node_config.path_publish_period = yamlValue<double>(config, "path_publish_period", m_node_config.path_publish_period);
        m_node_config.path_max_size = yamlValue<int>(config, "path_max_size", m_node_config.path_max_size);
        m_node_config.publish_body_cloud = yamlValue<bool>(config, "publish_body_cloud", m_node_config.publish_body_cloud);
        m_node_config.publish_world_cloud = yamlValue<bool>(config, "publish_world_cloud", m_node_config.publish_world_cloud);
        m_node_config.publish_viz_body_cloud = yamlValue<bool>(config, "publish_viz_body_cloud", m_node_config.publish_viz_body_cloud);
        m_node_config.publish_viz_world_cloud = yamlValue<bool>(config, "publish_viz_world_cloud", m_node_config.publish_viz_world_cloud);
        m_node_config.publish_stamp_as_ros_time = yamlValue<bool>(config, "publish_stamp_as_ros_time", m_node_config.publish_stamp_as_ros_time);
        m_node_config.publish_lidar_to_body_tf = yamlValue<bool>(config, "publish_lidar_to_body_tf", m_node_config.publish_lidar_to_body_tf);
        const auto lidar_to_body_xyz = config["lidar_to_body_xyz"].as<std::vector<double>>();
        if (lidar_to_body_xyz.size() != 3)
            throw std::runtime_error("lidar_to_body_xyz must contain exactly 3 values");
        m_node_config.lidar_to_body_xyz = {lidar_to_body_xyz[0], lidar_to_body_xyz[1], lidar_to_body_xyz[2]};
        const auto lidar_to_body_rpy = config["lidar_to_body_rpy"].as<std::vector<double>>();
        if (lidar_to_body_rpy.size() != 3)
            throw std::runtime_error("lidar_to_body_rpy must contain exactly 3 values");
        m_node_config.lidar_to_body_rpy = {lidar_to_body_rpy[0], lidar_to_body_rpy[1], lidar_to_body_rpy[2]};
        m_node_config.print_time_cost = config["print_time_cost"].as<bool>();

        RCLCPP_INFO(
            this->get_logger(),
            "Frame profile: lidar-to-body (world=%s, body=%s, lidar=%s)",
            m_node_config.world_frame.c_str(),
            m_node_config.body_frame.c_str(),
            m_node_config.lidar_frame.c_str());

        m_builder_config.lidar_filter_num = config["lidar_filter_num"].as<int>();
        m_builder_config.lidar_min_range = config["lidar_min_range"].as<double>();
        m_builder_config.lidar_max_range = config["lidar_max_range"].as<double>();
        m_builder_config.scan_resolution = config["scan_resolution"].as<double>();
        m_builder_config.map_resolution = config["map_resolution"].as<double>();
        m_builder_config.cube_len = config["cube_len"].as<double>();
        m_builder_config.det_range = config["det_range"].as<double>();
        m_builder_config.move_thresh = config["move_thresh"].as<double>();
        m_builder_config.na = config["na"].as<double>();
        m_builder_config.ng = config["ng"].as<double>();
        m_builder_config.nba = config["nba"].as<double>();
        m_builder_config.nbg = config["nbg"].as<double>();

        m_builder_config.imu_init_num = config["imu_init_num"].as<int>();
        m_builder_config.imu_init_max_num = yamlValue<int>(config, "imu_init_max_num", m_builder_config.imu_init_max_num);
        m_builder_config.imu_init_acc_std_thresh = yamlValue<double>(config, "imu_init_acc_std_thresh", m_builder_config.imu_init_acc_std_thresh);
        m_builder_config.imu_init_gyro_std_thresh = yamlValue<double>(config, "imu_init_gyro_std_thresh", m_builder_config.imu_init_gyro_std_thresh);
        m_builder_config.near_search_num = config["near_search_num"].as<int>();
        m_builder_config.ieskf_max_iter = config["ieskf_max_iter"].as<int>();
        m_builder_config.gravity_align = config["gravity_align"].as<bool>();
        m_builder_config.online_gravity_estimate = yamlValue<bool>(config, "online_gravity_estimate", m_builder_config.online_gravity_estimate);
        m_builder_config.esti_il = config["esti_il"].as<bool>();
        m_builder_config.adaptive_voxel_enable = yamlValue<bool>(config, "adaptive_voxel_enable", m_builder_config.adaptive_voxel_enable);
        m_builder_config.target_scan_points = yamlValue<int>(config, "target_scan_points", m_builder_config.target_scan_points);
        m_builder_config.near_range = yamlValue<double>(config, "near_range", m_builder_config.near_range);
        m_builder_config.far_range = yamlValue<double>(config, "far_range", m_builder_config.far_range);
        m_builder_config.near_voxel_size = yamlValue<double>(config, "near_voxel_size", m_builder_config.near_voxel_size);
        m_builder_config.mid_voxel_size = yamlValue<double>(config, "mid_voxel_size", m_builder_config.mid_voxel_size);
        m_builder_config.far_voxel_size = yamlValue<double>(config, "far_voxel_size", m_builder_config.far_voxel_size);
        m_builder_config.mid_ground_z_voxel_size = yamlValue<double>(config, "mid_ground_z_voxel_size", m_builder_config.mid_ground_z_voxel_size);
        m_builder_config.pca_plane_enable = yamlValue<bool>(config, "pca_plane_enable", m_builder_config.pca_plane_enable);
        m_builder_config.plane_max_dist_thresh = yamlValue<double>(config, "plane_max_dist_thresh", m_builder_config.plane_max_dist_thresh);
        m_builder_config.plane_min_planarity = yamlValue<double>(config, "plane_min_planarity", m_builder_config.plane_min_planarity);
        m_builder_config.adaptive_lidar_weight = yamlValue<bool>(config, "adaptive_lidar_weight", m_builder_config.adaptive_lidar_weight);
        std::vector<double> t_il_vec = config["t_il"].as<std::vector<double>>();
        std::vector<double> r_il_vec = config["r_il"].as<std::vector<double>>();
        m_builder_config.t_il << t_il_vec[0], t_il_vec[1], t_il_vec[2];
        m_builder_config.r_il << r_il_vec[0], r_il_vec[1], r_il_vec[2], r_il_vec[3], r_il_vec[4], r_il_vec[5], r_il_vec[6], r_il_vec[7], r_il_vec[8];
        const double r_il_orthogonality_error = (m_builder_config.r_il.transpose() * m_builder_config.r_il - M3D::Identity()).cwiseAbs().maxCoeff();
        m_builder_config.r_il = projectToSO3(m_builder_config.r_il);
        if (r_il_orthogonality_error > 1e-9)
        {
            RCLCPP_WARN(this->get_logger(), "r_il is not exactly orthonormal, projected it to SO(3). max|R^T R - I| = %.3e", r_il_orthogonality_error);
        }
        m_builder_config.lidar_cov_inv = config["lidar_cov_inv"].as<double>();

        m_node_config.pointcloud2_config.filter_num = m_builder_config.lidar_filter_num;
        m_node_config.pointcloud2_config.min_range = m_builder_config.lidar_min_range;
        m_node_config.pointcloud2_config.max_range = m_builder_config.lidar_max_range;
        m_node_config.pointcloud2_config.scan_period = yamlValue<double>(config, "scan_period", m_node_config.pointcloud2_config.scan_period);
        m_node_config.pointcloud2_config.time_field = yamlValue<std::string>(config, "pointcloud2_time_field", m_node_config.pointcloud2_config.time_field);
        m_node_config.pointcloud2_config.time_unit = yamlValue<std::string>(config, "pointcloud2_time_unit", m_node_config.pointcloud2_config.time_unit);
        m_node_config.pointcloud2_config.time_mode = yamlValue<std::string>(config, "pointcloud2_time_mode", m_node_config.pointcloud2_config.time_mode);
        m_node_config.pointcloud2_config.intensity_field = yamlValue<std::string>(config, "pointcloud2_intensity_field", m_node_config.pointcloud2_config.intensity_field);
        m_node_config.pointcloud2_config.ring_field = yamlValue<std::string>(config, "pointcloud2_ring_field", m_node_config.pointcloud2_config.ring_field);
        m_node_config.pointcloud2_config.ring_filter_min = yamlValue<int>(config, "ring_filter_min", m_node_config.pointcloud2_config.ring_filter_min);
        m_node_config.pointcloud2_config.ring_filter_max = yamlValue<int>(config, "ring_filter_max", m_node_config.pointcloud2_config.ring_filter_max);
    }

    /// @brief IMU 订阅回调。用 msg-> 读取样本并按配置缩放，持锁将其放进 imu_buffer。lock_guard 在离开作用域时解锁（第10章析构，18.7.1 并发入门）。
    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(m_state_data.imu_mutex);
        double timestamp = Utils::getSec(msg->header);
        if (timestamp < m_state_data.last_imu_time)
        {
            RCLCPP_WARN(this->get_logger(), "IMU Message is out of order");
            std::deque<IMUData>().swap(m_state_data.imu_buffer);
        }
        m_state_data.imu_buffer.emplace_back(V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z) * m_node_config.imu_acc_scale,
                                             V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z) * m_node_config.imu_gyro_scale,
                                             timestamp);
        if (trace_) trace_->imu(m_state_data.imu_buffer.back());
        m_state_data.last_imu_time = timestamp;
    }

    /// @brief A2 的 Livox 回调，先调用 Utils::livox2PCL，再将帧首时间和点云交给 pushLidarFrame。msg 是共享指针，用 -> 取消息字段（16.2）。
    void livoxLidarCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        CloudType::Ptr cloud = Utils::livox2PCL(msg, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range);
        pushLidarFrame(Utils::getSec(msg->header), cloud);
    }

    void pointCloud2CB(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        PointCloud2ConvertResult result = Utils::pointCloud2ToPCL(msg, m_node_config.pointcloud2_config);
        pushLidarFrame(result.cloud_start_time, result.cloud);
    }

    /// @brief 丢弃空云，时间回退时清空旧缓存，用 emplace_back(timestamp, cloud) 在双端队列尾部构造时间与云指针对（第16章容器）。
    void pushLidarFrame(double timestamp, CloudType::Ptr cloud)
    {
        if (!cloud || cloud->empty())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Converted lidar cloud is empty, skip this frame");
            return;
        }

        std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
        if (timestamp < m_state_data.last_lidar_time)
        {
            RCLCPP_WARN(this->get_logger(), "Lidar Message is out of order");
            std::deque<std::pair<double, pcl::PointCloud<pcl::PointXYZINormal>::Ptr>>().swap(m_state_data.lidar_buffer);
        }
        m_state_data.lidar_buffer.emplace_back(timestamp, cloud);
        m_state_data.last_lidar_time = timestamp;
    }

    /// @brief 为队首扫描配 IMU。最后 IMU 时间须到达扫描末尾；只取时间严格小于末尾的样本。返回 false 时 timerCB 等待下次触发（第5、6章，16.4 容器，18.4 排序用的 lambda）。
    bool syncPackage()
    {
        if (m_state_data.imu_buffer.empty() || m_state_data.lidar_buffer.empty())
            return false;
        if (!m_state_data.lidar_pushed)
        {
            m_package.cloud = m_state_data.lidar_buffer.front().second;
            std::sort(m_package.cloud->points.begin(), m_package.cloud->points.end(), [](PointType &p1, PointType &p2)
                      { return p1.curvature < p2.curvature; });
            m_package.cloud_start_time = m_state_data.lidar_buffer.front().first;
            m_package.cloud_end_time = m_package.cloud_start_time + m_package.cloud->points.back().curvature / 1000.0;
            m_state_data.lidar_pushed = true;
        }
        if (m_state_data.last_imu_time < m_package.cloud_end_time)
            return false;

        Vec<IMUData>().swap(m_package.imus);
        while (!m_state_data.imu_buffer.empty() && m_state_data.imu_buffer.front().time < m_package.cloud_end_time)
        {
            m_package.imus.emplace_back(m_state_data.imu_buffer.front());
            m_state_data.imu_buffer.pop_front();
        }
        m_state_data.lidar_buffer.pop_front();
        m_state_data.lidar_pushed = false;
        return true;
    }

    builtin_interfaces::msg::Time outputStamp(const double &sensor_time)
    {
        if (m_node_config.publish_stamp_as_ros_time)
            return this->now();
        return Utils::getTime(sensor_time);
    }

    void publishCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, CloudType::Ptr cloud, std::string frame_id, const builtin_interfaces::msg::Time &stamp)
    {
        if (pub->get_subscription_count() <= 0)
            return;
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud, cloud_msg);
        cloud_msg.header.frame_id = frame_id;
        cloud_msg.header.stamp = stamp;
        pub->publish(cloud_msg);
    }

    void publishOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id, std::string child_frame, const builtin_interfaces::msg::Time &stamp)
    {
        if (odom_pub->get_subscription_count() <= 0)
            return;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.header.stamp = stamp;
        odom.child_frame_id = child_frame;
        odom.pose.pose.position.x = m_kf->x().t_wi.x();
        odom.pose.pose.position.y = m_kf->x().t_wi.y();
        odom.pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        V3D vel = m_kf->x().r_wi.transpose() * m_kf->x().v;
        odom.twist.twist.linear.x = vel.x();
        odom.twist.twist.linear.y = vel.y();
        odom.twist.twist.linear.z = vel.z();
        odom_pub->publish(odom);
    }

    void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub, std::string frame_id, const builtin_interfaces::msg::Time &stamp)
    {
        if (path_pub->get_subscription_count() <= 0)
            return;
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = stamp;
        pose.pose.position.x = m_kf->x().t_wi.x();
        pose.pose.position.y = m_kf->x().t_wi.y();
        pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();
        m_state_data.path.poses.push_back(pose);
        if (m_node_config.path_max_size > 0 && m_state_data.path.poses.size() > static_cast<size_t>(m_node_config.path_max_size))
        {
            const size_t overflow = m_state_data.path.poses.size() - static_cast<size_t>(m_node_config.path_max_size);
            m_state_data.path.poses.erase(m_state_data.path.poses.begin(), m_state_data.path.poses.begin() + overflow);
        }
        m_state_data.path.header.frame_id = frame_id;
        m_state_data.path.header.stamp = stamp;
        path_pub->publish(m_state_data.path);
    }

    void broadCastTF(std::shared_ptr<tf2_ros::TransformBroadcaster> broad_caster, std::string frame_id, std::string child_frame, const builtin_interfaces::msg::Time &stamp)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = frame_id;
        transformStamped.child_frame_id = child_frame;
        transformStamped.header.stamp = stamp;
        Eigen::Quaterniond q(m_kf->x().r_wi);
        V3D t = m_kf->x().t_wi;
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        broad_caster->sendTransform(transformStamped);
    }

    void publishLidarToBodyStaticTF()
    {
        if (!m_node_config.publish_lidar_to_body_tf)
            return;

        const std::string parent_frame = m_node_config.body_frame;
        const std::string child_frame = m_node_config.lidar_frame;
        if (parent_frame == child_frame)
        {
            RCLCPP_WARN(this->get_logger(), "Static lidar-to-body TF has identical parent and child '%s'; skipped.",
                        parent_frame.c_str());
            return;
        }

        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped.header.stamp = this->now();
        transform_stamped.header.frame_id = parent_frame;
        transform_stamped.child_frame_id = child_frame;
        transform_stamped.transform.translation.x = m_node_config.lidar_to_body_xyz[0];
        transform_stamped.transform.translation.y = m_node_config.lidar_to_body_xyz[1];
        transform_stamped.transform.translation.z = m_node_config.lidar_to_body_xyz[2];

        tf2::Quaternion q;
        q.setRPY(m_node_config.lidar_to_body_rpy[0],
                 m_node_config.lidar_to_body_rpy[1],
                 m_node_config.lidar_to_body_rpy[2]);
        q.normalize();
        transform_stamped.transform.rotation.x = q.x();
        transform_stamped.transform.rotation.y = q.y();
        transform_stamped.transform.rotation.z = q.z();
        transform_stamped.transform.rotation.w = q.w();

        m_static_tf_broadcaster->sendTransform(transform_stamped);
        RCLCPP_INFO(this->get_logger(), "Published static TF %s -> %s",
                    parent_frame.c_str(), child_frame.c_str());
    }

    // --- 新增：后台发图线程的核心函数 ---
    /// @brief 后台等待点云发布任务，从队列取出数据后转换并发布所需点云。[this] 使等待条件能读取本对象的队列和退出标志（18.4、18.7.1）。
    void publishThreadFunc()
    {
        while (rclcpp::ok() && m_is_running)
        {
            PublishData data;
            {
                // 等待队列里有数据，或者 ROS 退出
                std::unique_lock<std::mutex> lock(m_pub_mutex);
                m_pub_cv.wait(lock, [this]() { return !m_pub_queue.empty() || !m_is_running; });
                
                // 如果退出信号来了，直接跳出循环
                if (!m_is_running && m_pub_queue.empty()) break; 
                if (m_pub_queue.empty()) continue; // 虚假唤醒防护

                data = m_pub_queue.front();
                m_pub_queue.pop();
            }

            if (data.publish_body)
            {
                CloudType::Ptr src_cloud = downsampleCloud(data.lidar_cloud, m_node_config.body_cloud_resolution);
                CloudType::Ptr body_cloud = LidarProcessor::transformCloud(src_cloud, data.r_body, data.t_body);
                publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_frame, data.stamp);
            }
            if (data.publish_world)
            {
                CloudType::Ptr world_cloud = LidarProcessor::transformCloud(data.lidar_cloud, data.r_world, data.t_world);
                publishCloud(m_world_cloud_pub, world_cloud, m_node_config.world_frame, data.stamp);
            }
            if (data.publish_viz_body || data.publish_viz_world)
            {
                CloudType::Ptr viz_cloud = downsampleCloud(data.lidar_cloud, m_node_config.visual_cloud_resolution);
                if (data.publish_viz_body)
                {
                    CloudType::Ptr body_cloud = LidarProcessor::transformCloud(viz_cloud, data.r_body, data.t_body);
                    publishCloud(m_viz_body_cloud_pub, body_cloud, m_node_config.body_frame, data.stamp);
                }
                if (data.publish_viz_world)
                {
                    CloudType::Ptr world_cloud = LidarProcessor::transformCloud(viz_cloud, data.r_world, data.t_world);
                    publishCloud(m_viz_world_cloud_pub, world_cloud, m_node_config.world_frame, data.stamp);
                }
            }
        }
    }

    /// @brief 同步成功才调用 m_builder->process(m_package)。进入 MAPPING 后发布里程计和 TF，并按订阅需求安排点云发布；-> 调用指针指向对象的方法（第4、10章）。
    void timerCB()
    {
        if (!syncPackage())
            return;
        const auto stage = m_builder->status();
        auto t1 = std::chrono::steady_clock::now();
        m_builder->process(m_package);
        auto t2 = std::chrono::steady_clock::now();
        if (trace_)
        {
            const double ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
            auto markers = trace_->frame(m_package, stage, m_builder->status() != IMU_INIT,
                *m_kf, m_builder_config, ms, m_state_data.lidar_buffer.size(),
                m_node_config.world_frame, outputStamp(m_package.cloud_end_time));
            health_pub_->publish(markers);
        }

        if (m_node_config.print_time_cost)
        {
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
            RCLCPP_WARN(this->get_logger(), "Time cost: %.2f ms", time_used);
        }

        if (m_builder->status() != BuilderStatus::MAPPING)
            return;

        const auto output_stamp = outputStamp(m_package.cloud_end_time);

        // 【极速发布区】：TF, Odometry 和 Path 计算量极小，直接在主线程发送，保证 Nav2 和 PGO 控制的绝对零延迟！
        broadCastTF(m_tf_broadcaster, m_node_config.world_frame, m_node_config.body_frame, output_stamp);
        publishOdometry(m_odom_pub, m_node_config.world_frame, m_node_config.body_frame, output_stamp);
        if (m_package.cloud_end_time - m_last_path_publish_time >= m_node_config.path_publish_period)
        {
            publishPath(m_path_pub, m_node_config.world_frame, output_stamp);
            m_last_path_publish_time = m_package.cloud_end_time;
        }

        const bool need_body_cloud = m_node_config.publish_body_cloud && m_body_cloud_pub->get_subscription_count() > 0;
        const bool need_world_cloud = m_node_config.publish_world_cloud && m_world_cloud_pub->get_subscription_count() > 0;
        const bool need_viz_body_cloud = m_node_config.publish_viz_body_cloud && m_viz_body_cloud_pub->get_subscription_count() > 0;
        const bool need_viz_world_cloud = m_node_config.publish_viz_world_cloud && m_viz_world_cloud_pub->get_subscription_count() > 0;
        const bool publish_viz_now = (need_viz_body_cloud || need_viz_world_cloud) &&
                                     m_package.cloud_end_time - m_last_visual_publish_time >= m_node_config.visual_publish_period;
        if (!need_body_cloud && !need_world_cloud && !publish_viz_now)
            return;

        PublishData data;
        data.lidar_cloud = m_package.cloud;
        data.r_body = rotationFromRpy(m_node_config.lidar_to_body_rpy);
        data.t_body = vectorFromArray(m_node_config.lidar_to_body_xyz);
        data.r_world = m_builder->lidar_processor()->r_wl();
        data.t_world = m_builder->lidar_processor()->t_wl();
        data.stamp = output_stamp;
        data.publish_body = need_body_cloud;
        data.publish_world = need_world_cloud;
        data.publish_viz_body = publish_viz_now && need_viz_body_cloud;
        data.publish_viz_world = publish_viz_now && need_viz_world_cloud;

        {
            std::lock_guard<std::mutex> lock(m_pub_mutex);
            while (!m_pub_queue.empty())
            {
                m_pub_queue.pop();
            }
            m_pub_queue.push(data);
        }
        if (publish_viz_now)
            m_last_visual_publish_time = m_package.cloud_end_time;
        m_pub_cv.notify_one();
    }

private:
    CloudType::Ptr downsampleCloud(CloudType::Ptr cloud, double resolution)
    {
        if (!cloud || cloud->empty() || resolution <= 0.0)
            return cloud;

        CloudType::Ptr filtered(new CloudType);
        fastlio2::AdaptiveVoxelGrid::downsampleUniform(*cloud, resolution, *filtered);
        return filtered;
    }

    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr m_livox_lidar_sub;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_pointcloud_lidar_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_viz_body_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_viz_world_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

    std::unique_ptr<MappingTrace> trace_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr health_pub_;
    rclcpp::TimerBase::SharedPtr m_timer;
    StateData m_state_data;
    SyncPackage m_package;
    NodeConfig m_node_config;
    Config m_builder_config;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<MapBuilder> m_builder;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> m_static_tf_broadcaster;
    double m_last_visual_publish_time = -1.0;
    double m_last_path_publish_time = -1.0;

    // --- 新增：后台发图线程专用的成员变量 ---
    std::thread m_pub_thread;               // 执行后台发图的工人
    std::mutex m_pub_mutex;                 // 保护队列的锁
    std::condition_variable m_pub_cv;       // 用于主线程唤醒工人的铃铛
    std::queue<PublishData> m_pub_queue;    // 堆放点云的流水线履带
    std::atomic<bool> m_is_running;         // 工人的下班标志位
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    // 使用最经典、最稳定的单线程 ROS 2 执行器，守护主算法的时序绝对安全
    rclcpp::spin(std::make_shared<LIONode>());
    rclcpp::shutdown();
    return 0;
}
