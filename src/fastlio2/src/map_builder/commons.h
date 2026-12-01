#pragma once
#include <Eigen/Eigen>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

using PointType = pcl::PointXYZINormal;
using CloudType = pcl::PointCloud<PointType>;
using PointVec = std::vector<PointType, Eigen::aligned_allocator<PointType>>;

using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;
using M3F = Eigen::Matrix3f;
using V3F = Eigen::Vector3f;
using M2D = Eigen::Matrix2d;
using V2D = Eigen::Vector2d;
using M2F = Eigen::Matrix2f;
using V2F = Eigen::Vector2f;
using M4D = Eigen::Matrix4d;
using V4D = Eigen::Vector4d;


/// @brief 类型别名模板。把 T 换成 IMUData，Vec<IMUData> 就是 std::vector<IMUData>，可用 size() 查看样本数（第14、16章）。
template <typename T>
using Vec = std::vector<T>;


/// @brief 用地图邻点拟合局部平面，通过 out 写回系数，bool 报告是否通过阈值检查。调用方先判断返回值，再读 out（第7章及8.2）。
bool esti_plane(PointVec &points, const double &thresh, V4D &out);

/// @brief 基于 3x3 协方差直接特征值分解拟合局部平面，兼具平面厚度检验与反单线共线退化门控。
bool esti_plane_pca(const PointVec &points, double max_dist_thresh, double min_planarity_ratio, V4D &out, double *out_lambda0 = nullptr);

float sq_dist(const PointType &p1, const PointType &p2);

struct Config
{
    int lidar_filter_num = 3;
    double lidar_min_range = 0.5;
    double lidar_max_range = 20.0;
    double scan_resolution = 0.15;
    double map_resolution = 0.3;

    double cube_len = 300;
    double det_range = 60;
    double move_thresh = 1.5;

    double na = 0.01;
    double ng = 0.01;
    double nba = 0.0001;
    double nbg = 0.0001;
    int imu_init_num = 20;
    int imu_init_max_num = 600;
    double imu_init_acc_std_thresh = 0.5;
    double imu_init_gyro_std_thresh = 0.08;
    int near_search_num = 5;
    int ieskf_max_iter = 5;
    bool gravity_align = true;
    bool online_gravity_estimate = true;
    bool esti_il = false;
    M3D r_il = M3D::Identity();
    V3D t_il = V3D::Zero();

    double lidar_cov_inv = 1000.0;

    // 距离+地面各向异性自适应哈希体素与 PCA 平面加权配置
    bool adaptive_voxel_enable = true;
    int target_scan_points = 1800;
    double near_range = 6.0;
    double far_range = 18.0;
    double near_voxel_size = 0.15;
    double mid_voxel_size = 0.22;
    double far_voxel_size = 0.40;
    double mid_ground_z_voxel_size = 0.10;
    bool pca_plane_enable = true;
    double plane_max_dist_thresh = 0.09;
    double plane_min_planarity = 0.03;
    bool adaptive_lidar_weight = true;
};

/// @brief 保存一次测量的加速度、角速度和时间。imuCB 在队列尾部构造它；用 imu.time 读取该次测量的时间（第4、10章）。
struct IMUData
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    V3D acc;
    V3D gyro;
    double time;
    IMUData() = default;
    IMUData(const V3D &a, const V3D &g, double &t) : acc(a), gyro(g), time(t) {}
};

struct Pose
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double offset;
    V3D acc;
    V3D gyro;
    V3D vel;
    V3D trans;
    M3D rot;
    Pose() = default;
    Pose(double t, const V3D &a, const V3D &g, const V3D &v, const V3D &p, const M3D &r) : offset(t), acc(a), gyro(g), vel(v), trans(p), rot(r) {}
};

/// @brief 一帧点云、扫描起止时间和分配给它的 IMU 样本。用 package.imus 取容器，package.cloud->points 取点数组（第4章、16.2、16.3）。
struct SyncPackage
{
    Vec<IMUData> imus;
    CloudType::Ptr cloud;
    double cloud_start_time = 0.0;
    double cloud_end_time = 0.0;
};