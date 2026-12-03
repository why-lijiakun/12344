#pragma once
#include <cstdint>
#include <unordered_map>
#include <Eigen/Eigen>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <string>

using PointType = pcl::PointXYZI;
using CloudType = pcl::PointCloud<PointType>;
using PointVec = std::vector<PointType, Eigen::aligned_allocator<PointType>>;

using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;
using M3F = Eigen::Matrix3f;
using V3F = Eigen::Vector3f;
using M4F = Eigen::Matrix4f;
using V4F = Eigen::Vector4f;

struct PoseWithTime {
    V3D t;
    M3D r;
    int32_t sec;
    uint32_t nsec;
    double second;
    void setTime(int32_t sec, uint32_t nsec);
    // double second() const;
};

/// @brief 把点云指针、带时间的位姿和点云坐标系装进一个对象。syncCB 填字段，timerCB 将它交给 addKeyPose（第4章结构、第8章引用）。
struct CloudWithPose {
    CloudType::Ptr cloud;
    PoseWithTime pose;
    std::string cloud_frame;
};

/// @brief 64位整数空间哈希质心体素滤波，规避 PCL VoxelGrid 在大范围校园地图上的 INT32 索引溢出。
CloudType::Ptr voxelDownsample64(const CloudType::ConstPtr &input, double leaf_size);

/// @brief 单遍增量 64 位空间哈希体素累计表：持续累加新增变换点云，零重复全图重扫，最后一次性输出质心融合点云。
class VoxelGrid64Accumulator
{
public:
    explicit VoxelGrid64Accumulator(double leaf_size, std::size_t reserve_voxels = 0);

    void addCloud(const CloudType &cloud);
    void addTransformedCloud(const CloudType &body_cloud, const M3D &r_global, const V3D &t_global);
    std::size_t voxelCount() const { return grid_.size(); }
    CloudType::Ptr extractCloud() const;

private:
    struct SplitMix64
    {
        std::size_t operator()(std::uint64_t x) const noexcept
        {
            x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9ULL;
            x = (x ^ (x >> 27U)) * 0x94d049bb133111ebULL;
            return static_cast<std::size_t>(x ^ (x >> 31U));
        }
    };
    struct VoxelAcc
    {
        std::uint32_t count = 0;
        double sx = 0.0, sy = 0.0, sz = 0.0, si = 0.0;
    };

    double inv_leaf_ = 0.0;
    std::unordered_map<std::uint64_t, VoxelAcc, SplitMix64> grid_;
};
