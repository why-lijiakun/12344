#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "commons.h"

namespace fastlio2
{

struct AdaptiveVoxelConfig
{
    int target_points = 1800;
    double near_range = 6.0;
    double far_range = 18.0;
    double near_voxel = 0.15;
    double mid_voxel = 0.22;
    double far_voxel = 0.40;
    double mid_ground_z_voxel = 0.10;
};

struct SplitMix64Hash
{
    std::size_t operator()(std::uint64_t x) const noexcept
    {
        x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27U)) * 0x94d049bb133111ebULL;
        return static_cast<std::size_t>(x ^ (x >> 31U));
    }
};

class AdaptiveVoxelGrid
{
public:
    explicit AdaptiveVoxelGrid(const AdaptiveVoxelConfig &config = AdaptiveVoxelConfig{});

    void setConfig(const AdaptiveVoxelConfig &config);
    double currentScale() const { return scale_; }
    void resetScale(double scale = 1.0) { scale_ = scale; }

    /// @brief 距离三区 + 重力对齐地面各向异性哈希体素降采样，带目标点数闭环比例尺调节。
    void filter(const CloudType &input, const V3D &up_in_lidar, CloudType &output);

    /// @brief 64位防溢出均匀空间哈希体素滤波（保留最接近体素质心的原始点），适用于大范围地图或 body_cloud。
    static void downsampleUniform(const CloudType &input, double leaf_size, CloudType &output);

    static std::uint64_t packKey(std::uint64_t zone, std::int64_t ix, std::int64_t iy, std::int64_t iz);

private:
    struct BucketEntry
    {
        std::uint32_t count = 0;
        std::uint32_t first_idx = 0;
        double sum_x = 0.0;
        double sum_y = 0.0;
        double sum_z = 0.0;
    };

    AdaptiveVoxelConfig config_;
    double scale_ = 1.0;
    std::unordered_map<std::uint64_t, BucketEntry, SplitMix64Hash> buckets_;
    std::vector<std::uint64_t> point_keys_;
};

} // namespace fastlio2
