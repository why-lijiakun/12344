#include "adaptive_voxel_grid.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fastlio2
{

namespace
{
M3D makeGravityAlignedBasis(const V3D &up_in_lidar)
{
    const V3D up = (up_in_lidar.squaredNorm() > 1e-8 && up_in_lidar.allFinite())
                       ? up_in_lidar.normalized()
                       : V3D(0.0, 0.0, 1.0);
    const V3D ref = (std::abs(up.x()) < 0.9) ? V3D(1.0, 0.0, 0.0) : V3D(0.0, 1.0, 0.0);
    const V3D e1 = (ref - ref.dot(up) * up).normalized();
    const V3D e2 = up.cross(e1).normalized();
    M3D basis;
    basis.row(0) = e1.transpose();
    basis.row(1) = e2.transpose();
    basis.row(2) = up.transpose();
    return basis;
}
} // namespace

AdaptiveVoxelGrid::AdaptiveVoxelGrid(const AdaptiveVoxelConfig &config)
    : config_(config)
{
    buckets_.reserve(4096);
}

void AdaptiveVoxelGrid::setConfig(const AdaptiveVoxelConfig &config)
{
    config_ = config;
}

std::uint64_t AdaptiveVoxelGrid::packKey(
    std::uint64_t zone, std::int64_t ix, std::int64_t iy, std::int64_t iz)
{
    constexpr std::int64_t kBias = 1LL << 19; // +/- 524288 格，0.1m 下覆盖 +/- 52km 无溢出
    const std::uint64_t ux = static_cast<std::uint64_t>(ix + kBias) & 0xFFFFFULL;
    const std::uint64_t uy = static_cast<std::uint64_t>(iy + kBias) & 0xFFFFFULL;
    const std::uint64_t uz = static_cast<std::uint64_t>(iz + kBias) & 0xFFFFFULL;
    return ((zone & 0x3ULL) << 60U) | (ux << 40U) | (uy << 20U) | uz;
}

void AdaptiveVoxelGrid::filter(const CloudType &input, const V3D &up_in_lidar, CloudType &output)
{
    output.clear();
    const std::size_t n = input.points.size();
    if (n == 0)
        return;

    buckets_.clear();
    if (buckets_.bucket_count() < 4096)
        buckets_.reserve(4096);
    point_keys_.assign(n, 0ULL);

    const M3D basis = makeGravityAlignedBasis(up_in_lidar);
    const double s = std::clamp(scale_, 0.6, 2.0);
    const double near_r_sq = config_.near_range * config_.near_range;
    const double far_r_sq = config_.far_range * config_.far_range;
    constexpr double kUnderfootRsq = 3.5 * 3.5;

    const double inv_near = 1.0 / std::max(0.05, config_.near_voxel * s);
    const double inv_underfoot = 1.0 / std::max(0.08, 1.6 * config_.near_voxel * s);
    const double inv_mid = 1.0 / std::max(0.06, config_.mid_voxel * s);
    const double inv_mid_gz = 1.0 / std::max(0.04, config_.mid_ground_z_voxel * s);
    const double inv_far = 1.0 / std::max(0.10, config_.far_voxel * s);

    constexpr std::uint64_t kInvalidKey = std::numeric_limits<std::uint64_t>::max();

    for (std::size_t i = 0; i < n; ++i)
    {
        const PointType &pt = input.points[i];
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
        {
            point_keys_[i] = kInvalidKey;
            continue;
        }
        const V3D p(pt.x, pt.y, pt.z);
        const double r_sq = p.squaredNorm();
        const V3D g_coord = basis * p; // (u1, u2, h_rel)
        const double h_rel = g_coord.z();
        const bool is_ground_band = (h_rel >= -1.85 && h_rel <= -0.15);

        std::uint64_t zone = 0;
        double inv_xy = inv_mid;
        double inv_z = inv_mid;
        if (r_sq < near_r_sq)
        {
            if (r_sq < kUnderfootRsq && is_ground_band)
            {
                zone = 0;
                inv_xy = inv_underfoot;
                inv_z = inv_underfoot;
            }
            else
            {
                zone = 0;
                inv_xy = inv_near;
                inv_z = inv_near;
            }
        }
        else if (r_sq < far_r_sq)
        {
            if (is_ground_band)
            {
                // 中场掠射地面黄金约束带：重力方向细切片，保留稀疏地面扫描环
                zone = 1;
                inv_xy = inv_mid;
                inv_z = inv_mid_gz;
            }
            else
            {
                zone = 2;
                inv_xy = inv_mid;
                inv_z = inv_mid;
            }
        }
        else
        {
            zone = 3;
            inv_xy = inv_far;
            inv_z = inv_far;
        }

        const auto ix = static_cast<std::int64_t>(std::floor(g_coord.x() * inv_xy));
        const auto iy = static_cast<std::int64_t>(std::floor(g_coord.y() * inv_xy));
        const auto iz = static_cast<std::int64_t>(std::floor(g_coord.z() * inv_z));
        const std::uint64_t key = packKey(zone, ix, iy, iz);
        point_keys_[i] = key;

        BucketEntry &entry = buckets_[key];
        if (entry.count == 0)
            entry.first_idx = static_cast<std::uint32_t>(i);
        ++entry.count;
        entry.sum_x += pt.x;
        entry.sum_y += pt.y;
        entry.sum_z += pt.z;
    }

    if (buckets_.empty())
        return;

    // 第二遍：每个哈希体素选取最靠近体素质心的真实采样点（精确保留去畸变曲率时间与强度）
    struct BestSelection
    {
        std::uint32_t idx = 0;
        float dist_sq = std::numeric_limits<float>::max();
    };
    std::unordered_map<std::uint64_t, BestSelection, SplitMix64Hash> best;
    best.reserve(buckets_.size());

    for (std::size_t i = 0; i < n; ++i)
    {
        const std::uint64_t key = point_keys_[i];
        if (key == kInvalidKey)
            continue;
        const auto bucket_it = buckets_.find(key);
        if (bucket_it == buckets_.end())
            continue;
        const BucketEntry &b = bucket_it->second;
        const double inv_c = 1.0 / static_cast<double>(b.count);
        const float dx = static_cast<float>(input.points[i].x - b.sum_x * inv_c);
        const float dy = static_cast<float>(input.points[i].y - b.sum_y * inv_c);
        const float dz = static_cast<float>(input.points[i].z - b.sum_z * inv_c);
        const float d2 = dx * dx + dy * dy + dz * dz;

        auto [it, inserted] = best.emplace(key, BestSelection{static_cast<std::uint32_t>(i), d2});
        if (!inserted && d2 < it->second.dist_sq)
        {
            it->second.idx = static_cast<std::uint32_t>(i);
            it->second.dist_sq = d2;
        }
    }

    std::vector<std::uint32_t> selected_indices;
    selected_indices.reserve(best.size());
    for (const auto &kv : best)
    {
        selected_indices.push_back(kv.second.idx);
    }
    std::sort(selected_indices.begin(), selected_indices.end());

    output.points.reserve(selected_indices.size());
    for (std::uint32_t idx : selected_indices)
    {
        output.points.push_back(input.points[idx]);
    }
    output.width = static_cast<std::uint32_t>(output.points.size());
    output.height = 1;
    output.is_dense = true;

    // 闭环点数控制器：平滑调节下一帧体素缩放因子，兼顾窄道与开阔广场
    if (config_.target_points > 100 && !output.points.empty())
    {
        const double ratio = static_cast<double>(output.points.size()) /
                             static_cast<double>(config_.target_points);
        const double factor = std::clamp(std::pow(ratio, 0.25), 0.85, 1.18);
        scale_ = std::clamp(scale_ * factor, 0.6, 2.0);
    }
}

void AdaptiveVoxelGrid::downsampleUniform(
    const CloudType &input, double leaf_size, CloudType &output)
{
    if (leaf_size <= 0.0 || input.empty())
    {
        output = input;
        return;
    }

    struct Acc
    {
        std::uint32_t count = 0;
        double sx = 0.0, sy = 0.0, sz = 0.0, si = 0.0;
        float curvature = 0.0f;
    };
    const double inv_leaf = 1.0 / leaf_size;
    std::unordered_map<std::uint64_t, Acc, SplitMix64Hash> map;
    map.reserve(input.size() / 2 + 1);

    constexpr std::int64_t kBias = 1LL << 20; // +/- 1,048,576 格，0.1m 下覆盖 +/- 104km
    for (const PointType &pt : input.points)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
            continue;
        const auto ix = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.x * inv_leaf)) + kBias) & 0x1FFFFFULL;
        const auto iy = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.y * inv_leaf)) + kBias) & 0x1FFFFFULL;
        const auto iz = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.z * inv_leaf)) + kBias) & 0x1FFFFFULL;
        const std::uint64_t key = (ix << 42U) | (iy << 21U) | iz;

        Acc &a = map[key];
        if (a.count == 0)
            a.curvature = pt.curvature;
        ++a.count;
        a.sx += pt.x;
        a.sy += pt.y;
        a.sz += pt.z;
        a.si += pt.intensity;
    }

    CloudType filtered;
    filtered.points.reserve(map.size());
    for (const auto &kv : map)
    {
        const Acc &a = kv.second;
        const double inv_c = 1.0 / static_cast<double>(a.count);
        PointType p;
        p.x = static_cast<float>(a.sx * inv_c);
        p.y = static_cast<float>(a.sy * inv_c);
        p.z = static_cast<float>(a.sz * inv_c);
        p.intensity = static_cast<float>(a.si * inv_c);
        p.curvature = a.curvature;
        filtered.points.push_back(p);
    }
    filtered.width = static_cast<std::uint32_t>(filtered.points.size());
    filtered.height = 1;
    filtered.is_dense = true;
    output.swap(filtered);
}

} // namespace fastlio2
