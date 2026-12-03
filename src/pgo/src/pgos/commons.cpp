#include "commons.h"

#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace
{
struct SplitMix64
{
    std::size_t operator()(std::uint64_t x) const noexcept
    {
        x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27U)) * 0x94d049bb133111ebULL;
        return static_cast<std::size_t>(x ^ (x >> 31U));
    }
};
} // namespace

void PoseWithTime::setTime(int32_t _sec, uint32_t _nsec)
{
    sec = _sec;
    nsec = _nsec;
    second = static_cast<double>(sec) + static_cast<double>(nsec) / 1e9;
}

CloudType::Ptr voxelDownsample64(const CloudType::ConstPtr &input, double leaf_size)
{
    CloudType::Ptr out(new CloudType);
    if (!input || input->empty())
        return out;
    if (leaf_size <= 0.0)
    {
        *out = *input;
        return out;
    }

    struct VoxelAcc
    {
        std::uint32_t count = 0;
        double sx = 0.0, sy = 0.0, sz = 0.0, si = 0.0;
    };
    const double inv_leaf = 1.0 / leaf_size;
    std::unordered_map<std::uint64_t, VoxelAcc, SplitMix64> grid;
    grid.reserve(input->size() / 2 + 1);

    constexpr std::int64_t kBias = 1LL << 20; // +/- 104 km @ 0.1m
    for (const PointType &pt : input->points)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
            continue;
        const auto ix = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.x * inv_leaf)) + kBias) & 0x1FFFFFULL;
        const auto iy = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.y * inv_leaf)) + kBias) & 0x1FFFFFULL;
        const auto iz = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.z * inv_leaf)) + kBias) & 0x1FFFFFULL;
        const std::uint64_t key = (ix << 42U) | (iy << 21U) | iz;

        VoxelAcc &acc = grid[key];
        ++acc.count;
        acc.sx += pt.x;
        acc.sy += pt.y;
        acc.sz += pt.z;
        acc.si += pt.intensity;
    }

    out->points.reserve(grid.size());
    for (const auto &kv : grid)
    {
        const VoxelAcc &acc = kv.second;
        const double inv_c = 1.0 / static_cast<double>(acc.count);
        PointType p;
        p.x = static_cast<float>(acc.sx * inv_c);
        p.y = static_cast<float>(acc.sy * inv_c);
        p.z = static_cast<float>(acc.sz * inv_c);
        p.intensity = static_cast<float>(acc.si * inv_c);
        out->points.push_back(p);
    }
    out->width = static_cast<std::uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
    return out;
}

VoxelGrid64Accumulator::VoxelGrid64Accumulator(double leaf_size, std::size_t reserve_voxels)
    : inv_leaf_(leaf_size > 0.0 ? (1.0 / leaf_size) : 0.0)
{
    if (reserve_voxels > 0)
        grid_.reserve(reserve_voxels);
}

void VoxelGrid64Accumulator::addCloud(const CloudType &cloud)
{
    if (inv_leaf_ <= 0.0 || cloud.empty())
        return;
    constexpr std::int64_t kBias = 1LL << 20; // +/- 104 km @ 0.1m
    for (const PointType &pt : cloud.points)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
            continue;
        const auto ix = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.x * inv_leaf_)) + kBias) & 0x1FFFFFULL;
        const auto iy = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.y * inv_leaf_)) + kBias) & 0x1FFFFFULL;
        const auto iz = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(pt.z * inv_leaf_)) + kBias) & 0x1FFFFFULL;
        const std::uint64_t key = (ix << 42U) | (iy << 21U) | iz;

        VoxelAcc &acc = grid_[key];
        ++acc.count;
        acc.sx += pt.x;
        acc.sy += pt.y;
        acc.sz += pt.z;
        acc.si += pt.intensity;
    }
}

void VoxelGrid64Accumulator::addTransformedCloud(
    const CloudType &body_cloud, const M3D &r_global, const V3D &t_global)
{
    if (inv_leaf_ <= 0.0 || body_cloud.empty())
        return;
    constexpr std::int64_t kBias = 1LL << 20;
    const double r00 = r_global(0, 0), r01 = r_global(0, 1), r02 = r_global(0, 2);
    const double r10 = r_global(1, 0), r11 = r_global(1, 1), r12 = r_global(1, 2);
    const double r20 = r_global(2, 0), r21 = r_global(2, 1), r22 = r_global(2, 2);
    const double tx = t_global.x(), ty = t_global.y(), tz = t_global.z();

    for (const PointType &pt : body_cloud.points)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
            continue;
        const double wx = r00 * pt.x + r01 * pt.y + r02 * pt.z + tx;
        const double wy = r10 * pt.x + r11 * pt.y + r12 * pt.z + ty;
        const double wz = r20 * pt.x + r21 * pt.y + r22 * pt.z + tz;
        const auto ix = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(wx * inv_leaf_)) + kBias) & 0x1FFFFFULL;
        const auto iy = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(wy * inv_leaf_)) + kBias) & 0x1FFFFFULL;
        const auto iz = static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(wz * inv_leaf_)) + kBias) & 0x1FFFFFULL;
        const std::uint64_t key = (ix << 42U) | (iy << 21U) | iz;

        VoxelAcc &acc = grid_[key];
        ++acc.count;
        acc.sx += wx;
        acc.sy += wy;
        acc.sz += wz;
        acc.si += pt.intensity;
    }
}

CloudType::Ptr VoxelGrid64Accumulator::extractCloud() const
{
    CloudType::Ptr out(new CloudType);
    out->points.reserve(grid_.size());
    for (const auto &kv : grid_)
    {
        const VoxelAcc &acc = kv.second;
        const double inv_c = 1.0 / static_cast<double>(acc.count);
        PointType p;
        p.x = static_cast<float>(acc.sx * inv_c);
        p.y = static_cast<float>(acc.sy * inv_c);
        p.z = static_cast<float>(acc.sz * inv_c);
        p.intensity = static_cast<float>(acc.si * inv_c);
        out->points.push_back(p);
    }
    out->width = static_cast<std::uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
    return out;
}