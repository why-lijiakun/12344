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