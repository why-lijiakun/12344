#include "ndt_map_code_descriptor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include <Eigen/Eigenvalues>

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct VoxelKey
{
    int x = 0;
    int y = 0;
    int z = 0;

    bool operator==(const VoxelKey &other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelKeyHash
{
    size_t operator()(const VoxelKey &key) const
    {
        size_t seed = std::hash<int>{}(key.x);
        seed ^= std::hash<int>{}(key.y) + 0x9e3779b9U +
                (seed << 6U) + (seed >> 2U);
        seed ^= std::hash<int>{}(key.z) + 0x9e3779b9U +
                (seed << 6U) + (seed >> 2U);
        return seed;
    }
};

struct VoxelStats
{
    size_t count = 0;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sum_outer = Eigen::Matrix3d::Zero();
};

int voxelIndex(double value, double resolution)
{
    return static_cast<int>(std::floor(value / resolution));
}

float wrapYaw(float yaw)
{
    constexpr float pi = static_cast<float>(kPi);
    while (yaw > pi)
        yaw -= 2.0F * pi;
    while (yaw < -pi)
        yaw += 2.0F * pi;
    return yaw;
}

void normalizeL2(std::vector<float> *values)
{
    if (!values)
        return;
    double squared_norm = 0.0;
    for (float value : *values)
        squared_norm += static_cast<double>(value) * value;
    if (squared_norm <= 1e-12)
        return;
    const float inverse_norm =
        static_cast<float>(1.0 / std::sqrt(squared_norm));
    for (float &value : *values)
        value *= inverse_norm;
}
} // namespace

NdtMapCodeDescriptor::NdtMapCodeDescriptor()
    : NdtMapCodeDescriptor(Config{})
{
}

NdtMapCodeDescriptor::NdtMapCodeDescriptor(const Config &config)
    : config_(config)
{
    if (!std::isfinite(config_.max_radius) || config_.max_radius <= 0.0 ||
        !std::isfinite(config_.voxel_resolution) ||
        config_.voxel_resolution <= 0.0 || config_.sector_count < 8 ||
        config_.minimum_points_per_cell < 3 ||
        config_.geometric_class_count != 8 ||
        config_.coarse_candidate_pool == 0)
    {
        throw std::invalid_argument("invalid NDT-Map-Code configuration");
    }
}

NdtMapCodeDescriptor::Descriptor NdtMapCodeDescriptor::makeDescriptor(
    const CloudType::Ptr &cloud) const
{
    std::shared_ptr<Data> descriptor = std::make_shared<Data>();
    descriptor->radial_bins = static_cast<size_t>(
        std::ceil(config_.max_radius / config_.voxel_resolution));
    descriptor->sector_count = config_.sector_count;
    const size_t descriptor_size =
        descriptor->radial_bins * descriptor->sector_count;
    descriptor->geometry.assign(descriptor_size, 0.0F);
    descriptor->entropy.assign(descriptor_size, 0.0F);
    descriptor->sector_key.assign(descriptor->sector_count * 2U, 0.0F);
    descriptor->geometric_key.assign(config_.geometric_class_count, 0.0F);
    if (!cloud || cloud->empty())
        return descriptor;

    std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> voxels;
    voxels.reserve(cloud->size() / config_.minimum_points_per_cell + 1U);
    for (const PointType &point : cloud->points)
    {
        const Eigen::Vector3d value(point.x, point.y, point.z);
        if (!value.allFinite() || value.head<2>().norm() > config_.max_radius)
            continue;
        const VoxelKey key{
            voxelIndex(value.x(), config_.voxel_resolution),
            voxelIndex(value.y(), config_.voxel_resolution),
            voxelIndex(value.z(), config_.voxel_resolution)};
        VoxelStats &stats = voxels[key];
        ++stats.count;
        stats.sum += value;
        stats.sum_outer += value * value.transpose();
    }

    std::vector<std::array<size_t, 8>> shape_votes(descriptor_size);
    std::vector<size_t> bin_counts(descriptor_size, 0U);
    for (const auto &entry : voxels)
    {
        const VoxelStats &stats = entry.second;
        if (stats.count < config_.minimum_points_per_cell)
            continue;
        const Eigen::Vector3d mean =
            stats.sum / static_cast<double>(stats.count);
        const Eigen::Matrix3d covariance =
            stats.sum_outer / static_cast<double>(stats.count) -
            mean * mean.transpose();
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
        if (solver.info() != Eigen::Success ||
            !solver.eigenvalues().allFinite())
        {
            continue;
        }
        const Eigen::Vector3d ascending = solver.eigenvalues();
        const double e1 = std::max(ascending.z(), 1e-9);
        const double e2 = std::max(ascending.y(), 1e-9);
        const double e3 = std::max(ascending.x(), 1e-9);
        const double g = std::clamp(e1 * e3 / (e2 * e2), 1e-4, 1e4);
        const double normalized_log_g = (std::log10(g) + 4.0) / 8.0;
        const size_t shape_class = std::min(
            config_.geometric_class_count - 1U,
            static_cast<size_t>(std::max(
                0.0, std::floor(normalized_log_g *
                                static_cast<double>(config_.geometric_class_count)))));

        const double radius = mean.head<2>().norm();
        if (radius >= config_.max_radius)
            continue;
        double angle = std::atan2(mean.y(), mean.x());
        if (angle < 0.0)
            angle += 2.0 * kPi;
        const size_t radial = std::min(
            descriptor->radial_bins - 1U,
            static_cast<size_t>(radius / config_.voxel_resolution));
        const size_t sector = std::min(
            descriptor->sector_count - 1U,
            static_cast<size_t>(angle / (2.0 * kPi) *
                                static_cast<double>(descriptor->sector_count)));
        const size_t bin = radial * descriptor->sector_count + sector;
        const double height_layer =
            std::max(0.0, std::floor(mean.z() / config_.voxel_resolution) + 4.0);
        const float height_weight =
            static_cast<float>(std::min(12.0, height_layer + 1.0));
        const double determinant = std::max(covariance.determinant(), 1e-18);
        const float entropy = static_cast<float>(
            std::max(0.0, 0.5 * std::log(determinant) + 24.0));

        if (shape_class < shape_votes[bin].size())
            ++shape_votes[bin][shape_class];
        descriptor->entropy[bin] += height_weight * entropy;
        ++bin_counts[bin];
        descriptor->geometric_key[shape_class] += 1.0F;
        ++descriptor->cell_count;
    }

    for (size_t bin = 0; bin < descriptor_size; ++bin)
    {
        if (bin_counts[bin] == 0)
            continue;
        const auto &votes = shape_votes[bin];
        const size_t shape_class = static_cast<size_t>(
            std::distance(votes.begin(),
                          std::max_element(votes.begin(), votes.end())));
        descriptor->geometry[bin] = static_cast<float>(shape_class + 1U);
        descriptor->entropy[bin] /= static_cast<float>(bin_counts[bin]);
        const size_t sector = bin % descriptor->sector_count;
        descriptor->sector_key[sector] += descriptor->geometry[bin];
        descriptor->sector_key[descriptor->sector_count + sector] +=
            descriptor->entropy[bin];
    }
    normalizeL2(&descriptor->geometry);
    normalizeL2(&descriptor->entropy);
    normalizeL2(&descriptor->sector_key);
    normalizeL2(&descriptor->geometric_key);
    return descriptor;
}

void NdtMapCodeDescriptor::addDescriptor(
    size_t frame_id, const Descriptor &descriptor)
{
    descriptors_[frame_id] = descriptor;
}

float NdtMapCodeDescriptor::normalizedCorrelationDistance(
    const std::vector<float> &left, const std::vector<float> &right)
{
    if (left.size() != right.size() || left.empty())
        return std::numeric_limits<float>::infinity();
    const double left_mean = std::accumulate(left.begin(), left.end(), 0.0) /
                             static_cast<double>(left.size());
    const double right_mean = std::accumulate(right.begin(), right.end(), 0.0) /
                              static_cast<double>(right.size());
    double numerator = 0.0;
    double left_norm = 0.0;
    double right_norm = 0.0;
    for (size_t index = 0; index < left.size(); ++index)
    {
        const double lhs = static_cast<double>(left[index]) - left_mean;
        const double rhs = static_cast<double>(right[index]) - right_mean;
        numerator += lhs * rhs;
        left_norm += lhs * lhs;
        right_norm += rhs * rhs;
    }
    if (left_norm <= 1e-12 || right_norm <= 1e-12)
        return 2.0F;
    const double correlation = std::clamp(
        numerator / std::sqrt(left_norm * right_norm), -1.0, 1.0);
    return static_cast<float>(1.0 - correlation);
}

float NdtMapCodeDescriptor::geometricKeyDistance(
    const std::vector<float> &left, const std::vector<float> &right)
{
    if (left.size() != right.size() || left.empty())
        return std::numeric_limits<float>::infinity();
    double squared_distance = 0.0;
    for (size_t index = 0; index < left.size(); ++index)
    {
        const double delta = static_cast<double>(left[index]) - right[index];
        squared_distance += delta * delta;
    }
    return static_cast<float>(std::sqrt(squared_distance));
}

NdtMapCodeDescriptor::DescriptorDistance
NdtMapCodeDescriptor::compareDescriptors(
    const Data &query, const Data &target) const
{
    DescriptorDistance best;
    if (query.empty() || target.empty() ||
        query.radial_bins != target.radial_bins ||
        query.sector_count != target.sector_count)
    {
        return best;
    }

    const size_t sectors = query.sector_count;
    std::vector<std::pair<float, int>> sector_shifts;
    sector_shifts.reserve(sectors);
    std::vector<float> shifted_sector_key(query.sector_key.size(), 0.0F);
    for (size_t shift = 0; shift < sectors; ++shift)
    {
        for (size_t channel = 0; channel < 2; ++channel)
        {
            for (size_t sector = 0; sector < sectors; ++sector)
            {
                shifted_sector_key[channel * sectors + sector] =
                    query.sector_key[channel * sectors +
                                     (sector + shift) % sectors];
            }
        }
        sector_shifts.emplace_back(
            normalizedCorrelationDistance(shifted_sector_key,
                                          target.sector_key),
            static_cast<int>(shift));
    }
    std::sort(sector_shifts.begin(), sector_shifts.end());

    const size_t shifts_to_check = std::min<size_t>(5U, sector_shifts.size());
    std::vector<float> shifted_geometry(query.geometry.size(), 0.0F);
    std::vector<float> shifted_entropy(query.entropy.size(), 0.0F);
    for (size_t rank = 0; rank < shifts_to_check; ++rank)
    {
        const int shift = sector_shifts[rank].second;
        for (size_t radial = 0; radial < query.radial_bins; ++radial)
        {
            for (size_t sector = 0; sector < sectors; ++sector)
            {
                const size_t output = radial * sectors + sector;
                const size_t input = radial * sectors +
                    (sector + static_cast<size_t>(shift)) % sectors;
                shifted_geometry[output] = query.geometry[input];
                shifted_entropy[output] = query.entropy[input];
            }
        }
        const float geometry_distance = normalizedCorrelationDistance(
            shifted_geometry, target.geometry);
        const float entropy_distance = normalizedCorrelationDistance(
            shifted_entropy, target.entropy);
        const float distance = 0.6F * geometry_distance +
                               0.4F * entropy_distance;
        if (distance < best.distance)
        {
            best.distance = distance;
            best.shift = shift;
        }
    }
    return best;
}

std::vector<NdtMapCodeDescriptor::Match>
NdtMapCodeDescriptor::detectCandidates(
    const Descriptor &query,
    const std::vector<size_t> &eligible_ids,
    float distance_threshold,
    size_t max_candidates,
    SearchDiagnostics *diagnostics) const
{
    std::vector<Match> results;
    if (diagnostics)
        *diagnostics = SearchDiagnostics{};
    if (!query || query->empty() || eligible_ids.empty() ||
        max_candidates == 0 || !std::isfinite(distance_threshold))
    {
        return results;
    }

    struct CoarseCandidate
    {
        size_t id = 0;
        float key_distance = std::numeric_limits<float>::infinity();
        Descriptor descriptor;
    };
    std::vector<CoarseCandidate> coarse;
    coarse.reserve(eligible_ids.size());
    for (size_t id : eligible_ids)
    {
        const auto it = descriptors_.find(id);
        if (it == descriptors_.end() || !it->second || it->second->empty())
            continue;
        coarse.push_back({id,
                          geometricKeyDistance(query->geometric_key,
                                               it->second->geometric_key),
                          it->second});
    }
    std::sort(coarse.begin(), coarse.end(), [](const auto &left, const auto &right) {
        if (left.key_distance != right.key_distance)
            return left.key_distance < right.key_distance;
        return left.id < right.id;
    });
    if (diagnostics)
        diagnostics->indexed_entries = coarse.size();
    const size_t pool_size = std::min(
        coarse.size(), std::max(config_.coarse_candidate_pool,
                                max_candidates * 16U));
    coarse.resize(pool_size);
    if (diagnostics)
        diagnostics->compared_entries = pool_size;

    for (size_t rank = 0; rank < coarse.size(); ++rank)
    {
        const CoarseCandidate &candidate = coarse[rank];
        const DescriptorDistance comparison = compareDescriptors(
            *query, *candidate.descriptor);
        if (diagnostics && std::isfinite(comparison.distance) &&
            (!diagnostics->has_raw_best ||
             comparison.distance < diagnostics->raw_best_distance))
        {
            diagnostics->has_raw_best = true;
            diagnostics->raw_best_distance = comparison.distance;
            diagnostics->raw_best_id = candidate.id;
            diagnostics->raw_best_geometric_rank = rank + 1U;
        }
        if (!std::isfinite(comparison.distance) ||
            comparison.distance > distance_threshold)
        {
            continue;
        }
        const float yaw = wrapYaw(
            -static_cast<float>(comparison.shift) *
            2.0F * static_cast<float>(kPi) /
            static_cast<float>(query->sector_count));
        results.push_back({candidate.id, comparison.distance, yaw});
    }
    std::sort(results.begin(), results.end(), [](const auto &left, const auto &right) {
        if (left.distance != right.distance)
            return left.distance < right.distance;
        return left.id < right.id;
    });
    if (results.size() > max_candidates)
        results.resize(max_candidates);
    return results;
}
