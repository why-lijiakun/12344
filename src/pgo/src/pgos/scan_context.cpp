#include "scan_context.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace
{
constexpr float kPi = 3.14159265358979323846F;
constexpr float kHeightOffset = 2.0F;

int wrappedSector(int sector, int sector_count)
{
    const int wrapped = sector % sector_count;
    return wrapped < 0 ? wrapped + sector_count : wrapped;
}
} // namespace

ScanContext::ScanContext(float max_radius) : max_radius_(max_radius)
{
}
//返回类型，浮点矩阵的工程名字，ScanContext::Descriptor;ScanContext::makeDescriptor，这是成员函数
ScanContext::Descriptor ScanContext::makeDescriptor(const CloudType::Ptr &cloud) const
{
    Descriptor descriptor = Descriptor::Zero(kRingCount, kSectorCount);
    if (!cloud || max_radius_ <= 0.0F)
        return descriptor;

    for (const PointType &point : cloud->points)
    {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            continue;

        const float radius = std::hypot(point.x, point.y);
        if (radius <= 0.0F || radius > max_radius_)
            continue;

        float angle = std::atan2(point.y, point.x);
        if (angle < 0.0F)
            angle += 2.0F * kPi;

        const int ring = std::min(
            kRingCount - 1,
            static_cast<int>(radius / max_radius_ * static_cast<float>(kRingCount)));
        const int sector = std::min(
            kSectorCount - 1,
            static_cast<int>(angle / (2.0F * kPi) * static_cast<float>(kSectorCount)));
        descriptor(ring, sector) = std::max(descriptor(ring, sector), point.z + kHeightOffset);
    }
    return descriptor;
}

void ScanContext::addDescriptor(size_t keyframe_id, const Descriptor &descriptor)
{
    Entry entry;
    entry.keyframe_id = keyframe_id;
    entry.descriptor = descriptor;
    entry.ring_key = makeRingKey(descriptor);
    entries_.push_back(std::move(entry));
    
}

std::vector<ScanContextMatch> ScanContext::detectCandidates(
    const Descriptor &query,
    const std::vector<size_t> &eligible_ids,
    float distance_threshold,
    size_t max_candidates,
    float *best_distance,
    ScanContextMatch *best_match,
    bool exhaustive_search,
    ScanContextSearchDiagnostics *diagnostics) const
{
    if (best_distance)
        *best_distance = std::numeric_limits<float>::infinity();
    if (best_match)
        *best_match = ScanContextMatch{};
    if (diagnostics)
        *diagnostics = ScanContextSearchDiagnostics{};
    if (query.rows() != kRingCount || query.cols() != kSectorCount ||
        eligible_ids.empty() || max_candidates == 0)
        return {};

    const std::unordered_set<size_t> eligible(eligible_ids.begin(), eligible_ids.end());
    const Eigen::VectorXf query_ring_key = makeRingKey(query);
    std::vector<std::pair<float, const Entry *>> prefiltered;
    prefiltered.reserve(std::min(entries_.size(), eligible.size()));
    for (const Entry &entry : entries_)
    {
        if (eligible.find(entry.keyframe_id) == eligible.end())
            continue;
        prefiltered.emplace_back((entry.ring_key - query_ring_key).squaredNorm(), &entry);
    }

    if (diagnostics)
    {
        diagnostics->eligible_entries = prefiltered.size();
        diagnostics->exhaustive = exhaustive_search;
    }

    std::sort(prefiltered.begin(), prefiltered.end(),
              [](const auto &left, const auto &right) {
                  if (left.first != right.first)
                      return left.first < right.first;
                  return left.second->keyframe_id < right.second->keyframe_id;
              });
    if (!exhaustive_search && prefiltered.size() > kPrefilterCandidateCount)
        prefiltered.resize(kPrefilterCandidateCount);
    if (diagnostics)
        diagnostics->compared_entries = prefiltered.size();

    std::vector<ScanContextMatch> matches;
    for (const auto &candidate : prefiltered)
    {
        ScanContextMatch match = compare(
            candidate.second->keyframe_id, candidate.second->descriptor, query);
        if (best_distance)
            *best_distance = std::min(*best_distance, match.distance);
        if (best_match && match.distance < best_match->distance)
            *best_match = match;
        if (match.distance <= distance_threshold)
            matches.push_back(match);
    }

    if (diagnostics)
        diagnostics->threshold_matches = matches.size();

    std::sort(matches.begin(), matches.end(),
              [](const ScanContextMatch &left, const ScanContextMatch &right) {
                  if (left.distance != right.distance)
                      return left.distance < right.distance;
                  return left.id < right.id;
              });

    std::vector<ScanContextMatch> clustered_matches;
    clustered_matches.reserve(std::min(matches.size(), max_candidates));
    for (const ScanContextMatch &match : matches)
    {
        const bool overlaps_selected_submap = std::any_of(
            clustered_matches.begin(), clustered_matches.end(),
            [&match](const ScanContextMatch &selected) {
                const size_t id_gap = match.id > selected.id
                                          ? match.id - selected.id
                                          : selected.id - match.id;
                return id_gap <= kCandidateIdClusterRadius;
            });
        if (overlaps_selected_submap)
            continue;
        clustered_matches.push_back(match);
        if (clustered_matches.size() >= max_candidates)
            break;
    }
    if (diagnostics)
        diagnostics->clustered_matches = clustered_matches.size();
    return clustered_matches;
}

bool ScanContext::compareKeyframe(size_t keyframe_id,
                                  const Descriptor &query,
                                  ScanContextMatch *match) const
{
    if (!match || query.rows() != kRingCount || query.cols() != kSectorCount)
        return false;

    const auto entry = std::find_if(
        entries_.begin(), entries_.end(),
        [keyframe_id](const Entry &candidate) {
            return candidate.keyframe_id == keyframe_id;
        });
    if (entry == entries_.end())
        return false;

    *match = compare(entry->keyframe_id, entry->descriptor, query);
    return std::isfinite(match->distance);
}

Eigen::VectorXf ScanContext::makeRingKey(const Descriptor &descriptor) const
{
    return descriptor.rowwise().mean();
}

ScanContextMatch ScanContext::compare(size_t keyframe_id,
                                      const Descriptor &reference,
                                      const Descriptor &query) const
{
    ScanContextMatch best;
    best.id = keyframe_id;
    const float reference_norm = reference.norm();
    if (reference_norm <= std::numeric_limits<float>::epsilon())
        return best;

    for (int shift = 0; shift < kSectorCount; ++shift)
    {
        float similarity_sum = 0.0F;
        int effective_sector_count = 0;
        for (int reference_sector = 0;
             reference_sector < kSectorCount;
             ++reference_sector)
        {
            const int query_sector = wrappedSector(reference_sector - shift, kSectorCount);
            const auto reference_column = reference.col(reference_sector);
            const auto query_column = query.col(query_sector);
            const float reference_column_norm = reference_column.norm();
            const float query_column_norm = query_column.norm();
            if (reference_column_norm <= std::numeric_limits<float>::epsilon() ||
                query_column_norm <= std::numeric_limits<float>::epsilon())
            {
                continue;
            }
            similarity_sum += reference_column.dot(query_column) /
                              (reference_column_norm * query_column_norm);
            ++effective_sector_count;
        }
        if (effective_sector_count < kMinimumEffectiveSectorCount)
            continue;
        const float similarity = similarity_sum /
                                 static_cast<float>(effective_sector_count);
        const float distance = 1.0F - std::clamp(similarity, -1.0F, 1.0F);
        if (distance < best.distance)
        {
            best.distance = distance;
            best.yaw_hint_rad = 2.0F * kPi * static_cast<float>(shift) /
                                static_cast<float>(kSectorCount);
            if (best.yaw_hint_rad > kPi)
                best.yaw_hint_rad -= 2.0F * kPi;
        }
    }
    return best;
}
