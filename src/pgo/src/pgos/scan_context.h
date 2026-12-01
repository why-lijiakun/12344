#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include "commons.h"
#include "loop_closure_policy.h"

struct ScanContextSearchDiagnostics
{
    size_t eligible_entries = 0;
    size_t compared_entries = 0;
    size_t threshold_matches = 0;
    size_t clustered_matches = 0;
    bool exhaustive = false;
};

class ScanContext
{
public:
//返回类型。在头文件里，using Descriptor = Eigen::MatrixXf; 给浮点矩阵起了一个工程里的名字。
    using Descriptor = Eigen::MatrixXf;

    explicit ScanContext(float max_radius);

    Descriptor makeDescriptor(const CloudType::Ptr &cloud) const;
    void addDescriptor(size_t keyframe_id, const Descriptor &descriptor);
    std::vector<ScanContextMatch> detectCandidates(
        const Descriptor &query,
        const std::vector<size_t> &eligible_ids,
        float distance_threshold,
        size_t max_candidates,
        float *best_distance = nullptr,
        ScanContextMatch *best_match = nullptr,
        bool exhaustive_search = false,
        ScanContextSearchDiagnostics *diagnostics = nullptr) const;
    bool compareKeyframe(size_t keyframe_id,
                         const Descriptor &query,
                         ScanContextMatch *match) const;

private:
    struct Entry
    {
        size_t keyframe_id = 0;
        Descriptor descriptor;
        Eigen::VectorXf ring_key;
    };

    static constexpr int kRingCount = 20;
    static constexpr int kSectorCount = 60;
    static constexpr size_t kPrefilterCandidateCount = 200;
    static constexpr size_t kCandidateIdClusterRadius = 16;
    static constexpr int kMinimumEffectiveSectorCount = 3;

    Eigen::VectorXf makeRingKey(const Descriptor &descriptor) const;
    ScanContextMatch compare(size_t keyframe_id,
                             const Descriptor &reference,
                             const Descriptor &query) const;

    float max_radius_;
    std::vector<Entry> entries_;
};
