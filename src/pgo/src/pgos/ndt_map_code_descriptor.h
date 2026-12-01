#pragma once

#include "commons.h"

#include <cstddef>
#include <limits>
#include <memory>
#include <unordered_map>
#include <vector>

// 依据 NDT-Map-Code 论文独立实现的无 ROS 候选检索核心。
// 描述子编码 NDT cell 的几何类别、熵及其 range/bearing/height 空间位置；
// 只返回历史候选和 yaw 初值，不承担精确点云配准。
class NdtMapCodeDescriptor
{
public:
    struct Config
    {
        double max_radius = 40.0;
        double voxel_resolution = 1.0;
        size_t sector_count = 60;
        size_t minimum_points_per_cell = 5;
        size_t geometric_class_count = 8;
        size_t coarse_candidate_pool = 80;
    };

    struct Data
    {
        size_t radial_bins = 0;
        size_t sector_count = 0;
        size_t cell_count = 0;
        std::vector<float> geometry;
        std::vector<float> entropy;
        std::vector<float> sector_key;
        std::vector<float> geometric_key;

        bool empty() const { return cell_count == 0 || geometry.empty(); }
    };

    using Descriptor = std::shared_ptr<const Data>;

    struct Match
    {
        size_t id = 0;
        float distance = std::numeric_limits<float>::infinity();
        float yaw_hint_rad = 0.0F;
    };

    struct SearchDiagnostics
    {
        size_t indexed_entries = 0;
        size_t compared_entries = 0;
        float raw_best_distance = std::numeric_limits<float>::infinity();
        size_t raw_best_id = 0;
        size_t raw_best_geometric_rank = 0;
        bool has_raw_best = false;
    };

    NdtMapCodeDescriptor();
    explicit NdtMapCodeDescriptor(const Config &config);

    Descriptor makeDescriptor(const CloudType::Ptr &cloud) const;
    void addDescriptor(size_t frame_id, const Descriptor &descriptor);

    /// @brief 在允许的历史帧中检索相似描述子，返回含帧号、距离和 yaw 初值的候选列表。diagnostics 是可选输出指针，默认 nullptr（8.3、16.3）。
    std::vector<Match> detectCandidates(
        const Descriptor &query,
        const std::vector<size_t> &eligible_ids,
        float distance_threshold,
        size_t max_candidates,
        SearchDiagnostics *diagnostics = nullptr) const;

private:
    struct DescriptorDistance
    {
        float distance = std::numeric_limits<float>::infinity();
        int shift = 0;
    };

    static float normalizedCorrelationDistance(
        const std::vector<float> &left,
        const std::vector<float> &right);
    static float geometricKeyDistance(
        const std::vector<float> &left,
        const std::vector<float> &right);
    DescriptorDistance compareDescriptors(
        const Data &query, const Data &target) const;

    Config config_;
    std::unordered_map<size_t, Descriptor> descriptors_;
};
