#pragma once
#include "localizer/alignment_report.hpp"
#include "localizer/candidate_search_policy.h"
#include "commons.h"
#include "sliding_submap_manager.h"
#include <filesystem>
#include <functional>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <pcl/filters/voxel_grid.h>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

struct ICPConfig
{
    double refine_scan_resolution = 0.1;
    double refine_map_resolution = 0.1;
    double refine_score_thresh = 0.1;
    double map_switch_refine_score_thresh = std::numeric_limits<double>::quiet_NaN();
    int refine_max_iteration = 10;

    double rough_scan_resolution = 0.25;
    double rough_map_resolution = 0.25;
    double rough_score_thresh = 0.2;
    double map_switch_rough_score_thresh = std::numeric_limits<double>::quiet_NaN();
    int rough_max_iteration = 5;

    bool debug_alignment = false;
    bool debug_log_candidates = false;
    localizer::CandidateSearchConfig candidate_search;
    localizer::SlidingSubmapConfig submap;
};

class ICPLocalizer
{
public:
    ICPLocalizer(const ICPConfig &config);
    
    bool loadMap(const std::string &path);
    bool preloadMap(const std::string &path);
    bool activateMap(const std::string &path);
    bool hasLoadedMap(const std::string &path) const;
    std::size_t cachedMapCount() const;
    std::string activeMapPath() const;

    void setInput(const CloudType::ConstPtr &cloud);
    bool prepareTarget(
        const M4F &map_body_guess,
        double steady_now_sec,
        bool force_refresh,
        localizer::SubmapUpdateInfo * update_info = nullptr);

    bool align(M4F &guess);
    bool alignWithReport(
        M4F &guess,
        AlignmentReport *report,
        bool use_candidate_search,
        localizer::FinalCorrectionMode correction_mode,
        const std::function<bool()> & canceled = {},
        std::optional<double> rough_score_thresh_override = std::nullopt,
        std::optional<double> refine_score_thresh_override = std::nullopt);
    ICPConfig &config() { return m_config; }
    CloudType::Ptr roughMap() { return m_rough_map; }
    CloudType::Ptr refineMap() { return m_refine_map; }
    std::shared_ptr<const localizer::SlidingSubmapSnapshot> activeSubmap() const;
    std::uint64_t mapGeneration() const;


private:
    struct MapTargets
    {
        CloudType::Ptr refine{new CloudType};
        CloudType::Ptr rough{new CloudType};
    };

    bool buildMapTargets(const std::string &path, MapTargets &targets);
    void evictInactiveMapIfNeeded();

    ICPConfig m_config;
    pcl::VoxelGrid<PointType> m_voxel_filter;
    pcl::IterativeClosestPoint<PointType, PointType> m_refine_icp;
    pcl::IterativeClosestPoint<PointType, PointType> m_rough_icp;
    CloudType::Ptr m_refine_inp;
    CloudType::Ptr m_rough_inp;
    CloudType::Ptr m_refine_map;
    CloudType::Ptr m_rough_map;
    CloudType::ConstPtr m_refine_tgt;
    CloudType::ConstPtr m_rough_tgt;
    localizer::SlidingSubmapManager m_submap_manager;
    std::shared_ptr<const localizer::SlidingSubmapSnapshot> m_active_submap;
    std::string m_pcd_path;
    std::unordered_map<std::string, std::shared_ptr<MapTargets>> m_map_cache;
    std::vector<std::string> m_cache_order;
    mutable std::mutex m_map_cache_mutex;
    static constexpr std::size_t kMaxCachedMaps = 2U;
};
