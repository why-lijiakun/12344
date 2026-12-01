#include "icp_localizer.h"

#include <algorithm>
#include <cmath>

namespace
{

double yawFromTransform(const M4F &transform)
{
    return std::atan2(transform(1, 0), transform(0, 0));
}

M4F applyCandidateOffset(const M4F &seed, const localizer::CandidateOffset &offset)
{
    M4F candidate = seed;
    const Eigen::AngleAxisf yaw_offset(
        static_cast<float>(offset.dyaw),
        Eigen::Vector3f::UnitZ());
    candidate.block<3, 3>(0, 0) =
        (yaw_offset.toRotationMatrix() * seed.block<3, 3>(0, 0)).eval();
    candidate(0, 3) += static_cast<float>(offset.dx);
    candidate(1, 3) += static_cast<float>(offset.dy);
    return candidate;
}

void fillPlanarDelta(
    const M4F &seed,
    const M4F &result,
    double &dx,
    double &dy,
    double &dyaw)
{
    dx = static_cast<double>(result(0, 3) - seed(0, 3));
    dy = static_cast<double>(result(1, 3) - seed(1, 3));
    dyaw = localizer::normalizeAngle(yawFromTransform(result) - yawFromTransform(seed));
}

} // namespace

ICPLocalizer::ICPLocalizer(const ICPConfig &config)
: m_config(config), m_submap_manager(config.submap)
{
    m_refine_inp.reset(new CloudType);
    m_refine_map.reset(new CloudType);
    m_rough_inp.reset(new CloudType);
    m_rough_map.reset(new CloudType);
}
bool ICPLocalizer::loadMap(const std::string &path)
{
    return preloadMap(path) && activateMap(path);
}

bool ICPLocalizer::buildMapTargets(const std::string &path, MapTargets &targets)
{
    if (!std::filesystem::exists(path))
    {
        std::cerr << "Map file not found: " << path << std::endl;
        return false;
    }
    pcl::PCDReader reader;
    CloudType::Ptr cloud(new CloudType);
    if (reader.read(path, *cloud) < 0 || cloud->empty())
    {
        std::cerr << "Failed to read non-empty map: " << path << std::endl;
        return false;
    }
    if (m_config.refine_map_resolution > 0)
    {
        pcl::VoxelGrid<PointType> voxel_filter;
        voxel_filter.setLeafSize(m_config.refine_map_resolution, m_config.refine_map_resolution, m_config.refine_map_resolution);
        voxel_filter.setInputCloud(cloud);
        voxel_filter.filter(*targets.refine);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *targets.refine);
    }

    if (m_config.rough_map_resolution > 0)
    {
        pcl::VoxelGrid<PointType> voxel_filter;
        voxel_filter.setLeafSize(m_config.rough_map_resolution, m_config.rough_map_resolution, m_config.rough_map_resolution);
        voxel_filter.setInputCloud(cloud);
        voxel_filter.filter(*targets.rough);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *targets.rough);
    }
    return !targets.refine->empty() && !targets.rough->empty();
}

void ICPLocalizer::evictInactiveMapIfNeeded()
{
    while (m_map_cache.size() >= kMaxCachedMaps)
    {
        auto candidate = std::find_if(
            m_cache_order.begin(), m_cache_order.end(),
            [this](const std::string &path) { return path != m_pcd_path; });
        if (candidate == m_cache_order.end())
        {
            return;
        }
        m_map_cache.erase(*candidate);
        m_cache_order.erase(candidate);
    }
}

bool ICPLocalizer::preloadMap(const std::string &path)
{
    {
        std::lock_guard<std::mutex> lock(m_map_cache_mutex);
        if (m_map_cache.find(path) != m_map_cache.end())
        {
            return true;
        }
    }

    auto targets = std::make_shared<MapTargets>();
    if (!buildMapTargets(path, *targets))
    {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(m_map_cache_mutex);
        if (m_map_cache.find(path) != m_map_cache.end())
        {
            return true;
        }
        evictInactiveMapIfNeeded();
        if (m_map_cache.size() >= kMaxCachedMaps)
        {
            return false;
        }
        m_map_cache[path] = std::move(targets);
        m_cache_order.push_back(path);
    }
    return true;
}

bool ICPLocalizer::activateMap(const std::string &path)
{
    std::lock_guard<std::mutex> lock(m_map_cache_mutex);
    const auto found = m_map_cache.find(path);
    if (found == m_map_cache.end())
    {
        return false;
    }
    if (path == m_pcd_path && m_refine_map == found->second->refine &&
        m_rough_map == found->second->rough)
    {
        return true;
    }

    m_refine_map = found->second->refine;
    m_rough_map = found->second->rough;
    if (!m_submap_manager.setFullMaps(m_rough_map, m_refine_map))
        return false;
    m_active_submap.reset();
    m_rough_tgt.reset();
    m_refine_tgt.reset();
    m_pcd_path = path;
    return true;
}

bool ICPLocalizer::hasLoadedMap(const std::string &path) const
{
    std::lock_guard<std::mutex> lock(m_map_cache_mutex);
    return m_map_cache.find(path) != m_map_cache.end();
}

std::size_t ICPLocalizer::cachedMapCount() const
{
    std::lock_guard<std::mutex> lock(m_map_cache_mutex);
    return m_map_cache.size();
}

std::string ICPLocalizer::activeMapPath() const
{
    std::lock_guard<std::mutex> lock(m_map_cache_mutex);
    return m_pcd_path;
}
void ICPLocalizer::setInput(const CloudType::ConstPtr &cloud)
{
    if (m_config.refine_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.refine_scan_resolution, m_config.refine_scan_resolution, m_config.refine_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_refine_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_refine_inp);
    }

    if (m_config.rough_scan_resolution > 0)
    {
        m_voxel_filter.setLeafSize(m_config.rough_scan_resolution, m_config.rough_scan_resolution, m_config.rough_scan_resolution);
        m_voxel_filter.setInputCloud(cloud);
        m_voxel_filter.filter(*m_rough_inp);
    }
    else
    {
        pcl::copyPointCloud(*cloud, *m_rough_inp);
    }
}

bool ICPLocalizer::prepareTarget(
    const M4F &map_body_guess,
    double steady_now_sec,
    bool force_refresh,
    localizer::SubmapUpdateInfo * update_info)
{
    const localizer::SubmapCenter center{
        static_cast<double>(map_body_guess(0, 3)),
        static_cast<double>(map_body_guess(1, 3)),
        static_cast<double>(map_body_guess(2, 3))};
    m_active_submap = m_submap_manager.ensureSubmap(
        center, steady_now_sec, force_refresh, update_info);
    if (!m_active_submap)
        return false;
    m_rough_tgt = m_active_submap->rough_cloud;
    m_refine_tgt = m_active_submap->refine_cloud;
    return m_rough_tgt && m_refine_tgt && !m_rough_tgt->empty() && !m_refine_tgt->empty();
}

std::shared_ptr<const localizer::SlidingSubmapSnapshot> ICPLocalizer::activeSubmap() const
{
    return m_active_submap;
}

std::uint64_t ICPLocalizer::mapGeneration() const
{
    return m_submap_manager.mapGeneration();
}

bool ICPLocalizer::align(M4F &guess)
{
    return alignWithReport(
        guess,
        nullptr,
        false,
        localizer::FinalCorrectionMode::kTracking);
}

bool ICPLocalizer::alignWithReport(
    M4F &guess,
    AlignmentReport *report,
    bool use_candidate_search,
    localizer::FinalCorrectionMode correction_mode,
    const std::function<bool()> & canceled,
    std::optional<double> rough_score_thresh_override,
    std::optional<double> refine_score_thresh_override)
{
    CloudType::Ptr aligned_cloud(new CloudType);
    if (report)
    {
        report->accepted = false;
        report->obsolete = false;
        report->reject_reason.clear();
        report->map_generation = m_active_submap ? m_active_submap->map_generation : 0U;
        report->submap_id = m_active_submap ? m_active_submap->submap_id : 0U;
        report->candidate_search_used = use_candidate_search && m_config.candidate_search.enabled;
        report->rough_input_points = m_rough_inp->size();
        report->refine_input_points = m_refine_inp->size();
        report->rough_map_points = m_rough_tgt->size();
        report->refine_map_points = m_refine_tgt->size();
        report->candidates.clear();
    }

    if (m_refine_tgt->size() == 0 || m_rough_tgt->size() == 0)
    {
        if (report)
            report->reject_reason = "map cloud is empty";
        return false;
    }

    const M4F original_guess = guess;
    auto offsets = localizer::orderedCandidateOffsets(m_config.candidate_search);
    if (!use_candidate_search || !m_config.candidate_search.enabled)
    {
        offsets = {localizer::CandidateOffset{}};
    }

    // 先用离选点(初值)最近的候选：按平面平移距离、再按 yaw 偏移升序，尽早命中正确初值。
    std::sort(
        offsets.begin(),
        offsets.end(),
        [](const localizer::CandidateOffset &lhs, const localizer::CandidateOffset &rhs) {
            const double lhs_xy = std::hypot(lhs.dx, lhs.dy);
            const double rhs_xy = std::hypot(rhs.dx, rhs.dy);
            if (lhs_xy != rhs_xy)
            {
                return lhs_xy < rhs_xy;
            }
            const double lhs_yaw = std::abs(lhs.dyaw);
            const double rhs_yaw = std::abs(rhs.dyaw);
            if (lhs_yaw != rhs_yaw)
            {
                return lhs_yaw < rhs_yaw;
            }
            return lhs.index < rhs.index;
        });

    m_rough_icp.setMaximumIterations(m_config.rough_max_iteration);
    m_rough_icp.setInputSource(m_rough_inp);
    m_rough_icp.setInputTarget(m_rough_tgt);

    m_refine_icp.setMaximumIterations(m_config.refine_max_iteration);
    m_refine_icp.setInputSource(m_refine_inp);
    m_refine_icp.setInputTarget(m_refine_tgt);

    double rough_score_thresh = m_config.rough_score_thresh;
    if (rough_score_thresh_override &&
        std::isfinite(*rough_score_thresh_override) &&
        *rough_score_thresh_override > 0.0)
    {
        rough_score_thresh = *rough_score_thresh_override;
    }

    double refine_score_thresh = m_config.refine_score_thresh;
    if (refine_score_thresh_override &&
        std::isfinite(*refine_score_thresh_override) &&
        *refine_score_thresh_override > 0.0)
    {
        refine_score_thresh = *refine_score_thresh_override;
    }

    int deepest_reject_stage = 0;
    std::string best_reject_reason = "no candidate passed threshold";
    const auto recordRejection = [&deepest_reject_stage, &best_reject_reason](
        int stage, const std::string & reason) {
        if (stage > deepest_reject_stage)
        {
            deepest_reject_stage = stage;
            best_reject_reason = reason;
        }
    };

    for (const auto &offset : offsets)
    {
        if (canceled && canceled())
        {
            if (report)
            {
                report->obsolete = true;
                report->reject_reason = "alignment request obsolete";
            }
            return false;
        }
        M4F candidate_guess = applyCandidateOffset(original_guess, offset);
        m_rough_icp.align(*aligned_cloud, candidate_guess);

        AlignmentCandidateReport candidate_report;
        candidate_report.candidate_index = offset.index;
        candidate_report.seed_dx = offset.dx;
        candidate_report.seed_dy = offset.dy;
        candidate_report.seed_dyaw = offset.dyaw;
        candidate_report.rough_converged = m_rough_icp.hasConverged();
        candidate_report.rough_score = candidate_report.rough_converged ?
            m_rough_icp.getFitnessScore() : std::numeric_limits<double>::infinity();

        M4F rough_transform = candidate_report.rough_converged ?
            m_rough_icp.getFinalTransformation() : candidate_guess;
        fillPlanarDelta(
            original_guess,
            rough_transform,
            candidate_report.rough_final_dx,
            candidate_report.rough_final_dy,
            candidate_report.rough_final_dyaw);

        if (!candidate_report.rough_converged)
        {
            candidate_report.reject_reason = "rough ICP did not converge";
        }
        else if (candidate_report.rough_score > rough_score_thresh)
        {
            candidate_report.reject_reason = "rough score above threshold";
        }
        else
        {
            if (canceled && canceled())
            {
                if (report)
                {
                    report->obsolete = true;
                    report->reject_reason = "alignment request obsolete";
                }
                return false;
            }
            // 粗匹配命中：立即精匹配，一旦通过就直接选用并提前返回，不再遍历剩余候选。
            candidate_report.rough_passed = true;
            m_refine_icp.align(*aligned_cloud, rough_transform);
            candidate_report.refine_converged = m_refine_icp.hasConverged();
            candidate_report.refine_score = candidate_report.refine_converged ?
                m_refine_icp.getFitnessScore() : std::numeric_limits<double>::infinity();
            const M4F refine_transform = candidate_report.refine_converged ?
                m_refine_icp.getFinalTransformation() : rough_transform;

            fillPlanarDelta(
                original_guess,
                refine_transform,
                candidate_report.final_dx,
                candidate_report.final_dy,
                candidate_report.final_dyaw);
            candidate_report.final_correction_accepted = localizer::isFinalCorrectionAccepted(
                candidate_report.final_dx,
                candidate_report.final_dy,
                candidate_report.final_dyaw,
                m_config.candidate_search,
                correction_mode);

            if (!candidate_report.refine_converged)
            {
                candidate_report.reject_reason = "refine ICP did not converge";
            }
            else if (candidate_report.refine_score > refine_score_thresh)
            {
                candidate_report.reject_reason = "refine score above threshold";
            }
            else if (!candidate_report.final_correction_accepted)
            {
                candidate_report.reject_reason = "final correction outside configured limits";
            }
            else
            {
                if (canceled && canceled())
                {
                    if (report)
                    {
                        report->obsolete = true;
                        report->reject_reason = "alignment request obsolete";
                    }
                    return false;
                }
                candidate_report.refine_passed = true;
                candidate_report.reject_reason.clear();
                if (report)
                {
                    report->candidates.push_back(candidate_report);
                    report->accepted = true;
                    report->reject_reason.clear();
                }
                guess = refine_transform;
                return true;
            }
        }

        if (!candidate_report.rough_converged ||
            candidate_report.rough_score > rough_score_thresh)
        {
            recordRejection(1, candidate_report.reject_reason);
        }
        else if (!candidate_report.refine_converged ||
                 candidate_report.refine_score > refine_score_thresh)
        {
            recordRejection(2, candidate_report.reject_reason);
        }
        else if (!candidate_report.final_correction_accepted)
        {
            recordRejection(3, candidate_report.reject_reason);
        }
        if (report)
        {
            report->candidates.push_back(candidate_report);
        }
    }

    if (report)
        report->reject_reason = best_reject_reason;
    return false;
}
