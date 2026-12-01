#include "lidar_processor.h"
#include "lidar_measurement_model.h"
#include <optional>

LidarProcessor::LidarProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_ikdtree = std::make_shared<KD_TREE<PointType>>();
    m_ikdtree->set_downsample_param(m_config.map_resolution);
    m_cloud_down_lidar.reset(new CloudType);
    m_cloud_down_world.reset(new CloudType(10000, 1));
    m_norm_vec.reset(new CloudType(10000, 1));
    m_effect_cloud_lidar.reset(new CloudType(10000, 1));
    m_effect_norm_vec.reset(new CloudType(10000, 1));
    m_nearest_points.resize(10000);
    m_point_selected_flag.resize(10000, false);

    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setLeafSize(m_config.scan_resolution, m_config.scan_resolution, m_config.scan_resolution);
    }
    fastlio2::AdaptiveVoxelConfig av_cfg;
    av_cfg.target_points = m_config.target_scan_points;
    av_cfg.near_range = m_config.near_range;
    av_cfg.far_range = m_config.far_range;
    av_cfg.near_voxel = m_config.near_voxel_size;
    av_cfg.mid_voxel = m_config.mid_voxel_size;
    av_cfg.far_voxel = m_config.far_voxel_size;
    av_cfg.mid_ground_z_voxel = m_config.mid_ground_z_voxel_size;
    m_adaptive_voxel.setConfig(av_cfg);

    m_kf->setLossFunction([&](State &s, SharedState &d)
                          { updateLossFunc(s, d); });
    m_kf->setStopFunction([&](const V21D &delta) -> bool
                          { V3D rot_delta = delta.block<3, 1>(0, 0);
                            V3D t_delta = delta.block<3, 1>(3, 0);
                            return (rot_delta.norm() * 57.3 < 0.01) && (t_delta.norm() * 100 < 0.015); });
}

void LidarProcessor::trimCloudMap()
{
    m_local_map.cub_to_rm.clear();
    const State &state = m_kf->x();
    Eigen::Vector3d pos_lidar = state.t_wi + state.r_wi * state.t_il;

    if (!m_local_map.initialed)
    {
        for (int i = 0; i < 3; i++)
        {
            m_local_map.local_map_corner.vertex_min[i] = pos_lidar[i] - m_config.cube_len / 2.0;
            m_local_map.local_map_corner.vertex_max[i] = pos_lidar[i] + m_config.cube_len / 2.0;
        }
        m_local_map.initialed = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    double det_thresh = m_config.move_thresh * m_config.det_range;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_max[i]);

        if (dist_to_map_edge[i][0] <= det_thresh || dist_to_map_edge[i][1] <= det_thresh)
            need_move = true;
    }
    if (!need_move)
        return;
    BoxPointType new_corner, temp_corner;
    new_corner = m_local_map.local_map_corner;
    float mov_dist = std::max((m_config.cube_len - 2.0 * m_config.move_thresh * m_config.det_range) * 0.5 * 0.9, double(m_config.det_range * (m_config.move_thresh - 1)));

    for (int i = 0; i < 3; i++)
    {
        temp_corner = m_local_map.local_map_corner;
        if (dist_to_map_edge[i][0] <= det_thresh)
        {
            new_corner.vertex_max[i] -= mov_dist;
            new_corner.vertex_min[i] -= mov_dist;
            temp_corner.vertex_min[i] = m_local_map.local_map_corner.vertex_max[i] - mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
        else if (dist_to_map_edge[i][1] <= det_thresh)
        {
            new_corner.vertex_max[i] += mov_dist;
            new_corner.vertex_min[i] += mov_dist;
            temp_corner.vertex_max[i] = m_local_map.local_map_corner.vertex_min[i] + mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
    }
    m_local_map.local_map_corner = new_corner;

    PointVec points_history;
    m_ikdtree->acquire_removed_points(points_history);

    // 删除局部地图之外的点云
    if (m_local_map.cub_to_rm.size() > 0)
        m_ikdtree->Delete_Point_Boxes(m_local_map.cub_to_rm);
    return;
}

void LidarProcessor::incrCloudMap()
{
    if (m_cloud_down_lidar->empty())
        return;
    const State &state = m_kf->x();
    int size = m_cloud_down_lidar->size();
    PointVec point_to_add;
    PointVec point_no_need_downsample;
    for (int i = 0; i < size; i++)
    {
        const PointType &p = m_cloud_down_lidar->points[i];
        Eigen::Vector3d point(p.x, p.y, p.z);
        point = state.r_wi * (state.r_il * point + state.t_il) + state.t_wi;
        m_cloud_down_world->points[i].x = point(0);
        m_cloud_down_world->points[i].y = point(1);
        m_cloud_down_world->points[i].z = point(2);
        m_cloud_down_world->points[i].intensity = m_cloud_down_lidar->points[i].intensity;
        // 如果该点附近没有近邻点则需要添加到地图中
        if (m_nearest_points[i].empty())
        {
            point_to_add.push_back(m_cloud_down_world->points[i]);
            continue;
        }

        const PointVec &points_near = m_nearest_points[i];
        bool need_add = true;
        PointType downsample_result, mid_point;
        mid_point.x = std::floor(m_cloud_down_world->points[i].x / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.y = std::floor(m_cloud_down_world->points[i].y / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.z = std::floor(m_cloud_down_world->points[i].z / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;

        // 如果该点所在的voxel没有点，则直接加入地图，且不需要降采样
        if (fabs(points_near[0].x - mid_point.x) > 0.5 * m_config.map_resolution && fabs(points_near[0].y - mid_point.y) > 0.5 * m_config.map_resolution && fabs(points_near[0].z - mid_point.z) > 0.5 * m_config.map_resolution)
        {
            point_no_need_downsample.push_back(m_cloud_down_world->points[i]);
            continue;
        }
        float dist = sq_dist(m_cloud_down_world->points[i], mid_point);

        for (int readd_i = 0; readd_i < m_config.near_search_num; readd_i++)
        {
            // 如果该点的近邻点较少，则需要加入到地图中
            if (points_near.size() < static_cast<size_t>(m_config.near_search_num))
                break;
            // 如果该点的近邻点距离voxel中心点的距离比该点距离voxel中心点更近，则不需要加入该点
            if (sq_dist(points_near[readd_i], mid_point) < dist)
            {
                need_add = false;
                break;
            }
        }
        if (need_add)
            point_to_add.push_back(m_cloud_down_world->points[i]);
    }
    m_ikdtree->Add_Points(point_to_add, true);
    m_ikdtree->Add_Points(point_no_need_downsample, false);
}

void LidarProcessor::initCloudMap(PointVec &point_vec)
{
    m_ikdtree->Build(point_vec);
}

void LidarProcessor::process(SyncPackage &package)
{
    // m_kf->setLossFunction([&](State &s, SharedState &d)
    //                       { updateLossFunc(s, d); });
    // m_kf->setStopFunction([&](const V21D &delta) -> bool
    //                       { V3D rot_delta = delta.block<3, 1>(0, 0);
    //                         V3D t_delta = delta.block<3, 1>(3, 0);
    //                         return (rot_delta.norm() * 57.3 < 0.01) && (t_delta.norm() * 100 < 0.015); });
    if (m_config.adaptive_voxel_enable)
    {
        const V3D up_in_lidar = -(m_kf->x().r_wi * m_kf->x().r_il).transpose() * m_kf->x().g.normalized();
        m_adaptive_voxel.filter(*package.cloud, up_in_lidar, *m_cloud_down_lidar);
    }
    else if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setInputCloud(package.cloud);
        m_scan_filter.filter(*m_cloud_down_lidar);
    }
    else
    {
        pcl::copyPointCloud(*package.cloud, *m_cloud_down_lidar);
    }
    const size_t cloud_size = m_cloud_down_lidar->size();
    m_cloud_down_world->resize(cloud_size);
    m_norm_vec->resize(cloud_size);
    m_effect_cloud_lidar->resize(cloud_size);
    m_effect_norm_vec->resize(cloud_size);
    m_nearest_points.resize(cloud_size);
    m_point_selected_flag.assign(cloud_size, false);

    trimCloudMap();
    std::optional<State> prior;
    if (diagnostics_)
    {
        *diagnostics_ = LidarDiagnostics{};
        diagnostics_->down = static_cast<int>(cloud_size);
        diagnostics_->prior_variance = m_kf->P().diagonal().head<21>();
        prior = m_kf->x();
    }
    m_kf->update();
    if (diagnostics_)
    {
        const V21D change = m_kf->x() - *prior;
        diagnostics_->correction_m = change.segment<3>(3).norm();
        diagnostics_->correction_rad = change.head<3>().norm();
        if (diagnostics_->inliers > 0)
        {
            std::vector<double> residuals(diagnostics_->inliers);
            for (int i = 0; i < diagnostics_->inliers; ++i)
                residuals[i] = std::abs(m_effect_norm_vec->points[i].intensity);
            const auto rank = static_cast<size_t>(std::ceil(0.95 * residuals.size())) - 1;
            std::nth_element(residuals.begin(), residuals.begin() + rank, residuals.end());
            diagnostics_->p95 = residuals[rank];
        }
    }
    incrCloudMap();
}

void LidarProcessor::updateLossFunc(State &state, SharedState &share_data)
{
    int size = m_cloud_down_lidar->size();
    int nearest_ok_num = 0;
    int plane_ok_num = 0;
    int residual_ok_num = 0;
    const M3D r_wl_cur = state.r_wi * state.r_il;
    const V3D t_wl_cur = state.r_wi * state.t_il + state.t_wi;
    const V3D g_unit = state.g.normalized();
#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for reduction(+ : nearest_ok_num, plane_ok_num, residual_ok_num)
#endif
    for (int i = 0; i < size; i++)
    {
        PointType &point_body = m_cloud_down_lidar->points[i];
        PointType &point_world = m_cloud_down_world->points[i];
        Eigen::Vector3d point_body_vec(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d point_world_vec = r_wl_cur * point_body_vec + t_wl_cur;
        point_world.x = point_world_vec(0);
        point_world.y = point_world_vec(1);
        point_world.z = point_world_vec(2);
        point_world.intensity = point_body.intensity;
        std::vector<float> point_sq_dist(m_config.near_search_num);
        auto &points_near = m_nearest_points[i];
        m_ikdtree->Nearest_Search(point_world, m_config.near_search_num, points_near, point_sq_dist);
        if (points_near.size() >= static_cast<size_t>(m_config.near_search_num) && point_sq_dist[m_config.near_search_num - 1] <= 5)
        {
            m_point_selected_flag[i] = true;
            nearest_ok_num++;
        }
        else
            m_point_selected_flag[i] = false;
        if (!m_point_selected_flag[i])
            continue;

        Eigen::Vector4d pabcd;
        double lambda0 = 0.0;
        m_point_selected_flag[i] = false;
        const bool plane_valid = m_config.pca_plane_enable
                                     ? esti_plane_pca(points_near, m_config.plane_max_dist_thresh, m_config.plane_min_planarity, pabcd, &lambda0)
                                     : esti_plane(points_near, 0.1, pabcd);
        if (plane_valid)
        {
            plane_ok_num++;
            double pd2 = pabcd(0) * point_world_vec(0) + pabcd(1) * point_world_vec(1) + pabcd(2) * point_world_vec(2) + pabcd(3);
            const double range = point_body_vec.norm();
            double s = 1 - 0.9 * std::fabs(pd2) / std::sqrt(std::max(0.1, range));
            if (s > 0.9)
            {
                residual_ok_num++;
                m_point_selected_flag[i] = true;
                m_norm_vec->points[i].x = pabcd(0);
                m_norm_vec->points[i].y = pabcd(1);
                m_norm_vec->points[i].z = pabcd(2);
                m_norm_vec->points[i].intensity = pd2;
                float weight_scale = 1.0f;
                if (m_config.adaptive_lidar_weight)
                {
                    const V3D n_world(pabcd(0), pabcd(1), pabcd(2));
                    const V3D n_lidar = r_wl_cur.transpose() * n_world;
                    const double cos_inc = std::clamp(
                        std::abs(point_body_vec.dot(n_lidar)) / std::max(0.2, range),
                        0.30, 1.0);
                    const double range_factor = 1.0 / (1.0 + (range / 25.0) * (range / 25.0));
                    const double roughness_factor = 1.0 / (1.0 + lambda0 / 0.0012);
                    const double cos_vert = std::abs(n_world.dot(g_unit));
                    const double ground_boost = (cos_vert > 0.85 && lambda0 < 0.0005) ? 1.35 : 1.0;
                    weight_scale = static_cast<float>(
                        std::clamp(cos_inc * range_factor * roughness_factor * ground_boost * 1.25, 0.20, 1.40));
                }
                m_norm_vec->points[i].curvature = weight_scale;
            }
        }
    }

    int effect_feat_num = 0;
    for (int i = 0; i < size; i++)
    {
        if (!m_point_selected_flag[i])
            continue;
        m_effect_cloud_lidar->points[effect_feat_num] = m_cloud_down_lidar->points[i];
        m_effect_norm_vec->points[effect_feat_num] = m_norm_vec->points[i];
        effect_feat_num++;
    }
    if (diagnostics_)
    {
        ++diagnostics_->iterations;
        diagnostics_->near = nearest_ok_num;
        diagnostics_->plane = plane_ok_num;
        diagnostics_->inliers = effect_feat_num;
        double sum = 0.0;
        for (int i = 0; i < effect_feat_num; ++i)
        {
            const double residual = m_effect_norm_vec->points[i].intensity;
            sum += residual * residual;
        }
        diagnostics_->last_rms = effect_feat_num ? std::sqrt(sum / effect_feat_num) : LidarDiagnostics::missing;
        if (diagnostics_->iterations == 1)
            diagnostics_->first_rms = diagnostics_->last_rms;
    }
    if (effect_feat_num < 1)
    {
        share_data.valid = false;
        std::cerr << "NO Effective Points! cloud_down=" << size
                  << " map_valid=" << m_ikdtree->validnum()
                  << " nearest_ok=" << nearest_ok_num
                  << " plane_ok=" << plane_ok_num
                  << " residual_ok=" << residual_ok_num
                  << std::endl;
        return;
    }
    share_data.valid = true;
    share_data.H.setZero();
    share_data.b.setZero();
    Eigen::Matrix<double, 1, 12> J;
    for (int i = 0; i < effect_feat_num; i++)
    {
        J.setZero();
        const PointType &laser_p = m_effect_cloud_lidar->points[i];
        const PointType &norm_p = m_effect_norm_vec->points[i];
        Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
        Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);
        Eigen::Matrix<double, 1, 3> B = fastlio2::pointToPlaneRotationJacobian(
            state.r_wi, state.r_il, state.t_il, laser_p_vec, norm_vec);
        J.block<1, 3>(0, 0) = B;
        J.block<1, 3>(0, 3) = norm_vec.transpose();
        if (m_config.esti_il)
        {
            Eigen::Matrix<double, 1, 3> C = -norm_vec.transpose() * state.r_wi * state.r_il * Sophus::SO3d::hat(laser_p_vec);
            Eigen::Matrix<double, 1, 3> D = norm_vec.transpose() * state.r_wi;
            J.block<1, 3>(0, 6) = C;
            J.block<1, 3>(0, 9) = D;
        }
        const double w = m_config.lidar_cov_inv *
                         (m_config.adaptive_lidar_weight ? static_cast<double>(norm_p.curvature) : 1.0);
        share_data.H += J.transpose() * w * J;
        share_data.b += J.transpose() * w * norm_p.intensity;
    }
    if (diagnostics_)
        diagnostics_->information = share_data.H.topLeftCorner<6, 6>();
}

CloudType::Ptr LidarProcessor::transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = r.cast<float>();
    transform.block<3, 1>(0, 3) = t.cast<float>();
    CloudType::Ptr ret(new CloudType);
    pcl::transformPointCloud(*inp, *ret, transform);
    return ret;
}
