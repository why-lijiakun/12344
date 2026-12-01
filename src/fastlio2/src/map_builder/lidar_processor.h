#pragma once
#include "commons.h"
#include "adaptive_voxel_grid.h"
#include "ieskf.h"
#include "lidar_diagnostics.h"
#include "ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>

struct LocalMap
{
    bool initialed = false;
    BoxPointType local_map_corner;
    Vec<BoxPointType> cub_to_rm;
};

class LidarProcessor
{
public:
    void setDiagnostics(LidarDiagnostics *output) { diagnostics_ = output; }
    LidarProcessor(Config &config, std::shared_ptr<IESKF> kf);

    /// @brief 根据当前位置维护局部地图的立方体边界，需要平移时从树中删除移出范围的区域。数据保存在本对象的 m_local_map（第10章）。
    void trimCloudMap();

    /// @brief 用更新后位姿把当前扫描点变换到世界系，结合邻点与体素位置选择要加入 ikd-Tree 的点（第5、6章，16.3）。
    void incrCloudMap();

    /// @brief 用第一批世界坐标点建立 ikd-Tree。调用时传 cloud_world->points，PointVec & 直接引用这个点数组（8.2、16.3）。
    void initCloudMap(PointVec &point_vec);

    /// @brief 在 MAPPING 阶段处理一帧去畸变点云。准备采样点和缓存，依次裁局部地图、调用滤波器 update、向树增点（第7、10章）。
    void process(SyncPackage &package);

    /// @brief 对当前点找邻居、拟合平面，累加有效观测的 H 和 b，通过 share_data 引用写回滤波器。无有效点时设置 valid=false（8.2、18.4）。
    void updateLossFunc(State &state, SharedState &share_data);

    static CloudType::Ptr transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t);
    M3D r_wl() { return m_kf->x().r_wi * m_kf->x().r_il; }
    V3D t_wl() { return m_kf->x().t_wi + m_kf->x().r_wi * m_kf->x().t_il; }

private:
    LidarDiagnostics *diagnostics_ = nullptr;
    Config m_config;
    LocalMap m_local_map;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<KD_TREE<PointType>> m_ikdtree;
    CloudType::Ptr m_cloud_lidar;
    CloudType::Ptr m_cloud_down_lidar;
    CloudType::Ptr m_cloud_down_world;
    std::vector<bool> m_point_selected_flag;
    CloudType::Ptr m_norm_vec;
    CloudType::Ptr m_effect_cloud_lidar;
    CloudType::Ptr m_effect_norm_vec;
    std::vector<PointVec> m_nearest_points;
    pcl::VoxelGrid<PointType> m_scan_filter;
    fastlio2::AdaptiveVoxelGrid m_adaptive_voxel;
};
