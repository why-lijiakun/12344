#pragma once
#include "imu_processor.h"
#include "lidar_processor.h"

/// @brief 三个枚举值分别表示积累 IMU、建立初始局部地图、逐帧匹配。可用 status() 读取当前阶段（第4章，枚举）。
enum BuilderStatus
{
    IMU_INIT,
    MAP_INIT,
    MAPPING
};

class MapBuilder
{
public:
    /// @brief 构造前端并让两个处理器共享同一个滤波器。config 用引用传入，m_config 保存副本；kf 复制智能指针，共享滤波状态（第8、10章及16.2）。
    MapBuilder(Config &config, std::shared_ptr<IESKF> kf);

    /// @brief 处理一个已同步的点云与 IMU 包。按当前阶段初始化、建树或匹配；初始化成功后也会立即 return，下一包才建树。void 表示结果留在对象和同步包中（第6、7章及8.2）。
    void process(SyncPackage &package);
    BuilderStatus status() { return m_status; }    
    std::shared_ptr<LidarProcessor> lidar_processor(){return m_lidar_processor;}

private:
    Config m_config;
    BuilderStatus m_status;
    std::shared_ptr<IESKF> m_kf;
    /// @brief 持有 IMU 处理器。表达式 m_imu_processor->undistort(package) 通过智能指针调用该对象的方法（4章指针，16.2 智能指针）。
    std::shared_ptr<IMUProcessor> m_imu_processor;
    std::shared_ptr<LidarProcessor> m_lidar_processor;
};
