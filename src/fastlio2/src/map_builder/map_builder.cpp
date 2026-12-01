#include "map_builder.h"

// MapBuilder 类的构造函数：创建 MapBuilder 对象时会自动调用这个函数
// MapBuilder:: 表示这里是在类 MapBuilder 的作用域中定义构造函数
// 构造函数名与类名相同；没有返回类型，创建对象时执行
// Config &config：接收一个 Config 对象的引用，& 表示不复制对象，而是直接使用传入的对象
// std::shared_ptr<IESKF> kf：接收一个智能指针 kf，用于安全地共享 IESKF 滤波器对象
// 冒号后面的 m_config(config), m_kf(kf) 是初始化成员变量的列表：
// m_config 引用外部的 config，m_kf 保存传入的 kf 智能指针
MapBuilder::MapBuilder(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_kf->setMaxIter(static_cast<size_t>(std::max(1, config.ieskf_max_iter)));
    m_kf->setOnlineGravityEstimate(config.online_gravity_estimate);

    // std::make_shared<IMUProcessor>(...) 创建 IMUProcessor 对象，并返回其 shared_ptr 智能指针
    // 将智能指针保存到成员变量 m_imu_processor 中，后续可通过它调用 IMU 处理相关功能
    m_imu_processor = std::make_shared<IMUProcessor>(config, kf);

    // 创建 LidarProcessor 对象，用于处理激光雷达数据，并保存到成员变量 m_lidar_processor 中
    m_lidar_processor = std::make_shared<LidarProcessor>(config, kf);

    // 设置当前建图状态为 IMU 初始化状态：程序刚启动时，先等待并完成 IMU 初始化
    m_status = BuilderStatus::IMU_INIT;
}

void MapBuilder::process(SyncPackage &package)
{
    if (m_status == BuilderStatus::IMU_INIT)
    {
        if (m_imu_processor->initialize(package))
            m_status = BuilderStatus::MAP_INIT;
        return;
    }

    m_imu_processor->undistort(package);

    if (m_status == BuilderStatus::MAP_INIT)
    {
        CloudType::Ptr cloud_world = LidarProcessor::transformCloud(package.cloud, m_lidar_processor->r_wl(), m_lidar_processor->t_wl());
        m_lidar_processor->initCloudMap(cloud_world->points);
        m_status = BuilderStatus::MAPPING;
        return;
    }
    
    m_lidar_processor->process(package);
}