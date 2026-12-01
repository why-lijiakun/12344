#pragma once  // 编译器指令：保证这个头文件在整个项目中只被包含一次，防止重复定义报错
#include "ieskf.h"    // 引入迭代误差状态卡尔曼滤波（后端核心大脑）的头文件
#include "commons.h"  // 引入公共数据结构（比如 V3D, M12D, IMUData 等别名定义）

class IMUProcessor
{
public:
    // 构造函数：创建这个类的时候，必须给它喂两个东西：
    // 1. config：你写的那个 yaml 配置文件
    // 2. kf：卡尔曼滤波器的智能指针（相当于把大脑接入进来）
    IMUProcessor(Config &config, std::shared_ptr<IESKF> kf);

    // 初始化函数：开机时处理前几十帧 IMU，算重力、算零偏。成功返回 true，失败返回 false
    /// @brief 累计同步包里的 IMU 样本；数量足够时用均值初始化零偏、重力和滤波状态，再返回 true。读 for (const auto &imu : m_imu_cache) 时，每轮只读一个已有样本（8.2、16.3.4）。
    bool initialize(SyncPackage &package);

    // 去畸变核心函数：一边推算轨迹，一边把被机器狗晃歪了的激光点云“掰”正
    /// @brief 从连续 IMU 样本向前预测，再按点的采样时间将点补偿到扫描末尾。SyncPackage & 允许直接修改调用方点云；迭代器 *it_imu 表示当前位置的样本（8.2、16.4）。
    void undistort(SyncPackage &package);

private:
    // =================================================================
    // 下面这些是这个类私有的“账本”，专门用来记录上一次的状态，方便下一次继续算
    // =================================================================

    Config m_config;                            // 账本1：存配置参数 (比如你设定的噪声大小 na, ng)
    std::shared_ptr<IESKF> m_kf;                // 工具1：卡尔曼滤波器大脑的遥控器 (智能指针)
    
    double m_last_propagate_end_time;           // 账本2：上次算到了几分几秒？(记录时间戳，防止漏算或重复算)
    
    Vec<IMUData> m_imu_cache;                   // 仓库1：IMU 数据缓存区 (排队等待处理的 IMU 原始数据)
    Vec<Pose> m_poses_cache;                    // 仓库2：位姿缓存区 (积分推算出来的一串临时轨迹，用来给点云找位置)
    
    V3D m_last_acc;                             // 账本3：上一时刻的 3轴加速度
    V3D m_last_gyro;                            // 账本4：上一时刻的 3轴角速度
    
    M12D m_Q;                                   // 账本5：系统噪声协方差矩阵 (就是你 yaml 里那几个噪声组合起来的大矩阵)
    
    IMUData m_last_imu;                         // 账本6：保留的最后一帧 IMU 完整数据（包含时间、加速度、角速度）
    double m_best_init_score = 1e18;
    V3D m_best_acc_mean = V3D::Zero();
    V3D m_best_gyro_mean = V3D::Zero();
};