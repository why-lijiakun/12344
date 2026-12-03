#include "imu_processor.h"

// 构造函数：初始化协方差矩阵 Q，Q 决定了系统对 IMU 噪声的容忍度
IMUProcessor::IMUProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_Q.setIdentity(); // 初始化为单位阵
    // block<3,3>(r, c) 表示从第 r 行第 c 列开始截取 3x3 的矩阵块
    m_Q.block<3, 3>(0, 0) = M3D::Identity() * m_config.ng;   // 设置角速度噪声协方差
    m_Q.block<3, 3>(3, 3) = M3D::Identity() * m_config.na;   // 设置加速度噪声协方差
    m_Q.block<3, 3>(6, 6) = M3D::Identity() * m_config.nbg;  // 设置角速度漂移（Bias）噪声
    m_Q.block<3, 3>(9, 9) = M3D::Identity() * m_config.nba;  // 设置加速度漂移（Bias）噪声
    m_last_acc.setZero();     // 记录上一时刻加速度
    m_last_gyro.setZero();    // 记录上一时刻角速度
    m_imu_cache.clear();      // IMU 原始数据缓存
    m_poses_cache.clear();    // 积分出来的位姿缓存
}

// 初始化函数：在启动时利用静止窗口数据确定重力方向和初始 Bias，带运动方差门控与超时兜底
bool IMUProcessor::initialize(SyncPackage &package)
{
    m_imu_cache.insert(m_imu_cache.end(), package.imus.begin(), package.imus.end());
    const size_t window_size = static_cast<size_t>(std::max(10, m_config.imu_init_num));
    if (m_imu_cache.size() < window_size)
        return false;

    const size_t start_idx = m_imu_cache.size() - window_size;
    V3D acc_mean = V3D::Zero();
    V3D gyro_mean = V3D::Zero();
    for (size_t i = start_idx; i < m_imu_cache.size(); ++i)
    {
        acc_mean += m_imu_cache[i].acc;
        gyro_mean += m_imu_cache[i].gyro;
    }
    acc_mean /= static_cast<double>(window_size);
    gyro_mean /= static_cast<double>(window_size);

    V3D acc_var = V3D::Zero();
    V3D gyro_var = V3D::Zero();
    for (size_t i = start_idx; i < m_imu_cache.size(); ++i)
    {
        const V3D da = m_imu_cache[i].acc - acc_mean;
        const V3D dg = m_imu_cache[i].gyro - gyro_mean;
        acc_var += da.cwiseProduct(da);
        gyro_var += dg.cwiseProduct(dg);
    }
    const double denom = static_cast<double>(std::max<size_t>(1, window_size - 1));
    const double acc_std = std::sqrt((acc_var / denom).sum());
    const double gyro_std = std::sqrt((gyro_var / denom).sum());
    const double score = acc_std / std::max(0.05, m_config.imu_init_acc_std_thresh) +
                         gyro_std / std::max(0.01, m_config.imu_init_gyro_std_thresh);
    if (score < m_best_init_score)
    {
        m_best_init_score = score;
        m_best_acc_mean = acc_mean;
        m_best_gyro_mean = gyro_mean;
    }

    const bool stationary_ok = (acc_std <= m_config.imu_init_acc_std_thresh) &&
                               (gyro_std <= m_config.imu_init_gyro_std_thresh);
    const size_t max_wait = static_cast<size_t>(std::max(m_config.imu_init_num, m_config.imu_init_max_num));
    if (!stationary_ok && m_imu_cache.size() < max_wait)
        return false;

    const V3D chosen_acc = stationary_ok ? acc_mean : m_best_acc_mean;
    const V3D chosen_gyro = stationary_ok ? gyro_mean : m_best_gyro_mean;

    m_kf->x().r_il = m_config.r_il;
    m_kf->x().t_il = m_config.t_il;
    m_kf->x().bg = chosen_gyro;

    if (m_config.gravity_align)
    {
        m_kf->x().r_wi = Eigen::Quaterniond::FromTwoVectors((-chosen_acc).normalized(), V3D(0.0, 0.0, -1.0)).toRotationMatrix();
        m_kf->x().initGravityDir(V3D(0.0, 0.0, -1.0));
    }
    else
    {
        m_kf->x().initGravityDir(-chosen_acc);
    }

    // 物理先验协方差初始化（区分静止通过与动态兜底）
    const double attitude_var = stationary_ok ? 0.0004 : 0.01;
    const double gravity_var = m_config.online_gravity_estimate ? (stationary_ok ? 0.000025 : 0.001) : 1e-12;
    m_kf->P().setIdentity();
    m_kf->P().block<3, 3>(0, 0) = M3D::Identity() * attitude_var;   // 初始姿态 r_wi
    m_kf->P().block<3, 3>(3, 3) = M3D::Identity() * 0.0001;         // 初始位置 t_wi
    m_kf->P().block<3, 3>(6, 6) = M3D::Identity() * 0.00001;        // 外参旋转 r_il
    m_kf->P().block<3, 3>(9, 9) = M3D::Identity() * 0.00001;        // 外参平移 t_il
    m_kf->P().block<3, 3>(12, 12) = M3D::Identity() * (stationary_ok ? 0.001 : 0.25); // 初始速度 v
    m_kf->P().block<3, 3>(15, 15) = M3D::Identity() * 0.0001;       // 陀螺仪 Bias bg
    m_kf->P().block<3, 3>(18, 18) = M3D::Identity() * 0.0001;       // 加速度计 Bias ba
    m_kf->P().block<2, 2>(21, 21) = Eigen::Matrix2d::Identity() * gravity_var; // S2 重力方向

    m_last_imu = m_imu_cache.back();
    m_last_propagate_end_time = package.cloud_end_time;
    return true;
}

// 去畸变与位姿传播函数：核心业务逻辑
void IMUProcessor::undistort(SyncPackage &package)
{
    m_imu_cache.clear();
    m_imu_cache.push_back(m_last_imu); // 为了积分连续性，放入上一帧最后一个 IMU 数据
    m_imu_cache.insert(m_imu_cache.end(), package.imus.begin(), package.imus.end());

    const double imu_time_end = m_imu_cache.back().time;      // IMU 序列的最后时间
    const double cloud_time_begin = package.cloud_start_time;  // 本帧点云开始时间
    const double propagate_time_end = package.cloud_end_time;  // 本帧点云结束时间（即目标时刻）

    m_poses_cache.clear();
    // 存入初始位姿：offset 为 0，以及当前的 v, t, r
    m_poses_cache.emplace_back(0.0, m_last_acc, m_last_gyro, m_kf->x().v, m_kf->x().t_wi, m_kf->x().r_wi);

    V3D acc_val, gyro_val;
    double dt = 0.0;
    Input inp; // IESKF 的输入结构体，包含 a 和 omega
    inp.acc = m_imu_cache.back().acc;
    inp.gyro = m_imu_cache.back().gyro;

    // --- 遍历 IMU 序列进行 ESKF 预测 (Forward Propagation) ---
    for (auto it_imu = m_imu_cache.begin(); it_imu < (m_imu_cache.end() - 1); it_imu++)
    {
        IMUData &head = *it_imu;
        IMUData &tail = *(it_imu + 1);
        // 如果数据时间早于上次传播结束时间，直接跳过
        if (tail.time < m_last_propagate_end_time)
            continue;
        
        // 中值积分：取前后两帧 IMU 的平均值
        gyro_val = 0.5 * (head.gyro + tail.gyro);
        acc_val = 0.5 * (head.acc + tail.acc);

        // 计算积分步长 dt
        if (head.time < m_last_propagate_end_time)
            dt = tail.time - m_last_propagate_end_time;
        else
            dt = tail.time - head.time;

        inp.acc = acc_val;
        inp.gyro = gyro_val;
        // 【高级工程师实战：动态协方差 (Adaptive ESKF)】
        // ==========================================
        // 1. 拷贝一份基础的系统噪声矩阵
        M12D dynamic_Q = m_Q;
        // 计算当前加速度的模长 (注意：Livox 原始数据单位为 g)
        // double acc_norm = acc_val.norm();
        
        // // 设定物理世界的真实冲击阈值：对应约 45.0 m/s^2
        // double threshold_base = 2.0; // 超过 2g (约 20m/s^2) 开始启动自适应
        // if (acc_norm > threshold_base) 
        // {
        //     // 让放大倍数随着冲击力线性/指数增长，没有生硬的阈值切换！
        //     // 比如：(acc_norm - 2.0) * 20.0
        //     // 如果 acc = 3.0g，倍数是 20倍；如果 acc = 5.0g，倍数是 60倍
        //     double scale_factor = 1.0 + (acc_norm - threshold_base) * 20.0;
        //     dynamic_Q.block<3, 3>(3, 3) = M3D::Identity() * (m_config.na * scale_factor);
        // }


        // 【核心】调用 ESKF 的 predict 函数，更新状态变量 x 和协方差 P
        m_kf->predict(inp, dt, dynamic_Q);

        // 计算当前时刻在世界坐标系下的加速度和角速度（减去 Bias）
        m_last_gyro = gyro_val - m_kf->x().bg;
        m_last_acc = m_kf->x().r_wi * (acc_val - m_kf->x().ba) + m_kf->x().g;
        // 计算当前 IMU 时刻相对于点云起始时刻的偏移
        double offset = tail.time - cloud_time_begin;
        // 将每一段积分出来的中间位姿存入缓存，供后面点云去畸变查询
        m_poses_cache.emplace_back(offset, m_last_acc, m_last_gyro, m_kf->x().v, m_kf->x().t_wi, m_kf->x().r_wi);
    }

    // 补齐最后一段：从最后一个 IMU 时间到点云结束时刻
    dt = propagate_time_end - imu_time_end;
    m_kf->predict(inp, dt, m_Q);
    m_last_imu = m_imu_cache.back();
    m_last_propagate_end_time = propagate_time_end;

    // 提取当前帧结束时刻（最新更新）的状态量
    M3D cur_r_wi = m_kf->x().r_wi; // 此时刻 IMU 到世界的旋转
    V3D cur_t_wi = m_kf->x().t_wi; // 此时刻 IMU 到世界的位移
    M3D cur_r_il = m_kf->x().r_il; // 外参：LiDAR 到 IMU 的旋转
    V3D cur_t_il = m_kf->x().t_il; // 外参：LiDAR 到 IMU 的位移
    
    // 获取点云指针，准备从后往前（时间戳从大到小）处理点
    auto it_pcl = package.cloud->points.end() - 1;

    // --- 反向遍历位姿缓存，对每个激光点进行位置补偿 ---
    for (auto it_kp = m_poses_cache.end() - 1; it_kp != m_poses_cache.begin(); it_kp--)
    {
        auto head = it_kp - 1; // 当前 IMU 段的起点
        auto tail = it_kp;     // 当前 IMU 段的终点

        M3D imu_r_wi = head->rot;   // 起点姿态
        V3D imu_t_wi = head->trans; // 起点位置
        V3D imu_vel = head->vel;    // 起点速度
        V3D imu_acc = tail->acc;    // 该段加速度（已去 Bias）
        V3D imu_gyro = tail->gyro;  // 该段角速度（已去 Bias）

        // 查找属于这一个 IMU dt 间隔内的所有激光点
        // curvature 字段被 livox_ros_driver2 用来存储该点相对于点云首帧的时间偏移(ms)
        for (; it_pcl->curvature / double(1000) > head->offset; it_pcl--)
        {
            // 计算点相对于该段 IMU 起点的时间间隔
            dt = it_pcl->curvature / double(1000) - head->offset;
            V3D point(it_pcl->x, it_pcl->y, it_pcl->z); // 原始点坐标
            
            // 局部积分计算该点发射瞬间的 IMU 位姿
            M3D point_rot = imu_r_wi * Sophus::SO3d::exp(imu_gyro * dt).matrix();
            V3D point_pos = imu_t_wi + imu_vel * dt + 0.5 * imu_acc * dt * dt;
            
            // 【核心数学变换】去畸变：将点转换到当前帧结束时刻的雷达坐标系下
            // 逻辑：原始点 -> 加外参转到 IMU 系 -> 加位姿转到世界系 -> 减去当前帧结束位姿转回当前 IMU 系 -> 减外参转回雷达系
            V3D p_compensate = cur_r_il.transpose() * (cur_r_wi.transpose() * (point_rot * (cur_r_il * point + cur_t_il) + point_pos - cur_t_wi) - cur_t_il);
            
            // 更新点云坐标
            it_pcl->x = p_compensate(0);
            it_pcl->y = p_compensate(1);
            it_pcl->z = p_compensate(2);
            
            if (it_pcl == package.cloud->points.begin())
                break;
        }
    }
}