#pragma once
#include <Eigen/Eigen>
#include <sophus/so3.hpp>
#include "commons.h"

using M12D = Eigen::Matrix<double, 12, 12>;
using M21D = Eigen::Matrix<double, 21, 21>;
using M23D = Eigen::Matrix<double, 23, 23>;

using V12D = Eigen::Matrix<double, 12, 1>;
using V21D = Eigen::Matrix<double, 21, 1>;
using V23D = Eigen::Matrix<double, 23, 1>;
using M21X12D = Eigen::Matrix<double, 21, 12>;
using M23X12D = Eigen::Matrix<double, 23, 12>;

M3D Jr(const V3D &inp);
M3D JrInv(const V3D &inp);
Eigen::Matrix<double, 3, 2> gravityBasis(const V3D &g);

/// @brief 在滤波器与雷达观测回调间传递本轮结果。回调填 H、b、valid；update 先检查 valid 再使用矩阵（第4章、8.2）。
struct SharedState
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    M12D H;
    V12D b;
    double res = 1e10;
    bool valid = false;
    size_t iter_num = 0;
};
struct Input
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    V3D acc;
    V3D gyro;
    Input() = default;
    Input(V3D &a, V3D &g) : acc(a), gyro(g) {}
    Input(double a1, double a2, double a3, double g1, double g2, double g3) : acc(a1, a2, a3), gyro(g1, g2, g3) {}
};
struct State
{
    static constexpr double gravity = 9.7913;
    M3D r_wi = M3D::Identity();
    V3D t_wi = V3D::Zero();
    M3D r_il = M3D::Identity();
    V3D t_il = V3D::Zero();
    V3D v = V3D::Zero();
    V3D bg = V3D::Zero();
    V3D ba = V3D::Zero();
    V3D g = V3D(0.0, 0.0, -gravity);

    void initGravityDir(const V3D &gravity_dir) { g = gravity_dir.normalized() * State::gravity; }

    /// @brief 把误差增量施加到滤波状态。看到 m_x += delta 时跳到这个重载，看旋转、位置与 S2 重力方向如何分别更新（第11章）。
    void operator+=(const V21D &delta);
    void operator+=(const V23D &delta);

    V21D operator-(const State &other) const;
    V23D minus23(const State &other) const;

    friend std::ostream &operator<<(std::ostream &os, const State &state);
};

/// @brief 能保存具有此签名的可调用对象。雷达处理器注册 lambda，滤波器迭代时以 m_loss_func(m_x, shared_data) 调用（18.4、18.5）。
using loss_func = std::function<void(State &, SharedState &)>;
using stop_func = std::function<bool(const V21D &)>;

class IESKF
{
public:
    IESKF();
    void setMaxIter(size_t iter) { m_max_iter = iter; }
    void setOnlineGravityEstimate(bool enable) { m_online_gravity_estimate = enable; }
    bool onlineGravityEstimate() const { return m_online_gravity_estimate; }
    void setLossFunction(loss_func func) { m_loss_func = func; }
    void setStopFunction(stop_func func) { m_stop_func = func; }

    /// @brief 用 IMU 输入、时间间隔 dt 和噪声矩阵 Q 传播状态与协方差。dt 按值传入，inp 和 Q 用 const 引用读取（第7章、8.2）。
    void predict(const Input &inp, double dt, const M12D &Q);

    /// @brief 反复调用已注册的观测函数，以有效的点到平面约束修正状态，再更新协方差。追踪 m_loss_func 的赋值，可找到观测代码（18.4、18.5）。
    void update();

    /// @brief 返回内部状态的可写引用。m_kf->x().bg = gyro_mean 会修改同一滤波器里的陀螺仪零偏（8.2 引用，第10章成员函数）。
    State &x() { return m_x; }
    const State &x() const { return m_x; }

    M23D &P() { return m_P; }
    const M23D &P() const { return m_P; }

private:
    size_t m_max_iter = 10;
    bool m_online_gravity_estimate = true;
    State m_x;
    M23D m_P;
    loss_func m_loss_func;
    stop_func m_stop_func;
    M23D m_F;
    M23X12D m_G;
};
