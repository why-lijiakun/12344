#include "ieskf.h"

#include <algorithm>
#include <cmath>
#include <Eigen/Cholesky>
#include <type_traits>
#include <utility>

namespace
{

M3D skewSymmetric(const V3D &v)
{
    M3D m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

M3D leftJacobianSO3(const V3D &phi)
{
    const double theta_sq = phi.squaredNorm();
    const M3D phi_hat = skewSymmetric(phi);
    const M3D phi_hat_sq = phi_hat * phi_hat;

    M3D J = M3D::Identity();
    if (theta_sq < 1e-12) {
        J += 0.5 * phi_hat + (1.0 / 6.0) * phi_hat_sq;
        return J;
    }

    const double theta = std::sqrt(theta_sq);
    const double a = (1.0 - std::cos(theta)) / theta_sq;
    const double b = (theta - std::sin(theta)) / (theta_sq * theta);
    J += a * phi_hat + b * phi_hat_sq;
    return J;
}

M3D leftJacobianInverseSO3(const V3D &phi)
{
    const double theta_sq = phi.squaredNorm();
    const M3D phi_hat = skewSymmetric(phi);
    const M3D phi_hat_sq = phi_hat * phi_hat;

    M3D J_inv = M3D::Identity();
    if (theta_sq < 1e-12) {
        J_inv -= 0.5 * phi_hat + (1.0 / 12.0) * phi_hat_sq;
        return J_inv;
    }

    const double theta = std::sqrt(theta_sq);
    const double half_theta = 0.5 * theta;
    const double cot_half_theta = std::cos(half_theta) / std::sin(half_theta);
    const double c = (1.0 / theta_sq) - (0.5 * cot_half_theta / theta);
    J_inv -= 0.5 * phi_hat;
    J_inv += c * phi_hat_sq;
    return J_inv;
}

template <typename T, typename = void>
struct has_left_jacobian : std::false_type
{
};

template <typename T>
struct has_left_jacobian<T, std::void_t<decltype(T::leftJacobian(std::declval<V3D>()))>> : std::true_type
{
};

template <typename T, typename = void>
struct has_left_jacobian_inverse : std::false_type
{
};

template <typename T>
struct has_left_jacobian_inverse<T, std::void_t<decltype(T::leftJacobianInverse(std::declval<V3D>()))>> : std::true_type
{
};

template <typename T>
M3D jrImpl(const V3D &inp, std::true_type)
{
    return T::leftJacobian(inp).transpose();
}

template <typename T>
M3D jrImpl(const V3D &inp, std::false_type)
{
    return leftJacobianSO3(inp).transpose();
}

template <typename T>
M3D jrInvImpl(const V3D &inp, std::true_type)
{
    return T::leftJacobianInverse(inp).transpose();
}

template <typename T>
M3D jrInvImpl(const V3D &inp, std::false_type)
{
    return leftJacobianInverseSO3(inp).transpose();
}

}  // namespace

M3D Jr(const V3D &inp)
{
    return jrImpl<Sophus::SO3d>(inp, has_left_jacobian<Sophus::SO3d>{});
}
M3D JrInv(const V3D &inp)
{
    return jrInvImpl<Sophus::SO3d>(inp, has_left_jacobian_inverse<Sophus::SO3d>{});
}

Eigen::Matrix<double, 3, 2> gravityBasis(const V3D &g)
{
    const double norm = g.norm();
    const V3D u = (norm > 1e-12) ? (g / norm) : V3D(0.0, 0.0, -1.0);
    if (u.z() < 0.999999)
    {
        const double d = 1.0 - u.z();
        Eigen::Matrix<double, 3, 2> B;
        B(0, 0) = 1.0 - (u.x() * u.x()) / d;
        B(1, 0) = -(u.x() * u.y()) / d;
        B(2, 0) = u.x();
        B(0, 1) = -(u.x() * u.y()) / d;
        B(1, 1) = 1.0 - (u.y() * u.y()) / d;
        B(2, 1) = u.y();
        return B;
    }
    const M3D R = Eigen::Quaterniond::FromTwoVectors(V3D(0.0, 0.0, -1.0), u).toRotationMatrix();
    return R.leftCols<2>();
}

namespace
{
Eigen::Matrix2d gravityBoxminusJacobian(const V3D &g_cur, const V3D &g_ref)
{
    const V3D u_cur = g_cur.normalized();
    const V3D u_ref = g_ref.normalized();
    const Eigen::Matrix<double, 3, 2> B_cur = gravityBasis(g_cur);
    const Eigen::Matrix<double, 3, 2> B_ref = gravityBasis(g_ref);
    const Eigen::Matrix<double, 3, 2> du = -skewSymmetric(u_cur) * B_cur;
    const Eigen::Matrix<double, 3, 2> dc = skewSymmetric(u_ref) * du;
    const Eigen::Matrix<double, 1, 2> dc0 = u_ref.transpose() * du;

    const V3D c = u_ref.cross(u_cur);
    const double s = c.norm();
    const double c0 = std::clamp(u_ref.dot(u_cur), -1.0, 1.0);
    if (s < 1e-7)
    {
        return B_ref.transpose() * dc;
    }
    const double theta = std::atan2(s, c0);
    const Eigen::Matrix<double, 1, 2> ds = (c.transpose() / s) * dc;
    const Eigen::Matrix<double, 1, 2> dtheta = c0 * ds - s * dc0;
    const Eigen::Matrix<double, 3, 2> domega =
        (theta / s) * dc + c * ((s * dtheta - theta * ds) / (s * s));
    return B_ref.transpose() * domega;
}
} // namespace

void State::operator+=(const V21D &delta)
{
    V23D full = V23D::Zero();
    full.head<21>() = delta;
    *this += full;
}

void State::operator+=(const V23D &delta)
{
    r_wi *= Sophus::SO3d::exp(delta.segment<3>(0)).matrix();
    t_wi += delta.segment<3>(3);
    r_il *= Sophus::SO3d::exp(delta.segment<3>(6)).matrix();
    t_il += delta.segment<3>(9);
    v += delta.segment<3>(12);
    bg += delta.segment<3>(15);
    ba += delta.segment<3>(18);
    const Eigen::Vector2d dg = delta.segment<2>(21);
    if (dg.squaredNorm() > 0.0)
    {
        const V3D omega = gravityBasis(g) * dg;
        g = (Sophus::SO3d::exp(omega).matrix() * g).normalized() * State::gravity;
    }
}

V23D State::minus23(const State &other) const
{
    V23D delta = V23D::Zero();
    delta.segment<3>(0) = Sophus::SO3d(other.r_wi.transpose() * r_wi).log();
    delta.segment<3>(3) = t_wi - other.t_wi;
    delta.segment<3>(6) = Sophus::SO3d(other.r_il.transpose() * r_il).log();
    delta.segment<3>(9) = t_il - other.t_il;
    delta.segment<3>(12) = v - other.v;
    delta.segment<3>(15) = bg - other.bg;
    delta.segment<3>(18) = ba - other.ba;

    const V3D u_cur = g.normalized();
    const V3D u_ref = other.g.normalized();
    const V3D cross_vec = u_ref.cross(u_cur);
    const double sin_theta = cross_vec.norm();
    const double cos_theta = std::clamp(u_ref.dot(u_cur), -1.0, 1.0);
    V3D omega = V3D::Zero();
    if (sin_theta > 1e-12)
    {
        const double theta = std::atan2(sin_theta, cos_theta);
        omega = (theta / sin_theta) * cross_vec;
    }
    else if (cos_theta < 0.0)
    {
        omega = gravityBasis(other.g).col(0) * 3.14159265358979323846;
    }
    delta.segment<2>(21) = gravityBasis(other.g).transpose() * omega;
    return delta;
}

V21D State::operator-(const State &other) const
{
    return minus23(other).head<21>();
}

std::ostream &operator<<(std::ostream &os, const State &state)
{
    os << "==============START===============" << std::endl;
    os << "r_wi: " << state.r_wi.eulerAngles(2, 1, 0).transpose() << std::endl;
    os << "t_il: " << state.t_il.transpose() << std::endl;
    os << "r_il: " << state.r_il.eulerAngles(2, 1, 0).transpose() << std::endl;
    os << "t_wi: " << state.t_wi.transpose() << std::endl;
    os << "v: " << state.v.transpose() << std::endl;
    os << "bg: " << state.bg.transpose() << std::endl;
    os << "ba: " << state.ba.transpose() << std::endl;
    os << "g: " << state.g.transpose() << std::endl;
    os << "===============END================" << std::endl;

    return os;
}

IESKF::IESKF()
{
    m_P = M23D::Identity() * 1e-4;
    m_F.setIdentity();
    m_G.setZero();
}

void IESKF::predict(const Input &inp, double dt, const M12D &Q)
{
    if (dt <= 0.0)
        return;
    V23D delta = V23D::Zero();
    delta.segment<3>(0) = (inp.gyro - m_x.bg) * dt;
    delta.segment<3>(3) = m_x.v * dt;
    delta.segment<3>(12) = (m_x.r_wi * (inp.acc - m_x.ba) + m_x.g) * dt;

    m_F.setIdentity();
    m_F.block<3, 3>(0, 0) = Sophus::SO3d::exp(-(inp.gyro - m_x.bg) * dt).matrix();
    m_F.block<3, 3>(0, 15) = -Jr((inp.gyro - m_x.bg) * dt) * dt;
    m_F.block<3, 3>(3, 12) = Eigen::Matrix3d::Identity() * dt;
    m_F.block<3, 3>(12, 0) = -m_x.r_wi * Sophus::SO3d::hat(inp.acc - m_x.ba) * dt;
    m_F.block<3, 3>(12, 18) = -m_x.r_wi * dt;
    if (m_online_gravity_estimate)
    {
        m_F.block<3, 2>(12, 21) = -Sophus::SO3d::hat(m_x.g) * gravityBasis(m_x.g) * dt;
    }

    m_G.setZero();
    m_G.block<3, 3>(0, 0) = -Jr((inp.gyro - m_x.bg) * dt) * dt;
    m_G.block<3, 3>(12, 3) = -m_x.r_wi * dt;
    m_G.block<3, 3>(15, 6) = Eigen::Matrix3d::Identity() * dt;
    m_G.block<3, 3>(18, 9) = Eigen::Matrix3d::Identity() * dt;

    m_x += delta;
    m_P = m_F * m_P * m_F.transpose() + m_G * Q * m_G.transpose();
    m_P = 0.5 * (m_P + m_P.transpose());
}

void IESKF::update()
{
    State predict_x = m_x;
    SharedState shared_data;
    shared_data.iter_num = 0;
    shared_data.res = 1e10;
    V23D step = V23D::Zero();
    V23D residual_prior = V23D::Zero();
    M23D H = M23D::Identity();
    V23D b = V23D::Zero();

    M23D P_reg = 0.5 * (m_P + m_P.transpose());
    for (int i = 0; i < 23; ++i)
    {
        if (P_reg(i, i) < 1e-12)
            P_reg(i, i) = 1e-12;
    }
    const Eigen::LDLT<M23D> P_ldlt(P_reg);
    const M23D P_inv = P_ldlt.solve(M23D::Identity());

    for (size_t i = 0; i < m_max_iter; i++)
    {
        m_loss_func(m_x, shared_data);
        if (!shared_data.valid)
            break;
        H.setZero();
        b.setZero();
        residual_prior = m_x.minus23(predict_x);
        M23D J = M23D::Identity();
        J.block<3, 3>(0, 0) = JrInv(residual_prior.segment<3>(0));
        J.block<3, 3>(6, 6) = JrInv(residual_prior.segment<3>(6));
        if (m_online_gravity_estimate)
        {
            J.block<2, 2>(21, 21) = gravityBoxminusJacobian(m_x.g, predict_x.g);
        }
        H.noalias() += J.transpose() * P_inv * J;
        b.noalias() += J.transpose() * P_inv * residual_prior;

        H.block<12, 12>(0, 0) += shared_data.H;
        b.block<12, 1>(0, 0) += shared_data.b;
        if (!m_online_gravity_estimate)
        {
            H.block<2, 23>(21, 0).setZero();
            H.block<23, 2>(0, 21).setZero();
            H.block<2, 2>(21, 21) = Eigen::Matrix2d::Identity() * 1e12;
            b.segment<2>(21).setZero();
        }

        step = -H.ldlt().solve(b);
        if (!m_online_gravity_estimate)
            step.segment<2>(21).setZero();

        m_x += step;
        shared_data.iter_num += 1;

        if (m_stop_func && m_stop_func(step.head<21>()))
            break;
    }

    if (shared_data.iter_num == 0)
        return;

    M23D L = M23D::Identity();
    L.block<3, 3>(0, 0) = Jr(step.segment<3>(0));
    L.block<3, 3>(6, 6) = Jr(step.segment<3>(6));
    if (m_online_gravity_estimate)
    {
        const Eigen::Matrix2d J_g = gravityBoxminusJacobian(m_x.g, predict_x.g);
        if (std::abs(J_g.determinant()) > 1e-9)
            L.block<2, 2>(21, 21) = J_g.inverse();
    }
    const M23D H_inv = H.ldlt().solve(M23D::Identity());
    m_P = L * H_inv * L.transpose();
    if (!m_online_gravity_estimate)
    {
        m_P.block<2, 23>(21, 0).setZero();
        m_P.block<23, 2>(0, 21).setZero();
        m_P.block<2, 2>(21, 21) = Eigen::Matrix2d::Identity() * 1e-12;
    }
    m_P = 0.5 * (m_P + m_P.transpose());
}
