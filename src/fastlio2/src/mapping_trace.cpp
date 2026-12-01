#include "mapping_trace.h"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>

namespace
{
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
constexpr double missing = LidarDiagnostics::missing;

std::ofstream createFile(const std::filesystem::path &path)
{
    // Each run owns a newly created directory. Refuse accidental reuse.
    if (std::filesystem::exists(path))
        throw std::runtime_error("Diagnostic file already exists: " + path.string());
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path);
    file << std::setprecision(17);
    return file;
}
}

MappingTrace::MappingTrace(const std::string &directory)
{
    std::filesystem::create_directories(directory);
    frames_ = createFile(std::filesystem::path(directory) / "frames.csv");
    imu_ = createFile(std::filesystem::path(directory) / "imu.csv");
    imu_ << "stamp,ax,ay,az,gx,gy,gz\n";
    frames_ << "stamp,start,stage,process_ms,pending_scans,scan_points,imu_count,imu_max_dt_s,"
               "q_gyro,q_acc,q_bg,q_ba,lidar_weight,down,near,plane,n,iterations,first_rms_m,"
               "last_rms_m,last_p95_m,dp_m,drot_rad,x,y,z,qx,qy,qz,qw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz";
    for (const auto name : {"ax","ay","az","gx","gy","gz"}) frames_ << ",std_" << name;
    for (const auto name : {"prior_var","post_var"})
        for (int i = 0; i < 21; ++i) frames_ << "," << name << i;
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) frames_ << ",h" << i << j;
    for (int i = 1; i <= 6; ++i) frames_ << ",lambda" << i;
    frames_ << ",weak_tx,weak_ty,weak_tz,weak_translation_lambda" << std::endl;
}

void MappingTrace::imu(const IMUData &sample)
{
    imu_ << sample.time;
    for (double x : sample.acc) imu_ << ',' << x;
    for (double x : sample.gyro) imu_ << ',' << x;
    imu_ << std::endl;
}

visualization_msgs::msg::MarkerArray MappingTrace::frame(const SyncPackage &scan, BuilderStatus stage,
    bool initialized, IESKF &kf, const Config &config, double milliseconds, size_t pending_scans,
    const std::string &world, const builtin_interfaces::msg::Time &stamp)
{
    const LidarDiagnostics empty;
    const auto &m = stage == MAPPING ? measurement : empty;
    Vector6 sigma = Vector6::Constant(missing), mean = Vector6::Zero(), scatter = Vector6::Zero();
    double max_dt = missing;
    for (size_t i = 0; i < scan.imus.size(); ++i)
    {
        const auto &s = scan.imus[i];
        Vector6 v;
        v << s.acc, s.gyro;
        const Vector6 diff = v - mean;
        mean += diff / double(i + 1);
        scatter += diff.cwiseProduct(v - mean);
        if (i) max_dt = std::fmax(max_dt, s.time - scan.imus[i-1].time);
    }
    if (scan.imus.size() > 1)
        sigma = (scatter / double(scan.imus.size()-1)).cwiseMax(0).cwiseSqrt();

    Vector6 spectrum = Vector6::Constant(missing);
    V3D weak = V3D::Constant(missing);
    double weak_value = missing;
    if (m.inliers && config.lidar_cov_inv > 0.0 && m.information.allFinite())
    {
        Vector6 scale;
        scale << .2,.2,.2,1.,1.,1.; // Compare rotations using a fixed 5 m lever arm.
        const Matrix6 h = scale.asDiagonal() * m.information * scale.asDiagonal() /
                          (m.inliers * config.lidar_cov_inv);
        Eigen::SelfAdjointEigenSolver<Matrix6> pose(h, Eigen::EigenvaluesOnly);
        if (pose.info() == Eigen::Success) spectrum = pose.eigenvalues();
        const M3D cross = h.topRightCorner<3,3>();
        Eigen::SelfAdjointEigenSolver<M3D> rot(h.topLeftCorner<3,3>());
        const auto r = rot.eigenvalues();
        const double cutoff = 1e-12 * r.maxCoeff();
        V3D inverse = V3D::Zero();
        for (int i = 0; i < 3; ++i)
            if (r[i] > cutoff) inverse[i] = 1.0 / r[i];
        const M3D inverse_rot = rot.eigenvectors() * inverse.asDiagonal() * rot.eigenvectors().transpose();
        const M3D marginal = h.bottomRightCorner<3,3>() - cross.transpose() * inverse_rot * cross;
        Eigen::SelfAdjointEigenSolver<M3D> translation(marginal);
        if (translation.info() == Eigen::Success)
        {
            weak = translation.eigenvectors().col(0);
            weak_value = translation.eigenvalues()[0];
        }
    }
    const auto &x = kf.x();
    const Eigen::Quaterniond q(x.r_wi);
    frames_ << scan.cloud_end_time << ',' << scan.cloud_start_time << ',' << int(stage)
            << ',' << milliseconds << ',' << pending_scans << ',' << scan.cloud->size()
            << ',' << scan.imus.size() << ',' << max_dt
            << ',' << config.ng << ',' << config.na << ',' << config.nbg << ',' << config.nba
            << ',' << config.lidar_cov_inv << ',' << m.down << ',' << m.near << ',' << m.plane
            << ',' << m.inliers << ',' << m.iterations << ',' << m.first_rms << ',' << m.last_rms
            << ',' << m.p95 << ',' << m.correction_m << ',' << m.correction_rad;
    for (double v : x.t_wi) frames_ << ',' << v;
    for (double v : q.coeffs()) frames_ << ',' << v;
    for (const auto &vec : {x.v, x.bg, x.ba, V3D(sigma.head<3>()), V3D(sigma.tail<3>())})
        for (double v : vec) frames_ << ',' << v;
    for (double v : m.prior_variance) frames_ << ',' << v;
    for (int i = 0; i < 21; ++i) frames_ << ',' << (initialized ? kf.P()(i,i) : missing);
    for (int i = 0; i < 6; ++i)
        for (int j = i; j < 6; ++j) frames_ << ',' << (m.inliers ? m.information(i,j) : missing);
    for (double v : spectrum) frames_ << ',' << v;
    for (double v : weak) frames_ << ',' << v;
    frames_ << ',' << weak_value << std::endl;

    using Marker = visualization_msgs::msg::Marker;
    Marker label;
    label.header.frame_id = world;
    label.header.stamp = stamp;
    label.ns = "lio_health";
    label.type = Marker::TEXT_VIEW_FACING;
    label.pose.orientation.w = 1;
    label.pose.position.x = x.t_wi.x();
    label.pose.position.y = x.t_wi.y();
    label.pose.position.z = x.t_wi.z() + 1.8;
    label.scale.z = 0.30;
    label.color.r = label.color.g = label.color.b = label.color.a = 1;
    std::ostringstream msg;
    msg << std::fixed << std::setprecision(2) << "LIO " << milliseconds << " ms | points " << m.inliers
        << "/" << m.down << "\nRMS " << 100*m.last_rms << " cm | lambda min "
        << std::setprecision(3) << spectrum[0] << "\nZ sigma "
        << (initialized ? 1000*std::sqrt(kf.P()(5,5)) : missing) << " mm | acc/gyro SD "
        << sigma.head<3>().norm() << " / " << sigma.tail<3>().norm();
    label.text = msg.str();
    Marker arrow = label;
    arrow.id = 1;
    arrow.type = Marker::ARROW;
    arrow.pose.position.z = x.t_wi.z();
    arrow.scale.x = .06;
    arrow.scale.y = .15;
    arrow.scale.z = .22;
    arrow.color.g = .65;
    arrow.color.b = 0;
    arrow.text.clear();
    if (weak.allFinite())
    {
        geometry_msgs::msg::Point tip;
        tip.x = 2*weak.x(); tip.y = 2*weak.y(); tip.z = 2*weak.z();
        arrow.points = {geometry_msgs::msg::Point{}, tip};
    }
    else arrow.action = Marker::DELETE;
    visualization_msgs::msg::MarkerArray out;
    out.markers = {label, arrow};
    return out;
}
