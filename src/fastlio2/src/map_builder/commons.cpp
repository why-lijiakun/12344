#include "commons.h"
#include <Eigen/Eigenvalues>
#include <cmath>

bool esti_plane(PointVec &points, const double &thresh, V4D &out)
{
    Eigen::MatrixXd A(points.size(), 3);
    Eigen::MatrixXd b(points.size(), 1);
    A.setZero();
    b.setOnes();
    b *= -1.0;
    for (size_t i = 0; i < points.size(); i++)
    {
        A(i, 0) = points[i].x;
        A(i, 1) = points[i].y;
        A(i, 2) = points[i].z;
    }
    V3D normvec = A.colPivHouseholderQr().solve(b);
    double norm = normvec.norm();
    out[0] = normvec(0) / norm;
    out[1] = normvec(1) / norm;
    out[2] = normvec(2) / norm;
    out[3] = 1.0 / norm;
    for (size_t j = 0; j < points.size(); j++)
    {
        if (std::fabs(out(0) * points[j].x + out(1) * points[j].y + out(2) * points[j].z + out(3)) > thresh)
        {
            return false;
        }
    }
    return true;
}

bool esti_plane_pca(const PointVec &points, double max_dist_thresh, double min_planarity_ratio, V4D &out, double *out_lambda0)
{
    const size_t n = points.size();
    if (n < 3)
        return false;

    V3D mean = V3D::Zero();
    for (size_t i = 0; i < n; ++i)
    {
        mean.x() += points[i].x;
        mean.y() += points[i].y;
        mean.z() += points[i].z;
    }
    mean /= static_cast<double>(n);

    M3D cov = M3D::Zero();
    for (size_t i = 0; i < n; ++i)
    {
        const V3D d(points[i].x - mean.x(), points[i].y - mean.y(), points[i].z - mean.z());
        cov.noalias() += d * d.transpose();
    }
    cov /= static_cast<double>(n);

    Eigen::SelfAdjointEigenSolver<M3D> solver(cov);
    if (solver.info() != Eigen::Success)
        return false;

    const V3D evals = solver.eigenvalues(); // 升序: lambda_0 <= lambda_1 <= lambda_2
    if (!evals.allFinite() || evals(2) < 1e-6)
        return false;

    // 反共线退化门控：单扫描线点集满足 lambda_1 / lambda_2 ~ 0，必须剔除以防止生成虚假 Z 轴法向
    if (evals(1) < min_planarity_ratio * evals(2))
        return false;

    V3D normal = solver.eigenvectors().col(0);
    const double d_coeff = -normal.dot(mean);
    if (d_coeff < 0.0)
    {
        normal = -normal;
    }
    out << normal.x(), normal.y(), normal.z(), -normal.dot(mean);

    for (size_t j = 0; j < n; ++j)
    {
        const double dist = std::fabs(out(0) * points[j].x + out(1) * points[j].y + out(2) * points[j].z + out(3));
        if (dist > max_dist_thresh)
            return false;
    }
    if (out_lambda0)
        *out_lambda0 = std::max(0.0, evals(0));
    return true;
}

float sq_dist(const PointType &p1, const PointType &p2)
{
    return (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z);
}