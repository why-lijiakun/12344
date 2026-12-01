#include <cmath>
#include <gtest/gtest.h>

#include "map_builder/adaptive_voxel_grid.h"
#include "map_builder/commons.h"

namespace
{

TEST(AdaptiveVoxelAndPcaPlane, RejectsCollinearSingleScanLineAndAcceptsTruePlane)
{
    PointVec collinear;
    for (int i = 0; i < 5; ++i)
    {
        PointType p;
        p.x = 12.0f + 0.35f * static_cast<float>(i);
        p.y = 3.0f + 0.15f * static_cast<float>(i);
        p.z = -0.55f;
        collinear.push_back(p);
    }
    V4D plane_coeff = V4D::Zero();
    double lambda0 = -1.0;
    EXPECT_FALSE(esti_plane_pca(collinear, 0.09, 0.03, plane_coeff, &lambda0));

    PointVec true_ground;
    const double coords[5][2] = {
        {10.0, 0.0}, {10.4, 0.0}, {9.7, 0.25}, {10.2, -0.28}, {10.1, 0.12}};
    for (const auto &xy : coords)
    {
        PointType p;
        p.x = static_cast<float>(xy[0]);
        p.y = static_cast<float>(xy[1]);
        p.z = -0.52f;
        true_ground.push_back(p);
    }
    ASSERT_TRUE(esti_plane_pca(true_ground, 0.09, 0.03, plane_coeff, &lambda0));
    EXPECT_NEAR(std::abs(plane_coeff(2)), 1.0, 1e-5);
    EXPECT_NEAR(lambda0, 0.0, 1e-8);
}

TEST(AdaptiveVoxelAndPcaPlane, HandlesPitchedSensorGroundAndLargeCampusCoordinatesWithoutOverflow)
{
    CloudType dense;
    // 模拟雷达向下俯仰 15.4 度时 0~25m 平整地面与侧墙点
    const double pitch = 15.4 * M_PI / 180.0;
    const Eigen::Matrix3d r_wl = Eigen::AngleAxisd(pitch, V3D::UnitY()).toRotationMatrix();
    const V3D up_in_lidar = r_wl.transpose() * V3D::UnitZ();

    for (int ix = 4; ix <= 220; ++ix)
    {
        for (int iy = -30; iy <= 30; ++iy)
        {
            const V3D p_world(0.1 * ix, 0.1 * iy, -0.55);
            const V3D p_lidar = r_wl.transpose() * p_world;
            PointType pt;
            pt.x = static_cast<float>(p_lidar.x());
            pt.y = static_cast<float>(p_lidar.y());
            pt.z = static_cast<float>(p_lidar.z());
            pt.curvature = 12.5f;
            dense.push_back(pt);
        }
    }

    fastlio2::AdaptiveVoxelConfig cfg;
    cfg.target_points = 1500;
    fastlio2::AdaptiveVoxelGrid grid(cfg);
    CloudType out1, out2;
    grid.filter(dense, up_in_lidar, out1);
    ASSERT_FALSE(out1.empty());
    EXPECT_LT(out1.size(), dense.size());

    // 验证闭环比例尺在点数超标时自动放大体素以压低点数
    if (out1.size() > static_cast<size_t>(cfg.target_points))
    {
        EXPECT_GT(grid.currentScale(), 1.0);
        grid.filter(dense, up_in_lidar, out2);
        EXPECT_LE(out2.size(), out1.size());
    }

    // 验证 5km 超大坐标范围下 64位哈希均匀体素无 INT32 溢出
    CloudType huge_campus;
    for (int i = 0; i < 100; ++i)
    {
        PointType p;
        p.x = -2500.0f + 50.0f * static_cast<float>(i);
        p.y = -2500.0f + 50.0f * static_cast<float>(i);
        p.z = -30.0f + 0.6f * static_cast<float>(i);
        huge_campus.push_back(p);
    }
    CloudType uniform_out;
    fastlio2::AdaptiveVoxelGrid::downsampleUniform(huge_campus, 0.15, uniform_out);
    EXPECT_EQ(uniform_out.size(), 100U);
}

} // namespace
