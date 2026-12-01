#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

#include "pgos/loop_region_confirmation.h"
#include "pgos/multi_resolution_ndt.h"
#include "pgos/ndt_map_code_descriptor.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;

CloudType::Ptr makeStructuredCloud()
{
    CloudType::Ptr cloud(new CloudType);
    const std::vector<Eigen::Vector3f> centers{
        {3.5F, 1.5F, 0.5F},   {6.5F, 2.5F, 1.5F},
        {2.5F, 7.5F, 0.5F},   {-3.5F, 5.5F, 2.5F},
        {-7.5F, 1.5F, 1.5F},  {-5.5F, -4.5F, 0.5F},
        {1.5F, -7.5F, 2.5F},  {7.5F, -4.5F, 1.5F}};
    for (size_t center_index = 0; center_index < centers.size(); ++center_index)
    {
        const Eigen::Vector3f &center = centers[center_index];
        for (int x = -2; x <= 2; ++x)
        {
            for (int y = -2; y <= 2; ++y)
            {
                for (int z = -2; z <= 2; ++z)
                {
                    PointType point;
                    point.x = center.x() + 0.04F * static_cast<float>(x);
                    point.y = center.y() + 0.04F * static_cast<float>(y);
                    point.z = center.z() +
                        0.02F * static_cast<float>(
                            z * static_cast<int>(center_index % 3U + 1U));
                    cloud->push_back(point);
                }
            }
        }
    }
    return cloud;
}
} // namespace

TEST(LoopRegionConfirmation, CountsSuccessfulDetectionsInSameRegion)
{
    LoopRegionConfirmation confirmation(3);
    const LoopTransformUncertainty uncertainty{0.2, 0.05};
    Eigen::Isometry3d correction = Eigen::Isometry3d::Identity();
    correction.translation() = Eigen::Vector3d(20.0, -3.0, 5.0);
    correction.linear() =
        Eigen::AngleAxisd(1.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    EXPECT_EQ(confirmation.observe(20, correction, uncertainty).count, 1U);
    correction.translation().x() += 0.05;
    EXPECT_EQ(confirmation.observe(22, correction, uncertainty).count, 2U);
    correction.translation().y() -= 0.05;
    const auto result = confirmation.observe(19, correction, uncertainty);
    EXPECT_EQ(result.count, 3U);
    EXPECT_TRUE(result.confirmed);
    EXPECT_TRUE(result.transform_consistency.consistent);

    EXPECT_EQ(confirmation.observe(100, correction, uncertainty).count, 1U);
    confirmation.reset();
    EXPECT_EQ(confirmation.observe(100, correction, uncertainty).count, 1U);
}

TEST(LoopRegionConfirmation, RejectsInconsistentCorrectionWithoutAbsoluteLimit)
{
    LoopRegionConfirmation confirmation(2);
    const LoopTransformUncertainty uncertainty{0.2, 0.05};
    Eigen::Isometry3d first = Eigen::Isometry3d::Identity();
    first.translation() = Eigen::Vector3d(50.0, -20.0, 12.0);
    first.linear() =
        Eigen::AngleAxisd(114.0 * kPi / 180.0,
                          Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    EXPECT_EQ(confirmation.observe(82, first, uncertainty).count, 1U);

    Eigen::Isometry3d inconsistent = first;
    inconsistent.linear() =
        Eigen::AngleAxisd(90.0 * kPi / 180.0,
                          Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const auto reset = confirmation.observe(78, inconsistent, uncertainty);
    EXPECT_EQ(reset.count, 1U);
    EXPECT_FALSE(reset.confirmed);
    EXPECT_FALSE(reset.transform_consistency.consistent);

    Eigen::Isometry3d consistent = inconsistent;
    consistent.translation().x() += 0.03;
    consistent.linear() =
        Eigen::AngleAxisd(89.0 * kPi / 180.0,
                          Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const auto accepted = confirmation.observe(79, consistent, uncertainty);
    EXPECT_EQ(accepted.count, 2U);
    EXPECT_TRUE(accepted.confirmed);
    EXPECT_TRUE(accepted.transform_consistency.consistent);
}

TEST(LoopTransformConsistency, UsesFitnessAndGeometryAsUncertainty)
{
    const auto uncertainty = estimateLoopTransformUncertainty(
        0.04, 0.5, 20.0);
    EXPECT_NEAR(uncertainty.translation_sigma, 0.2, 1e-9);
    EXPECT_GT(uncertainty.rotation_sigma, 0.0);

    Eigen::Isometry3d forward = Eigen::Isometry3d::Identity();
    forward.translation() = Eigen::Vector3d(8.0, -2.0, 3.0);
    const Eigen::Isometry3d reverse = forward.inverse();
    const auto closure = evaluateLoopTransformConsistency(
        forward.inverse(), uncertainty, reverse, uncertainty);
    EXPECT_TRUE(closure.valid);
    EXPECT_TRUE(closure.consistent);
    EXPECT_NEAR(closure.translation_error, 0.0, 1e-9);
    EXPECT_NEAR(closure.rotation_error, 0.0, 1e-9);
}

TEST(NdtMapCodeDescriptor, RetrievesRotatedPlaceAndProvidesYawHint)
{
    NdtMapCodeDescriptor descriptor;
    const CloudType::Ptr reference_cloud = makeStructuredCloud();
    const auto reference = descriptor.makeDescriptor(reference_cloud);
    ASSERT_TRUE(reference);
    ASSERT_FALSE(reference->empty());
    descriptor.addDescriptor(7, reference);

    const float yaw = static_cast<float>(kPi / 6.0);
    Eigen::Affine3f rotation = Eigen::Affine3f::Identity();
    rotation.rotate(Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()));
    CloudType::Ptr query_cloud(new CloudType);
    pcl::transformPointCloud(*reference_cloud, *query_cloud, rotation);
    const auto query = descriptor.makeDescriptor(query_cloud);
    ASSERT_TRUE(query);
    ASSERT_FALSE(query->empty());

    const auto matches = descriptor.detectCandidates(query, {7}, 2.0F, 5);
    ASSERT_EQ(matches.size(), 1U);
    EXPECT_EQ(matches.front().id, 7U);
    EXPECT_LT(matches.front().distance, 0.35F);
    EXPECT_NEAR(matches.front().yaw_hint_rad, -yaw,
                static_cast<float>(2.0 * kPi / 60.0));

    NdtMapCodeDescriptor::SearchDiagnostics diagnostics;
    const auto rejected = descriptor.detectCandidates(
        query, {7}, -1.0F, 5, &diagnostics);
    EXPECT_TRUE(rejected.empty());
    EXPECT_EQ(diagnostics.indexed_entries, 1U);
    EXPECT_EQ(diagnostics.compared_entries, 1U);
    ASSERT_TRUE(diagnostics.has_raw_best);
    EXPECT_EQ(diagnostics.raw_best_id, 7U);
    EXPECT_EQ(diagnostics.raw_best_geometric_rank, 1U);
    EXPECT_TRUE(std::isfinite(diagnostics.raw_best_distance));
}

TEST(MultiResolutionNdt, RejectsInvalidResolutionOrder)
{
    EXPECT_THROW(MultiResolutionNdt({}), std::invalid_argument);
    EXPECT_THROW(MultiResolutionNdt({1.0, 2.0}), std::invalid_argument);
    EXPECT_THROW(MultiResolutionNdt({2.0, 0.0}), std::invalid_argument);
}

TEST(MultiResolutionNdt, AlignsIdenticalStructuredCloud)
{
    MultiResolutionNdt ndt({2.0, 1.0, 0.5});
    const CloudType::Ptr cloud = makeStructuredCloud();
    const auto result = ndt.align(cloud, cloud, M4F::Identity());
    ASSERT_TRUE(result.converged);
    ASSERT_EQ(result.level_scores.size(), 3U);
    EXPECT_TRUE(result.final_transform.allFinite());
    EXPECT_LT(result.level_scores.back(), 1e-4);
}
