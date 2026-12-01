#include <filesystem>
#include <string>

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include "icp_localizer.h"

namespace
{

std::filesystem::path writeMap(const std::string & name, float offset)
{
  const auto path = std::filesystem::temp_directory_path() / name;
  CloudType cloud;
  for (int index = 0; index < 20; ++index) {
    PointType point;
    point.x = offset + static_cast<float>(index) * 0.2F;
    point.y = static_cast<float>(index % 4) * 0.2F;
    point.z = static_cast<float>(index % 3) * 0.1F;
    point.intensity = static_cast<float>(index);
    cloud.push_back(point);
  }
  pcl::io::savePCDFileBinary(path.string(), cloud);
  return path;
}

TEST(IcpMapCache, PreloadsTwoMapsAndSwitchesActiveTargetsWithoutReload)
{
  ICPConfig config;
  config.refine_map_resolution = 0.0;
  config.rough_map_resolution = 0.0;
  config.submap.radius_m = 2.5;
  ICPLocalizer localizer(config);
  const auto map_a = writeMap("localizer_cache_map_a.pcd", 0.0F);
  const auto map_b = writeMap("localizer_cache_map_b.pcd", 10.0F);

  ASSERT_TRUE(localizer.loadMap(map_a.string()));
  const auto generation_a = localizer.mapGeneration();
  ASSERT_TRUE(localizer.prepareTarget(M4F::Identity(), 1.0, true));
  const auto submap_a = localizer.activeSubmap();
  ASSERT_TRUE(submap_a);
  EXPECT_EQ(submap_a->map_generation, generation_a);

  ASSERT_TRUE(localizer.preloadMap(map_b.string()));
  EXPECT_EQ(localizer.cachedMapCount(), 2U);
  EXPECT_EQ(localizer.activeMapPath(), map_a.string());
  EXPECT_EQ(localizer.mapGeneration(), generation_a);

  ASSERT_TRUE(localizer.activateMap(map_b.string()));
  EXPECT_EQ(localizer.activeMapPath(), map_b.string());
  EXPECT_GT(localizer.mapGeneration(), generation_a);
  EXPECT_FALSE(localizer.activeSubmap());
  M4F map_b_guess = M4F::Identity();
  map_b_guess(0, 3) = 11.0F;
  ASSERT_TRUE(localizer.prepareTarget(map_b_guess, 2.0, true));
  const auto submap_b = localizer.activeSubmap();
  ASSERT_TRUE(submap_b);
  EXPECT_GT(submap_b->map_generation, submap_a->map_generation);
  ASSERT_FALSE(submap_b->rough_cloud->empty());
  for (const auto & point : *submap_b->rough_cloud) {
    EXPECT_GT(point.x, 5.0F);
  }

  ASSERT_TRUE(localizer.activateMap(map_a.string()));
  EXPECT_EQ(localizer.activeMapPath(), map_a.string());
  EXPECT_FALSE(localizer.activeSubmap());
}

}  // namespace
