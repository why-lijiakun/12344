#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>

#include "unitree_topo_nav/topology_store.hpp"

namespace
{

TEST(TopologyStore, LoadsLegacyTopologyAndComputesDefaultEdgeWeight)
{
  const auto path = std::filesystem::temp_directory_path() / "legacy_topology.json";
  std::ofstream out(path);
  out << R"json({
    "map_name": "lab",
    "nodes": [
      {"name": "p1", "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0},
      {"name": "p2", "x": 3.0, "y": 4.0, "z": 0.0, "yaw": 1.57}
    ],
    "edges": [
      {"name": "p1_to_p2", "start_node": "p1", "end_node": "p2", "length": 0.0, "speed": 0.5}
    ]
  })json";
  out.close();

  const unitree_topo_nav::TopologyStore store;
  const auto topology = store.load(path);

  ASSERT_EQ(topology.map_name, "lab");
  ASSERT_EQ(topology.nodes.size(), 2U);
  ASSERT_EQ(topology.edges.size(), 1U);
  EXPECT_EQ(topology.nodes[1].name, "p2");
  EXPECT_DOUBLE_EQ(topology.nodes[1].pose.x, 3.0);
  EXPECT_DOUBLE_EQ(topology.nodes[1].pose.y, 4.0);
  EXPECT_NEAR(topology.nodes[1].pose.yaw, 1.57, 1e-9);
  EXPECT_EQ(topology.edges[0].start_node, "p1");
  EXPECT_EQ(topology.edges[0].end_node, "p2");
  EXPECT_NEAR(topology.edges[0].weight, 5.0, 1e-9);
  EXPECT_TRUE(topology.edges[0].bidirectional);
}

}  // namespace
