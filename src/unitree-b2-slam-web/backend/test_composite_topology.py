import math
import tempfile
import unittest
from pathlib import Path

from composite_topology import (
    build_composite_topology,
    plan_composite_path,
    relative_map_transform,
    switch_arrival_residual,
    switch_target_anchor_pose,
)
from models import CompositePose, Edge, Node, TopologyMap


class CompositeTopologyTest(unittest.TestCase):
    def _source(self, root: Path, name: str, nodes, edges):
        directory = root / name
        directory.mkdir(parents=True)
        pcd = directory / "pgo_global_map.pcd"
        topology_path = directory / "topology.json"
        pcd.write_text("pcd", encoding="utf-8")
        topology_path.write_text("{}", encoding="utf-8")
        info = {
            "name": name,
            "dir": str(directory),
            "pcd_path": str(pcd),
            "topology_path": str(topology_path),
        }
        return info, TopologyMap(map_name=name, nodes=nodes, edges=edges, tasks=[])

    def test_relative_transform_aligns_full_anchor_pose(self):
        map1 = Node(name="a", x=4.0, y=1.0, z=2.0, roll=0.1, pitch=-0.2, yaw=0.7)
        map2 = Node(name="b", x=-2.0, y=3.0, z=0.5, roll=-0.2, pitch=0.1, yaw=-0.4)

        transform = relative_map_transform(map1, map2)

        from composite_topology import transform_pose
        aligned = transform_pose(transform, map2)
        self.assertAlmostEqual(aligned.x, map1.x, places=6)
        self.assertAlmostEqual(aligned.y, map1.y, places=6)
        self.assertAlmostEqual(aligned.z, map1.z, places=6)
        self.assertAlmostEqual(aligned.roll, map1.roll, places=6)
        self.assertAlmostEqual(aligned.pitch, map1.pitch, places=6)
        self.assertAlmostEqual(aligned.yaw, map1.yaw, places=6)

    def test_builds_suffixed_graph_and_switch_edge(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            info1, topo1 = self._source(
                root, "floor4",
                [Node(name="a0", x=0, y=0), Node(name="anchor", x=1, y=0, yaw=0.2)],
                [Edge(name="a", start_node="a0", end_node="anchor", length=1.0)],
            )
            info2, topo2 = self._source(
                root, "floor5",
                [Node(name="anchor", x=4, y=2, z=3, yaw=-0.5), Node(name="b0", x=5, y=2, z=3)],
                [Edge(name="b", start_node="anchor", end_node="b0", length=1.0)],
            )

            composite = build_composite_topology(
                "floor4_floor5", info1, topo1, "anchor", info2, topo2, "anchor")

            self.assertEqual({node.name for node in composite.nodes}, {"a0_map1", "anchor_map1", "anchor_map2", "b0_map2"})
            common = [node for node in composite.nodes if node.is_common_point]
            self.assertEqual(len(common), 2)
            switch = next(edge for edge in composite.edges if edge.edge_type == "map_switch")
            self.assertEqual(switch.start_node, "anchor_map1")
            self.assertEqual(switch.end_node, "anchor_map2")
            self.assertEqual(plan_composite_path(composite, "a0_map1", "b0_map2"), [
                "a0_map1", "anchor_map1", "anchor_map2", "b0_map2"
            ])

    def test_switch_seed_is_recorded_target_anchor(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            info1, topo1 = self._source(
                root, "floor4",
                [Node(name="a0", x=0, y=0), Node(name="anchor", x=1, y=0, yaw=0.2)],
                [Edge(name="a", start_node="a0", end_node="anchor", length=1.0)],
            )
            info2, topo2 = self._source(
                root, "floor5",
                [Node(name="anchor", x=4, y=2, z=3, yaw=-0.5), Node(name="b0", x=5, y=2, z=3)],
                [Edge(name="b", start_node="anchor", end_node="b0", length=1.0)],
            )
            composite = build_composite_topology(
                "floor4_floor5", info1, topo1, "anchor", info2, topo2, "anchor")

            seed = switch_target_anchor_pose(composite, "anchor_map2")

            self.assertAlmostEqual(seed.x, 4.0)
            self.assertAlmostEqual(seed.y, 2.0)
            self.assertAlmostEqual(seed.z, 3.0)
            self.assertAlmostEqual(seed.yaw, -0.5)

    def test_switch_arrival_residual_is_source_body_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            info1, topo1 = self._source(
                root, "floor4",
                [Node(name="a0", x=0, y=0), Node(name="anchor", x=1, y=0, yaw=0.2)],
                [Edge(name="a", start_node="a0", end_node="anchor", length=1.0)],
            )
            info2, topo2 = self._source(
                root, "floor5",
                [Node(name="anchor", x=4, y=2, z=3, yaw=-0.5), Node(name="b0", x=5, y=2, z=3)],
                [Edge(name="b", start_node="anchor", end_node="b0", length=1.0)],
            )
            composite = build_composite_topology(
                "floor4_floor5", info1, topo1, "anchor", info2, topo2, "anchor")
            current = CompositePose(x=1.1, y=0.2, z=0.0, roll=0.0, pitch=0.0, yaw=0.35)

            residual = switch_arrival_residual(composite, "anchor_map1", current)

            expected_x = 0.1 * math.cos(0.2) + 0.2 * math.sin(0.2)
            expected_y = -0.1 * math.sin(0.2) + 0.2 * math.cos(0.2)
            self.assertAlmostEqual(residual.local_x, expected_x)
            self.assertAlmostEqual(residual.local_y, expected_y)
            self.assertAlmostEqual(residual.yaw, 0.15)
            self.assertAlmostEqual(residual.distance_xy, math.hypot(expected_x, expected_y))


if __name__ == "__main__":
    unittest.main()
