import unittest

from models import Node
from topology_geometry import nearest_node_distance, validate_min_waypoint_distance


class TopologyGeometryTest(unittest.TestCase):
    def test_rejects_waypoint_closer_than_one_meter(self):
        nodes = [Node(name="p1", x=0.0, y=0.0, z=0.0, yaw=0.0)]

        result = validate_min_waypoint_distance(nodes, x=0.6, y=0.0, z=0.0, min_distance=1.0)

        self.assertFalse(result.valid)
        self.assertEqual(result.nearest_node, "p1")
        self.assertAlmostEqual(result.distance, 0.6)

    def test_allows_waypoint_at_exactly_one_meter(self):
        nodes = [Node(name="p1", x=0.0, y=0.0, z=0.0, yaw=0.0)]

        result = validate_min_waypoint_distance(nodes, x=1.0, y=0.0, z=0.0, min_distance=1.0)

        self.assertTrue(result.valid)
        self.assertEqual(result.nearest_node, "p1")
        self.assertAlmostEqual(result.distance, 1.0)

    def test_nearest_node_distance_returns_none_for_empty_topology(self):
        self.assertIsNone(nearest_node_distance([], x=0.0, y=0.0, z=0.0))


if __name__ == "__main__":
    unittest.main()
