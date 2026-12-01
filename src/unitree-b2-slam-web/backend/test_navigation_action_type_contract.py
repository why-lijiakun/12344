import unittest
from pathlib import Path


BACKEND_DIR = Path(__file__).resolve().parent


class NavigationActionTypeContractTest(unittest.TestCase):
    def test_ros_adapter_uses_shared_navigation_action_type(self):
        source = (BACKEND_DIR / "ros_adapter.py").read_text(encoding="utf-8")

        self.assertIn("from unitree_navigation_msgs.action import NavigateToNode", source)
        self.assertNotIn("from unitree_topo_nav.action import NavigateToNode", source)
        self.assertIn("ActionClient(\n            self.node,\n            NavigateToNode,", source)
        self.assertIn("goal = NavigateToNode.Goal()", source)


if __name__ == "__main__":
    unittest.main()
