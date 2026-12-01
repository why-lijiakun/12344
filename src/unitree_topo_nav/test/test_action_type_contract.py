#!/usr/bin/env python3
"""Static contract tests for the runtime NavigateToNode action type."""

import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
TOPO_PACKAGE = REPO_ROOT / "src" / "unitree_topo_nav"


def _read(relative_path: str) -> str:
    return (TOPO_PACKAGE / relative_path).read_text(encoding="utf-8")


class ActionTypeContractTest(unittest.TestCase):
    def test_topo_nav_runtime_uses_navigation_msgs_action_only(self):
        node_source = _read("src/topo_nav_node.cpp")
        integration_test = _read("test/test_navigation_action_integration.py")

        self.assertIn('unitree_navigation_msgs/action/navigate_to_node.hpp', node_source)
        self.assertNotIn('unitree_topo_nav/action/navigate_to_node.hpp', node_source)
        self.assertIn('from unitree_navigation_msgs.action import NavigateToNode', integration_test)
        self.assertNotIn('from unitree_topo_nav.action import NavigateToNode', integration_test)

    def test_topo_nav_package_no_longer_generates_navigate_action(self):
        cmake = _read("CMakeLists.txt")
        package_xml = _read("package.xml")

        self.assertFalse((TOPO_PACKAGE / "action" / "NavigateToNode.action").exists())
        self.assertNotIn('"action/NavigateToNode.action"', cmake)
        self.assertIn('"srv/PlanPath.srv"', cmake)
        self.assertIn("<depend>unitree_navigation_msgs</depend>", package_xml)


if __name__ == "__main__":
    unittest.main()
