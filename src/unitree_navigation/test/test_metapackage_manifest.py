#!/usr/bin/env python3
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


class MetapackageManifestTest(unittest.TestCase):
    def setUp(self):
        self.root = ET.parse(PACKAGE_ROOT / "package.xml").getroot()

    def _exec_depends(self):
        return {element.text for element in self.root.findall("exec_depend")}

    def test_is_ros2_aggregate_package(self):
        export = self.root.find("export")
        self.assertIsNotNone(export)
        self.assertEqual("ament_cmake", export.findtext("build_type"))
        self.assertIsNone(export.find("metapackage"))

    def test_aggregates_current_runtime_stack_without_future_local_planner(self):
        expected = {
            "unitree_navigation_bringup",
            "unitree_navigation_msgs",
            "unitree_nav_safety",
            "unitree_topo_nav",
            "unitree_cmd_vel_bridge",
        }
        self.assertTrue(expected.issubset(self._exec_depends()))
        self.assertNotIn("unitree_local_planner", self._exec_depends())


if __name__ == "__main__":
    unittest.main()
