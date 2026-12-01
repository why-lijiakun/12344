#!/usr/bin/env python3
"""Static contract tests for the Task 12 command topic boundary."""

import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
TOPO_PACKAGE = REPO_ROOT / "src" / "unitree_topo_nav"


def _read(relative_path: str) -> str:
    return (TOPO_PACKAGE / relative_path).read_text(encoding="utf-8")


class CmdVelNavContractTest(unittest.TestCase):
    def test_topo_nav_defaults_to_pre_supervisor_command_topic(self):
        node_source = _read("src/topo_nav_node.cpp")
        g1_config = _read("config/topo_nav_g1.yaml")
        go2_config = _read("config/topo_nav_go2.yaml")

        self.assertIn('declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_nav")', node_source)
        self.assertIn('cmd_vel_topic: "/cmd_vel_nav"', g1_config)
        self.assertIn('cmd_vel_topic: "/cmd_vel_nav"', go2_config)
        self.assertNotIn('cmd_vel_topic: "/cmd_vel"', g1_config)
        self.assertNotIn('cmd_vel_topic: "/cmd_vel"', go2_config)

    def test_profile_launches_do_not_remap_topo_nav_back_to_final_cmd_vel(self):
        for launch_name in ("topo_nav_g1.launch.py", "topo_nav_go2.launch.py"):
            with self.subTest(launch_name=launch_name):
                launch_source = _read(f"launch/{launch_name}")
                self.assertNotIn('"cmd_vel_topic": "/cmd_vel"', launch_source)


if __name__ == "__main__":
    unittest.main()
