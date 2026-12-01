#!/usr/bin/env python3
import importlib.util
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from launch.actions import DeclareLaunchArgument


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
TOPO_NAV_ROOT = PACKAGE_ROOT.parent / "unitree_topo_nav"
ROBOT_PROFILES = ("g1", "go2", "a2")


def _load_launch_module(path):
    spec = importlib.util.spec_from_file_location(path.stem.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _launch_arguments(launch_description):
    return {
        action.name: action
        for action in launch_description.entities
        if isinstance(action, DeclareLaunchArgument)
    }


def _default_text(action):
    values = action.default_value
    if values is None:
        return ""
    if not isinstance(values, (list, tuple)):
        values = [values]
    parts = []
    for value in values:
        parts.append(getattr(value, "text", str(value)))
    return "".join(parts)


class BringupContractTest(unittest.TestCase):
    COMMON_ARGUMENTS = {
        "robot_profile",
        "map_dir",
        "map_basename",
        "topology_file",
        "topo_nav_params_file",
        "start_localizer",
        "start_topo_nav",
        "start_safety_supervisor",
        "start_local_planner",
        "start_bridge",
        "safety_profile",
        "use_sim_time",
    }

    def test_package_manifest_lists_runtime_dependencies_without_future_local_planner(self):
        root = ET.parse(PACKAGE_ROOT / "package.xml").getroot()
        exec_depends = {element.text for element in root.findall("exec_depend")}
        expected = {
            "fastlio2",
            "localizer",
            "launch",
            "launch_ros",
            "unitree_cmd_vel_bridge",
            "unitree_nav_safety",
            "unitree_navigation_msgs",
            "unitree_topo_nav",
        }
        self.assertTrue(expected.issubset(exec_depends))
        self.assertNotIn("unitree_local_planner", exec_depends)

    def test_profiles_define_launch_files_and_runtime_defaults(self):
        for robot_profile in ROBOT_PROFILES:
            with self.subTest(robot_profile=robot_profile):
                path = PACKAGE_ROOT / "config" / "profiles" / f"{robot_profile}.yaml"
                data = yaml.safe_load(path.read_text(encoding="utf-8"))
                self.assertEqual(robot_profile, data["robot_profile"])
                self.assertEqual(
                    f"topo_nav_{robot_profile}.launch.py",
                    data["topo_nav"]["launch_file"],
                )
                self.assertEqual(
                    f"topo_nav_{robot_profile}.yaml",
                    data["topo_nav"]["params_file"],
                )
                self.assertTrue(data["default_start"]["bridge"])
                self.assertFalse(data["default_start"]["local_planner"])
                self.assertTrue(data["default_start"]["safety_supervisor"])

    def test_unified_launch_defaults_to_supervised_bridge(self):
        module = _load_launch_module(PACKAGE_ROOT / "launch" / "navigation.launch.py")
        arguments = _launch_arguments(module.generate_launch_description())
        self.assertTrue(self.COMMON_ARGUMENTS.issubset(arguments.keys()))
        self.assertEqual("g1", _default_text(arguments["robot_profile"]))
        self.assertEqual("true", _default_text(arguments["start_bridge"]))
        self.assertEqual("false", _default_text(arguments["start_local_planner"]))
        self.assertEqual("true", _default_text(arguments["start_safety_supervisor"]))

    def test_profile_launch_wrappers_pin_robot_profile(self):
        for robot_profile in ROBOT_PROFILES:
            with self.subTest(robot_profile=robot_profile):
                module = _load_launch_module(
                    PACKAGE_ROOT / "launch" / f"navigation_{robot_profile}.launch.py"
                )
                arguments = _launch_arguments(module.generate_launch_description())
                self.assertTrue(self.COMMON_ARGUMENTS.issubset(arguments.keys()))
                self.assertEqual(robot_profile, _default_text(arguments["robot_profile"]))
                self.assertEqual("true", _default_text(arguments["start_bridge"]))
                self.assertEqual("false", _default_text(arguments["start_local_planner"]))
                self.assertEqual("true", _default_text(arguments["start_safety_supervisor"]))

    def test_profile_topo_launch_declares_profile_bridge_argument(self):
        for robot_profile in ROBOT_PROFILES:
            with self.subTest(robot_profile=robot_profile):
                profile_path = PACKAGE_ROOT / "config" / "profiles" / f"{robot_profile}.yaml"
                profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
                topo_launch = TOPO_NAV_ROOT / "launch" / profile["topo_nav"]["launch_file"]
                module = _load_launch_module(topo_launch)
                arguments = _launch_arguments(module.generate_launch_description())
                self.assertIn(f"start_{robot_profile}_bridge", arguments)

    def test_profile_validation_rejects_future_components_and_uncalibrated_production(self):
        from unitree_navigation_bringup import profile_validation

        profile = profile_validation.load_profile_file(
            PACKAGE_ROOT / "config" / "profiles" / "g1.yaml"
        )
        profile_validation.validate_safety_profile(profile, "test")
        with self.assertRaisesRegex(RuntimeError, "thresholds_calibrated"):
            profile_validation.validate_safety_profile(profile, "production")
        profile_validation.validate_requested_components(
            start_safety_supervisor=True,
            start_local_planner=False,
        )
        with self.assertRaisesRegex(RuntimeError, "start_safety_supervisor"):
            profile_validation.validate_requested_components(
                start_safety_supervisor=False,
                start_local_planner=False,
                start_bridge=True,
            )
        with self.assertRaisesRegex(RuntimeError, "unitree_local_planner"):
            profile_validation.validate_requested_components(
                start_safety_supervisor=False,
                start_local_planner=True,
            )

    def test_unified_launch_contains_nav_safety_supervisor_node(self):
        source = (PACKAGE_ROOT / "launch" / "navigation.launch.py").read_text(encoding="utf-8")

        self.assertIn('package="unitree_nav_safety"', source)
        self.assertIn('executable="nav_safety_supervisor"', source)
        self.assertIn('cmd_vel_nav_topic', source)
        self.assertIn('cmd_vel_topic', source)

    def test_map_arguments_fail_fast_for_enabled_runtime_nodes(self):
        from unitree_navigation_bringup import profile_validation

        profile_validation.validate_map_arguments(
            map_dir="/maps/lab",
            topology_file="",
            start_localizer=True,
            start_topo_nav=True,
        )
        profile_validation.validate_map_arguments(
            map_dir="",
            topology_file="/maps/lab/topology.json",
            start_localizer=False,
            start_topo_nav=True,
        )
        with self.assertRaisesRegex(RuntimeError, "map_dir"):
            profile_validation.validate_map_arguments(
                map_dir="",
                topology_file="",
                start_localizer=True,
                start_topo_nav=False,
            )
        with self.assertRaisesRegex(RuntimeError, "topology_file"):
            profile_validation.validate_map_arguments(
                map_dir="",
                topology_file="",
                start_localizer=False,
                start_topo_nav=True,
            )


if __name__ == "__main__":
    unittest.main()
