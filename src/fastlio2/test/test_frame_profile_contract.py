#!/usr/bin/env python3

import math
import re
import sys
import unittest
from pathlib import Path


CONFIG_DIR = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parents[1] / "config"
SOURCE_FILE = (
    Path(sys.argv[2])
    if len(sys.argv) > 2
    else Path(__file__).parents[1] / "src" / "lio_node.cpp"
)


def read_top_level_values(path: Path):
    values = {}
    pattern = re.compile(r"^([A-Za-z0-9_]+):\s*(.*?)\s*(?:#.*)?$")
    for line in path.read_text(encoding="utf-8").splitlines():
        match = pattern.match(line)
        if match:
            values[match.group(1)] = match.group(2).strip()
    return values


def parse_vector(value: str):
    if not value.startswith("[") or not value.endswith("]"):
        raise ValueError(f"not a vector: {value}")
    return [float(item.strip()) for item in value[1:-1].split(",")]


class FrameProfileContractTest(unittest.TestCase):
    def test_source_has_no_legacy_frame_path(self):
        source = SOURCE_FILE.read_text(encoding="utf-8")
        self.assertNotIn("body_base_frame", source)
        self.assertNotIn("use_explicit_lidar_frame", source)
        self.assertNotIn("data.r_body = m_kf->x().r_il", source)
        self.assertIn('config["lidar_frame"].as<std::string>()', source)
        self.assertIn(
            "data.r_body = rotationFromRpy(m_node_config.lidar_to_body_rpy)",
            source,
        )

    def test_all_robot_profiles_use_explicit_lidar_to_body_contract(self):
        expected_rpy = {
            "a2": [0.0, 0.0, 0.0],
            "g1": [math.pi, 0.0, 0.0],
            "go2": [0.0, 0.0, 0.0],
        }

        for profile, expected_rotation in expected_rpy.items():
            with self.subTest(profile=profile):
                values = read_top_level_values(CONFIG_DIR / f"fastlio_{profile}.yaml")
                self.assertEqual(values.get("lidar_frame"), "lidar")
                self.assertEqual(values.get("body_frame"), "body")
                self.assertEqual(values.get("publish_lidar_to_body_tf"), "true")
                self.assertNotIn("body_base_frame", values)
                self.assertEqual(parse_vector(values["lidar_to_body_xyz"]), [0.0, 0.0, 0.0])
                actual_rotation = parse_vector(values["lidar_to_body_rpy"])
                self.assertEqual(len(actual_rotation), 3)
                for actual, expected in zip(actual_rotation, expected_rotation):
                    self.assertAlmostEqual(actual, expected, places=12)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
