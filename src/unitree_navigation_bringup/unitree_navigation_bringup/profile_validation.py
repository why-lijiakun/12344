"""Profile validation helpers for the Unitree navigation bringup launch files."""

import re
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


_PROFILE_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]+$")
_TRUE_VALUES = {"1", "true", "yes", "on"}
_FALSE_VALUES = {"0", "false", "no", "off", ""}


def as_bool(value):
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in _TRUE_VALUES:
        return True
    if text in _FALSE_VALUES:
        return False
    raise RuntimeError(f"Invalid boolean launch value: {value}")


def validate_robot_profile(robot_profile):
    if not _PROFILE_NAME_RE.fullmatch(robot_profile):
        raise RuntimeError(f"Invalid robot_profile: {robot_profile}")
    profiles_dir = Path(get_package_share_directory("unitree_navigation_bringup")) / "config" / "profiles"
    known_profiles = {
        p.stem for p in profiles_dir.glob("*.yaml") if p.is_file()
    } if profiles_dir.is_dir() else {"g1", "go2"}
    if robot_profile not in known_profiles:
        raise RuntimeError(f"Unsupported robot_profile: {robot_profile}")


def load_profile_file(path):
    profile_path = Path(path)
    if not profile_path.is_file():
        raise RuntimeError(f"Navigation profile not found: {profile_path}")
    profile = yaml.safe_load(profile_path.read_text(encoding="utf-8")) or {}
    if not isinstance(profile, dict):
        raise RuntimeError(f"Navigation profile must be a mapping: {profile_path}")
    robot_profile = profile.get("robot_profile", "")
    validate_robot_profile(robot_profile)
    return profile


def validate_safety_profile(profile, safety_profile):
    if safety_profile not in {"test", "dry_run", "production"}:
        raise RuntimeError(f"Unsupported safety_profile: {safety_profile}")

    safety = profile.get("safety", {})
    if not isinstance(safety, dict):
        raise RuntimeError("Profile safety section must be a mapping")

    if safety_profile == "production" and not bool(safety.get("thresholds_calibrated", False)):
        raise RuntimeError("production safety_profile requires thresholds_calibrated=true")

    if safety_profile == "production":
        for section in ("localization_quality", "pose_continuity", "obstacle", "system_health"):
            mode = safety.get(section, {}).get("mode")
            if mode != "enforce":
                raise RuntimeError(f"production safety_profile requires {section}.mode=enforce")


def validate_requested_components(start_safety_supervisor, start_local_planner, start_bridge=False):
    if as_bool(start_bridge) and not as_bool(start_safety_supervisor):
        raise RuntimeError("start_bridge=true requires start_safety_supervisor=true")
    if as_bool(start_local_planner):
        raise RuntimeError("unitree_local_planner is a future task and is not created in Task 10")


def validate_map_arguments(map_dir, topology_file, start_localizer, start_topo_nav):
    map_directory = str(map_dir).strip()
    topology = str(topology_file).strip()
    if as_bool(start_localizer) and not map_directory:
        raise RuntimeError("start_localizer requires map_dir")
    if as_bool(start_topo_nav) and not (topology or map_directory):
        raise RuntimeError("start_topo_nav requires topology_file or map_dir")


def resolve_topology_file(map_dir, topology_file):
    explicit_topology = str(topology_file).strip()
    if explicit_topology:
        return explicit_topology
    map_directory = str(map_dir).strip()
    if not map_directory:
        return ""
    return str(Path(map_directory) / "topology.json")
