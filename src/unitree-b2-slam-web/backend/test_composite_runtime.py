import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace

from composite_catalog import CompositeTopologyCatalog
from map_catalog import MapCatalog
from models import (
    CompositeNavigationTarget,
    CompositeTopologyCreate,
    CurrentPosition,
    Feedback,
    FeedbackStatus,
    SystemState,
)
import ros_adapter
from ros_adapter import ROS2Adapter


def write_map(root: Path, name: str, start: str, anchor: str, offset: float) -> None:
    directory = root / name
    directory.mkdir(parents=True)
    (directory / "pgo_global_map.pcd").write_text("pcd", encoding="utf-8")
    topology = {
        "map_name": name,
        "nodes": [
            {"name": start, "x": offset, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0},
            {"name": anchor, "x": offset + 1, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0},
        ],
        "edges": [{
            "name": f"{start}_to_{anchor}", "start_node": start, "end_node": anchor,
            "length": 1.0, "weight": 1.0, "speed": 0.4, "bidirectional": True,
        }],
        "tasks": [],
    }
    (directory / "topology.json").write_text(json.dumps(topology), encoding="utf-8")


class CompositeRuntimeTest(unittest.TestCase):
    def _catalog(self, project: Path) -> CompositeTopologyCatalog:
        maps = project / "maps"
        write_map(maps, "a", "a0", "anchor_a", 0.0)
        write_map(maps, "b", "b0", "anchor_b", 5.0)
        map_catalog = MapCatalog(project_root=project, map_root=maps)
        catalog = CompositeTopologyCatalog(project, map_catalog)
        catalog.save(CompositeTopologyCreate(
            name="a_b", map1_name="a", map1_anchor_node="anchor_a",
            map2_name="b", map2_anchor_node="anchor_b",
        ))
        return catalog

    @staticmethod
    def _start_adapter(catalog: CompositeTopologyCatalog) -> ROS2Adapter:
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.composite_catalog = catalog
        adapter.feedback_history = []
        adapter.composite_navigation = None
        adapter.composite_navigation_lock = threading.Lock()
        adapter.navigation_manager = SimpleNamespace(current_state=lambda: object())
        adapter.active_localizer_mode = "managed"
        adapter.current_goal_handle = None
        adapter.current_goal_node_name = None
        adapter.active_navigation_map_name = "a"
        adapter.state = SystemState.LOCALIZATION_COMPLETE
        adapter.bridge_motion_enabled = False
        adapter.latest_localization_quality = None
        adapter.get_current_position = lambda: CurrentPosition(
            x=0, y=0, z=0, roll=0, pitch=0, yaw=0, timestamp="now")
        return adapter

    def test_start_preloads_both_maps_and_sends_common_point_goal(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            adapter = self._start_adapter(self._catalog(project))
            preloaded = []
            adapter._call_service = lambda _client, request, service, timeout_sec=0: (
                preloaded.append(request.pcd_path) or SimpleNamespace(success=True, message="ok")
            )
            adapter.preload_map_client = object()
            sent = []
            adapter._send_navigation_goal = lambda seq, node, _session_id=None: (
                sent.append(node) or Feedback(index=seq, feedback=1, state=5, notice="sent")
            )

            feedback = adapter.start_composite_navigation(
                "seq", "a_b", CompositeNavigationTarget(target_node="b0_map2"))

            self.assertEqual(feedback.feedback, 1)
            self.assertEqual(len(preloaded), 2)
            self.assertEqual(sent, ["anchor_a"])
            self.assertEqual(adapter.composite_navigation["status"], "NAVIGATING_TO_SWITCH")

    def test_same_map_target_skips_switch_and_finishes_directly(self):
        with tempfile.TemporaryDirectory() as tmp:
            adapter = self._start_adapter(self._catalog(Path(tmp)))
            adapter._call_service = lambda *_args, **_kwargs: SimpleNamespace(
                success=True, message="ok")
            adapter.preload_map_client = object()
            sent = []
            adapter._send_navigation_goal = lambda seq, node, _session_id=None: (
                sent.append(node) or Feedback(index=seq, feedback=1, state=5, notice="sent")
            )

            feedback = adapter.start_composite_navigation(
                "seq", "a_b", CompositeNavigationTarget(target_node="a0_map1"))

            self.assertEqual(feedback.feedback, FeedbackStatus.SUCCESS)
            self.assertEqual(sent, ["a0"])
            self.assertEqual(adapter.composite_navigation["status"], "NAVIGATING_TO_TARGET")
            self.assertFalse(adapter._handle_composite_action_success())
            self.assertFalse(adapter.composite_navigation["active"])
            self.assertEqual(adapter.composite_navigation["status"], "SUCCEEDED")

    def test_session_reservation_does_not_overwrite_active_navigation(self):
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.composite_navigation_lock = threading.Lock()
        adapter.composite_navigation = {
            "active": True,
            "session_id": "existing-session",
            "status": "NAVIGATING_TO_SWITCH",
        }

        reserved = adapter._reserve_composite_navigation(
            session_id="new-session", status="PRELOADING")

        self.assertFalse(reserved)
        self.assertEqual(
            adapter.composite_navigation["session_id"], "existing-session")

    def test_stop_during_preload_does_not_recreate_session_or_send_goal(self):
        with tempfile.TemporaryDirectory() as tmp:
            adapter = self._start_adapter(self._catalog(Path(tmp)))
            adapter.preload_map_client = object()
            sent = []

            def stop_during_preload(_topology):
                with adapter.composite_navigation_lock:
                    adapter.composite_navigation = None

            adapter._preload_composite_maps = stop_during_preload
            adapter._send_navigation_goal = lambda *_args: sent.append(True)

            feedback = adapter.start_composite_navigation(
                "seq", "a_b", CompositeNavigationTarget(target_node="b0_map2"))

            self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
            self.assertEqual(sent, [])
            self.assertIsNone(adapter.composite_navigation)

    def test_switch_retries_recorded_six_degree_seed_and_updates_active_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            maps = project / "maps"
            write_map(maps, "a", "a0", "anchor_a", 0.0)
            write_map(maps, "b", "b0", "anchor_b", 5.0)
            map_catalog = MapCatalog(project_root=project, map_root=maps)
            composite_catalog = CompositeTopologyCatalog(project, map_catalog)
            composite_catalog.save(CompositeTopologyCreate(
                name="a_b", map1_name="a", map1_anchor_node="anchor_a",
                map2_name="b", map2_anchor_node="anchor_b",
            ))

            adapter = ROS2Adapter.__new__(ROS2Adapter)
            adapter.composite_catalog = composite_catalog
            adapter.composite_navigation_lock = threading.Lock()
            adapter.composite_navigation = {
                "active": True,
                "name": "a_b",
                "status": "SWITCH_STOPPED",
                "planned_nodes": ["anchor_a_map1", "anchor_b_map2", "b0_map2"],
                "switch_index": 0,
                "target_node": "b0_map2",
                "bridge_was_enabled": False,
                "session_id": "switch-session",
            }
            adapter.feedback_history = []
            adapter.bridge_motion_enabled = False
            bridge_updates = []
            adapter.set_bridge_motion_enabled = lambda _seq, enabled: (
                bridge_updates.append(enabled) or Feedback(
                    index="bridge", feedback=1, state=5, notice="ok"))
            adapter.latest_localization_quality = {"sequence": 7}
            adapter.get_current_position = lambda: CurrentPosition(
                x=1.2, y=0.1, z=0.3, roll=0.1, pitch=-0.2, yaw=0.1, timestamp="now")
            adapter._publish_zero_cmd = lambda: None
            adapter._wait_for_composite_switch_settle = lambda _session_id: adapter.get_current_position()
            recovery_attempts = []

            def wait_for_recovery(sequence):
                recovery_attempts.append(sequence)
                if len(recovery_attempts) == 1:
                    raise RuntimeError("first relocalization rejected")
                return {
                    "relocalize_sequence": 9,
                    "tracking_sequence": 11,
                    "healthy_hold_sec": 3.0,
                }

            adapter._wait_for_relocalization_and_quality = wait_for_recovery
            adapter._load_topology_context = lambda _name: None
            adapter.selected_map_name = "a"
            adapter.selected_map_path = maps / "a" / "pgo_global_map.pcd"
            adapter.last_map_name = "a"
            adapter.last_map_dir = maps / "a"
            adapter.last_map_path = adapter.selected_map_path
            adapter.active_navigation_map_name = "a"
            adapter.active_navigation_topology_path = maps / "a" / "topology.json"
            adapter.state = SystemState.LOCALIZATION_COMPLETE
            adapter.relocalize_client = object()
            adapter.relocalize_check_client = object()
            adapter.topo_set_topology_client = object()
            requests = []

            def call_service(_client, request, service, timeout_sec=0):
                requests.append((service, request, timeout_sec))
                return SimpleNamespace(success=True, message="ok")

            adapter._call_service = call_service
            sent = []
            visual_session_restarts = []
            adapter._restart_navigation_visual_session = lambda: visual_session_restarts.append(True)
            adapter._send_navigation_goal = lambda seq, node, _session_id=None: (
                sent.append(node) or Feedback(index=seq, feedback=1, state=5, notice="sent")
            )

            adapter._execute_composite_map_switch()

            reloc_services = [
                item for item in requests if item[0] == "/localizer/relocalize"
            ]
            self.assertEqual(len(reloc_services), 2)
            for reloc_service in reloc_services:
                reloc_request = reloc_service[1]
                self.assertTrue(reloc_request.use_z)
                self.assertTrue(reloc_request.use_roll_pitch)
                self.assertAlmostEqual(reloc_request.x, 6.0)
                self.assertAlmostEqual(reloc_request.y, 0.0)
                self.assertAlmostEqual(reloc_request.z, 0.0)
                self.assertAlmostEqual(reloc_request.roll, 0.0)
                self.assertAlmostEqual(reloc_request.pitch, 0.0)
                self.assertAlmostEqual(reloc_request.yaw, 0.0)
                self.assertEqual(
                    reloc_service[2],
                    ros_adapter.COMPOSITE_SWITCH_RELOCALIZE_SERVICE_TIMEOUT_SEC)
            self.assertEqual(adapter.active_navigation_map_name, "b")
            self.assertEqual(adapter.composite_navigation["status"], "NAVIGATING_TO_TARGET")
            self.assertEqual(sent, ["b0"])
            self.assertEqual(bridge_updates, [])
            self.assertEqual(len(recovery_attempts), 2)
            self.assertEqual(visual_session_restarts, [True])

    def test_switch_fails_closed_when_source_arrival_residual_is_too_large(self):
        with tempfile.TemporaryDirectory() as tmp:
            adapter = self._start_adapter(self._catalog(Path(tmp)))
            adapter.composite_navigation = {
                "active": True,
                "name": "a_b",
                "status": "SWITCH_STOPPED",
                "planned_nodes": ["anchor_a_map1", "anchor_b_map2", "b0_map2"],
                "switch_index": 0,
                "target_node": "b0_map2",
                "bridge_was_enabled": False,
                "session_id": "switch-session",
            }
            adapter.bridge_motion_enabled = False
            adapter._publish_zero_cmd = lambda: None
            adapter._wait_for_composite_switch_settle = lambda _session_id: CurrentPosition(
                x=2.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0, timestamp="now")
            relocalize_calls = []
            adapter._call_service = lambda client, request, service, timeout_sec=0: (
                relocalize_calls.append(service) or SimpleNamespace(success=True, message="ok")
            )

            adapter._execute_composite_map_switch()

            self.assertFalse(adapter.composite_navigation["active"])
            self.assertEqual(adapter.composite_navigation["status"], "FAILED")
            self.assertIn("arrival residual", adapter.composite_navigation["error"])
            self.assertEqual(relocalize_calls, [])

    def test_switch_stops_after_two_failed_recorded_pose_attempts(self):
        with tempfile.TemporaryDirectory() as tmp:
            adapter = self._start_adapter(self._catalog(Path(tmp)))
            adapter.composite_navigation = {
                "active": True,
                "name": "a_b",
                "status": "SWITCH_STOPPED",
                "planned_nodes": ["anchor_a_map1", "anchor_b_map2", "b0_map2"],
                "switch_index": 0,
                "target_node": "b0_map2",
                "bridge_was_enabled": False,
                "session_id": "switch-session",
            }
            adapter.bridge_motion_enabled = False
            adapter.latest_localization_quality = {"sequence": 7}
            adapter._publish_zero_cmd = lambda: None
            adapter._wait_for_composite_switch_settle = lambda _session_id: CurrentPosition(
                x=1.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0,
                timestamp="now")
            adapter.relocalize_client = object()
            requests = []

            def call_service(_client, request, service, timeout_sec=0):
                requests.append((service, request, timeout_sec))
                return SimpleNamespace(success=True, message="queued")

            adapter._call_service = call_service
            recovery_attempts = []

            def reject_recovery(sequence):
                recovery_attempts.append(sequence)
                raise RuntimeError("relocalization rejected")

            adapter._wait_for_relocalization_and_quality = reject_recovery

            adapter._execute_composite_map_switch()

            reloc_requests = [
                request for service, request, _timeout in requests
                if service == "/localizer/relocalize"
            ]
            self.assertEqual(len(reloc_requests), 2)
            self.assertEqual(len(recovery_attempts), 2)
            self.assertEqual(
                [
                    (request.x, request.y, request.z,
                     request.roll, request.pitch, request.yaw)
                    for request in reloc_requests
                ],
                [(6.0, 0.0, 0.0, 0.0, 0.0, 0.0)] * 2,
            )
            self.assertFalse(adapter.composite_navigation["active"])
            self.assertEqual(adapter.composite_navigation["status"], "FAILED")
            self.assertIn("failed after 2 attempts", adapter.composite_navigation["error"])

    def test_async_goal_rejection_fails_closed_and_disables_bridge(self):
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.feedback_history = []
        adapter.composite_navigation_lock = threading.Lock()
        adapter.composite_navigation = {
            "active": True,
            "status": "NAVIGATING_TO_TARGET",
            "session_id": "reject-session",
        }
        adapter.bridge_motion_enabled = True
        adapter.state = SystemState.NAVIGATION
        adapter.current_goal_handle = object()
        adapter.current_goal_node_name = "b0"
        adapter._generate_seq = lambda: "seq"
        adapter._clear_active_task_sequence = lambda: None
        adapter._end_navigation_visual_session = lambda: None
        adapter._set_navigation_status = lambda **_updates: None
        zero_commands = []
        bridge_updates = []
        adapter._publish_zero_cmd = lambda: zero_commands.append(True)

        def set_bridge(_seq, enabled):
            bridge_updates.append(enabled)
            adapter.bridge_motion_enabled = enabled
            return Feedback(index="bridge", feedback=1, state=5, notice="ok")

        adapter.set_bridge_motion_enabled = set_bridge
        future = SimpleNamespace(result=lambda: SimpleNamespace(accepted=False))

        adapter._nav_goal_response_callback(future, "reject-session")

        self.assertEqual(zero_commands, [True])
        self.assertEqual(bridge_updates, [False])
        self.assertFalse(adapter.composite_navigation["active"])
        self.assertEqual(adapter.composite_navigation["status"], "FAILED")

    def test_async_result_exception_fails_closed(self):
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.feedback_history = []
        adapter.composite_navigation_lock = threading.Lock()
        adapter.composite_navigation = {
            "active": True,
            "status": "NAVIGATING_TO_TARGET",
            "session_id": "result-session",
        }
        adapter.bridge_motion_enabled = False
        adapter.state = SystemState.NAVIGATION
        adapter._generate_seq = lambda: "seq"
        adapter._clear_active_task_sequence = lambda: None
        adapter._end_navigation_visual_session = lambda: None
        adapter._set_navigation_status = lambda **_updates: None
        zero_commands = []
        adapter._publish_zero_cmd = lambda: zero_commands.append(True)

        def raise_result_error():
            raise RuntimeError("result future failed")

        adapter._nav_result_callback(
            SimpleNamespace(result=raise_result_error), "result-session")

        self.assertEqual(zero_commands, [True])
        self.assertFalse(adapter.composite_navigation["active"])
        self.assertEqual(adapter.composite_navigation["status"], "FAILED")
        self.assertIn("result future failed", adapter.composite_navigation["error"])

    def test_stale_goal_response_is_cancelled_without_recreating_session(self):
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.composite_navigation_lock = threading.Lock()
        adapter.composite_navigation = None
        cancelled = []
        stale_handle = SimpleNamespace(
            accepted=True,
            cancel_goal_async=lambda: cancelled.append(True),
        )

        adapter._nav_goal_response_callback(
            SimpleNamespace(result=lambda: stale_handle), "stopped-session")

        self.assertEqual(cancelled, [True])
        self.assertIsNone(adapter.composite_navigation)


if __name__ == "__main__":
    unittest.main()
