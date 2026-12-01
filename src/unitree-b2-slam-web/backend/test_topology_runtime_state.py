import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from map_catalog import MapCatalog
from models import Edge, FeedbackStatus, NavigationConfig, SystemState, TopologyMap
from ros_adapter import ROS2Adapter


class FakeNode:
    def __init__(self, names_and_namespaces=None):
        self._names_and_namespaces = names_and_namespaces or []

    def get_node_names_and_namespaces(self):
        return list(self._names_and_namespaces)

    def get_logger(self):
        return SimpleNamespace(warning=lambda *_args, **_kwargs: None)


class FakeManager:
    def __init__(self, running=False):
        self.running = running
        self.stop_count = 0
        self.started_configs = []

    def current_state(self):
        return object() if self.running else None

    def stop(self):
        self.stop_count += 1
        self.running = False
        return SimpleNamespace(was_running=True, pid=123, log_path="/tmp/fake.log")

    def start(self, config):
        self.running = True
        self.started_configs.append(config)
        return SimpleNamespace(pid=456, log_path="/tmp/fake.log", config=config)


class FakeFrontendVisualization:
    def __init__(self):
        self.next_session_id = 1
        self.started = []
        self.ended = []

    def begin_navigation_visual_session(self):
        session_id = self.next_session_id
        self.next_session_id += 1
        self.started.append(session_id)
        return session_id

    def end_navigation_visual_session(self, session_id):
        self.ended.append(session_id)

    def navigation_visual_session_status(self):
        active_id = self.started[-1] if self.started and self.started[-1] not in self.ended else None
        return {"id": self.next_session_id - 1, "active": active_id is not None, "active_id": active_id}

    def visualization_health(self):
        return {"world": {"received": False, "point_count": 0}}


def _write_map(maps_root: Path, name: str, node_name: str, edge_extra=None) -> Path:
    map_dir = maps_root / name
    map_dir.mkdir(parents=True)
    (map_dir / "pgo_global_map.pcd").write_text("pcd", encoding="utf-8")
    edge = {
        "name": f"{node_name}_edge",
        "start_node": node_name,
        "end_node": node_name,
        "length": 1.0,
        "speed": 0.4,
        "avoid_method": 0,
    }
    edge.update(edge_extra or {})
    topology = {
        "map_name": name,
        "nodes": [{"name": node_name, "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}],
        "edges": [edge],
        "tasks": [],
        "metadata": {},
    }
    (map_dir / "topology.json").write_text(json.dumps(topology), encoding="utf-8")
    return map_dir


class TopologyRuntimeStateTest(unittest.TestCase):
    def _adapter(self, maps_root: Path, names_and_namespaces=None) -> ROS2Adapter:
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.node = FakeNode(names_and_namespaces)
        adapter.map_catalog = MapCatalog(project_root=maps_root.parent, map_root=maps_root)
        adapter.nodes = {}
        adapter.edges = {}
        adapter.tasks = {}
        adapter.feedback_history = []
        adapter.state = SystemState.IDLE
        adapter.selected_map_name = None
        adapter.selected_map_path = None
        adapter.last_map_name = None
        adapter.last_map_dir = None
        adapter.last_map_path = None
        adapter.topology_map_name = None
        adapter.topology_path = None
        adapter.last_waypoint = ""
        adapter.teach_session = None
        adapter.mapping_manager = FakeManager()
        adapter.navigation_manager = FakeManager()
        adapter.relocalization_manager = FakeManager()
        adapter.frontend_viz = FakeFrontendVisualization()
        adapter.navigation_visual_session_id = None
        adapter.current_goal_handle = None
        adapter.current_goal_node_name = None
        adapter.active_task_queue = []
        adapter.active_task_loop_nodes = []
        adapter.active_task_loop = False
        return adapter

    def test_edge_model_preserves_cpp_navigation_fields(self):
        edge = Edge(
            name="p1_to_p2",
            start_node="p1",
            end_node="p2",
            length=1.0,
            weight=2.5,
            bidirectional=False,
            obstacle_policy="stop_wait",
            gait="slow",
        )
        topo = TopologyMap(map_name="lab", nodes=[], edges=[edge], tasks=[])

        serialized_topology = topo.model_dump(exclude_none=True) if hasattr(topo, "model_dump") else topo.dict(exclude_none=True)
        serialized = serialized_topology["edges"][0]

        self.assertEqual(serialized["weight"], 2.5)
        self.assertFalse(serialized["bidirectional"])
        self.assertEqual(serialized["obstacle_policy"], "stop_wait")
        self.assertEqual(serialized["gait"], "slow")

    def test_get_topology_map_with_map_name_does_not_mutate_current_context(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_a = _write_map(maps_root, "map_a", "a1")
            _write_map(maps_root, "map_b", "b1")
            adapter = self._adapter(maps_root)
            adapter._load_topology_context("map_a")

            topo_b = adapter.get_topology_map("map_b")

            self.assertEqual(topo_b.map_name, "map_b")
            self.assertEqual(adapter.topology_map_name, "map_a")
            self.assertEqual(adapter.topology_path, map_a / "topology.json")
            self.assertEqual(set(adapter.nodes), {"a1"})

    def test_runtime_topology_sync_returns_to_active_navigation_map(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_a = _write_map(maps_root, "map_a", "a1")
            map_b = _write_map(maps_root, "map_b", "b1")
            adapter = self._adapter(maps_root)
            adapter._load_topology_context("map_a")
            adapter.active_navigation_map_name = "map_a"
            adapter.active_navigation_topology_path = map_a / "topology.json"
            adapter._load_topology_context("map_b")
            adapter.topo_set_topology_client = object()
            requested_paths = []

            def fake_call(_client, request, _service_name, timeout_sec=0.0):
                requested_paths.append(request.topology_path)
                return SimpleNamespace(success=True, message="ok")

            adapter._call_service = fake_call

            adapter._sync_topology_runtime()

            self.assertEqual(requested_paths, [str(map_a / "topology.json")])
            self.assertEqual(adapter.topology_map_name, "map_a")
            self.assertEqual(set(adapter.nodes), {"a1"})
            self.assertNotEqual(adapter.topology_path, map_b / "topology.json")

    def test_delete_map_rejects_when_external_navigation_nodes_are_running(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(maps_root, [("topo_nav_node", "/")])

            feedback = adapter.delete_map("seq", "map_a")

            self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
            self.assertTrue(map_dir.exists())
            self.assertIn("/topo_nav_node", feedback.notice)

    def test_record_waypoint_rejects_unhealthy_localization_safety(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(maps_root)
            adapter._load_topology_context("map_a")
            adapter.navigation_safety = {
                "state": "PROTECTIVE_STOP",
                "fault_code": "SAFETY_LOCALIZATION_QUALITY_SUSPECT",
                "evidence": {"Q": "SUSPECT", "C": "HEALTHY"},
            }
            adapter.get_current_position = lambda: SimpleNamespace(
                x=1.0,
                y=2.0,
                z=0.0,
                roll=0.0,
                pitch=0.0,
                yaw=0.0,
            )

            feedback = adapter.record_waypoint("seq", "new_node", map_name="map_a")

            self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
            self.assertIn("safety state=PROTECTIVE_STOP", feedback.notice)
            self.assertNotIn("new_node", adapter.nodes)

    def test_start_navigation_rejects_external_localizer_without_stopping_owned_relocalization(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(
                maps_root,
                [("localizer_node", "/localizer"), ("localizer_node", "/localizer")],
            )
            adapter.relocalization_manager = FakeManager(running=True)

            feedback = adapter.start_navigation(
                "seq",
                NavigationConfig(map_path=str(map_dir / "pgo_global_map.pcd")),
            )

            self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
            self.assertEqual(adapter.relocalization_manager.stop_count, 0)
            self.assertIn("/localizer/localizer_node", feedback.notice)

    def test_start_navigation_attaches_to_exactly_one_external_localizer(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(maps_root, [("localizer_node", "/localizer")])

            feedback = adapter.start_navigation(
                "seq",
                NavigationConfig(
                    map_path=str(map_dir / "pgo_global_map.pcd"),
                    localizer_mode="external",
                ),
            )

            self.assertEqual(feedback.feedback, FeedbackStatus.SUCCESS)
            self.assertEqual(adapter.relocalization_manager.stop_count, 0)
            self.assertEqual(len(adapter.navigation_manager.started_configs), 1)
            self.assertFalse(adapter.navigation_manager.started_configs[0].start_localizer)
            self.assertEqual(adapter.active_localizer_mode, "external")

    def test_start_navigation_uses_robot_profile_launch_file(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(maps_root)

            feedback = adapter.start_navigation(
                "seq",
                NavigationConfig(
                    map_path=str(map_dir / "pgo_global_map.pcd"),
                    robot_profile="go2",
                ),
            )

            self.assertEqual(feedback.feedback, FeedbackStatus.SUCCESS)
            self.assertEqual(adapter.navigation_manager.started_configs[0].launch_file, "navigation_go2.launch.py")
            self.assertTrue(adapter.navigation_manager.started_configs[0].start_localizer)
            self.assertTrue(adapter.navigation_manager.started_configs[0].start_g1_bridge)
            self.assertTrue(adapter.bridge_motion_enabled)

    def test_external_navigation_uses_bringup_without_localizer(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(maps_root, [("localizer_node", "/localizer")])

            feedback = adapter.start_navigation(
                "seq",
                NavigationConfig(
                    map_path=str(map_dir / "pgo_global_map.pcd"),
                    localizer_mode="external",
                ),
            )

            self.assertEqual(feedback.feedback, FeedbackStatus.SUCCESS)
            launch_config = adapter.navigation_manager.started_configs[0]
            self.assertEqual(launch_config.launch_file, "navigation_a2.launch.py")
            self.assertFalse(launch_config.start_localizer)
            self.assertTrue(launch_config.start_g1_bridge)
            self.assertEqual(feedback.details["navigation_backend"], "unitree_navigation_bringup")

    def test_start_navigation_passes_catalog_map_basename_to_bringup(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            custom_pcd = map_dir / "custom_global.pcd"
            custom_pcd.write_text("pcd", encoding="utf-8")
            adapter = self._adapter(maps_root)
            adapter.map_catalog.map_basename = "custom_global"
            adapter.map_catalog.global_map_name = "custom_global.pcd"

            feedback = adapter.start_navigation(
                "seq",
                NavigationConfig(map_path=str(custom_pcd)),
            )

            self.assertEqual(feedback.feedback, FeedbackStatus.SUCCESS)
            launch_config = adapter.navigation_manager.started_configs[0]
            self.assertEqual(launch_config.map_basename, "custom_global")

    def test_start_navigation_rejects_external_mode_without_localizer(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            maps_root = Path(tmp_dir) / "maps"
            map_dir = _write_map(maps_root, "map_a", "a1")
            adapter = self._adapter(maps_root)

            feedback = adapter.start_navigation(
                "seq",
                NavigationConfig(
                    map_path=str(map_dir / "pgo_global_map.pcd"),
                    localizer_mode="external",
                ),
            )

            self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
            self.assertIn("External localizer mode requires exactly one", feedback.notice)

    def test_navigation_feedback_updates_status_payload(self):
        adapter = self._adapter(Path(tempfile.gettempdir()) / "maps")
        adapter.navigation_status = {}
        feedback_msg = SimpleNamespace(
            feedback=SimpleNamespace(
                state="moving",
                current_node="p1",
                target_node="p2",
                distance_remaining=0.42,
                obstacle_wait_count=1,
            )
        )

        adapter._nav_feedback_callback(feedback_msg)
        status = adapter.get_status()

        self.assertEqual(status["navigation_status"]["state"], "moving")
        self.assertEqual(status["navigation_status"]["target_node"], "p2")
        self.assertAlmostEqual(status["navigation_status"]["distance_remaining"], 0.42)
        self.assertEqual(status["navigation_status"]["obstacle_wait_count"], 1)

    def test_safety_localization_jump_result_clears_localization_lock(self):
        adapter = self._adapter(Path(tempfile.gettempdir()) / "maps")
        adapter.state = SystemState.NAVIGATION
        future = SimpleNamespace(
            result=lambda: SimpleNamespace(
                result=SimpleNamespace(
                    success=False,
                    message="SAFETY_LOCALIZATION_JUMP: map->body window motion",
                    planned_nodes=["p1", "p2"],
                )
            )
        )

        adapter._nav_result_callback(future)
        status = adapter.get_status()

        self.assertFalse(status["localization_locked"])
        self.assertEqual(status["navigation_status"]["state"], "localization_lost")
        self.assertIn("SAFETY_LOCALIZATION_JUMP", status["navigation_status"]["message"])

    def test_safety_odom_fault_result_clears_localization_lock(self):
        adapter = self._adapter(Path(tempfile.gettempdir()) / "maps")
        adapter.state = SystemState.NAVIGATION
        future = SimpleNamespace(
            result=lambda: SimpleNamespace(
                result=SimpleNamespace(
                    success=False,
                    message="SAFETY_ODOM_FAULT: odom->body window motion",
                    planned_nodes=["p1", "p2"],
                )
            )
        )

        adapter._nav_result_callback(future)
        status = adapter.get_status()

        self.assertFalse(status["localization_locked"])
        self.assertEqual(status["navigation_status"]["state"], "odom_fault")
        self.assertIn("SAFETY_ODOM_FAULT", status["navigation_status"]["message"])

    def test_safety_obstacle_blocked_result_keeps_localization_lock(self):
        adapter = self._adapter(Path(tempfile.gettempdir()) / "maps")
        adapter.state = SystemState.NAVIGATION
        future = SimpleNamespace(
            result=lambda: SimpleNamespace(
                result=SimpleNamespace(
                    success=False,
                    message="SAFETY_OBSTACLE_BLOCKED: front roi blocked",
                    planned_nodes=["p1", "p2"],
                )
            )
        )

        adapter._nav_result_callback(future)
        status = adapter.get_status()

        self.assertTrue(status["localization_locked"])
        self.assertEqual(status["navigation_status"]["state"], "obstacle_blocked")
        self.assertIn("SAFETY_OBSTACLE_BLOCKED", status["navigation_status"]["message"])

    def test_safety_status_and_event_are_exposed_in_api_status(self):
        adapter = self._adapter(Path(tempfile.gettempdir()) / "maps")
        status_msg = SimpleNamespace(
            event_id=7,
            route_id=42,
            segment_index=3,
            global_state=1,
            internal_phase=1,
            q_state=1,
            c_state=3,
            g_state=1,
            p_state=0,
            o_state=1,
            h_state=1,
            speed_scale=0.0,
            fault_code="SAFETY_LOCALIZATION_DISCONTINUITY",
            reason="map jump suspect",
        )
        event_msg = SimpleNamespace(
            event_id=8,
            status=status_msg,
            trigger_category=2,
            trigger_level=3,
            observed_translation=0.36,
            observed_yaw=0.02,
            threshold_translation=0.35,
            threshold_yaw=0.30,
            innovation_along=0.12,
            innovation_cross=0.04,
            innovation_yaw=0.01,
            odom_net_translation=0.01,
            odom_cumulative_path=0.02,
            odom_net_yaw=0.0,
            odom_cumulative_yaw=0.0,
            quality_sequence=99,
            recovery_level=1,
            recovery_result="STOP_OBSERVE",
        )

        adapter._safety_status_callback(status_msg)
        adapter._safety_event_callback(event_msg)
        status = adapter.get_status()

        safety = status["navigation_safety"]
        self.assertEqual(safety["state"], "PROTECTIVE_STOP")
        self.assertEqual(safety["phase"], "STOP_OBSERVE")
        self.assertEqual(safety["route_id"], 42)
        self.assertEqual(safety["segment_index"], 3)
        self.assertEqual(safety["fault_code"], "SAFETY_LOCALIZATION_DISCONTINUITY")
        self.assertEqual(safety["evidence"]["C"], "SUSPECT")
        self.assertEqual(status["latest_safety_event"]["event_id"], 8)
        self.assertAlmostEqual(status["latest_safety_event"]["observed_translation"], 0.36)

    def test_navigation_visual_session_is_started_once_and_cleared_at_business_task_end(self):
        adapter = self._adapter(Path(tempfile.gettempdir()) / "maps")
        adapter.frontend_viz = FakeFrontendVisualization()

        first_session = adapter._begin_navigation_visual_session()
        repeated_session = adapter._begin_navigation_visual_session()
        adapter._end_navigation_visual_session()

        self.assertEqual(first_session, repeated_session)
        self.assertEqual(adapter.frontend_viz.started, [first_session])
        self.assertEqual(adapter.frontend_viz.ended, [first_session])
        self.assertFalse(adapter.get_status()["navigation_visual_session"]["active"])
        self.assertFalse(adapter.get_status()["visualization_health"]["world"]["received"])

if __name__ == "__main__":
    unittest.main()
