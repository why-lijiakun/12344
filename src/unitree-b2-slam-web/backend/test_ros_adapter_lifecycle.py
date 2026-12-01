import unittest  # 使用标准库 unittest，避免增加后端测试依赖。
from pathlib import Path  # 用 Path 创建测试地图路径。
from tempfile import NamedTemporaryFile
from types import SimpleNamespace

from models import FeedbackStatus, NavigationConfig, RelocalizationConfig, SystemState
import ros_adapter
from ros_adapter import ROS2Adapter  # 测试 Web 后端 ROS 适配层的生命周期保护。


class FakeNode:  # 模拟 rclpy node 的 ROS graph 查询能力。
    def __init__(self, names_and_namespaces):
        self._names_and_namespaces = names_and_namespaces

    def get_node_names_and_namespaces(self):
        return list(self._names_and_namespaces)


class FakeManager:  # 模拟 launch 进程管理器。
    def __init__(self, running=False):
        self.running = running
        self.stop_count = 0

    def current_state(self):
        return object() if self.running else None

    def stop(self):
        self.stop_count += 1
        self.running = False
        return object()


class FakeGoalHandle:  # 模拟正在执行的导航 goal。
    def __init__(self):
        self.cancel_count = 0

    def cancel_goal_async(self):
        self.cancel_count += 1


class FakeExecutor:  # 模拟 ROS executor shutdown。
    def __init__(self):
        self.shutdown_count = 0

    def shutdown(self):
        self.shutdown_count += 1


class FakeThread:  # 模拟 spin 线程。
    def __init__(self):
        self.join_count = 0

    def join(self, timeout=None):
        self.join_count += 1


class ROS2AdapterLifecycleTest(unittest.TestCase):
    def _adapter_with_graph(self, names_and_namespaces):
        adapter = ROS2Adapter.__new__(ROS2Adapter)
        adapter.node = FakeNode(names_and_namespaces)
        adapter.mapping_manager = FakeManager()
        adapter.navigation_manager = FakeManager()
        adapter.relocalization_manager = FakeManager()
        adapter.state = SystemState.IDLE
        adapter.feedback_history = []
        return adapter

    def test_start_relocalization_rejects_existing_external_localizer_node(self):
        adapter = self._adapter_with_graph([("localizer_node", "/localizer")])

        feedback = adapter.start_relocalization("seq", RelocalizationConfig())

        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn("/localizer/localizer_node", feedback.notice)

    def test_start_navigation_rejects_existing_external_topo_nav_node(self):
        adapter = self._adapter_with_graph([("topo_nav_node", "/")])

        feedback = adapter.start_navigation("seq", NavigationConfig(map_path=str(Path("/tmp/map.pcd"))))

        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn("/topo_nav_node", feedback.notice)

    def test_shutdown_stops_owned_launches_once_and_cancels_goal(self):
        adapter = self._adapter_with_graph([])
        adapter.mapping_manager = FakeManager(running=True)
        adapter.navigation_manager = FakeManager(running=True)
        adapter.relocalization_manager = FakeManager(running=True)
        goal_handle = FakeGoalHandle()
        adapter.current_goal_handle = goal_handle
        adapter.current_goal_node_name = "n1"
        adapter.paused_goal_node_name = "n2"
        adapter.executor = FakeExecutor()
        adapter.spin_thread = FakeThread()
        adapter.node = None
        adapter._shutdown_started = False
        zero_cmd_calls = []
        adapter._publish_zero_cmd = lambda: zero_cmd_calls.append(True)

        adapter.shutdown()
        adapter.shutdown()

        self.assertEqual(adapter.mapping_manager.stop_count, 1)
        self.assertEqual(adapter.navigation_manager.stop_count, 1)
        self.assertEqual(adapter.relocalization_manager.stop_count, 1)
        self.assertEqual(goal_handle.cancel_count, 1)
        self.assertEqual(zero_cmd_calls, [True])
        self.assertEqual(adapter.executor.shutdown_count, 1)
        self.assertEqual(adapter.spin_thread.join_count, 1)

    def test_relocalization_init_distinguishes_omitted_and_explicit_zero_height(self):
        class FakeRelocalize:
            class Request:
                pass

        adapter = self._adapter_with_graph([])
        map_file = NamedTemporaryFile(suffix=".pcd")
        adapter.selected_map_path = Path(map_file.name)
        adapter.last_map_path = None
        adapter.last_map_dir = None
        adapter.last_map_name = None
        adapter.relocalize_client = object()
        requests = []
        adapter._call_service = lambda client, request, service, timeout_sec: (
            requests.append(request) or SimpleNamespace(success=True, message="accepted")
        )

        original_relocalize = ros_adapter.Relocalize
        ros_adapter.Relocalize = FakeRelocalize
        try:
            adapter.init_relocalization(
                "no-z", RelocalizationConfig(x=1.0, y=2.0, yaw=0.3))
            adapter.init_relocalization(
                "zero-z", RelocalizationConfig(x=1.0, y=2.0, z=0.0, yaw=0.3))
        finally:
            ros_adapter.Relocalize = original_relocalize
            map_file.close()

        self.assertFalse(requests[0].use_z)
        self.assertEqual(requests[0].z, 0.0)
        self.assertTrue(requests[1].use_z)
        self.assertEqual(requests[1].z, 0.0)

    def test_relocalization_init_reports_service_rejection(self):
        class FakeRelocalize:
            class Request:
                pass

        adapter = self._adapter_with_graph([])
        map_file = NamedTemporaryFile(suffix=".pcd")
        adapter.selected_map_path = Path(map_file.name)
        adapter.last_map_path = None
        adapter.last_map_dir = None
        adapter.last_map_name = None
        adapter.relocalize_client = object()
        adapter._call_service = lambda client, request, service, timeout_sec: (
            SimpleNamespace(
                success=False,
                message="LIO_NOT_READY: waiting for consecutive valid synchronized cloud/odom inputs: current=4 required=10",
            )
        )

        original_relocalize = ros_adapter.Relocalize
        ros_adapter.Relocalize = FakeRelocalize
        try:
            feedback = adapter.init_relocalization(
                "not-ready", RelocalizationConfig(x=1.0, y=2.0, yaw=0.3))
        finally:
            ros_adapter.Relocalize = original_relocalize
            map_file.close()

        self.assertEqual(feedback.feedback, FeedbackStatus.FAILURE)
        self.assertIn("Relocalization request rejected", feedback.notice)
        self.assertIn("current=4 required=10", feedback.notice)
        self.assertNotIn("Relocalization request sent", feedback.notice)

    def test_bridge_motion_control_updates_adapter_state(self):
        adapter = self._adapter_with_graph([])
        adapter.bridge_motion_enable_client = object()
        adapter.bridge_motion_enabled = None
        requests = []
        adapter._call_service = lambda client, request, service, timeout_sec: (
            requests.append(request) or SimpleNamespace(success=True, message="ok")
        )

        stop_feedback = adapter.set_bridge_motion_enabled("stop-seq", False)
        self.assertFalse(adapter.bridge_motion_enabled)
        run_feedback = adapter.set_bridge_motion_enabled("run-seq", True)

        self.assertEqual(stop_feedback.feedback, FeedbackStatus.SUCCESS)
        self.assertEqual(run_feedback.feedback, FeedbackStatus.SUCCESS)
        self.assertFalse(requests[0].data)
        self.assertTrue(requests[1].data)
        self.assertTrue(adapter.bridge_motion_enabled)


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()
