import json
import os
import struct
import tempfile
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from launch_ros.actions import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster
from unitree_navigation_msgs.action import NavigateToNode
from unitree_navigation_msgs.msg import LocalizationQuality, RouteContext


def _make_topology_file():
    handle = tempfile.NamedTemporaryFile(
        mode="w", suffix="-task6-topology.json", delete=False, encoding="utf-8"
    )
    json.dump(
        {
            "map_name": "task6_test",
            "nodes": [
                {"name": "A", "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}},
                {"name": "B", "pose": {"x": 2.0, "y": 0.0, "yaw": 0.0}},
                {"name": "C", "pose": {"x": 5.0, "y": 0.0, "yaw": 0.0}},
                {"name": "D", "pose": {"x": 0.0, "y": 0.5, "yaw": 0.0}},
                {"name": "E", "pose": {"x": 5.0, "y": 0.5, "yaw": 0.0}},
            ],
            "edges": [
                {
                    "name": "A_B",
                    "start_node": "A",
                    "end_node": "B",
                    "weight": 2.0,
                    "bidirectional": True,
                },
                {
                    "name": "D_E",
                    "start_node": "D",
                    "end_node": "E",
                    "weight": 5.0,
                    "bidirectional": True,
                },
            ],
            "tasks": [],
        },
        handle,
    )
    handle.close()
    return handle.name


_TOPOLOGY_FILE = _make_topology_file()


def _schedule_launch_loop_wakeup(_context):
    # Keep a pending timer in launch's asyncio loop.  This also makes shutdown
    # deterministic in restricted test namespaces where call_soon_threadsafe()
    # may not wake an otherwise idle selector.
    if _context.is_shutdown:
        return []
    return [
        launch.actions.TimerAction(
            period=0.5,
            actions=[
                launch.actions.OpaqueFunction(function=_schedule_launch_loop_wakeup)
            ],
        )
    ]


@pytest.mark.launch_test
def generate_test_description():
    topo_node = Node(
        package="unitree_topo_nav",
        executable="topo_nav_node",
        name="topo_nav_node_task6_test",
        output="screen",
        parameters=[
            {
                "topology_file": _TOPOLOGY_FILE,
                "cmd_vel_topic": "/task6/cmd_vel",
                "navigate_action_name": "/task6/navigate_to_node",
                "localization_quality_topic": "/task6/localizer/quality",
                "obstacle_cloud_topic": "/task6/body_cloud",
                "control_rate_hz": 20.0,
                "max_start_edge_distance": 1.0,
                "tf_lookup_timeout_sec": 0.05,
                "tf_source_stale_timeout_sec": 0.50,
                "localization_quality_stale_suspect_timeout_sec": 0.50,
                "localization_quality_stale_hard_timeout_sec": 1.50,
                "stopped_tf_observe_window_sec": 0.10,
                "stopped_tf_observe_timeout_sec": 2.00,
                "stopped_tf_sample_stale_timeout_sec": 0.50,
                "stopped_tf_healthy_hold_sec": 0.20,
                "stopped_tf_minimum_fresh_samples": 3,
                "stopped_tf_max_odom_window_translation_m": 0.05,
                "stopped_tf_max_odom_window_yaw_rad": 0.10,
                "stopped_tf_max_map_window_translation_m": 0.05,
                "stopped_tf_max_map_window_yaw_rad": 0.10,
                "stopped_tf_hard_odom_single_translation_m": 0.35,
                "stopped_tf_hard_odom_single_yaw_rad": 0.60,
                "stopped_tf_hard_map_single_translation_m": 1.00,
                "stopped_tf_hard_map_single_yaw_rad": 0.60,
                "stopped_tf_hard_odom_window_translation_m": 1.00,
                "stopped_tf_hard_odom_window_yaw_rad": 1.00,
                "stopped_tf_hard_map_window_translation_m": 1.00,
                "stopped_tf_hard_map_window_yaw_rad": 1.00,
                "stopped_tf_max_net_translation_m": 0.15,
                "stopped_tf_max_net_yaw_rad": 0.30,
                "stopped_tf_max_cumulative_path_m": 0.30,
                "stopped_tf_max_cumulative_yaw_rad": 0.60,
                "stopped_tf_max_recovery_along_innovation_m": 0.20,
                "stopped_tf_max_recovery_cross_innovation_m": 0.15,
                "stopped_tf_max_recovery_yaw_innovation_rad": 0.30,
                "stopped_tf_hard_along_innovation_m": 1.00,
                "stopped_tf_hard_cross_innovation_m": 1.00,
                "stopped_tf_hard_yaw_innovation_rad": 0.60,
                "route_recovery_tolerance_m": 0.50,
                "obstacle_cloud_stale_timeout_sec": 0.50,
                "obstacle_require_verified_coverage": False,
                "obstacle_min_points": 5,
                "route_context_topic": "/task6/route_context",
            }
        ],
    )
    return (
        launch.LaunchDescription(
            [
                topo_node,
                launch.actions.OpaqueFunction(function=_schedule_launch_loop_wakeup),
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"topo_node": topo_node},
    )


class SafetyFixture:
    _global_sequence_lock = threading.Lock()
    _global_sequence = 0

    def __init__(self):
        self.node = rclpy.create_node("task6_navigation_action_fixture")
        self.tf_broadcaster = TransformBroadcaster(self.node)
        self.quality_pub = self.node.create_publisher(
            LocalizationQuality,
            "/task6/localizer/quality",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.cloud_pub = self.node.create_publisher(
            PointCloud2, "/task6/body_cloud", 10
        )
        self.action_client = ActionClient(
            self.node, NavigateToNode, "/task6/navigate_to_node"
        )
        self._lock = threading.Lock()
        self._quality_mode = "healthy"
        self._success_count = 0
        self._obstacle_blocked = False
        self._body_x = 0.0
        self._body_y = 0.0
        self._body_z = 0.0
        self.commands = []
        self.feedback_states = []
        self.route_contexts = []
        self.command_sub = self.node.create_subscription(
            Twist, "/task6/cmd_vel", self._command_callback, 50
        )
        self.route_context_sub = self.node.create_subscription(
            RouteContext, "/task6/route_context", self._route_context_callback, 50
        )
        self.tf_timer = self.node.create_timer(0.05, self._publish_tf_and_cloud)
        self.quality_timer = self.node.create_timer(0.10, self._publish_quality_timer)

    def close(self):
        self.node.destroy_node()

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _command_callback(self, message):
        with self._lock:
            self.commands.append((time.monotonic(), message))

    def _route_context_callback(self, message):
        with self._lock:
            self.route_contexts.append(message)

    def command_count(self):
        with self._lock:
            return len(self.commands)

    def commands_after(self, index):
        with self._lock:
            return list(self.commands[index:])

    def feedback_count(self, state):
        with self._lock:
            return self.feedback_states.count(state)

    def latest_route_context(self):
        with self._lock:
            if not self.route_contexts:
                return None
            return self.route_contexts[-1]

    def has_route_context_after(self, route_id):
        with self._lock:
            return any(context.route_id > route_id for context in self.route_contexts)

    def set_obstacle_blocked(self, blocked):
        with self._lock:
            self._obstacle_blocked = blocked

    def set_body_position(self, x, y, z=0.0):
        with self._lock:
            self._body_x = x
            self._body_y = y
            self._body_z = z

    def _feedback_callback(self, message):
        with self._lock:
            self.feedback_states.append(message.feedback.state)

    def _publish_tf_and_cloud(self):
        stamp = self.node.get_clock().now().to_msg()
        map_odom = TransformStamped()
        map_odom.header.stamp = stamp
        map_odom.header.frame_id = "map"
        map_odom.child_frame_id = "odom"
        map_odom.transform.rotation.w = 1.0
        odom_body = TransformStamped()
        odom_body.header.stamp = stamp
        odom_body.header.frame_id = "odom"
        odom_body.child_frame_id = "body"
        with self._lock:
            odom_body.transform.translation.x = self._body_x
            odom_body.transform.translation.y = self._body_y
            odom_body.transform.translation.z = self._body_z
        odom_body.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform([map_odom, odom_body])

        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = "body"
        with self._lock:
            obstacle_blocked = self._obstacle_blocked
        points = (
            [(0.4, 0.0, 0.0)] * 5
            if obstacle_blocked
            else [(2.0, 2.0, 2.0)]
        )
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.data = b"".join(struct.pack("<fff", *point) for point in points)
        cloud.is_dense = True
        self.cloud_pub.publish(cloud)

    def _quality_message(self, accepted, state, failures, successes, reason):
        message = LocalizationQuality()
        stamp = self.node.get_clock().now().to_msg()
        message.header.stamp = stamp
        message.header.frame_id = "map"
        message.report_stamp = Time(sec=stamp.sec, nanosec=stamp.nanosec)
        with SafetyFixture._global_sequence_lock:
            SafetyFixture._global_sequence += 1
            message.sequence = SafetyFixture._global_sequence
        message.mode = LocalizationQuality.MODE_TRACKING
        message.state = state
        message.accepted = accepted
        message.rough_converged = accepted
        message.refine_converged = accepted
        message.rough_score = 0.1 if accepted else 0.0
        message.refine_score = 0.1 if accepted else 0.0
        message.input_points = 100 if accepted else 0
        message.correction_xy = 0.0
        message.correction_yaw = 0.0
        message.consecutive_failures = failures
        message.consecutive_successes = successes
        message.reason = reason
        return message

    def _publish_quality_timer(self):
        with self._lock:
            mode = self._quality_mode
            if mode == "paused":
                return
            self._success_count += 1
            successes = self._success_count
        state = (
            LocalizationQuality.STATE_HEALTHY
            if successes >= 2 or mode == "healthy"
            else LocalizationQuality.STATE_SUSPECT
        )
        self.quality_pub.publish(
            self._quality_message(True, state, 0, successes, "tracking accepted")
        )

    def inject_suspect(self):
        with self._lock:
            self._quality_mode = "paused"
            self._success_count = 0
        self.quality_pub.publish(
            self._quality_message(
                False,
                LocalizationQuality.STATE_SUSPECT,
                1,
                0,
                "tracking rejected",
            )
        )

    def start_recovery(self):
        with self._lock:
            self._success_count = 0
            self._quality_mode = "recover"

    def send_goal(self, target_node="B"):
        goal = NavigateToNode.Goal()
        goal.target_node = target_node
        future = self.action_client.send_goal_async(
            goal, feedback_callback=self._feedback_callback
        )
        wait_for(lambda: future.done(), 5.0, "goal response", self.node)
        handle = future.result()
        if not handle.accepted:
            raise AssertionError("navigation goal was rejected")
        return handle, handle.get_result_async()


def wait_for(predicate, timeout, label, node=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        if node is None:
            time.sleep(0.02)
        else:
            rclpy.spin_once(node, timeout_sec=0.02)
    raise AssertionError(f"timed out waiting for {label}")


def is_nonzero(command):
    return (
        abs(command.linear.x) > 1e-5
        or abs(command.linear.y) > 1e-5
        or abs(command.angular.z) > 1e-5
    )


def has_three_consecutive_zeros(samples):
    run = 0
    for _, command in samples:
        if is_nonzero(command):
            run = 0
        else:
            run += 1
            if run >= 3:
                return True
    return False


class TestNavigationActionProtectiveStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.fixture = SafetyFixture()
        self.assertTrue(self.fixture.action_client.wait_for_server(timeout_sec=10.0))
        self.fixture.spin_for(0.8)

    def tearDown(self):
        self.fixture.close()

    def test_soft_stop_cancel_and_same_goal_recovery(self):
        self.fixture.set_body_position(1.0, 2.0)
        self.fixture.spin_for(0.2)
        far_command_index = self.fixture.command_count()
        _, far_result = self.fixture.send_goal("B")
        wait_for(lambda: far_result.done(), 5.0, "far-edge abort", self.fixture.node)
        far_response = far_result.result()
        self.assertEqual(far_response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn("nearest start edge 'D_E' is too far", far_response.result.message)
        self.assertFalse(
            any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(far_command_index)
            )
        )

        # The projection is closer to A, but target B lies directly ahead on
        # the same bidirectional edge.  The virtual start must choose P -> B
        # instead of forcing P -> A -> B.
        self.fixture.set_body_position(0.2, 0.2)
        self.fixture.spin_for(0.2)
        join_command_index = self.fixture.command_count()
        direct_handle, direct_result = self.fixture.send_goal("B")
        wait_for(
            lambda: any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(join_command_index)
            ),
            5.0,
            "nearest-edge joining motion",
            self.fixture.node,
        )
        # Feed a physically plausible pose sequence.  A single simulated
        # teleport would correctly trip the normal-motion TF rate guard before
        # the controller reaches the projected start.
        # Entering the 10 cm projection-join range is sufficient.  The action
        # must not wait for precise_xy_tolerance or an exact P pose.
        for body_y in (0.15, 0.10, 0.08):
            self.fixture.set_body_position(0.2, body_y)
            self.fixture.spin_for(0.10)
        wait_for(
            lambda: (
                self.fixture.latest_route_context() is not None
                and self.fixture.latest_route_context().segment_index == 2
            ),
            3.0,
            "projected start to B route context",
            self.fixture.node,
        )
        direct_context = self.fixture.latest_route_context()
        self.assertAlmostEqual(direct_context.segment_start.x, 0.2)
        self.assertAlmostEqual(direct_context.segment_target.x, 2.0)
        cancel_future = direct_handle.cancel_goal_async()
        wait_for(lambda: cancel_future.done(), 3.0, "direct goal cancel", self.fixture.node)
        wait_for(lambda: direct_result.done(), 3.0, "direct canceled result", self.fixture.node)
        direct_response = direct_result.result()
        self.assertEqual(direct_response.status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(list(direct_response.result.planned_nodes), ["B"])

        # A_B is geometrically closer, but it cannot reach E.  The action must
        # select the slightly farther D_E candidate and join its projection.
        self.fixture.set_body_position(1.8, 0.1)
        self.fixture.spin_for(0.2)
        reachable_command_index = self.fixture.command_count()
        reachable_handle, reachable_result = self.fixture.send_goal("E")
        wait_for(
            lambda: any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(reachable_command_index)
            ),
            5.0,
            "route-aware alternate edge joining motion",
            self.fixture.node,
        )
        for body_y in (0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.42):
            self.fixture.set_body_position(1.8, body_y)
            self.fixture.spin_for(0.10)
        wait_for(
            lambda: (
                self.fixture.latest_route_context() is not None
                and self.fixture.latest_route_context().route_id > direct_context.route_id
                and self.fixture.latest_route_context().segment_index == 2
            ),
            3.0,
            "route-aware alternate edge context",
            self.fixture.node,
        )
        reachable_context = self.fixture.latest_route_context()
        self.assertAlmostEqual(reachable_context.segment_start.x, 1.8)
        self.assertAlmostEqual(reachable_context.segment_start.y, 0.5)
        self.assertAlmostEqual(reachable_context.segment_target.x, 5.0)
        self.assertAlmostEqual(reachable_context.segment_target.y, 0.5)
        cancel_future = reachable_handle.cancel_goal_async()
        wait_for(
            lambda: cancel_future.done(), 3.0, "alternate edge goal cancel", self.fixture.node
        )
        wait_for(
            lambda: reachable_result.done(),
            3.0,
            "alternate edge canceled result",
            self.fixture.node,
        )
        self.assertEqual(reachable_result.result().status, GoalStatus.STATUS_CANCELED)

        self.fixture.set_body_position(1.8, 0.2)
        self.fixture.spin_for(0.2)
        no_path_command_index = self.fixture.command_count()
        _, no_path_result = self.fixture.send_goal("C")
        wait_for(lambda: no_path_result.done(), 5.0, "no-path abort", self.fixture.node)
        no_path_response = no_path_result.result()
        self.assertEqual(no_path_response.status, GoalStatus.STATUS_ABORTED)
        self.assertIn("no topology path", no_path_response.result.message)
        self.assertIn("to C", no_path_response.result.message)
        self.assertFalse(
            any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(no_path_command_index)
            )
        )

        self.fixture.set_body_position(0.0, 0.0)
        self.fixture.set_obstacle_blocked(True)
        self.fixture.spin_for(0.2)
        first_handle, first_result = self.fixture.send_goal()
        wait_for(
            lambda: self.fixture.feedback_count("SAFETY_RECOVERY_WAITING_O") >= 3,
            2.0,
            "preflight obstacle gate",
            self.fixture.node,
        )
        self.assertFalse(first_result.done(), "preflight obstacle must keep action active")
        self.fixture.set_obstacle_blocked(False)
        first_motion_index = self.fixture.command_count()
        wait_for(
            lambda: any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(first_motion_index)
            ),
            5.0,
            "first goal motion",
            self.fixture.node,
        )
        wait_for(
            lambda: (
                self.fixture.latest_route_context() is not None
                and self.fixture.latest_route_context().segment_index == 2
            ),
            2.0,
            "first topology-edge route context",
            self.fixture.node,
        )
        first_context = self.fixture.latest_route_context()
        self.assertGreater(first_context.route_id, 0)
        self.assertEqual(first_context.segment_index, 2)
        self.assertEqual(first_context.navigation_mode, RouteContext.FOLLOW_TOPO_EDGE)
        self.assertAlmostEqual(first_context.segment_start.x, 0.0)
        self.assertAlmostEqual(first_context.segment_start.y, 0.0)
        self.assertAlmostEqual(first_context.segment_target.x, 2.0)
        self.assertAlmostEqual(first_context.segment_target.y, 0.0)
        self.assertAlmostEqual(first_context.local_goal.x, 2.0)
        self.assertAlmostEqual(first_context.local_goal.y, 0.0)
        self.assertTrue(first_context.final_segment)
        first_route_id = first_context.route_id

        first_stop_index = self.fixture.command_count()
        self.fixture.inject_suspect()
        wait_for(
            lambda: has_three_consecutive_zeros(
                self.fixture.commands_after(first_stop_index)
            ),
            2.0,
            "protective stop zeros",
            self.fixture.node,
        )
        self.assertFalse(first_result.done(), "soft Q stop must keep action active")

        cancel_future = first_handle.cancel_goal_async()
        wait_for(
            lambda: cancel_future.done(), 3.0, "cancel response", self.fixture.node
        )
        wait_for(lambda: first_result.done(), 3.0, "canceled result", self.fixture.node)
        self.assertEqual(first_result.result().status, GoalStatus.STATUS_CANCELED)

        self.fixture.start_recovery()
        self.fixture.spin_for(0.3)
        second_handle, second_result = self.fixture.send_goal()
        second_motion_index = self.fixture.command_count()
        wait_for(
            lambda: any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(second_motion_index)
            ),
            6.0,
            "second goal initial motion",
            self.fixture.node,
        )
        wait_for(
            lambda: self.fixture.has_route_context_after(first_route_id),
            2.0,
            "second route context with a new route id",
            self.fixture.node,
        )

        second_stop_index = self.fixture.command_count()
        self.fixture.inject_suspect()
        wait_for(
            lambda: has_three_consecutive_zeros(
                self.fixture.commands_after(second_stop_index)
            ),
            2.0,
            "second protective stop zeros",
            self.fixture.node,
        )
        self.assertFalse(second_result.done())

        resume_index = self.fixture.command_count()
        self.fixture.start_recovery()
        wait_for(
            lambda: any(
                is_nonzero(command)
                for _, command in self.fixture.commands_after(resume_index)
            ),
            5.0,
            "same goal resumed motion",
            self.fixture.node,
        )
        self.assertFalse(second_result.done(), "recovery must continue the same goal")

        cancel_future = second_handle.cancel_goal_async()
        wait_for(
            lambda: cancel_future.done(), 3.0, "second cancel response", self.fixture.node
        )
        wait_for(
            lambda: second_result.done(), 3.0, "second canceled result", self.fixture.node
        )
        self.assertEqual(second_result.result().status, GoalStatus.STATUS_CANCELED)

@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_topo_node_exited_cleanly(self, proc_info, topo_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=topo_node)

    @classmethod
    def tearDownClass(cls):
        if os.path.exists(_TOPOLOGY_FILE):
            os.unlink(_TOPOLOGY_FILE)
