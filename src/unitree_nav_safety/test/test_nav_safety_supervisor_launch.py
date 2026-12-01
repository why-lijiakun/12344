import threading
import time

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch_ros.actions import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from unitree_navigation_msgs.msg import LocalizationQuality, NavigationSafetyStatus, RouteContext


@pytest.mark.launch_test
def generate_test_description():
    supervisor = Node(
        package="unitree_nav_safety",
        executable="nav_safety_supervisor",
        name="nav_safety_supervisor_task12_test",
        output="screen",
        parameters=[
            {
                "cmd_vel_nav_topic": "/task12/cmd_vel_nav",
                "cmd_vel_topic": "/task12/cmd_vel",
                "safety_status_topic": "/task12/safety_status",
                "route_context_topic": "/task12/route_context",
                "localization_quality_topic": "/task12/localizer/quality",
                "control_rate_hz": 20.0,
                "command_stale_timeout_sec": 0.5,
                "safety_status_stale_timeout_sec": 0.5,
                "route_context_stale_timeout_sec": 0.5,
                "quality_stale_timeout_sec": 0.8,
            }
        ],
    )
    return (
        launch.LaunchDescription(
            [
                supervisor,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"supervisor": supervisor},
    )


class SupervisorFixture:
    def __init__(self):
        self.node = rclpy.create_node("task12_supervisor_fixture")
        self.cmd_pub = self.node.create_publisher(Twist, "/task12/cmd_vel_nav", 10)
        self.status_pub = self.node.create_publisher(
            NavigationSafetyStatus, "/task12/safety_status", 10
        )
        self.route_pub = self.node.create_publisher(
            RouteContext, "/task12/route_context", 10
        )
        self.quality_pub = self.node.create_publisher(
            LocalizationQuality,
            "/task12/localizer/quality",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._lock = threading.Lock()
        self.commands = []
        self.command_sub = self.node.create_subscription(
            Twist, "/task12/cmd_vel", self._command_callback, 50
        )

    def close(self):
        self.node.destroy_node()

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _command_callback(self, message):
        with self._lock:
            self.commands.append(message)

    def latest_command(self):
        with self._lock:
            if not self.commands:
                return None
            return self.commands[-1]

    def publish_all(self, *, route_id=7, segment_index=2, protective_stop=False, vx=0.24):
        status = NavigationSafetyStatus()
        status.route_id = route_id
        status.segment_index = segment_index
        status.global_state = (
            NavigationSafetyStatus.GLOBAL_STATE_PROTECTIVE_STOP
            if protective_stop
            else NavigationSafetyStatus.GLOBAL_STATE_NORMAL
        )
        status.internal_phase = (
            NavigationSafetyStatus.PHASE_STOP_OBSERVE
            if protective_stop
            else NavigationSafetyStatus.PHASE_INACTIVE
        )
        status.q_state = NavigationSafetyStatus.EVIDENCE_HEALTHY
        status.c_state = NavigationSafetyStatus.EVIDENCE_HEALTHY
        status.g_state = NavigationSafetyStatus.EVIDENCE_HEALTHY
        status.p_state = NavigationSafetyStatus.EVIDENCE_HEALTHY
        status.o_state = (
            NavigationSafetyStatus.EVIDENCE_SUSPECT
            if protective_stop
            else NavigationSafetyStatus.EVIDENCE_HEALTHY
        )
        status.h_state = NavigationSafetyStatus.EVIDENCE_HEALTHY
        status.fault_code = "SAFETY_OBSTACLE_BLOCKED" if protective_stop else ""
        self.status_pub.publish(status)

        route = RouteContext()
        route.route_id = route_id
        route.segment_index = segment_index
        self.route_pub.publish(route)

        quality = LocalizationQuality()
        quality.mode = LocalizationQuality.MODE_TRACKING
        quality.state = LocalizationQuality.STATE_HEALTHY
        quality.sequence = 11
        self.quality_pub.publish(quality)

        command = Twist()
        command.linear.x = vx
        command.angular.z = 0.13
        self.cmd_pub.publish(command)


class TestNavSafetySupervisor:
    def setup_method(self):
        rclpy.init()
        self.fixture = SupervisorFixture()

    def teardown_method(self):
        self.fixture.close()
        rclpy.shutdown()

    def test_forwards_cmd_vel_nav_when_evidence_is_healthy(self):
        for _ in range(5):
            self.fixture.publish_all(vx=0.24)
            self.fixture.spin_for(0.1)

        latest = self.fixture.latest_command()
        assert latest is not None
        assert latest.linear.x > 0.2
        assert latest.angular.z > 0.1

    def test_zeros_cmd_vel_when_safety_status_requests_stop(self):
        for _ in range(5):
            self.fixture.publish_all(protective_stop=True, vx=0.24)
            self.fixture.spin_for(0.1)

        latest = self.fixture.latest_command()
        assert latest is not None
        assert latest.linear.x == 0.0
        assert latest.angular.z == 0.0
